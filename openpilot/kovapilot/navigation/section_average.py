"""KOVA kova_sectionavgimpl_1213 (janpoo 12/13 09:24:50 '넣는 것을 검토해줘 평균이 높을 때는 낮추는 것 까지 검토', 10:05:12
'1. A 2.B 3. B 4.A 5.A 6.A 7.B 좋아'): the section speed enforcement zone average, stage 1 = counted, shown and recorded only.
Nothing here reaches the planner or the camera events: the car keeps the limit cap as before (applied is always false).

- Zone: open while the car navigation (CAN-FD 0x4B4 POS_RANGE_AVG_SPEED 1-509 with a 0x4A3 limit) or the app (a section it
  reports inside, kova_navi_udp.app_section, up to 50 km before its end) says so. When neither does, a gap (tunnel, app lost or
  suspended) is bridged by wheel distance while the app's remaining distance counted down stays above END_NEAR_M (GAP_MAX_NS at
  most), without that distance for CAR_GAP_NS; the car's 0 (once it reported the zone) or the app's section stopping near its end
  is the end, and the app's next section starts a new zone. A limit change inside falls back to 'unknown' (how 0x4B4 counts then
  is unknown).
- Start seen: the car's 0 or the app reporting no section within START_WINDOW_NS before the zone; elapsed time and distance
  (vEgo x ACTUAL_PER_VEGO) count from there.
- Average now (actual speed): the car's 0x4B4 / CAR_PER_ACTUAL, else the comma's own count (start seen), else unknown. The app's
  average fields are recorded only (their meaning is unknown).
- Target average = limit - 2 ('2.B'). Start seen with the remaining distance: remaining / (zone length / target average - elapsed),
  zone length = traveled + remaining, within [limit x 0.8 ('4.A'), min(set speed, limit + 20) ('3.B')], 'cannotMeet' below the
  lower bound; once that time is used up (slower than the target average so far: any speed keeps the average under it) the upper
  bound, 'ok' (kova_sectionfix_1214, janpoo 12/14 00:05:17 'b. A'). Otherwise with an average: max(lower, target average - 5) while
  above it, else the limit (no raising). Recomputed every second, floored to km/h (never faster than needed), moving 1 km/h at most
  every 2 s.
KOVA: 구간단속 평균(1단계 = 셈·표시·기록만, 차 움직임 바뀜 0) — 지금 평균 = 차 0x4B4 ÷1.03 → 콤마 셈(시작 봤을 때만) → 모름 ·
목표 평균 = 제한−2 · 목표 = 남은 거리 ÷ (구간 길이 ÷ 목표 평균 − 지난 시간), 위 min(설정, 제한+20)·아래 제한×0.8 · 끊김은 바퀴
거리로 이어 셈, 끝(차 0·앱 끝 근처)이면 처음부터 · 구간 안 제한 바뀜 → 모름.
kova_sectionfix_1214: 그 시간을 다 썼으면(이미 목표 평균보다 천천히 옴) 목표 = 위 상한·ok(전에는 'CAN'T MEET').
"""
from dataclasses import dataclass
import math

from openpilot.kovapilot.navigation.kova_navi_udp import AppSection

ACTUAL_PER_VEGO = 1.011  # GPS / vEgo distance, janpoo's IONIQ 9 (kova_sectionavg_1213 2 ②: 1.006-1.015 measured)
CAR_PER_ACTUAL = 1.03  # 0x4B4 average / actual speed, cluster basis (kova_sectionavg_1213 2 ①)
MARGIN_KPH = 2  # target average = limit - 2
OVER_LIMIT_KPH = 20  # upper bound min(set speed, limit + 20)
LOWER_RATIO = 0.8  # lower bound limit x 0.8
FEEDBACK_KPH = 5  # without the start or the remaining distance: max(lower, target average - 5) while above it
CAR_ZONE_MAX = 509  # 0x4B4 1-509 inside a zone, 0 outside; 510 came only at ignition (vehicle_navi.SECTION_START_AVG)
START_WINDOW_NS = 5_000_000_000
END_NEAR_M = 150.0  # the app's section stopping within this of its end is the end
NEXT_SECTION_M = 500.0  # the app's remaining distance this much above the one counted down: its next section
GAP_MAX_NS = 600_000_000_000  # 10 min: an 11 km tunnel at 66 km/h
CAR_GAP_NS = 3_000_000_000  # no remaining distance (the car only): 3 s, as carrot starts over after 3 s off
RECOMPUTE_NS = 1_000_000_000
STEP_NS = 2_000_000_000
MIN_COUNT_S = 5.0  # the comma's own average from 5 s after the start


@dataclass
class Zone:
  zone_id: int
  limit_kph: int
  start: tuple[int, float] | None  # (ns, odo m) of a seen start, None: not seen
  last_in_ns: int
  fallback: bool = False  # the limit changed inside
  gap: bool = False  # no source reports the zone in the last update
  car_seen: bool = False  # the car navigation reported this zone (its 0 then ends it)
  app_anchor: tuple[int, float, float] | None = None  # (app report ns, its remaining m, odo m when it came)


class SectionAverage:
  def __init__(self):
    self.zone: Zone | None = None
    self.next_id = 0
    self.car_out_ns: int | None = None  # the last 0x4B4 0 (outside a zone)
    self.app_out_ns: int | None = None  # the last app report without a section inside
    self.car_raw = 0
    self.app: AppSection | None = None
    self.set_speed_kph: float | None = None
    self.desired: int | None = None
    self.state = "unknown"
    self.target: int | None = None
    self.target_ns = 0
    self.compute_ns: int | None = None

  def update(self, now_ns: int, odo_m: float, car_average: int | None, car_limit_kph: float | None,
             app: tuple[AppSection | None, int] | None, set_speed_kph: float | None = None) -> None:
    """car_average: 0x4B4 as sent while fresh on a car where it is a zone average, else None; car_limit_kph: 0x4A3 while fresh;
    app: (its section inside or None, report ns) while the app reports, else None; set_speed_kph: carState.vCruiseCluster."""
    car_in = car_average is not None and 0 < car_average <= CAR_ZONE_MAX
    section = app[0] if app is not None else None
    if car_average == 0:
      self.car_out_ns = now_ns
    if app is not None and section is None:
      self.app_out_ns = now_ns
    self.car_raw, self.app = (car_average if car_in else 0), section
    self.set_speed_kph = set_speed_kph if set_speed_kph is not None and 0 < set_speed_kph < 255 else None
    car_limit = round(car_limit_kph) if car_in and car_limit_kph is not None and 30 < car_limit_kph <= 200 else None
    limit = section.limit_kph if section is not None else car_limit
    zone = self.zone
    # the app went on to its next section: that one starts here
    next_seen = zone is not None and section is not None and zone.app_anchor is not None and \
      section.remaining_m > self.remaining_m(odo_m) + NEXT_SECTION_M
    if next_seen:
      zone = self.zone = None
    if zone is None:
      if limit is None:
        return
      seen = next_seen or (car_in and self._recent(self.car_out_ns, now_ns)) or \
        (section is not None and self._recent(self.app_out_ns, now_ns))
      self.next_id += 1
      zone = self.zone = Zone(self.next_id, limit, (now_ns, odo_m) if seen else None, now_ns)
      self.target = self.compute_ns = None
    elif car_in or section is not None:
      zone.last_in_ns, zone.gap = now_ns, False
      if limit is not None and limit != zone.limit_kph:
        zone.fallback, zone.limit_kph = True, limit
      remaining = self.remaining_m(odo_m)
      if section is None and app is not None and remaining is not None and remaining <= END_NEAR_M:
        zone.app_anchor = None  # the app's section ended near its end while the car still reports the zone
    else:
      zone.gap = True
      remaining = self.remaining_m(odo_m)
      hold_ns = GAP_MAX_NS if remaining is not None else CAR_GAP_NS
      if (car_average == 0 and zone.car_seen) or (remaining is not None and remaining <= END_NEAR_M) or \
         now_ns - zone.last_in_ns > hold_ns:
        self.zone = self.target = None
        return
    zone.car_seen = zone.car_seen or car_in
    if section is not None and (zone.app_anchor is None or zone.app_anchor[0] != app[1]):
      zone.app_anchor = (app[1], section.remaining_m, odo_m)
    self._step_target(now_ns, odo_m)

  @staticmethod
  def _recent(seen_ns: int | None, now_ns: int) -> bool:
    return seen_ns is not None and 0 <= now_ns - seen_ns <= START_WINDOW_NS

  def elapsed_s(self, now_ns: int) -> float | None:
    start = self.zone.start
    return (now_ns - start[0]) / 1e9 if start is not None else None

  def traveled_m(self, odo_m: float, raw: bool = False) -> float | None:
    start = self.zone.start
    return (odo_m - start[1]) * (1.0 if raw else ACTUAL_PER_VEGO) if start is not None else None

  def remaining_m(self, odo_m: float) -> float | None:
    anchor = self.zone.app_anchor
    return max(0.0, anchor[1] - (odo_m - anchor[2]) * ACTUAL_PER_VEGO) if anchor is not None else None

  def average(self, now_ns: int, odo_m: float) -> tuple[float | None, str]:
    """(average now in km/h, its source)."""
    if self.car_raw:
      return self.car_raw / CAR_PER_ACTUAL, "car"
    elapsed = self.elapsed_s(now_ns)
    if elapsed is not None and elapsed >= MIN_COUNT_S:
      return self.traveled_m(odo_m) / elapsed * 3.6, "comma"
    return None, "none"

  def _desired(self, now_ns: int, odo_m: float) -> tuple[int | None, str]:
    zone = self.zone
    limit = zone.limit_kph
    goal, lower = limit - MARGIN_KPH, limit * LOWER_RATIO
    upper = limit + OVER_LIMIT_KPH if self.set_speed_kph is None else min(self.set_speed_kph, limit + OVER_LIMIT_KPH)
    elapsed, remaining = self.elapsed_s(now_ns), self.remaining_m(odo_m)
    average = self.average(now_ns, odo_m)[0]
    if zone.fallback:
      return None, "unknown"
    if elapsed is not None and remaining is not None and remaining > END_NEAR_M:
      left = (self.traveled_m(odo_m) + remaining) / (goal / 3.6) - elapsed
      # KOVA kova_sectionfix_1214 (janpoo 12/14 00:05:17 'b. A'): left <= 0, slower than the target average so far: the upper bound.
      speed = remaining / left * 3.6 if left > 0 else math.inf
      state = "ok" if speed >= lower else "cannotMeet"
    elif average is not None:
      speed = max(lower, goal - FEEDBACK_KPH) if average > goal else limit
      state = "ok" if elapsed is not None else "startUnknown"
    else:
      return None, "unknown"
    return math.floor(min(upper, max(lower, speed)) + 1e-6), state

  def _step_target(self, now_ns: int, odo_m: float) -> None:
    if self.compute_ns is None or now_ns - self.compute_ns >= RECOMPUTE_NS:
      self.compute_ns = now_ns
      self.desired, self.state = self._desired(now_ns, odo_m)
    if self.desired is None:
      self.target = None
    elif self.target is None:
      self.target, self.target_ns = self.desired, now_ns
    elif self.desired != self.target and now_ns - self.target_ns >= STEP_NS:
      self.target += 1 if self.desired > self.target else -1
      self.target_ns = now_ns

  def record(self, now_ns: int, odo_m: float) -> dict | None:
    """kovaNavigation.sectionAverage while in a zone (or bridging a gap), else None (the schema default: not active)."""
    zone = self.zone
    if zone is None:
      return None
    average, source = self.average(now_ns, odo_m)
    record = {"active": True, "zoneId": zone.zone_id, "limitKph": zone.limit_kph, "targetAverageKph": zone.limit_kph - MARGIN_KPH,
              "averageSource": source, "carAverageRaw": self.car_raw, "targetKph": self.target or 0, "state": self.state,
              "applied": False, "startSeen": zone.start is not None, "gap": zone.gap}
    app = self.app
    values = (("averageKph", average), ("remainingM", self.remaining_m(odo_m)), ("elapsedS", self.elapsed_s(now_ns)),
              ("traveledM", self.traveled_m(odo_m)), ("traveledRawM", self.traveled_m(odo_m, raw=True)))
    if app is not None:
      values += (("appAverageKph", app.average_kph), ("appOverallAverageKph", app.overall_average_kph),
                 ("appRemainingTimeS", app.remaining_time_s), ("appProgress", app.progress),
                 ("appBlockAverageKph", app.block_average_kph), ("appBlockTimeS", app.block_time_s))
    record.update((key, float(value)) for key, value in values if value is not None)
    return record
