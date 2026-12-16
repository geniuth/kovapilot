from collections.abc import Callable
from dataclasses import asdict, dataclass, replace
from math import isfinite

from openpilot.kovapilot.longitudinal.shadow import SpeedCandidate, select_candidate
from openpilot.kovapilot.navigation.camera_input import CameraInput, CameraInputs, MAX_CAMERA_AGE_NS
from openpilot.kovapilot.navigation.camera_profile import (
  PROFILE_ACCEL_MPS2, PROFILE_JERK_MPS3, RECOVERY_ACCEL_MPS2, SpeedRamp, speed_ramp, target_distance,
)

# KOVA kova_camdecelfix_1207 (janpoo 12/07 23:49:35 '1. A 2. A'): a hurried approach (Approach.min_finish_m) searches the deceleration
# it needs in these steps over decel_limit_mps2 and plans it with this margin (kova_camdecel_1207 sim_cd.py sample_adaptive); with
# less room than HURRY_MIN_ROOM_M it takes max_decel_mps2 at once.
# KOVA: 0.5 로 모자랄 때 필요한 감속을 0.05 걸음으로 찾고 1.15 배로 계획(1.2 까지, 모의 A 꼴).
HURRY_STEP_MPS2 = 0.05
HURRY_MARGIN = 1.15
HURRY_MIN_ROOM_M = 1.0
# Section zone events are present at distance 0 while the car is inside the zone: the app's kova_navi_udp EventTracker
# "section-N" (UDP and v2) and the stock navigation zone's vehicle_navi VehicleSectionTracker "car-section-N" (Approach.in_section).
# KOVA kova_sectentry_1208 (janpoo 12/08 08:39:13 '1. B'): 구간 안(거리 0) 이벤트 = 앱 section-N·순정 car-section-N.
SECTION_EVENT_PREFIXES = ("section-", "car-section-")


@dataclass
class Approach:
  initial_distance_m: float
  target_mps: float
  decel_limit_mps2: float = PROFILE_ACCEL_MPS2
  jerk_limit_mps3: float = PROFILE_JERK_MPS3
  response_time_s: float = 0.0
  response_distance_m: float = 0.0
  ramp: SpeedRamp | None = None
  start_distance_m: float | None = None
  progress_m: float = 0.0
  reached_distance_m: float | None = None
  overspeed_s: float = 0.0
  last_sample_ns: int | None = None
  was_over_target: bool = False
  last_cap_mps: float | None = None
  was_eligible: bool = False
  # The distance is an estimate (stock navigation): start on receipt and reach the target by the
  # margin before the estimated point, whatever the profile, using as little of decel_limit as fits.
  estimated_distance: bool = False
  # KOVA kova_camdecelfix_1207 (janpoo 12/07 23:49:35 '1. A 2. A'): unless the distance is an estimate, the finish is at least
  # min_finish_m before the point. When decel_limit_mps2 cannot reach the target there (response margin included), this approach
  # starts now, finishes there and plans the deceleration it needs (x HURRY_MARGIN, at most max_decel_mps2, None: decel_limit_mps2,
  # also when even that is short), its cap never above the decel_limit_mps2 ramp from the same start (limit_ramp).
  # KOVA: 끝점은 늘 min_finish_m 앞 이상 — 0.5 로 못 닿으면 그 다가가기만 바로 시작·필요한 감속(×1.15, max_decel 까지)·지금 램프보다 높지 않게.
  min_finish_m: float = 0.0
  max_decel_mps2: float | None = None
  hurried: bool = False
  # KOVA camera ramp (geniu 2026-12-16): with approach_start_m (speed cameras with a measured distance) every profile
  # starts its approach once the camera is this close (at once when first reported closer, earlier when -decel_limit_mps2 needs
  # more room) and spreads the slowdown evenly down to the latest finish (min_finish_m), in place of the profile's early finish
  # (profile 1: 75 % / profile 2: 50 % of the first reported distance) that cut the speed in a short stretch. None: as before.
  # KOVA: 과속 카메라는 프로필과 상관없이 600 m 부터(더 가까이에서 처음 받으면 바로) 카메라 100 m 앞까지 고르게 천천히 줄임.
  start_max_m: float | None = None
  limit_ramp: SpeedRamp | None = None
  # Inside a section zone (a section event at distance 0) the ramp moves on with the time since it started (ramp_ns), there being no
  # point ahead to measure; entry_cap_mps: the cap of the section approach this one takes over from (a new limit in the zone), where
  # its ramp starts when the car is faster (CameraShadow._enter_section).
  # KOVA kova_sectentry_1208 (janpoo 12/08 08:39:13 '1. B'): 구간 안이면 램프를 시작한 뒤 지난 시간으로 내려감, 같은 구간에서 이어받으면 그때 상한에서 시작.
  in_section: bool = False
  ramp_ns: int | None = None
  entry_cap_mps: float | None = None

  def sample(self, profile: int, distance_m: float, ego_mps: float, now_ns: int, eligible: bool) -> dict:
    # A section approach taking over from another one's cap starts its ramp there when the car is faster; any other at the car's speed.
    # KOVA kova_sectentry_1208 (janpoo 12/08 08:39:13 '1. B'): 이어받은 구간 다가가기는 그때 상한에서(차가 더 빠를 때), 나머지는 지금처럼 차 속도에서.
    start_mps = ego_mps if self.entry_cap_mps is None else min(ego_mps, self.entry_cap_mps)
    if self.ramp is None and self.min_finish_m > 0.0 and not self.estimated_distance and not self.hurried:
      self._hurry_if_short(distance_m, start_mps)
    spread = self.start_max_m is not None and not self.estimated_distance and not self.in_section  # KOVA camera ramp
    finish_m = target_distance(3 if self.estimated_distance or self.hurried or spread else profile, self.initial_distance_m,
                               self.target_mps)
    if not self.estimated_distance:
      finish_m = max(finish_m, self.min_finish_m)
    if self.last_sample_ns is not None and self.was_over_target:
      self.overspeed_s += min(0.25, (now_ns - self.last_sample_ns) / 1e9)
    self.last_sample_ns = now_ns
    self.was_over_target = ego_mps > self.target_mps
    if ego_mps <= self.target_mps and self.reached_distance_m is None:
      self.reached_distance_m = distance_m

    if self.ramp is None:
      reserve_m = ego_mps * self.response_time_s if ego_mps > self.target_mps else 0.0
      minimum = speed_ramp(max(start_mps, self.target_mps), self.target_mps, self.decel_limit_mps2, max_jerk_mps3=self.jerk_limit_mps3)
      # Allow one model update of travel to avoid crossing the calculated start between frames.
      latest_start_m = finish_m + reserve_m + minimum.distance_m + ego_mps * 0.05
      if spread:
        start_now = self.hurried or distance_m <= max(self.start_max_m, latest_start_m)  # KOVA camera ramp
      else:
        start_now = profile == 1 or self.estimated_distance or self.hurried or distance_m <= latest_start_m
      if start_now:
        self.start_distance_m = distance_m
        self.response_distance_m = reserve_m
        self.ramp_ns = now_ns
        self.ramp = speed_ramp(minimum.start_mps, self.target_mps, self.decel_limit_mps2, distance_m - finish_m - reserve_m,
                               max_jerk_mps3=self.jerk_limit_mps3)

    planned_finish = None
    phase = "waiting"
    self.last_cap_mps = None
    if self.ramp is not None and self.in_section and self.ramp_ns is not None:
      # Inside a section zone the distance stays 0: the cap is the ramp's speed at the time since it started (the same ramp as a
      # camera's: the jerk limit in and out, at most decel_limit_mps2), the progress the ramp's own distance by then.
      # KOVA kova_sectentry_1208 (janpoo 12/08 08:39:13 '1. B'): 구간 안은 거리가 늘 0 — 상한 = 시작 뒤 지난 시간의 램프 속도(카메라와 같은 램프).
      elapsed_s = max(0.0, (now_ns - self.ramp_ns) / 1e9)
      traveled_m, ramp_mps = self.ramp.sample(elapsed_s)
      if self.limit_ramp is not None:
        ramp_mps = min(ramp_mps, self.limit_ramp.sample(elapsed_s)[1])
      # an earlier now (never in plannerd) keeps the cap reached so far
      self.last_cap_mps = ramp_mps if traveled_m >= self.progress_m else self.ramp.speed_at_distance(self.progress_m)
      self.progress_m = max(self.progress_m, traveled_m)
    elif self.ramp is not None:
      self.progress_m = max(self.progress_m, self.start_distance_m - distance_m)
      self.last_cap_mps = self.ramp.speed_at_distance(self.progress_m)
      if self.limit_ramp is not None:
        self.last_cap_mps = min(self.last_cap_mps, self.limit_ramp.speed_at_distance(self.progress_m))
    if self.ramp is not None:
      planned_finish = self.start_distance_m - self.ramp.distance_m - self.response_distance_m
      phase = "holding" if self.progress_m >= self.ramp.distance_m else "approach"
    self.was_eligible = eligible
    return {
      "phase": phase, "initial_distance_m": self.initial_distance_m, "distance_m": distance_m,
      "target_mps": self.target_mps, "target_distance_m": finish_m, "start_distance_m": self.start_distance_m,
      "planned_arrival_m": planned_finish, "observed_arrival_m": self.reached_distance_m,
      "baseline_overspeed_s": self.overspeed_s, "speed_cap_mps": self.last_cap_mps,
      "target_feasible": planned_finish is None or planned_finish >= finish_m - 1e-6,
    }

  def _hurry_if_short(self, distance_m: float, ego_mps: float) -> None:
    # KOVA kova_camdecelfix_1207: the first HURRY_STEP_MPS2 step over decel_limit_mps2 whose ramp reaches the target by the
    # latest finish (min_finish_m or the margin, plus the response distance), x HURRY_MARGIN, at most max_decel_mps2 — that
    # also when no step fits (janpoo '2. A'). Fits at decel_limit_mps2 (or no deceleration needed): nothing changes.
    if ego_mps <= self.target_mps:
      return
    limit_mps2 = self.decel_limit_mps2 if self.max_decel_mps2 is None else max(self.decel_limit_mps2, self.max_decel_mps2)
    finish_m = max(self.min_finish_m, target_distance(3, self.initial_distance_m, self.target_mps))
    room_m = distance_m - finish_m - ego_mps * self.response_time_s
    need_mps2 = limit_mps2
    if room_m > HURRY_MIN_ROOM_M:
      for step in range(round((limit_mps2 - self.decel_limit_mps2) / HURRY_STEP_MPS2) + 1):
        decel_mps2 = self.decel_limit_mps2 + HURRY_STEP_MPS2 * step
        if speed_ramp(ego_mps, self.target_mps, decel_mps2, max_jerk_mps3=self.jerk_limit_mps3).distance_m <= room_m:
          if step == 0:
            return
          need_mps2 = decel_mps2
          break
    self.limit_ramp = speed_ramp(ego_mps, self.target_mps, self.decel_limit_mps2, max_jerk_mps3=self.jerk_limit_mps3)
    self.decel_limit_mps2 = min(limit_mps2, need_mps2 * HURRY_MARGIN)
    self.hurried = True


# KOVA kova_limitsync_1203 (janpoo 12/03 20:18, fix A): the recovery ramp takes a new target only when the set speed moves more
# than this. carState.vCruise is the cluster set speed x the measured wheel / cluster speed ratio since ea42ac17f (11/28), so it
# moves a little almost every frame (rlog 7d1 19:52:04-21: 1,791 changes in 1,800 carState); a new ramp from 0 s on every move
# held the cap at the ended road limit (7d1 19:52:17-20: accel target about 0 for 3.2 s, until the accelerator).
# KOVA: 설정 속도가 1 km/h 넘게 바뀔 때만 되돌아가기 목표를 새로 잡는다(작은 흔들림마다 0초부터 다시 시작해 상한이 굳던 것을 고침).
RECOVERY_RETARGET_MPS = 1.0 / 3.6
# KOVA kova_limitsync2_1203: the candidates passed on at or over the set speed while the car is still faster than them (observe):
# the approach and hold caps of the speed cameras, road limits and speed bumps, not their recovery ramps and not a curve.
OVER_SET_SPEED_CANDIDATES = ("camera:",)


@dataclass
class Recovery:
  source: str
  started_ns: int
  cap_mps: float
  ramp: SpeedRamp | None = None

  def sample(self, now_ns: int, cruise_mps: float, accel_mps2: float) -> float:
    """The cap climbing back to the set speed at the profile acceleration (RECOVERY_ACCEL_MPS2)."""
    if self.ramp is None or abs(cruise_mps - self.ramp.target_mps) > RECOVERY_RETARGET_MPS:
      # A new target continues from the cap reached so far (cut to the set speed when that is lower).
      self.ramp = speed_ramp(min(self.cap_mps, cruise_mps), cruise_mps, accel_mps2)
      self.started_ns = now_ns
    elapsed_s = (now_ns - self.started_ns) / 1e9
    # A small set speed move keeps the ramp and only cuts it to the set speed. A finished ramp ends at the set speed, so a set
    # speed a little above the ramp target still ends the recovery (cap >= cruise below).
    ramp_mps = cruise_mps if elapsed_s >= self.ramp.duration_s else self.ramp.sample(elapsed_s)[1]
    self.cap_mps = min(ramp_mps, cruise_mps)
    return self.cap_mps


class CameraShadow:
  def __init__(self, profile: int, *, decel_limit_mps2: float = PROFILE_ACCEL_MPS2, jerk_limit_mps3: float = PROFILE_JERK_MPS3,
               response_time_s: float = 0.0, estimated_distance_sources: dict[str, float] | None = None,
               min_finish_m: float = 0.0, max_decel_mps2: float | None = None, approach_start_m: float | None = None):
    self.profile = profile
    self.decel_limit_mps2 = decel_limit_mps2
    self.approach_start_m = approach_start_m  # KOVA camera ramp: Approach.start_max_m of every approach (None: as before)
    # KOVA kova_camdecelfix_1207: Approach.min_finish_m / max_decel_mps2 of every approach (0 / None: as before), and this
    # frame's approach caps (source, cap, planned deceleration) for approach_decel.
    self.min_finish_m = min_finish_m
    self.max_decel_mps2 = max_decel_mps2
    self.approach_caps: list[tuple[str, float, float]] = []
    # Sources whose distance is an estimate (e.g. distance-less stock navigation warnings), with the
    # deceleration their approaches may plan; other sources use decel_limit_mps2 and the profile.
    self.estimated_distance_sources = dict(estimated_distance_sources or {})
    self.jerk_limit_mps3 = jerk_limit_mps3
    self.response_time_s = response_time_s
    self.inputs = CameraInputs()
    self.approaches: dict[str, Approach] = {}
    self.initial_distances: dict[str, float] = {}
    self.recoveries: dict[str, Recovery] = {}
    self.passed: set[str] = set()
    self.rejected: set[tuple[str, str]] = set()

  def update(self, event: CameraInput) -> None:
    reason = self.inputs.put(event)
    if reason is not None:
      self.rejected.add((event.source, reason))
      return
    if (event.event_id not in self.passed and event.state == "present" and event.road_match
        and event.received_ns - event.observed_ns <= MAX_CAMERA_AGE_NS):
      self.initial_distances.setdefault(event.event_id, event.distance_m)

  def observe(self, now_ns: int, ego_mps: float | None, cruise_mps: float | None,
              curve: SpeedCandidate | None, *, traveled_since: Callable[[int], float] | None = None) -> dict:
    eligible = cruise_mps is not None
    self.approach_caps = []
    current, excluded = self.inputs.current(now_ns)
    excluded.extend({"source": source, "reason": reason} for source, reason in sorted(self.rejected))
    self.rejected.clear()
    report: dict = {"profile": self.profile, "eligible": eligible, "cameras": [], "excluded": excluded, "selected_candidate": None}
    candidates = [curve] if curve is not None else []
    if self.profile == 0:
      report["reason"] = "profile_off"
      return report

    active_ids = set()
    # The section approaches of the last frame, for a new section approach to take over from (_enter_section).
    # KOVA kova_sectentry_1208 (janpoo 12/08 08:39:13 '1. B'): 지난 프레임의 구간 다가가기 — 새 구간 다가가기가 이어받을 것.
    sections = {event_id: plan for event_id, plan in self.approaches.items() if plan.in_section}
    for event_id, sources in sorted(current.items()):
      winner = min(sources, key=lambda event: (-event.observed_ns, event.state != "passed", event.source))
      if event_id in self.passed:
        continue
      if any(self._conflicts(winner, event, ego_mps or 0.0) for event in sources):
        excluded.extend({"source": event.source, "reason": "conflicting_camera"} for event in sources)
        continue
      excluded.extend({"source": event.source, "reason": "duplicate_camera"} for event in sources if event is not winner)
      if winner.state == "passed":
        plan = self.approaches.get(event_id)
        if plan is not None and plan.was_eligible and plan.last_cap_mps is not None and eligible:
          self.recoveries[event_id] = Recovery(winner.source, now_ns, plan.last_cap_mps)
        self.passed.add(event_id)
        self.initial_distances.pop(event_id, None)
        report["cameras"].append({"source": winner.source, "phase": "passed"})
        continue

      if ego_mps is None or not isfinite(ego_mps) or ego_mps < 0:
        excluded.append({"source": winner.source, "reason": "vehicle_speed_unavailable"})
        continue
      initial_m = self.initial_distances[event_id]
      plan = self.approaches.get(event_id)
      if plan is None or plan.target_mps != winner.target_mps:
        plan = self.approaches[event_id] = Approach(initial_m, winner.target_mps, self.decel_limit(winner.source),
                                                    self.jerk_limit_mps3, self.response_time_s,
                                                    estimated_distance=winner.source in self.estimated_distance_sources,
                                                    min_finish_m=self.min_finish_m, max_decel_mps2=self.max_decel_mps2,
                                                    start_max_m=self.approach_start_m)
        # A section event at distance 0: the car is inside the zone (Approach.in_section).
        # KOVA kova_sectentry_1208 (janpoo 12/08 08:39:13 '1. B'): 거리 0 구간 이벤트 = 구간 안 — 시간으로 내려가는 다가가기.
        if initial_m == 0.0 and event_id.startswith(SECTION_EVENT_PREFIXES):
          plan = self.approaches[event_id] = self._enter_section(plan, sections)
      active_ids.add(event_id)
      distance_m = max(0.0, winner.distance_m - traveled_since(winner.observed_ns)) if traveled_since else winner.distance_m
      result = plan.sample(self.profile, distance_m, ego_mps, now_ns, eligible)
      report["cameras"].append({"source": winner.source, **result})
      if result["speed_cap_mps"] is not None:
        candidates.append(SpeedCandidate(f"camera:{winner.source}", result["speed_cap_mps"], now_ns))
        self.approach_caps.append((winner.source, result["speed_cap_mps"],
                                   plan.decel_limit_mps2 if plan.hurried else self.decel_limit(winner.source)))

    self.approaches = {event_id: self.approaches[event_id] for event_id in active_ids}
    if not eligible:
      self.recoveries.clear()
    for event_id, recovery in list(self.recoveries.items()):
      cap = recovery.sample(now_ns, cruise_mps, RECOVERY_ACCEL_MPS2[self.profile])
      report["cameras"].append({"source": recovery.source, "phase": "recovery", "speed_cap_mps": cap})
      candidates.append(SpeedCandidate(f"camera_recovery:{recovery.source}", cap, now_ns))
      if cap >= cruise_mps:
        del self.recoveries[event_id]

    if eligible:
      selected = select_candidate(now_ns, cruise_mps, candidates)
      if selected is None and ego_mps is not None:
        # KOVA kova_limitsync2_1203 (janpoo 12/03 21:52, 23:33): once the set speed came down to or under it (road limit sync 2,
        # the driver), an approach or hold cap the car is still faster than is passed on, so the planner can carry its
        # deceleration down to it (longitudinal_planner.py keeps only a cap it was following). Recovery ramps end at the set
        # speed as before.
        # KOVA: 설정 속도가 내려가도 차가 더 빠르면 다가가기·제한 상한을 플래너에 넘긴다(되돌아가기 램프는 그대로 설정에서 끝).
        selected = select_candidate(now_ns, ego_mps, [c for c in candidates if c.source.startswith(OVER_SET_SPEED_CANDIDATES)])
      report["selected_candidate"] = asdict(selected) if selected is not None else None
    return report

  def decel_limit(self, source: str) -> float:
    return self.estimated_distance_sources.get(source, self.decel_limit_mps2)

  @staticmethod
  def _enter_section(plan: Approach, sections: dict[str, Approach]) -> Approach:
    """A new section approach (inside the zone). It takes over from the lowest cap of the last frame's section approaches (the stock
    zone an app section ends, the section of the limit before): the same limit goes on with that one's ramp as it is (no new start),
    another limit starts its ramp at that cap when the car is faster. Without one it starts at the car's speed."""
    # KOVA kova_sectentry_1208 (janpoo 12/08 08:39:13 '1. B'): 같은 구간에서 이어받음 — 같은 제한은 그 램프 그대로(다시 시작 0), 다른 제한은 그때 상한에서.
    plan.in_section = True
    donors = [(other.last_cap_mps, event_id, other) for event_id, other in sections.items()
              if other.ramp is not None and other.last_cap_mps is not None and isfinite(other.last_cap_mps)]
    if not donors:
      return plan
    cap, _, donor = min(donors, key=lambda row: (row[0], row[1]))
    if donor.target_mps == plan.target_mps:
      return replace(donor)
    plan.entry_cap_mps = cap
    return plan

  def approach_decel(self, source: str, speed_mps: float) -> float:
    """KOVA kova_camdecelfix_1207: the deceleration planned for this frame's approach of the source that gave this cap — the
    largest when several of that source give it (or none does), decel_limit(source) without an approach."""
    caps = [(cap, decel) for cap_source, cap, decel in self.approach_caps if cap_source == source]
    decels = [decel for cap, decel in caps if cap == speed_mps] or [decel for _, decel in caps]
    return max(decels, default=self.decel_limit(source))

  @staticmethod
  def _conflicts(winner: CameraInput, other: CameraInput, ego_mps: float) -> bool:
    if winner.state == other.state == "passed":
      return False
    # Allow reports from different times to differ by the distance traveled between samples.
    tolerance_m = 25.0 + abs(winner.observed_ns - other.observed_ns) / 1e9 * max(0.0, ego_mps)
    if abs(winner.distance_m - other.distance_m) > tolerance_m:
      return True
    return winner.state == other.state == "present" and abs(winner.target_mps - other.target_mps) > 0.5
