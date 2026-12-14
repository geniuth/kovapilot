"""KOVA kova_limithudimpl_1211 (janpoo 12/11 08:15:59 '4.제한 기간 동안 화면에 B로 표시되고 화면에 계속 보이길 바랍니다. 현대 기아도
마찬가지입니다.', 08:28:36 every car the same calculation, 08:39:52 '진행해줘', 09:13:08 '3. A' the comma screen only): while a
deceleration target or the road speed limit holds the comma target under the set speed, longitudinalPlan.kovaLimitTargetKph and
kovaLimitReason carry that target (B, whole km/h) and its reason for the comma screen (kovapilot/display/limit_hud.py).
Read only: the plan, carState and what goes to the car are not changed. The same lines on every car with openpilot longitudinal;
only the road limit is known the way that car's road limit sync works (stock_plan.road_limit_path, kova_teslanavlimitimpl_1211):
- a speed cap the planner follows (speed camera, which also gives the section zone, speed bump, curve, navigation turn) more
  than OFF_KPH under the planner's set speed starts it, the same cap followed on frame after frame keeps it; passed (the recovery
  ramp after a camera or a bump), released or at the set speed ends it, another reason replaces it at once;
- the target path (Tesla): the comma target under the TACC number (bridges/road_limit_sync.py apply_target);
- the set speed path (Hyundai/Kia): the set speed number while the sync follows its limit (kovaRoadLimitSync) after the sync
  lowered it from the driver's number, until the driver's number is back, the driver changes it or engages at another number.
A number more than OFF_KPH off for CHANGE_S replaces the shown one; the display stays END_HOLD_S after the end. A speed camera or
bump cap staying at one number for CHANGE_S is shown as its cluster number even 1 km/h off (kova_limitexactimpl_1214 ④ B).
KOVA: 감속 목표·도로 제한이 콤마 목표를 설정 속도 밑으로 잡는 동안 그 목표(정수 km/h)·까닭을 콤마 화면에 — 계획·carState·보낸 CAN 손 0.
"""
from math import isfinite

from openpilot.common.constants import CV
from openpilot.kovapilot.bridges.road_limit_sync import RoadLimitFollow
from openpilot.kovapilot.longitudinal.cluster_speed import set_speed_ratio
from openpilot.kovapilot.longitudinal.stock_plan import ROAD_LIMIT_SET_SPEED, ROAD_LIMIT_TARGET, road_limit_path

# longitudinalPlan.kovaLimitReason. SECTION: the planner cannot tell a section zone from a speed camera (both come from the camera
# runtime as one cap), so a section shows CAMERA until plannerd passes it. KOVA: 구간은 지금 카메라로 보임(계획기가 못 가름).
NONE, CAMERA, SECTION, BUMP, ROAD_LIMIT, CURVE, NAV_TURN = range(7)
CAP_REASONS = {"camera": CAMERA, "bump": BUMP, "road_limit": ROAD_LIMIT, "curve": CURVE, "nav_turn": NAV_TURN}
# a target more than OFF_KPH under the set speed starts it, a number more than OFF_KPH off for CHANGE_S replaces the shown one,
# shown END_HOLD_S after the end. KOVA: 1 km/h 넘게 낮으면 시작 · 1 km/h 넘게 다른 숫자 0.5초 · 끝나고 2초 더.
OFF_KPH, CHANGE_S, END_HOLD_S, EPS_KPH = 1.0, 0.5, 2.0, 0.05
# KOVA kova_limitexactimpl_1214 (janpoo 12/14 00:42:45, 00:49:36): the speed camera (section) and bump caps hold the car where the cluster
# shows the limit (camera_runtime): shown as that cluster number - the cap and the set speed / the set speed's ratio, the number the
# screen shows as the set speed; the curve and navigation turn caps as before. KOVA: 카메라·구간·방지턱은 계기판 숫자로(커브·회전 그대로).
CLUSTER_REASONS = (CAMERA, BUMP)
# KOVA kova_limitexactimpl_1214 ④ B (janpoo 12/14 05:28:52 'B올려'): a camera (section) or bump cap the planner holds within STAY_KPH
# of one number for CHANGE_S - its own (wheel) number, so the set speed ratio wobbling frame by frame keeps the stay - is shown as its
# cluster number even 1 km/h off: the mean of the stay, only when more than EXACT_KPH off the shown number (no back and forth around
# x.5); a moving cap (coming down) as before. KOVA: 카메라·방지턱 상한이 한 값(바퀴 0.1 km/h 안)에 0.5초 머물면 1 차이도 맞춤 —
# 머문 동안 계기판 값 평균이 보이는 숫자와 0.6 넘게 다를 때만(x.5 깜빡임 0) · 내려오는 동안은 그대로.
STAY_KPH, EXACT_KPH = 0.1, 0.6


class LimitDisplay:
  def __init__(self, CP, dt: float):
    self.dt, self.path = dt, road_limit_path(CP)
    self.enabled = bool(CP.openpilotLongitudinalControl and not CP.dashcamOnly)
    self.follow: RoadLimitFollow | None = None  # the set speed path: kovaRoadLimitSync, subscribed with the first publish
    # shown; the cap reason of the last frame (a cap followed on keeps it); the change and end timers
    self.kph, self.reason, self.cap_reason, self.change_s, self.end_s = 0, NONE, NONE, 0.0, 0.0
    # the set speed path: the driver's number the sync lowered from; set number, engaged, follows of the last frame
    self.driver_kph, self.prev = None, None
    self.stay = None  # B: (the wheel number, the reason, frames, the sum of the cluster numbers) of the cap staying

  def publish(self, subscribe: bool = True) -> tuple[int, int]:
    """longitudinalPlan.kovaLimitTargetKph, kovaLimitReason; the first one subscribes kovaRoadLimitSync on the set speed path."""
    if self.follow is None and self.enabled and self.path == ROAD_LIMIT_SET_SPEED:
      self.follow = RoadLimitFollow(subscribe=subscribe)
    return self.kph, self.reason

  def road_limit(self, sm) -> float | None:
    """The road limit target the sync holds this frame (km/h as the screen's set speed), else None."""
    car_state, engaged = sm['carState'], bool(sm['carControl'].longActive)
    set_kph = float(car_state.vCruiseCluster)
    if self.path == ROAD_LIMIT_TARGET:
      return set_kph if engaged and 0 < car_state.vCruise < car_state.cruiseState.speed * CV.MS_TO_KPH - EPS_KPH else None
    if self.follow is None:
      return None
    self.follow.poll()
    follows = self.follow.follows(sm.logMonoTime['modelV2'])
    set_prev, engaged_prev, follows_prev = self.prev or (set_kph, engaged, False)
    # not following, engaged at another number (SET, a pedal resume: the driver's, as RoadLimitTarget) or back up at the driver's
    # number: none; the set number going down while engaged and following: the sync lowered the driver's number (a change by
    # anyone else ends follows). KOVA: 따름 아님·다른 숫자로 켬·운전자 숫자로 돌아옴 = 끝 · 따르는 채 내려감 = 동기화가 내림.
    if (not follows or (engaged and not engaged_prev and abs(set_kph - set_prev) > EPS_KPH) or
        (self.driver_kph is not None and set_kph >= self.driver_kph - EPS_KPH)):
      self.driver_kph = None
    elif engaged and engaged_prev and follows_prev and set_kph < set_prev - EPS_KPH and self.driver_kph is None:
      self.driver_kph = set_prev
    self.prev = (set_kph, engaged, follows)
    return set_kph if engaged and follows and self.driver_kph is not None else None

  def update(self, sm, *, followed: bool, source: str | None, recovery: bool, caps: dict, v_cruise: float) -> None:
    """Every planner frame after the plan: followed, source, recovery = the planner's speed cap this frame (speed_cap_followed,
    speed_cap_source, speed_cap_recovery), caps = the caps it was given by source (m/s), v_cruise = its set speed (m/s)."""
    candidate, stay_kph = None, None
    if self.enabled:
      reason = CAP_REASONS.get(source, NONE) if followed and not recovery else NONE
      cap_kph, set_kph = (caps.get(source) or 0.0) * CV.MS_TO_KPH, v_cruise * CV.MS_TO_KPH
      if reason in CLUSTER_REASONS:
        stay_kph = min(cap_kph, set_kph)  # B: the planner's own (wheel) number; the ratio's wobble keeps a stay
        try:
          ratio = set_speed_ratio(sm['carState']) or 1.0
        except (AttributeError, KeyError, TypeError):  # inputs without carState (tests, tools): as before
          ratio = 1.0
        cap_kph, set_kph = cap_kph / ratio, set_kph / ratio
      if reason != NONE and isfinite(cap_kph) and cap_kph > 0 and (reason == self.cap_reason or cap_kph < set_kph - OFF_KPH):
        candidate = (min(cap_kph, set_kph), reason)
      self.cap_reason = candidate[1] if candidate else NONE
      try:
        road = self.road_limit(sm)
      except (AttributeError, KeyError, TypeError):  # inputs without carControl or log times (tests, tools): no road limit
        road = None
      if candidate is None and road is not None and v_cruise > 0:
        candidate = (road, ROAD_LIMIT)
    self._show(candidate, stay_kph if candidate is not None and candidate[1] in CLUSTER_REASONS else None)

  def _show(self, candidate: tuple[float, int] | None, stay_kph: float | None = None) -> None:
    if candidate is None:
      self.stay = None
      self.change_s, self.end_s = 0.0, (self.end_s + self.dt if self.reason != NONE else 0.0)
      if self.end_s >= END_HOLD_S - 1e-6:
        self.kph, self.reason, self.end_s = 0, NONE, 0.0
      return
    kph, reason, self.end_s = min(max(int(candidate[0] + 0.5), 0), 255), candidate[1], 0.0
    # another reason at once; the same one with a number more than OFF_KPH off for CHANGE_S. KOVA: 까닭 바뀜 바로 · 숫자 0.5초.
    self.change_s = self.change_s + self.dt if reason == self.reason and abs(kph - self.kph) > OFF_KPH else 0.0
    if reason != self.reason or self.change_s >= CHANGE_S - 1e-6:
      self.kph, self.reason, self.change_s = kph, reason, 0.0
    # B: the same camera / bump cap STAY_KPH steady for CHANGE_S: the stay's mean cluster number when more than EXACT_KPH off.
    # KOVA: 한 값에 0.5초 머물면 그 평균(계기판)으로 — 0.6 넘게 다를 때만.
    if stay_kph is None or self.stay is None or self.stay[1] != reason or abs(stay_kph - self.stay[0]) > STAY_KPH:
      self.stay = None if stay_kph is None else (stay_kph, reason, 0, 0.0)
    if self.stay is not None:
      self.stay = (self.stay[0], reason, self.stay[2] + 1, self.stay[3] + candidate[0])
      mean = self.stay[3] / self.stay[2]
      if self.stay[2] * self.dt >= CHANGE_S - 1e-6 and abs(mean - self.kph) > EXACT_KPH:
        self.kph, self.change_s = min(max(int(mean + 0.5), 0), 255), 0.0
