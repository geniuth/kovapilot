"""VW MEB (ID.4) instrument cluster events, the carrotpilot cluster display on kovapilot's own inputs.

opendbc (volkswagen/mebutils.py MebClusterEvents) turns these hudControl fields into ACC_19:
- leadDistance: radarState leadOne.dRel while it is present (the real distance on the cluster), else 0
- naviSpeedLimit: the speed camera / section limit openpilot slows for (longitudinalPlan.kovaLimitReason 1 or 2, its
  kovaLimitTargetKph) -> the speed sign with "ahead"
- naviEventType / naviEventSpeed, the first that applies:
  1 curve: the vision curve slowdown (reason 5), its target, + right / - left from the model's yaw ahead
  2 intersection turn / 4 roundabout: the navigation turn slowdown (reason 6) by the TMAP turn code, its target
  3 fork / exit: a TMAP ramp code within FORK_SHOW_M with a road speed limit, that limit
  4 roundabout: a TMAP roundabout code within ROUNDABOUT_SHOW_M, its turn speed
  8 road speed limit: the road limit holds the target under the set speed (reason 4), that limit
  The speed bump (reason 3) is not shown, the cluster would read it as a speed sign. carrot's bottleneck (5) has no source here.
- leadLimiting: the planner follows a lead (longitudinalPlanSource lead0-2), the lead highlight goes before the km/h icon
Read only: nothing here changes the plan or the control.
KOVA: VW MEB 계기판 표시(캐롯 이식) — 단속·구간 제한, 커브·교차로·출구·로터리·도로 제한, 앞차 실제 거리. 제어는 안 바꿈.
"""
from math import isfinite

from openpilot.common.constants import CV
from openpilot.kovapilot.hud.navigation import NAVIGATION_AHEAD_NS
from openpilot.kovapilot.longitudinal.limit_display import BUMP, CAMERA, CURVE, NAV_TURN, ROAD_LIMIT, SECTION
from openpilot.kovapilot.longitudinal.nav_turn import GUIDANCE_TIMEOUT_NS, turn_speed
from openpilot.kovapilot.navigation.nav_blinker import RAMP_CODES

# hudControl.naviEventType (opendbc car.capnp)
EVENT_NONE, EVENT_CURVE, EVENT_TURN, EVENT_FORK, EVENT_ROUNDABOUT = 0, 1, 2, 3, 4
EVENT_ROAD_LIMIT = 8

ROUNDABOUT_CODES = frozenset(range(131, 143))  # TMAP rotary codes (carrot xTurnInfo 5)
ROUNDABOUT_SHOW_M = 500.0  # carrot: a roundabout within 500 m
FORK_SHOW_M = 300.0
CURVE_LOOKAHEAD_S = 6.0  # the model's yaw rate over this long gives the curve direction
LEAD_SOURCES = ("lead0", "lead1", "lead2")


CLUSTER_FIELDS = ("leadDistance", "naviSpeedLimit", "naviEventType", "naviEventSpeed", "leadLimiting")


def cluster_schema_present() -> bool:
  """True when the pinned opendbc car.capnp has the HUDControl cluster fields (an older opendbc leaves this off)."""
  try:
    from opendbc.car.structs import car
    fields = set(car.CarControl.HUDControl.schema.fieldnames)
  except (AttributeError, ImportError):
    return False
  return all(name in fields for name in CLUSTER_FIELDS)


def vw_meb_cluster_enabled(CP) -> bool:
  try:
    from opendbc.car.volkswagen.values import VolkswagenFlags
    return (CP.brand == "volkswagen" and bool(CP.flags & VolkswagenFlags.MEB) and CP.openpilotLongitudinalControl
            and cluster_schema_present())
  except (AttributeError, ImportError):
    return False


def curve_direction(model) -> int:
  """+1 right, -1 left, 0 unknown, from the yaw rate the model plans over the next CURVE_LOOKAHEAD_S (positive yaw = left)."""
  try:
    t, z = list(model.orientationRate.t), list(model.orientationRate.z)
  except AttributeError:
    return 0
  yaw = sum(rate for ti, rate in zip(t, z, strict=False) if ti <= CURVE_LOOKAHEAD_S and isfinite(rate))
  if yaw > 0:
    return -1
  return 1 if yaw < 0 else 0


def guide_point(navigation, navigation_mono_ns: int, now_ns: int) -> tuple[int, float] | None:
  """(TMAP turn code, distance m) of the current guide point of a fresh, guiding WebSocket v2 app, else None."""
  try:
    # a kovaNavigation logged just after the carState of this controls step is fresh too (hud/navigation.py)
    if (navigation is None or navigation_mono_ns <= 0 or
        not -NAVIGATION_AHEAD_NS <= now_ns - navigation_mono_ns <= GUIDANCE_TIMEOUT_NS):
      return None
    if str(navigation.source) != "kovaNaviV2" or not navigation.guidanceActive or navigation.offRoute:
      return None
    current = navigation.current
    distance = float(current.distanceM)
    if not current.valid or not isfinite(distance) or distance < 0:
      return None
    return int(current.turnType), distance
  except (AttributeError, TypeError, ValueError):
    return None


NO_FIELDS = (0., 0, EVENT_NONE, 0, False)


def cluster_fields(plan, radar_state, navigation, navigation_mono_ns: int, now_ns: int, model) -> tuple[float, int, int, int, bool]:
  """leadDistance, naviSpeedLimit, naviEventType, naviEventSpeed, leadLimiting; never raises (controlsd)."""
  try:
    return _cluster_fields(plan, radar_state, navigation, navigation_mono_ns, now_ns, model)
  except (AttributeError, TypeError, ValueError, OverflowError):
    return NO_FIELDS


INT16_MIN, INT16_MAX = -32768, 32767


def _int16(value) -> int:
  return max(INT16_MIN, min(INT16_MAX, int(value)))


def _write_fields(hud_control, fields) -> None:
  lead_distance, speed_limit, event_type, event_speed, lead_limiting = fields
  values = (float(lead_distance), _int16(speed_limit), _int16(event_type), _int16(event_speed), bool(lead_limiting))
  (hud_control.leadDistance, hud_control.naviSpeedLimit, hud_control.naviEventType, hud_control.naviEventSpeed,
   hud_control.leadLimiting) = values


def apply_cluster_fields(hud_control, plan, radar_state, navigation, navigation_mono_ns: int, now_ns: int, model) -> None:
  """Fill the five hudControl cluster fields; never raises (controlsd).

  The Int16 fields are int() then clipped to -32768..32767, leadDistance float(), leadLimiting bool(); a value that
  still fails (None, NaN, a capnp error) writes NO_FIELDS instead, so a bad input can not stop controlsd every cycle.
  """
  try:
    _write_fields(hud_control, cluster_fields(plan, radar_state, navigation, navigation_mono_ns, now_ns, model))
  except Exception:
    try:
      _write_fields(hud_control, NO_FIELDS)
    except Exception:
      pass


def _cluster_fields(plan, radar_state, navigation, navigation_mono_ns, now_ns, model):
  lead = radar_state.leadOne
  lead_distance = float(lead.dRel) if lead.present and isfinite(lead.dRel) and lead.dRel > 0 else 0.
  lead_limiting = bool(plan.hasLead) and str(plan.longitudinalPlanSource) in LEAD_SOURCES

  reason, target = int(plan.kovaLimitReason), int(plan.kovaLimitTargetKph)
  target = target if 0 < target < 255 else 0
  speed_limit, event_type, event_speed = 0, EVENT_NONE, 0
  guide = guide_point(navigation, navigation_mono_ns, now_ns)

  if reason in (CAMERA, SECTION) and target:
    speed_limit = target
  elif reason == CURVE and target:
    direction = curve_direction(model)
    if direction:
      event_type, event_speed = EVENT_CURVE, direction * target
  elif reason == NAV_TURN and target:
    roundabout = guide is not None and guide[0] in ROUNDABOUT_CODES
    event_type, event_speed = (EVENT_ROUNDABOUT if roundabout else EVENT_TURN), target

  if event_type == EVENT_NONE and speed_limit == 0 and reason != BUMP and guide is not None:
    code, distance = guide
    road_limit = int(getattr(navigation, "selectedRoadLimitKph", 0) or 0)
    if code in RAMP_CODES and distance <= FORK_SHOW_M and road_limit > 0:
      event_type, event_speed = EVENT_FORK, road_limit
    elif code in ROUNDABOUT_CODES and distance <= ROUNDABOUT_SHOW_M:
      speed = turn_speed(code)
      event_type, event_speed = EVENT_ROUNDABOUT, int(round(speed * CV.MS_TO_KPH)) if speed else 0

  if event_type == EVENT_NONE and speed_limit == 0 and reason == ROAD_LIMIT and target:
    event_type, event_speed = EVENT_ROAD_LIMIT, target

  return lead_distance, speed_limit, event_type, event_speed, lead_limiting
