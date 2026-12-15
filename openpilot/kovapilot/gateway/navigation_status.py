"""Navigation guidance and automatic lane change state for the KovaLink telemetry frame.

Display only: every reader falls back to nothing or "unknown" instead of raising.
"""
import math
import time

# carrot_serv._update_tbt turn_type_mapping, as KovaLink TbtManeuver names. Rotaries and
# toll gates have no KovaLink sign; the app shows their guidance text.
_MANEUVERS = {
  **dict.fromkeys((12, 16), "turnLeft"),
  **dict.fromkeys((13, 19), "turnRight"),
  **dict.fromkeys((102, 105, 112, 115, 7, 44, 17, 75, 76, 118), "slightLeft"),
  **dict.fromkeys((101, 104, 111, 114, 6, 43, 73, 74, 123, 124, 117), "slightRight"),
  14: "uTurn",
  201: "arrive",
  **dict.fromkeys((51, 52, 53, 54, 55), "straight"),
}
NAVIGATION_FRESH_NS = 1_000_000_000  # navcamd publishes kovaNavigation at 5 Hz
# KovaLink reads navigation.source by these words (road_scene.dart NavigationSource); kovaNavigation names them
# kovaNaviV2 / kovaNaviLegacy since kova_rename_1202 (janpoo 2026-12-02 2B), the words sent stay byte for byte.
# KOVA kova_nmirrorimpl_1215: nMirror2 as the app word KovaLink has for an app without guidance (an unknown word reads as none
# there, _enumByName); a word of its own needs the KovaLink app first. KOVA: nMirror 는 KovaLink 이 아는 '안내 없는 앱' 말로.
KOVALINK_SOURCES = {"kovaNaviV2": "carrotV2", "kovaNaviLegacy": "carrotLegacy", "kovaNmirror": "carrotLegacy"}
SETTING_KEY = "steering.lane_change_mode"
# setting: the old on / off field for apps before the three modes (on = automatic); mode: the setting itself
LEGACY_SETTING = {2: "on", 1: "off", 0: "off"}
MODES = {0: "off", 1: "nudge", 2: "auto"}
SETTING_REFRESH_NS = 1_000_000_000
LANE_CHANGE_STATES = ("off", "preLaneChange", "laneChangeStarting", "laneChangeFinishing")
AUTO_STATES = ("none", "pending", "waiting", "returning", "edgeLane")
# kovaNavigation.laneTurnInfo arrow bits (TMAP SDK LaneTurnType, TmapDriveGuideLaneModel.kt: 1 U-turn, 2 left, 4 left side,
# 8 straight, 16 right side, 32 right; that the app sends these bits is not checked against a drive log) as KovaLink
# LaneDirection names (road_scene.dart: straight, left, right, uTurn, any other name reads as straight there). KovaLink has no
# side arrow, so 4 shows as left and 16 as right; other bits are left out. Each name once, left to right.
LANE_ARROWS = ((1, "uTurn"), (2 | 4, "left"), (8, "straight"), (16 | 32, "right"))
MAX_GUIDE_LANES = 16  # kova_navi_v2.MAX_LANES


def maneuver(turn_type: int) -> str:
  return _MANEUVERS.get(turn_type, "unknown")


def _distance(value) -> float | None:
  return float(value) if isinstance(value, (int, float)) and math.isfinite(value) and value >= 0 else None


def lane_directions(turn_info: int) -> list[str]:
  """KovaLink arrow names of one lane's turn_info bits (LANE_ARROWS); none for 0 or a negative value."""
  return [name for bits, name in LANE_ARROWS if turn_info > 0 and turn_info & bits]


def lane_guidance(navigation) -> list[dict] | None:
  """KovaLink laneGuidance (road_scene.dart LaneGuide: directions, recommended), one item per lane left to right, from the
  lane picture in kovaNavigation: directions from laneTurnInfo, recommended when laneAvailable > 0 (carrot). None (the frame
  leaves the field out, which KovaLink reads as no lane guidance) unless the app shows a lane picture (laneVisible) of the
  laneCount lanes within 2 s (laneValid). No lane is marked as the car's: currentLane follows the guidance, not the car
  (kova_navlane_1203). Display only, never raises."""
  try:
    count = int(navigation.laneCount)
    if not (navigation.laneValid and navigation.laneVisible and 1 <= count <= MAX_GUIDE_LANES):
      return None
    turn_info, available = [int(v) for v in navigation.laneTurnInfo], [int(v) for v in navigation.laneAvailable]
    if len(turn_info) != count or len(available) != count:
      return None
    return [{"directions": lane_directions(turn), "recommended": lane > 0} for turn, lane in zip(turn_info, available, strict=True)]
  except (AttributeError, TypeError, ValueError):
    return None


def navigation_fields(navigation, now_ns: int) -> dict:
  """navigation (connection), tbt (KovaLink TbtInstruction), speedLimitKph and laneGuidance from kovaNavigation."""
  try:
    source = str(navigation.source)
    received = int(navigation.lastReceivedMonoTime)
    status = {"source": KOVALINK_SOURCES.get(source, "none"),
              "appVersion": str(navigation.appVersion) or None,
              "lastReceivedAgeMs": (now_ns - received) // 1_000_000 if 0 < received <= now_ns else None}
    fields = {"navigation": status}
    if source != "kovaNaviV2":
      return fields
    status.update(guidanceActive=bool(navigation.guidanceActive), offRoute=bool(navigation.offRoute))
    if 10 <= navigation.roadLimitKph <= 200:
      fields["speedLimitKph"] = float(navigation.roadLimitKph)
    current, following = navigation.current, navigation.next
    distance = _distance(current.distanceM)
    if current.valid and distance is not None:
      tbt = {"maneuver": maneuver(current.turnType), "turnType": int(current.turnType), "distanceMeters": distance,
             "roadName": str(current.roadName) or None, "mainText": str(current.mainText) or None,
             "nearDirection": str(current.nearDirection) or None}
      following_distance = _distance(following.distanceM)
      if following.valid and following_distance is not None:
        # carrot xDistToTurnNext: the next guide point counts from the current one.
        tbt.update(nextManeuver=maneuver(following.turnType), nextTurnType=int(following.turnType),
                   nextDistanceMeters=distance + following_distance, nextRoadName=str(following.roadName) or None)
      if navigation.routeValid:
        tbt.update(remainingDistanceMeters=float(navigation.remainingDistanceM),
                   remainingSeconds=int(navigation.remainingTimeS))
      fields["tbt"] = tbt
    guidance = lane_guidance(navigation)
    if guidance is not None:
      fields["laneGuidance"] = guidance
    return fields
  except (AttributeError, TypeError, ValueError):
    return {}


def _optional(reader, name: str):
  """A field this build may not have (automatic lane change schema); None when absent."""
  try:
    return getattr(reader, name)
  except (AttributeError, ValueError):
    return None


def auto_lane_change_fields(model, car, setting: int | None) -> dict:
  """autoLaneChange: the setting, the lane change and the blind-spot state, "unknown" where this build has none."""
  try:
    state = {"setting": LEGACY_SETTING.get(setting, "unknown"), "mode": MODES.get(setting, "unknown")}
    if model is not None:
      meta = model.meta
      lane = str(meta.laneChangeState)
      state["laneChange"] = lane if lane in LANE_CHANGE_STATES else "unknown"
      direction = str(meta.laneChangeDirection)
      state["direction"] = direction if direction in ("left", "right") else "none"
      auto = _optional(meta, "kovaAutoLaneChange")
      state["auto"] = str(auto) if auto is not None and str(auto) in AUTO_STATES else "unknown"
    else:
      state.update(laneChange="unknown", direction="none", auto="unknown")
    if car is not None:
      fresh = _optional(car, "blindspotFresh")
      state["blindSpotFresh"] = bool(fresh) if fresh is not None else None
      state["blindSpotLeft"], state["blindSpotRight"] = bool(car.leftBlindspot), bool(car.rightBlindspot)
    return {"autoLaneChange": state}
  except (AttributeError, TypeError, ValueError):
    return {"autoLaneChange": {"setting": "unknown", "mode": "unknown", "laneChange": "unknown", "direction": "none",
                               "auto": "unknown"}}


def cluster_lane_change_fields(car_control) -> dict:
  """clusterLaneChange (kova_lcdisplay_1205): the cluster lane change display kovapilot sends the car, carControl.hudControl
  left/rightLaneChangeArrow and left/rightLaneChangeTarget as they are (kovapilot/hud/lane_change_display.py decides them),
  and leftAvailable / rightAvailable (janpoo 12/05 16:38 #kovalink, the side lane color): a lane change to that side is
  allowed now while openpilot steers, carControl.latActive and hudControl.left/rightLaneChangeAvailable (the existing
  decision, kovapilot/hud/lane_display.py lane_change_available, the same the cluster LCA icon shows). {} when this message
  has none. Display only, never raises."""
  try:
    hud = car_control.hudControl
    steering = bool(car_control.latActive)
    return {"clusterLaneChange": {"leftArrow": bool(hud.leftLaneChangeArrow), "rightArrow": bool(hud.rightLaneChangeArrow),
                                  "leftTargetLane": bool(hud.leftLaneChangeTarget),
                                  "rightTargetLane": bool(hud.rightLaneChangeTarget),
                                  "leftAvailable": steering and bool(hud.leftLaneChangeAvailable),
                                  "rightAvailable": steering and bool(hud.rightLaneChangeAvailable)}}
  except Exception:
    return {}


# KOVA kova_sectionavgimpl_1213 (janpoo 12/13 10:05:12 '7.B' KovaLink too; CONTRACT tmp/sectionavgimpl_1213): kovaNavigation.
# sectionAverage.state as the app reads it. KOVA: 구간 평균 상태 낱말(앱 약속).
SECTION_STATES = {"ok": "ok", "cannotMeet": "cannot_meet", "startUnknown": "start_unknown", "unknown": "unknown"}
SECTION_SOURCES = ("car", "comma")


def section_average_fields(navigation) -> dict:
  """sectionAverage (kova_sectionavgimpl_1213): the section zone average from kovaNavigation.sectionAverage while in a zone, {} outside
  one (the key left out) or when this build has none. -1 / 0 (unknown) as null; applied always false in stage 1. Display only, never
  raises. KOVA: 구간 안일 때만 보냄(밖이면 키 없음), 모르는 칸은 null."""
  try:
    section = navigation.sectionAverage
    state = str(section.state)
    if not section.active or state not in SECTION_STATES or not 10 <= section.limitKph <= 200:
      return {}
    source = str(section.averageSource)

    def known(value, digits):
      return round(float(value), digits) if value >= 0 else None
    return {"sectionAverage": {
      "limitKph": int(section.limitKph), "targetAverageKph": int(section.targetAverageKph),
      "averageKph": known(section.averageKph, 1), "averageSource": source if source in SECTION_SOURCES else None,
      "remainingM": int(round(section.remainingM)) if section.remainingM >= 0 else None,
      "elapsedS": known(section.elapsedS, 1), "traveledM": known(section.traveledM, 1),
      "targetKph": int(section.targetKph) if section.targetKph > 0 else None, "state": SECTION_STATES[state],
      "applied": bool(section.applied)}}
  except (AttributeError, TypeError, ValueError):
    return {}


class AutoLaneChangeSetting:
  """The saved steering.lane_change_mode value, read at most once a second; None when this build has no such setting."""

  def __init__(self, read=None, clock=time.monotonic_ns):
    self.read, self.clock = read or _read_setting, clock
    self.value: int | None = None
    self.read_ns: int | None = None

  def __call__(self) -> int | None:
    now = self.clock()
    if self.read_ns is None or not 0 <= now - self.read_ns < SETTING_REFRESH_NS:
      self.read_ns = now
      try:
        self.value = self.read()
      except Exception:
        self.value = None
    return self.value


def _read_setting() -> int | None:
  from openpilot.common.params import Params
  from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend
  value = KovaParamsStore(ParamsKovaParamsBackend(Params())).values().get(SETTING_KEY)
  return value if type(value) is int and value in MODES else None
