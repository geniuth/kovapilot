"""One place that judges the conditions of every KovaParams setting (kova_settingsfix_1204).

janpoo 2026-12-04 13:47: KovaLink does not judge; it shows and hides by the rules. The comma takes the definition
(kova_params.json), the car conditions and the saved values, and says for every setting whether it is shown, hidden with
a guide, or not supported on this car (and why). KovaLink draws only that. The car takes the same judgement: a setting
hidden by its conditions is off on the car (effective value), and a hidden setting keeps its saved value (janpoo 11:45 A).

Two kinds of conditions (a dependency in the definition, in order = the order of the guide text):
- a car or start condition ({"condition": id}): conditions[] of the definition; its state comes from this start's
  CarParams and a few Params (condition_states). With "setting" it names the setting that changes it (openpilot
  longitudinal): the setting stays in its own place, that switch lists it (dependents).
- a setting value ({"setting": key, "equals": v} or {"setting": key, "in": [..]}): the first one is the parent the setting
  is drawn under.
A value of a setting can need conditions of its own (optionRequires): the value is hidden while they do not hold and the
car runs the fallback value instead.

Judgement of a setting (evaluate):
- unsupported: a dependency is 'unsupported' (this car or release cannot) - "이 차는 지원 안 함(까닭)"
- conditionHidden: a dependency is 'unmet' or 'pendingRestart' - the guide lists those, in order
- shown: every dependency is met, or not known yet ('unknown': no CarParams yet; janpoo 12/04 A: shown, waiting)
The effective value (what the car runs) is the saved value when every dependency is met, else the off value; a value whose
own conditions do not all hold runs its fallback.

Car facts (car_facts) are the functions the car code calls to decide the same thing (card sets the panda flags with them,
plannerd and modeld start the features with them); kovapilot/tests/test_settings_structure.py ties each one to its caller.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

MET, UNMET, PENDING_RESTART, UNSUPPORTED, UNKNOWN = "met", "unmet", "pendingRestart", "unsupported", "unknown"
SHOWN, CONDITION_HIDDEN = "shown", "conditionHidden"  # visibility; UNSUPPORTED is the third ('hidden' is never sent:
# KovaLink 1.0.37 never draws a setting with visibility 'hidden' or hidden true, kova_params_document.dart)
WAITING_STATES = (UNMET, PENDING_RESTART)
LONGITUDINAL = "openpilotLongitudinalApplied"
OFF_NONE = "none"


@dataclass(frozen=True)
class CarFacts:
  """What the conditions take from one CarParams; None where reading it failed (that condition unknown). Parsed once per
  CarParams (gateway/apply_states.parse_car_params, kova_settingsapply2_1203 (바))."""
  longitudinal: tuple[bool, bool, bool, bool] | None  # (usable, alphaLongitudinalAvailable, openpilotLongitudinalControl, pcmCruise)
  independent_lateral: bool | None
  blind_spot: bool | None
  blinker: bool | None
  radar: bool | None = None
  # KOVA kova_paramstree2_1208 (janpoo 12/08 13:33·15:46): stock_hda_sync went with the condition stockHdaSyncCapable (no setting).
  # KOVA kova_paramstree2_1208: 순정 MAIN·LFA 맞추기 차 조건 은퇴(설정 없이 늘 켬).
  hands_off_clear: bool | None = None
  auto_cruise: bool | None = None
  # KOVA kova_paramstree2_1208 (janpoo 12/08 15:54·16:18 B): stock_lfa_green (kova_lfagreen3_1208) went with stockLfaGreenCapable.
  # KOVA kova_paramstree2_1208: 순정 LFA 켜기 차 조건 은퇴(설정 없이 늘 켬).
  # KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): laneDepartureHaptic (engagement.lane_departure_haptic).
  # KOVA kova_ldwvib_1209: 차선 이탈 진동 차 조건.
  lane_departure_haptic: bool | None = None
  # KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): adrvBlinkerHold. KOVA kova_adrvonly2_1210 ('가' 2): the one-touch
  # hold, ① and the automatic turn signal 2 need it (the labs switch retired).
  # KOVA kova_adrvhold2_1209: 운전자 깜빡이 0x1EA 유지 차 조건.
  adrv_blinker_hold: bool | None = None
  # KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 09:13:08): the road speed limit sync takes the comma target only on this car once
  # openpilot longitudinal runs (the car keeps the set speed, stock_plan.road_limit_path). KOVA: 테슬라 = 목표만 길.
  road_limit_target: bool | None = None


def _guarded(predicate, cp) -> bool | None:
  from capnp import KjException

  try:
    return bool(predicate(cp))
  except (ValueError, KjException, AttributeError, TypeError):
    return None


def blind_spot_monitor(cp) -> bool:
  from openpilot.kovapilot.lateral.auto_lane_change import auto_lane_change_supported, tesla_auto_lane_change_supported
  # KOVA kova_teslasettingsimpl_1212 2부 (janpoo 12/12 14:17:39): + the Tesla HW4.5, its 'Automatic' (2) shows (modeld judges it in 2 only;
  # until 2부c)
  # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:07:04 'A', 글 1581220832192110684): modeld judges it in 1 and 2 (shows as before)
  # KOVA 2부c: modeld 는 '조향 개입 시'·'자동' 모두 판단(이 조건·보이는 값 그대로)
  # KOVA 2부: 테슬라 HW4.5 도 → 차선 변경 '자동' 값 보임(원터치 둘은 다른 조건으로 그대로 지원 안 함)
  return auto_lane_change_supported(cp) or tesla_auto_lane_change_supported(cp)  # AutoLaneChange.supported / tesla_bsm (modeld)


def blinker_output(cp) -> bool:
  from openpilot.kovapilot.vehicle.auto_blinker import session_supported
  return session_supported(cp)  # card apply_auto_blinker (the panda flag)


def radar_tracks(cp) -> bool:
  return not cp.radarUnavailable  # plannerd: LaneChangeSpeed only with radar tracks


# KOVA kova_paramstree2_1208 (janpoo 12/08 13:33·15:46): stock_hda_sync_capable and its openpilot longitudinal view of a CarParams
# went with the condition stockHdaSyncCapable - card turns the sync on wherever the car takes it (vehicle/stock_hda_sync.py).
# KOVA kova_paramstree2_1208: 순정 MAIN·LFA 맞추기 조건 판단 은퇴(card 가 지원 차에서 늘 켬).


def hands_off_clear_capable(cp) -> bool:
  from openpilot.kovapilot.vehicle.stock_hda_road import stock_hands_off_clear_available
  return stock_hands_off_clear_available(cp)  # card apply_stock_hands_off_clear


# KOVA kova_paramstree2_1208 (janpoo 12/08 15:54·16:18 B): stock_lfa_green_capable (kova_lfagreen3_1208) went with the condition
# stockLfaGreenCapable - card turns the stock LFA green on wherever the car takes it (vehicle/stock_lfa_green.py).
# KOVA kova_paramstree2_1208: 순정 LFA 켜기 조건 판단 은퇴(card 가 지원 차에서 늘 켬).


# KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): the car takes the lane departure haptic flag
# (Hyundai/Kia CAN FD angle steering with the camera CCNC_0x162, card apply_lane_departure_haptic).
# KOVA kova_ldwvib_1209: 차선 이탈 진동 지원 차(현대·기아 CAN FD 각도 조향 + 카메라 0x162) — 판단은 이 한 곳.
def lane_departure_haptic_capable(cp) -> bool:
  from openpilot.kovapilot.lateral.lane_departure_haptic import lane_departure_haptic_available
  return lane_departure_haptic_available(cp)  # card apply_lane_departure_haptic


# KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the car takes the driver's turn signal hold by the camera
# ADRV_0x1ea (a car whose turn signal openpilot lights with Hyundai CAN FD angle steering and camera SCC, card apply_adrv_blinker_hold).
# KOVA kova_adrvonly2_1210 ('가' 1): and whose start fingerprint showed the camera ADRV_0x1ea (kovaFlags CANFD_ADRV_HOLD_FP).
# KOVA kova_adrvhold2_1209: 운전자 깜빡이 0x1EA 유지 지원 차 — 판단은 이 한 곳.
def adrv_blinker_hold_capable(cp) -> bool:
  from openpilot.kovapilot.vehicle.auto_blinker import adrv_blinker_hold_supported
  return adrv_blinker_hold_supported(cp)  # card apply_adrv_blinker_hold


# KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 08:28:36, 09:13:08): a car whose openpilot longitudinal takes the road speed limit as
# the comma target only (Tesla TACC keeps the set speed; card stock_plan.road_limit_path). KOVA: 도로 제한 목표만 길 차(테슬라).
def road_limit_target_capable(cp) -> bool:
  from openpilot.kovapilot.longitudinal.stock_plan import stock_plan_only
  return stock_plan_only(cp)  # card road_limit_path (ROAD_LIMIT_TARGET with openpilot longitudinal and PCM cruise)


def openpilot_auto_engage_capable(cp) -> bool:
  """openpilot longitudinal engages by itself (bridges/auto_engage_runtime.py AutoEngageRuntime.supported). KOVA
  kova_sorentolongimpl_1207 (janpoo 12/07 15:11:13 '나', RESULT2 3-1 decision 4 A): on a Hyundai/Kia only where its panda
  takes the pedal resume flag (CAN FD, vehicle/pedal_resume.py); a CAN car's panda mode (hyundai.h) never allows controls
  on the pedals, so there it showed on and did nothing. Other brands as before.
  KOVA: 현대·기아는 판다 깃발 받는 차(CAN-FD)만. CAN 차는 판다가 페달에 허락하지 않아 '지원 안 함'."""
  from openpilot.kovapilot.vehicle.pedal_resume import pedal_resume_supported
  engages = bool(cp.openpilotLongitudinalControl and not (cp.pcmCruise or cp.dashcamOnly or cp.passive or cp.notCar))
  return engages and (cp.brand != "hyundai" or pedal_resume_supported(cp))


def auto_cruise_capable(cp) -> bool:
  """selfdrived engages it (bridges/auto_engage_runtime.py): openpilot longitudinal, or the stock automatic cruise."""
  from openpilot.kovapilot.vehicle.stock_auto_cruise import stock_auto_cruise_available
  return openpilot_auto_engage_capable(cp) or stock_auto_cruise_available(cp)


def car_facts(cp) -> CarFacts:
  from capnp import KjException
  from openpilot.kovapilot.vehicle.always_lateral import always_on_lateral_supported

  try:
    longitudinal = (not cp.dashcamOnly and not cp.notCar, bool(cp.alphaLongitudinalAvailable),
                    bool(cp.openpilotLongitudinalControl), bool(cp.pcmCruise))
  except (ValueError, KjException):
    longitudinal = None
  return CarFacts(longitudinal=longitudinal, independent_lateral=_guarded(always_on_lateral_supported, cp),
                  blind_spot=_guarded(blind_spot_monitor, cp), blinker=_guarded(blinker_output, cp),
                  radar=_guarded(radar_tracks, cp),
                  hands_off_clear=_guarded(hands_off_clear_capable, cp), auto_cruise=_guarded(auto_cruise_capable, cp),
                  lane_departure_haptic=_guarded(lane_departure_haptic_capable, cp),  # KOVA kova_ldwvib_1209
                  adrv_blinker_hold=_guarded(adrv_blinker_hold_capable, cp),  # KOVA kova_adrvhold2_1209
                  road_limit_target=_guarded(road_limit_target_capable, cp))  # KOVA kova_teslanavlimitimpl_1211


def longitudinal_state(release_branch: bool, facts: CarFacts | None) -> tuple[bool | None, bool, bool | None]:
  """(openpilot longitudinal possible on this car and branch, it runs this start, pcmCruise)."""
  if facts is None or facts.longitudinal is None:
    return None, False, None
  usable, alpha_available, openpilot_longitudinal, pcm_cruise = facts.longitudinal
  return (bool(usable and not release_branch and alpha_available), bool(usable and openpilot_longitudinal),
          bool(pcm_cruise) if usable else None)


def _condition(value: bool | None) -> str:
  return UNKNOWN if value is None else MET if value else UNSUPPORTED


def condition_states(facts: CarFacts | None, *, release_branch: bool, longitudinal_saved: bool,
                     disengage_on_accelerator: bool) -> dict[str, str]:
  """The state of every condition of the definition for one CarParams (facts None: none read yet)."""
  supported, applied, pcm_cruise = longitudinal_state(release_branch, facts)
  if supported is None:
    longitudinal = UNKNOWN
  elif applied:
    longitudinal = MET
  elif not supported:
    longitudinal = UNSUPPORTED
  elif longitudinal_saved:
    longitudinal = PENDING_RESTART
  else:
    longitudinal = UNMET
  if pcm_cruise is None:
    openpilot_speed_owner = stock_speed_owner = UNKNOWN
  elif pcm_cruise:
    openpilot_speed_owner = UNSUPPORTED if applied else longitudinal
    stock_speed_owner = MET
  else:
    openpilot_speed_owner, stock_speed_owner = MET, UNSUPPORTED
  # KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 09:13:08): the road speed limit sync as openpilotCruiseSpeedOwner, but on a car that
  # takes the comma target only (Tesla) the openpilot longitudinal state. KOVA: 현대 = 옛 값 그대로, 테슬라 = 콤마 종방향 켬이면 됨.
  road_limit_sync = (longitudinal if pcm_cruise and facts is not None and facts.road_limit_target
                     else openpilot_speed_owner)
  # KOVA kova_teslasettingsimpl_1212 (janpoo 12/12 12:28:02 '3.메시지는 바꾸고 테슬라에 적용은 하지마', 14:17:39 승인 1581178197377159190):
  # the cruise accelerator sync (cruise.accelerator_sync, the one setting of openpilotCruiseSpeedOwner) does not run on a car that takes
  # the comma target only (Tesla: TACC keeps the set speed) - unsupported with openpilot longitudinal off, saved or on (off showed 'turn
  # openpilot longitudinal on and start again', then unsupported once on). Other cars as before; roadLimitSyncCapable is set above.
  # KOVA kova_teslasettingsimpl_1212: 테슬라(목표만 길 차) = 콤마 종방향 끔·저장만·켬 모두 '지원 안 함'(안내 어긋남 바로잡음), 다른 차 그대로.
  if pcm_cruise and facts is not None and facts.road_limit_target:
    openpilot_speed_owner = UNSUPPORTED

  def fact(name):
    return _condition(getattr(facts, name) if facts is not None else None)

  return {
    LONGITUDINAL: longitudinal,
    "openpilotCruiseSpeedOwner": openpilot_speed_owner,
    "roadLimitSyncCapable": road_limit_sync,  # KOVA kova_teslanavlimitimpl_1211. KOVA: 도로 제한 동기화(테슬라 콤마 종방향도)
    "stockCruiseSpeedOwner": stock_speed_owner,
    "acceleratorDisengagementOff": UNMET if disengage_on_accelerator else MET,
    "independentLateralControl": fact("independent_lateral"),
    "blindSpotMonitor": fact("blind_spot"),
    "blinkerOutput": fact("blinker"),
    "radarTracks": fact("radar"),
    # KOVA kova_paramstree2_1208: stockHdaSyncCapable retired with its two settings. KOVA: 맞추기 차 조건 은퇴.
    "handsOffClearCapable": fact("hands_off_clear"),
    "autoCruiseCapable": fact("auto_cruise"),
    "laneDepartureHaptic": fact("lane_departure_haptic"),  # KOVA kova_ldwvib_1209. KOVA: 차선 이탈 진동 지원 차
    "adrvBlinkerHold": fact("adrv_blinker_hold"),  # KOVA kova_adrvhold2_1209. KOVA: 운전자 깜빡이 0x1EA 유지 지원 차
    # KOVA kova_paramstree2_1208: stockLfaGreenCapable (kova_lfagreen3_1208) retired with its setting. KOVA: LFA 켜기 차 조건 은퇴.
  }


def facts(CP, params) -> dict[str, str]:
  """The condition states the car runs with: this start's CarParams and the Params (params None: none set)."""
  def get_bool(key):
    try:
      return bool(params.get_bool(key)) if params is not None else False
    except Exception:
      return False

  return condition_states(car_facts(CP), release_branch=get_bool("IsReleaseBranch"),
                          longitudinal_saved=get_bool("AlphaLongitudinalEnabled"),
                          disengage_on_accelerator=get_bool("DisengageOnAccelerator"))


# ---- judgement --------------------------------------------------------------------------------------------------

def _text(value: Any, locale: str) -> str:
  if isinstance(value, dict):
    text = value.get(locale)
    if isinstance(text, str) and text:
      return text
    return next((v for v in value.values() if isinstance(v, str) and v), "")
  return value if isinstance(value, str) else ""


def _option_title(setting: dict[str, Any] | None, value: Any, locale: str) -> str:
  if setting is not None:
    title = (setting.get("optionTitles") or {}).get(str(value))
    if title:
      return _text(title, locale)
  return str(value)


def dependency_state(dependency: dict[str, Any], values: dict[str, Any], conditions: dict[str, str]) -> str:
  if "condition" in dependency:
    return conditions.get(dependency["condition"], UNKNOWN)
  key = dependency["setting"]
  if key not in values:
    return UNKNOWN
  wanted = dependency["in"] if "in" in dependency else [dependency["equals"]]
  return MET if any(type(v) is type(values[key]) and v == values[key] for v in wanted) else UNMET


def _states(dependencies, values, conditions) -> list[tuple[dict[str, Any], str]]:
  return [(dependency, dependency_state(dependency, values, conditions)) for dependency in dependencies or ()]


def _visibility(states: list[tuple[dict[str, Any], str]]) -> tuple[str, list[tuple[dict[str, Any], str]]]:
  unsupported = [(d, s) for d, s in states if s == UNSUPPORTED]
  if unsupported:
    return UNSUPPORTED, unsupported
  waiting = [(d, s) for d, s in states if s in WAITING_STATES]
  if waiting:
    return CONDITION_HIDDEN, waiting
  return SHOWN, []


def _step(dependency: dict[str, Any], state: str, table: dict[str, dict[str, Any]], by_key: dict[str, dict[str, Any]],
          locale: str) -> str:
  """One step of the guide text for a dependency that is unmet or waits for the next start."""
  if "condition" in dependency:
    condition = table.get(dependency["condition"], {})
    if state == PENDING_RESTART and condition.get("restartGuide"):
      return _text(condition["restartGuide"], locale)
    return _text(condition.get("guide"), locale) or _text(dependency.get("title"), locale)
  setting = by_key.get(dependency["setting"])
  name = _text(setting.get("title"), locale) if setting is not None else dependency["setting"]
  wanted = dependency["in"] if "in" in dependency else [dependency["equals"]]
  options = [_option_title(setting, value, locale) for value in wanted]
  if locale == "ko":
    # a fixed frame: no particle depends on the last sound of a name
    choice = "'" + "'·'".join(options) + "'"
    return f"'{name}' 설정을 {choice} {'값 중 하나로' if len(options) > 1 else '값으로'} 하기"
  choice = " or ".join(f"'{option}'" for option in options)
  return f"set '{name}' to {choice}"


def _reasons(states, table, locale) -> list[str]:
  reasons: list[str] = []
  for dependency, _ in states:
    condition = table.get(dependency.get("condition"), {})
    reason = _text(condition.get("unsupportedReason"), locale) or _text(dependency.get("title"), locale)
    if reason not in reasons:
      reasons.append(reason)
  return reasons


def guide_text(title: dict[str, Any], visibility: str, states, table, by_key, locales=("ko", "en"),
               option: str | None = None) -> dict[str, str] | None:
  """The guide of a hidden or unsupported setting (or one value of it): only what does not hold now, in definition order,
  the same step once (RESULT settingsmap 6-8). Fixed frames, so no Korean particle depends on the last sound of a name."""
  if visibility == SHOWN:
    return None
  guide = {}
  for locale in locales:
    name = _text(title, locale)
    if option is None:
      label = f"'{name}'"
    else:
      label = f"'{name}'의 '{option}'" if locale == "ko" else f"'{option}' of '{name}'"
    if visibility == UNSUPPORTED:
      reasons = ", ".join(_reasons(states, table, locale))
      guide[locale] = (f"{label}: 이 차는 지원 안 함({reasons})" if locale == "ko" else
                       f"{label}: not supported on this car ({reasons})")
      continue
    steps: list[str] = []
    for dependency, state in states:
      step = _step(dependency, state, table, by_key, locale)
      if step not in steps:
        steps.append(step)
    marks = "①②③④⑤⑥⑦⑧⑨"
    if locale == "ko":
      noun = "설정이" if option is None else "값이"
      guide[locale] = f"{label} {noun} 보이려면: " + " ".join(f"{marks[i] if i < len(marks) else i + 1} {s}"
                                                     for i, s in enumerate(steps))
    else:
      guide[locale] = f"To show {label}: " + " ".join(f"{i + 1}. {s}" for i, s in enumerate(steps))
  return guide


def _hidden_by(states) -> list[dict[str, Any]]:
  return [{**dependency, "state": state} for dependency, state in states]


def parent_of(setting: dict[str, Any]) -> str | None:
  """The first setting dependency: the setting this one is drawn under (a car condition has no parent)."""
  return next((d["setting"] for d in setting.get("dependencies", ()) if "condition" not in d and "setting" in d), None)


def off_value(setting: dict[str, Any]) -> Any:
  off = setting.get("offValue")
  if off is None and setting.get("control") == "switch":
    return 0
  return off


def evaluate(settings: list[dict[str, Any]], values: dict[str, Any], conditions: dict[str, str],
             table: list[dict[str, Any]] | None = None) -> dict[str, dict[str, Any]]:
  """The judgement of every setting: visibility, hiddenBy (the dependencies that hide it, in order), guide ({ko, en} or
  None), parent, hiddenOptions (values hidden by their own conditions, with their guides), dependents (settings that need
  this one: the openpilot longitudinal switch lists what it brings) and effective (the value the car runs)."""
  by_key = {setting["key"]: setting for setting in settings}
  conditions_table = {condition["id"]: condition for condition in table or ()}
  dependents: dict[str, list[str]] = {}
  for setting in settings:
    for dependency in setting.get("dependencies", ()):
      linked = dependency.get("setting")
      if linked in by_key and setting["key"] not in dependents.setdefault(linked, []):
        dependents[linked].append(setting["key"])
  result = {}
  for setting in settings:
    key = setting["key"]
    value = values.get(key, setting.get("defaultValue"))
    states = _states(setting.get("dependencies"), values, conditions)
    visibility, hiding = _visibility(states)
    hidden_options = []
    fallback = None
    for option, rule in (setting.get("optionRequires") or {}).items():
      option_states = _states(rule["requires"], values, conditions)
      option_visibility, option_hiding = _visibility(option_states)
      holds = all(state == MET for _, state in option_states)
      if not holds and str(value) == option:
        fallback = rule["fallback"]
      if option_visibility == SHOWN:
        continue
      option_value = next((o for o in setting.get("options", ()) if str(o) == option), option)
      titles = {locale: _option_title(setting, option_value, locale) for locale in ("ko", "en")}
      hidden_options.append({
        "value": option_value, "visibility": option_visibility, "hiddenBy": _hidden_by(option_hiding),
        "guide": {locale: guide_text(setting.get("title"), option_visibility, option_hiding, conditions_table, by_key,
                                     (locale,), titles[locale])[locale] for locale in ("ko", "en")},
      })
    all_met = all(state == MET for _, state in states)
    off = off_value(setting)
    effective = value if all_met or off in (None, OFF_NONE) else off
    if all_met and fallback is not None:
      effective = fallback
    result[key] = {
      "visibility": visibility,
      "hiddenBy": _hidden_by(hiding),
      "guide": guide_text(setting.get("title"), visibility, hiding, conditions_table, by_key),
      "parent": parent_of(setting),
      "hiddenOptions": hidden_options,
      "dependents": dependents.get(key, []),
      "effective": effective,
    }
  return result


def effective_values(catalog: dict[str, Any], values: dict[str, Any], conditions: dict[str, str]) -> dict[str, Any]:
  """What the car runs for every setting of a catalog with these saved values and condition states."""
  judged = evaluate(catalog["settings"], values, conditions, catalog.get("conditions"))
  return {key: item["effective"] for key, item in judged.items()}


def car_effective(setting: dict[str, Any], values: dict[str, Any], CP, params=None) -> Any:
  """The value the car runs for one setting with this start's CarParams (the manager: the lane camera process)."""
  return evaluate([setting], values, facts(CP, params))[setting["key"]]["effective"]


def setting_effective(setting: dict[str, Any], values: dict[str, Any]) -> Any:
  """KOVA kova_paramstree_1208 (janpoo 12/08 12:48:24 decision 6): the value the car runs for one setting by its setting
  dependencies, its car conditions taken as met: for a reader that leaves those to the car code as before (card: the stock ACC
  sync diagnostics only logs in stock ACC), so a setting under the labs switch is off on the car while the switch is off.
  KOVA: 설정 값 조건(실험실 스위치)만 같은 판단으로 — 차 조건은 지금처럼 읽는 코드가 스스로."""
  met = {dependency["condition"]: MET for dependency in setting.get("dependencies", ()) if "condition" in dependency}
  return evaluate([setting], values, met)[setting["key"]]["effective"]
