"""KOVA kova_teslasettingsimpl_1212 (janpoo 12/12 12:28:02 '1.A 2.A 3.메시지는 바꾸고 테슬라에 적용은 하지마', 14:17:39 승인
1581178197377159190, plan 1581152935012733114): the kovapilot side of the Tesla HW4.5 settings, part 1. New tests only.
- ⑩ lane_departure_haptic_available: the Tesla Model Y HW4.5 (the Gen2 layout) true, other Teslas, dashcam only, passive and notCar
  false, the Hyundai cars their old value (the Hyundai line alone)
- ⑪ apply_lane_departure_haptic (card): on a Tesla HW4.5 the setting on sets 128 only, off clears it; the condition laneDepartureHaptic
  is met there; the gateway session flags take it (saved, from the next start) like on a Hyundai car; controlsd's judgement is on
- ⑫ condition_states openpilotCruiseSpeedOwner: a Tesla (pcmCruise, the comma target only) unsupported with openpilot longitudinal
  off, saved or on; every other car the old value; roadLimitSyncCapable as before
- ⑬ the 25 settings as the gateway judges them: on the Tesla HW4.5 only 'lane departure vibration' (unsupported -> shown) and 'cruise
  accelerator sync' (openpilot longitudinal off or saved: 'turn it on and start again' -> unsupported) change; a Hyundai car none
- ⑭ the three descriptions ko and en carry the Tesla lines, the old words and endings stay
KOVA kova_teslasettingsimpl_1212: 테슬라 HW4.5 설정 1부 kovapilot 쪽 새 시험 — 진동 지원 판단(HW4.5 참·그 밖 거짓·현대 옛 값)·card 비트 128·
조건·게이트웨이 · 악셀 동기화 테슬라 늘 지원 안 함(다른 차 옛 값) · 25 설정 표시 바뀜 둘뿐 · 설명 글 셋 테슬라 줄."""
import itertools

from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.structs import car
from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, gen2_fingerprint, get_params
from opendbc.car.tesla.values import CANBUS, CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import load_bundled_catalog
from openpilot.kovapilot.lateral.lane_departure_haptic import (LANE_DEPARTURE_HAPTIC_KEY, LaneDepartureHaptic, apply_lane_departure_haptic,
                                                               lane_departure_haptic_available, lane_departure_haptic_enabled)
from openpilot.kovapilot.tests import test_lane_departure_haptic_1209 as ldw09  # the module: its tests are not collected here
from openpilot.kovapilot.vehicle.stock_hda_road import _session_supported

FLAG = ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC
SYNC = "cruise.accelerator_sync"
ALWAYS_ON, AUTO_CRUISE = "steering.always_on", "engagement.auto_cruise"
CATALOG = load_bundled_catalog()
SETTINGS = CATALOG["settings"]


def tesla(alpha=False, fingerprint=None):
  return get_params(CAR.TESLA_MODEL_Y_HW45, fingerprint or gen2_fingerprint(), alpha)


def tesla_dashcam():
  fingerprint = gen2_fingerprint()
  del fingerprint[CANBUS.vehicle][0x3F5]
  return tesla(fingerprint=fingerprint)


def other_teslas():
  return [get_params(platform, gen1_fingerprint(), alpha) for platform in (CAR.TESLA_MODEL_Y, CAR.TESLA_MODEL_3) for alpha in (False, True)]


def hyundai_cars():
  cps = [ldw09._ioniq9_cp(True), ldw09._ioniq9_cp(False), ldw09._sorento_cp(), ldw09._cp(), ldw09._cp(flags=ldw09.ANGLE),
         ldw09._cp(safetyConfigs=[{"safetyModel": "hyundai", "safetyParam": 0}])]
  for field in ("passive", "dashcamOnly", "notCar"):
    cp = ldw09._cp()
    setattr(cp, field, True)
    cps.append(cp)
  return cps


def old_available(cp):
  """the 8a6ec5b8 / ac762679c judgement: the Hyundai line alone"""
  return _session_supported(cp) and hyundaicanfd.lane_departure_haptic_supported(cp)


def old_speed_owner(facts, release, saved):
  """the ac762679c openpilotCruiseSpeedOwner (config/setting_conditions.py before this change)"""
  supported, applied, pcm = sc.longitudinal_state(release, facts)
  if supported is None:
    longitudinal = sc.UNKNOWN
  elif applied:
    longitudinal = sc.MET
  elif not supported:
    longitudinal = sc.UNSUPPORTED
  elif saved:
    longitudinal = sc.PENDING_RESTART
  else:
    longitudinal = sc.UNMET
  if pcm is None:
    return sc.UNKNOWN
  if pcm:
    return sc.UNSUPPORTED if applied else longitudinal
  return sc.MET


def states(cp, release=False, saved=False):
  return sc.condition_states(sc.car_facts(cp), release_branch=release, longitudinal_saved=saved, disengage_on_accelerator=False)


def all_on_values():
  values = {s["key"]: (max(s["options"]) if s.get("options") else s.get("defaultValue")) for s in SETTINGS}
  values.update({"steering.lane_change_mode": 2, "steering.auto_blinker": 2, "labs.enabled": 1})
  return values


def judged(conditions, values):
  out = sc.evaluate(SETTINGS, values, conditions, CATALOG["conditions"])
  return {key: (item["visibility"], item["effective"], [(d.get("condition") or d.get("setting"), d["state"]) for d in item["hiddenBy"]],
                [(o["value"], o["visibility"]) for o in item["hiddenOptions"]]) for key, item in out.items()}


# ---- ⑩ the vehicle judgement ------------------------------------------------------------------------------------------------
def test_available_on_the_tesla_hw45_only():
  for alpha in (False, True):
    assert lane_departure_haptic_available(tesla(alpha))
  assert not lane_departure_haptic_available(tesla_dashcam())
  for field in ("passive", "dashcamOnly", "notCar"):
    cp = tesla()
    setattr(cp, field, True)
    assert not lane_departure_haptic_available(cp), field
  for cp in other_teslas():
    assert not lane_departure_haptic_available(cp), cp.carFingerprint


def test_hyundai_cars_keep_their_old_value():
  cps = hyundai_cars()
  assert any(old_available(cp) for cp in cps) and not all(old_available(cp) for cp in cps)
  for cp in cps:
    assert lane_departure_haptic_available(cp) == old_available(cp), cp.carFingerprint


# ---- ⑪ card, the condition, the gateway, controlsd ---------------------------------------------------------------------------
def test_card_sets_only_the_flag_on_the_tesla_hw45():
  for alpha in (False, True):
    cp = tesla(alpha)
    cp.alternativeExperience = int(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
    assert apply_lane_departure_haptic(cp, True)
    assert int(cp.alternativeExperience) == int(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL) | FLAG
    assert lane_departure_haptic_enabled(cp) and LaneDepartureHaptic(cp).enabled
    assert not apply_lane_departure_haptic(cp, False)
    assert int(cp.alternativeExperience) == int(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
    assert not LaneDepartureHaptic(cp).enabled
  for cp in [tesla_dashcam(), *other_teslas()]:
    assert not apply_lane_departure_haptic(cp, True) and not int(cp.alternativeExperience) & FLAG


def test_the_condition_is_met_on_the_tesla_hw45():
  for alpha, saved in itertools.product((False, True), (False, True)):
    assert states(tesla(alpha), saved=saved)["laneDepartureHaptic"] == sc.MET
  assert states(tesla_dashcam())["laneDepartureHaptic"] == sc.UNSUPPORTED
  for cp in other_teslas():
    assert states(cp)["laneDepartureHaptic"] == sc.UNSUPPORTED


def test_the_gateway_takes_it_from_the_next_start():
  from openpilot.kovapilot.gateway.apply_states import LANE_DEPARTURE_HAPTIC_KEY as KEY, SESSION_KEYS, _session_flags
  assert KEY == LANE_DEPARTURE_HAPTIC_KEY and KEY in SESSION_KEYS
  cp = tesla()
  assert _session_flags(cp).takes[KEY] and not _session_flags(cp).flag[KEY]
  apply_lane_departure_haptic(cp, True)
  assert _session_flags(cp).takes[KEY] and _session_flags(cp).flag[KEY]
  for cp in other_teslas():
    assert not _session_flags(cp).takes[KEY]


# ---- ⑫ the accelerator sync condition ---------------------------------------------------------------------------------------
def test_the_accelerator_sync_is_unsupported_on_a_tesla():
  for alpha, saved, release in itertools.product((False, True), (False, True), (False, True)):
    cp = tesla(alpha)
    s = states(cp, release=release, saved=saved)
    assert s["openpilotCruiseSpeedOwner"] == sc.UNSUPPORTED, (alpha, saved, release)
    facts = sc.car_facts(cp)
    assert s["roadLimitSyncCapable"] == s[sc.LONGITUDINAL]  # as before (the comma target path)
    assert old_speed_owner(facts, release, saved) in (sc.UNMET, sc.PENDING_RESTART, sc.UNSUPPORTED)
  old = old_speed_owner(sc.car_facts(tesla()), False, False)
  assert old == sc.UNMET  # before: 'turn openpilot longitudinal on and start again'
  assert old_speed_owner(sc.car_facts(tesla()), False, True) == sc.PENDING_RESTART


def test_other_cars_keep_the_old_speed_owner():
  cps = [*hyundai_cars(),
         car.CarParams(brand="hyundai", alphaLongitudinalAvailable=True, openpilotLongitudinalControl=True, pcmCruise=False),
         car.CarParams(brand="hyundai", alphaLongitudinalAvailable=True, openpilotLongitudinalControl=False, pcmCruise=True),
         car.CarParams(brand="toyota", alphaLongitudinalAvailable=True, openpilotLongitudinalControl=True, pcmCruise=True),
         car.CarParams(brand="toyota", alphaLongitudinalAvailable=True, openpilotLongitudinalControl=False, pcmCruise=True)]
  for cp in cps:
    for saved, release in itertools.product((False, True), (False, True)):
      s = states(cp, release=release, saved=saved)
      assert s["openpilotCruiseSpeedOwner"] == old_speed_owner(sc.car_facts(cp), release, saved), (cp.brand, saved, release)
  none = sc.condition_states(None, release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
  assert none["openpilotCruiseSpeedOwner"] == sc.UNKNOWN


def test_only_the_accelerator_sync_reads_that_condition():
  users = [s["key"] for s in SETTINGS for d in s.get("dependencies") or () if d.get("condition") == "openpilotCruiseSpeedOwner"]
  assert users == [SYNC]


# ---- ⑬ the 25 settings ------------------------------------------------------------------------------------------------------
def test_the_tesla_hw45_shows_two_settings_differently():
  assert len(SETTINGS) == 25
  for alpha, saved in ((False, False), (False, True), (True, True), (True, False)):
    cp = tesla(alpha)
    new = states(cp, saved=saved)
    old = {**new, "laneDepartureHaptic": sc.UNSUPPORTED, "openpilotCruiseSpeedOwner": old_speed_owner(sc.car_facts(cp), False, saved)}
    for values in (all_on_values(), {s["key"]: s["defaultValue"] for s in SETTINGS}):
      a, b = judged(old, values), judged(new, values)
      changed = {k for k in a if a[k] != b[k]}
      expected = {LANE_DEPARTURE_HAPTIC_KEY} | ({SYNC} if not alpha else set())
      assert changed == expected, (alpha, saved, changed)
      assert b[LANE_DEPARTURE_HAPTIC_KEY][0] == sc.SHOWN and a[LANE_DEPARTURE_HAPTIC_KEY][0] == sc.UNSUPPORTED
      assert b[SYNC][0] == sc.UNSUPPORTED
      if not alpha:
        assert a[SYNC][0] == sc.CONDITION_HIDDEN


def test_a_hyundai_car_shows_every_setting_as_before():
  for cp in hyundai_cars():
    for saved in (False, True):
      new = states(cp, saved=saved)
      old = {**new, "laneDepartureHaptic": sc._condition(old_available(cp)),
             "openpilotCruiseSpeedOwner": old_speed_owner(sc.car_facts(cp), False, saved)}
      assert new == old
      assert judged(old, all_on_values()) == judged(new, all_on_values())


# ---- ⑭ the descriptions ------------------------------------------------------------------------------------------------------
def _description(key):
  return next(s for s in SETTINGS if s["key"] == key)["description"]


def test_the_three_descriptions_name_the_tesla():
  haptic = _description(LANE_DEPARTURE_HAPTIC_KEY)
  assert haptic["ko"].endswith("지원 차량(현대·기아 CAN FD 각도 조향, 테슬라 모델 Y HW4.5)만.")
  assert haptic["en"].endswith("Supported vehicles (Hyundai/Kia CAN FD angle steering, Tesla Model Y HW4.5) only.")
  always_on = _description(ALWAYS_ON)
  for words in ("테슬라 모델 Y HW4.5는 TACC를 켜면 조향도 켜지고 브레이크로 TACC가 꺼져도 조향을 이어 가며", "오른쪽 휠을 눌러 TACC를 끄거나",
                "차 메뉴의 오토스티어를 켜거나", "핸들을 세게 잡으면 꺼지지 않고 쉬었다가", "시속 9 km 이상에서 N·P", "'TAKE CONTROL'"):
    assert words in always_on["ko"], words
  for words in ("On the Tesla Model Y HW4.5 steering turns on with TACC and continues when the brake ends TACC",
                "Pressing the right scroll wheel to end TACC", "turning the car's Autosteer setting on", "N or P at 9 km/h or more"):
    assert words in always_on["en"], words
  assert always_on["ko"].endswith("다음 시동부터 적용됩니다.") and always_on["en"].endswith("Applies from the next start.")
  auto = _description(AUTO_CRUISE)
  for words in ("테슬라 모델 Y HW4.5는 D에서 TACC가 대기(회색)이고 시속 25 km를 넘을 때 가속 페달을 밟는 순간", "오른쪽 휠 누름을 한 번 보내",
                "브레이크를 뗄 때 다시 켜기는 아직 없어", "P에 둘 때까지 자동으로 켜지 않습니다"):
    assert words in auto["ko"], words
  for words in ("On the Tesla Model Y HW4.5, with TACC on standby (gray) in Drive above 25 km/h", "one right scroll wheel press",
                "when the brake is released yet", "put the car in Park"):
    assert words in auto["en"], words
  assert auto["ko"].endswith("동작합니다.")  # the last sentence as before


def test_the_descriptions_keep_the_hyundai_text():
  haptic = _description(LANE_DEPARTURE_HAPTIC_KEY)["ko"]
  for words in ("깜빡이 없이", "1초", "시속 30", "핸들을 돌릴 때", "5초", "차로 변경 중", "다음 시동부터", "CAN FD 각도 조향"):
    assert words in haptic, words
  always_on = _description(ALWAYS_ON)["ko"]
  assert always_on.startswith("지원 차량(현대·기아·제네시스)에서 켜면 크루즈로 켠 조향 보조를")
  assert "현대·기아 CAN 차량(순정 크루즈)은 MAIN이 조향 스위치입니다" in always_on
  auto = _description(AUTO_CRUISE)["ko"]
  assert auto.startswith("지원 차량에서 D로 가속 페달을 밟으면") and "현대·기아 CAN 차량(openpilot 종방향)은 openpilot이 같은 규칙으로 켭니다" in auto
