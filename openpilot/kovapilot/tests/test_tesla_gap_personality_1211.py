"""KOVA kova_teslagapimpl_1211 (janpoo 12/11 21:56:37 'A', 글 1580931313647484973 = 21:48 보고 글 1580929185067827251 정할 것 4 A;
물음 18:07:28 글 1580873646535086131): a Tesla's steering wheel follow distance step (CarState.pcmCruiseGap 1-7, opendbc tesla
carstate 0x3F8) picks the comma following distance with openpilot longitudinal: steps 1-2 aggressive (1.25 s), 3-4 standard (1.45 s),
5-7 relaxed (1.75 s), at 50 km/h behind a car of the same speed about 23, 26 and 30 m. CruiseGapLevels returns a personality only when
the step moves into another of the three (the first step read after the start included), selfdrived update_personality (unchanged)
sets it like the four level follow, controlsd shows personality + 1 bars. A Tesla never becomes a four level car. With stock
longitudinal nothing changes. Every other car (Hyundai four and three level cars, the distance button) runs exactly as in 6829cb846.
KOVA kova_teslagapimpl_1211: 테슬라 핸들 버튼 차간 거리 단(1~7) → 콤마 간격 성향: 1·2단 aggressive(1.25초)·3·4단 standard(1.45초)·
5~7단 relaxed(1.75초). 다른 성향으로 넘어갈 때만(시동 뒤 첫 단 포함), 같은 성향 안 단 바뀜 0, 4단 기억 0, 콤마 종방향 끔이면 그대로,
다른 차는 6829cb846 과 같음(sha256 핀)."""
import hashlib
import inspect
import json
import pathlib

from opendbc.car.structs import car
from opendbc.car.tesla.values import CAR as TESLA_CAR
from openpilot.cereal import log
from openpilot.kovapilot.config.longitudinal_personality import (
  DEFAULT_PERSONALITY, FOUR_LEVEL_CAR_PARAM, GAP_LEVELS, TESLA_GAP_PERSONALITY, CruiseGapLevels, clamp_personality, is_tesla,
)
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

P = log.LongitudinalPersonality
EN = log.OnroadEvent.EventName
TESLA = str(TESLA_CAR.TESLA_MODEL_Y_HW45)
OPENPILOT = pathlib.Path(__file__).parents[2]

# KOVA: 6829cb846(바탕)으로 잰 값 — s/golden_gap.py 가 이 파일의 other_car_runs 를 바탕·고친 사본에서 돌려 같은지 봄
OTHER_CARS_6829CB846 = "26b8e37a9c0437d8"
UPDATE_PERSONALITY_6829CB846 = "ed92fa0b19b32605"


class FakeParams:
  def __init__(self, values=None):
    self.values = dict(values or {})
    self.puts = []

  def get(self, key, return_default=False):
    return self.values.get(key)

  def put(self, key, value, block=False):
    self.puts.append((key, value))
    self.values[key] = value


def selfdrived_with(fingerprint=TESLA, op_long=True, personality=int(P.standard), values=None):
  sd = object.__new__(SelfdriveD)
  sd.CP = car.CarParams.new_message(openpilotLongitudinalControl=op_long, carFingerprint=fingerprint)
  sd.params = FakeParams(values)
  sd.gap_levels = CruiseGapLevels(sd.params, sd.CP.carFingerprint)
  sd.personality = personality
  sd.events = Events()
  return sd


def frame(sd, gap, press=False):
  buttons = [{"type": "gapAdjustCruise", "pressed": False}] if press else []
  sd.events = Events()
  sd.update_personality(car.CarState.new_message(pcmCruiseGap=gap, buttonEvents=buttons))
  return sd.personality, EN.personalityChanged in sd.events.names


def personality_puts(sd):
  return [v for k, v in sd.params.puts if k == "LongitudinalPersonality"]


def test_steps_to_personalities():
  assert dict(TESLA_GAP_PERSONALITY) == {1: 0, 2: 0, 3: 1, 4: 1, 5: 2, 6: 2, 7: 2}
  assert (int(P.aggressive), int(P.standard), int(P.relaxed)) == (0, 1, 2)
  assert [get_T_FOLLOW(TESLA_GAP_PERSONALITY[s]) for s in range(1, 8)] == [1.25, 1.25, 1.45, 1.45, 1.75, 1.75, 1.75]
  assert int(P.moreRelaxed) not in TESLA_GAP_PERSONALITY.values()
  # behind a car of the same speed the stop distance plus T_FOLLOW times the speed: 23, 26, 30 m at 50 km/h (KOVA: 시속 50 km 23·26·30 m)
  v = 50 / 3.6
  assert STOP_DISTANCE == 6.0
  assert [round(get_T_FOLLOW(p) * v + STOP_DISTANCE) for p in (0, 1, 2)] == [23, 26, 30]


def test_tesla_fingerprints():
  platforms = [str(p) for p in TESLA_CAR]
  assert TESLA in platforms and len(platforms) >= 4
  assert all(is_tesla(p) for p in platforms)
  from opendbc.car.hyundai.values import CAR as HYUNDAI_CAR
  assert not any(is_tesla(str(p)) for p in HYUNDAI_CAR)
  assert not any(is_tesla(s) for s in ("", None, "HYUNDAI_TEST_CAR", "TESLA", "tesla", TESLA.lower(), TESLA + "_X"))
  assert CruiseGapLevels(FakeParams(), TESLA).tesla
  assert not CruiseGapLevels(FakeParams(), "HYUNDAI_IONIQ_9").tesla


def test_first_step_then_only_when_the_personality_moves():
  gaps = CruiseGapLevels(FakeParams(), TESLA)
  assert gaps.levels == GAP_LEVELS
  steps = (0, 0, 2, 2, 3, 4, 5, 6, 7, 7, 6, 5, 4, 3, 2, 1)
  assert [gaps.update(s) for s in steps] == [None, None, 0, None, 1, None, 2, None, None, None, None, None, 1, None, 0, None]


def test_first_step_read_is_returned_whatever_it_is():
  for step in range(1, 8):
    assert CruiseGapLevels(FakeParams(), TESLA).update(step) == TESLA_GAP_PERSONALITY[step]


def test_unknown_and_not_a_step_keep_the_last():
  gaps = CruiseGapLevels(FakeParams(), TESLA)
  assert gaps.update(3) == 1
  assert [gaps.update(s) for s in (0, 3, 0, 4, 0, 0, 5, 8, 255, 0, 5, 1)] == [None, None, None, None, None, None, 2, None, None, None,
                                                                              None, 0]


def test_step_4_never_makes_a_four_level_car():
  params = FakeParams()
  gaps = CruiseGapLevels(params, TESLA)
  for s in (4, 4, 3, 4, 5, 4, 7, 4, 1, 4):
    gaps.update(s)
  assert gaps.levels == GAP_LEVELS and params.puts == []
  assert FOUR_LEVEL_CAR_PARAM not in params.values
  # remembered (never written for a Tesla: it reported 0 before) it stays three levels too
  assert CruiseGapLevels(FakeParams({FOUR_LEVEL_CAR_PARAM: TESLA}), TESLA).levels == GAP_LEVELS
  assert [gaps.next_personality(p) for p in (0, 1, 2)] == [2, 0, 1]
  assert clamp_personality(int(P.moreRelaxed), gaps.levels) == DEFAULT_PERSONALITY


def test_selfdrived_follows_the_tesla_steps():
  sd = selfdrived_with()
  rows = [frame(sd, s) for s in (0, 2, 2, 3, 4, 5, 6, 7, 6, 5, 4, 3, 2, 1)]
  assert rows == [(1, False), (0, True), (0, False), (1, True), (1, False), (2, True), (2, False), (2, False), (2, False),
                  (2, False), (1, True), (1, False), (0, True), (0, False)]
  assert personality_puts(sd) == [0, 1, 2, 1, 0]
  assert FOUR_LEVEL_CAR_PARAM not in sd.params.values and sd.gap_levels.levels == GAP_LEVELS


def test_selfdrived_at_the_start_takes_the_car_step():
  # the comma setting was relaxed, the car is at step 2: aggressive with the first frame read (KOVA: 시동 때 차 단으로)
  sd = selfdrived_with(personality=int(P.relaxed))
  assert frame(sd, 0) == (2, False)
  assert frame(sd, 2) == (0, True)
  assert personality_puts(sd) == [0]
  # the first step read matches the setting: no change, no alert, nothing written
  sd = selfdrived_with(personality=int(P.standard))
  assert frame(sd, 3) == (1, False)
  assert sd.params.puts == []
  assert frame(sd, 5) == (2, True)


def test_selfdrived_setting_stays_until_the_personality_moves():
  sd = selfdrived_with()
  assert frame(sd, 3) == (1, False)
  sd.personality = int(P.relaxed)  # picked in the comma settings (params_thread reads it)
  assert frame(sd, 4) == (2, False)  # 3 -> 4 inside standard: nothing
  assert frame(sd, 3) == (2, False)
  assert frame(sd, 5) == (2, False)  # into relaxed: already relaxed
  assert frame(sd, 4) == (1, True)  # back into standard: follows the car
  sd.personality = int(P.aggressive)
  assert frame(sd, 3) == (0, False)
  assert frame(sd, 2) == (0, False)
  assert frame(sd, 5) == (2, True)


def test_selfdrived_stock_longitudinal_does_nothing():
  sd = selfdrived_with(op_long=False)
  assert [frame(sd, s) for s in (2, 3, 5, 7, 1, 4)] == [(1, False)] * 6
  assert sd.params.puts == [] and sd.gap_levels._tesla_personality_prev is None


def test_lead_distance_bars_follow():
  text = (OPENPILOT / "selfdrive" / "controls" / "controlsd.py").read_text()
  assert text.count("hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1\n") == 1
  assert [TESLA_GAP_PERSONALITY[s] + 1 for s in range(1, 8)] == [1, 1, 2, 2, 3, 3, 3]


def test_selfdrived_path_as_6829cb846():
  src = inspect.getsource(SelfdriveD.update_personality) + inspect.getsource(SelfdriveD.set_personality)
  assert hashlib.sha256(src.encode()).hexdigest()[:16] == UPDATE_PERSONALITY_6829CB846
  text = (OPENPILOT / "selfdrive" / "selfdrived" / "selfdrived.py").read_text()
  assert text.count("self.gap_levels = CruiseGapLevels(self.params, self.CP.carFingerprint)\n") == 1
  assert text.count("car_personality = self.gap_levels.update(CS.pcmCruiseGap)\n") == 1


# KOVA: 다른 차(테슬라 아님) — 3단·4단·기억·버튼·콤마 종방향 끔, CruiseGapLevels 와 selfdrived 걸음마다. 바탕 6829cb846 과 sha256 같아야 함
OTHER_CARS = ("HYUNDAI_TEST_CAR", "", "HYUNDAI_IONIQ_9", "KIA_EV6", "GENESIS_GV80", "TOYOTA_RAV4", "HONDA_CIVIC")
OTHER_SCRIPT = ((0, False), (3, False), (2, False), (1, False), (2, True), (2, True), (2, False), (4, False), (4, True), (3, False),
                (2, False), (1, False), (0, False), (4, False), (0, True), (0, True), (3, True), (7, False), (5, False), (6, False),
                (4, False), (1, True), (2, False), (3, False))


def other_car_runs():
  rows = []
  for fingerprint in OTHER_CARS:
    for remembered in (False, True):
      gaps = CruiseGapLevels(FakeParams({FOUR_LEVEL_CAR_PARAM: fingerprint} if remembered else {}), fingerprint)
      rows.append(["levels", fingerprint, remembered, gaps.levels, [gaps.update(g) for g, _ in OTHER_SCRIPT], gaps.levels,
                   [gaps.next_personality(p) for p in range(4)]])
      for op_long in (True, False):
        for start in range(4):
          sd = object.__new__(SelfdriveD)
          sd.CP = car.CarParams.new_message(openpilotLongitudinalControl=op_long, carFingerprint=fingerprint)
          sd.params = FakeParams({FOUR_LEVEL_CAR_PARAM: fingerprint} if remembered else {})
          sd.gap_levels = CruiseGapLevels(sd.params, sd.CP.carFingerprint)
          sd.personality = clamp_personality(start, sd.gap_levels.levels)
          steps = []
          for gap, press in OTHER_SCRIPT:
            sd.events = Events()
            buttons = [{"type": "gapAdjustCruise", "pressed": False}] if press else []
            sd.update_personality(car.CarState.new_message(pcmCruiseGap=gap, buttonEvents=buttons))
            steps.append([int(sd.personality), EN.personalityChanged in sd.events.names, sd.gap_levels.levels])
          rows.append(["sd", fingerprint, remembered, op_long, start, steps, [list(p) for p in sd.params.puts]])
  return rows


def other_car_digest():
  return hashlib.sha256(json.dumps(other_car_runs()).encode()).hexdigest()[:16]


def test_other_cars_as_6829cb846():
  rows = other_car_runs()
  assert len(rows) == len(OTHER_CARS) * 2 * (1 + 2 * 4)
  # the scenes reach both paths: a four level follow with the param written, and the button steps
  assert any(r[0] == "sd" and [FOUR_LEVEL_CAR_PARAM, r[1]] in r[6] for r in rows if r[1])
  assert any(r[0] == "sd" and any(s[1] for s in r[5]) for r in rows)
  assert other_car_digest() == OTHER_CARS_6829CB846
