#!/usr/bin/env python3
"""KOVA kova_teslasettingsimpl_1212 2부 (janpoo 12/12 14:17:39 '승인할께 진행해', 글 1581178197377159190; 정할 것 2 A 12:28:02, 글
1581150613675442277; plan 글 1581152935012733114): the lane change 'Automatic' (2) on the Tesla Model Y HW4.5. With the blind-spot signal
alive (carState.blindspotFresh, opendbc car/tesla/carstate.py) its lane changes are judged in 2 only, as on the Hyundai cars with a
blind-spot monitor: the automatic start 0.7-1.5 s after the turn signal by personality, not while the blind spot was on in the last 3 s or
its signal is stale, not during the steering pause or the hold, not after braking or steering the other way, not with a driver monitoring
warning; before crossing a blind-spot warning, braking or steering the other way (TESLA_OPPOSITE_STEER_TORQUE Nm against it in
TESLA_OPPOSITE_STEER_FRAMES model frames in a row, not counted during the pause or the hold) cancels it and steers back to the original lane;
before crossing also means the car centre has not come within TESLA_NEAR_LINE of the target-side line. 'On steering input' (1) and Off
(0) on this car, the Hyundai cars, the cars without a blind-spot monitor and the other Teslas are frame by frame as the base ac762679c
(digests of the full modeld lane change output). The two one-touch settings stay unsupported on this car; the 'Automatic' value shows.
KOVA kova_teslasettingsimpl_1212 2부: 테슬라 HW4.5 '자동' — 성향 지연 자동 시작·3초 사각지대·신호 끊김·쉼/붙듦·브레이크·반대 핸들·운전자
감시 경고 땐 시작 차단, 선 넘기 전(0.5 m 문) 사각지대·브레이크·반대 핸들(1.0 Nm 모델 장 6, 쉼·붙듦 중 셈 0) = 취소+원래 차로로 ·
'조향 개입 시'·'끔'·현대·BSM 없는 차·다른 테슬라 = 바탕 sha256 · 원터치 둘 지원 안 함 · '자동' 값 보임."""
import hashlib
import json
from dataclasses import replace
from types import SimpleNamespace

import pytest

from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, get_params, merge
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import CLEAR, hw45_CP
from opendbc.car.tesla.values import CAR
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import bundled_setting, load_bundled_catalog
from openpilot.kovapilot.hud.lane_display import lane_change_available
from openpilot.kovapilot.lateral import auto_lane_change as alc_mod
from openpilot.kovapilot.lateral.auto_lane_change import (BLINDSPOT_CLEAR_TIME, MODE_AUTO, MODE_NUDGE, MODE_OFF, TESLA_NEAR_LINE,
                                                         TESLA_OPPOSITE_STEER_FRAMES, TESLA_OPPOSITE_STEER_TORQUE, AutoLaneChange,
                                                         AutoState, auto_lane_change_supported, running_one_touch_hold,
                                                         running_one_touch_tap_off, tesla_auto_lane_change_supported)
from openpilot.kovapilot.tests.test_auto_lane_change import LANE_WIDTH, LCD, LCS, DM, Drive, car_params, model, random_world
from openpilot.kovapilot.tests.test_settings_structure import FakeParams
from openpilot.kovapilot.tests.test_tesla_steer_hold_1211 import HoldLane
from openpilot.kovapilot.tests.test_tesla_steer_yield_1211 import RIGHT_HARD, RIGHT_NUDGE
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

P = log.LongitudinalPersonality
LANE, BLINKER, HOLD, LABS, TAP = ("steering.lane_change_mode", "steering.auto_blinker", "steering.lane_change_one_touch_hold",
                                  "labs.enabled", "steering.lane_change_one_touch_tap_off")
# the pause holds (above 0.5 Nm) with the hand light on the wheel to the right (0.8 Nm: no steeringPressed, the driver does not push)
LIGHT_HOLD = dict(CLEAR, EPAS3S_handsOnLevel=1, EPAS3S_torsionBarTorque=0.8)


def model_ahead(offset):
  m = model(offset)
  m.action = SimpleNamespace(desiredCurvature=0.0)
  return m


def run_full(rows, alc):
  """modeld's lane change output frame by frame (modeld.py:515-551 order): DesireHelper, kovaAutoLaneChange, the blocked alert, the
  lane change availability left and right, the assist, the return or settle curvature that overwrites the model's, the hold; sha256."""
  dh = DesireHelper()
  out = []
  last = None
  for cs, lat, prob, engaged, offset in rows:
    m = model_ahead(offset)
    sm = {"carState": cs, "carControl": SimpleNamespace(enabled=engaged, latActive=lat),
          "driverMonitoringState": SimpleNamespace(disableReason=DM.DisableReason.none, alertLevel=DM.AlertLevel.none)}
    alc.update(sm, m, dh.lane_change_state, prob)
    dh.update(cs, lat, prob, alc)
    state = alc.publish_state(dh.lane_change_state)
    blocked = alc.lane_change_blocked(dh.lane_change_state, dh.lane_change_direction)
    avail = [lane_change_available(alc, cs, d) for d in (LCD.left, LCD.right)]
    assist = float(alc.assist_curvature(m, cs.vEgo, dh.lane_change_state))
    ret = alc.return_curvature(m, cs.vEgo, last)
    if ret is None:
      ret = alc.settle_curvature(m, cs.vEgo, last)
    last = assist if ret is None else float(ret)
    out.append([int(dh.lane_change_state), int(dh.lane_change_direction), int(dh.desire), round(dh.lane_change_timer, 6), int(state),
                bool(blocked), bool(avail[0]), bool(avail[1]), round(assist, 9), None if ret is None else round(float(ret), 9),
                bool(alc.steer_hold)])
  return hashlib.sha256(json.dumps(out).encode()).hexdigest()[:16]


CARS = {"hyundai_bsm": lambda: car_params(True), "hyundai_nobsm": lambda: car_params(False),
        "tesla_stand_in": lambda: car_params(False, "tesla"), "tesla_hw45": hw45_CP,
        "tesla_gen1": lambda: get_params(CAR.TESLA_MODEL_3, gen1_fingerprint())}
# run_full over random_world seeds 0-2 on the base ac762679c (s/golden2.py, the same function; worker 12/12 15:02, p2/out/golden2_base.json;
# the changed copy gives the same 42 and differs only in tesla_hw45 mode 2, the new behaviour)
BASE = {
  "0/hyundai_bsm/0": "2165304d3e13e5d8", "0/hyundai_bsm/1": "3b20350db834388c", "0/hyundai_bsm/2": "4e31b547b6a9bfd3",
  "0/hyundai_nobsm/0": "2165304d3e13e5d8", "0/hyundai_nobsm/1": "ca0216fbcca116b3", "0/hyundai_nobsm/2": "ca0216fbcca116b3",
  "0/tesla_gen1/0": "2165304d3e13e5d8", "0/tesla_gen1/1": "ca0216fbcca116b3", "0/tesla_gen1/2": "ca0216fbcca116b3",
  # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:07:04 'A', 글 1581220832192110684): tesla_hw45/1 the new behaviour
  # KOVA 2부c: 테슬라 HW4.5 '조향 개입 시' 값만 새 동작(p2c/s/golden2.py 고친 판, 바탕 1c8f987f3 과 다른 것은 이 셋뿐)
  "0/tesla_hw45/0": "2165304d3e13e5d8", "0/tesla_hw45/1": "bd104e00c93e21a2",
  "0/tesla_stand_in/0": "2165304d3e13e5d8", "0/tesla_stand_in/1": "ca0216fbcca116b3", "0/tesla_stand_in/2": "ca0216fbcca116b3",
  "1/hyundai_bsm/0": "2165304d3e13e5d8", "1/hyundai_bsm/1": "db6cc77d41b1a6e1", "1/hyundai_bsm/2": "71b3c20e42477b83",
  "1/hyundai_nobsm/0": "2165304d3e13e5d8", "1/hyundai_nobsm/1": "cc0e809470638881", "1/hyundai_nobsm/2": "cc0e809470638881",
  "1/tesla_gen1/0": "2165304d3e13e5d8", "1/tesla_gen1/1": "cc0e809470638881", "1/tesla_gen1/2": "cc0e809470638881",
  # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:07:04 'A', 글 1581220832192110684): tesla_hw45/1 the new behaviour
  # KOVA 2부c: 테슬라 HW4.5 '조향 개입 시' 값만 새 동작
  "1/tesla_hw45/0": "2165304d3e13e5d8", "1/tesla_hw45/1": "4d5c407877a9b140",
  "1/tesla_stand_in/0": "2165304d3e13e5d8", "1/tesla_stand_in/1": "cc0e809470638881", "1/tesla_stand_in/2": "cc0e809470638881",
  "2/hyundai_bsm/0": "2165304d3e13e5d8", "2/hyundai_bsm/1": "819db0636f233cb3", "2/hyundai_bsm/2": "395d30901a5808e5",
  "2/hyundai_nobsm/0": "2165304d3e13e5d8", "2/hyundai_nobsm/1": "16e93b6c843bf039", "2/hyundai_nobsm/2": "16e93b6c843bf039",
  "2/tesla_gen1/0": "2165304d3e13e5d8", "2/tesla_gen1/1": "16e93b6c843bf039", "2/tesla_gen1/2": "16e93b6c843bf039",
  # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:07:04 'A', 글 1581220832192110684): tesla_hw45/1 the new behaviour
  # KOVA 2부c: 테슬라 HW4.5 '조향 개입 시' 값만 새 동작
  "2/tesla_hw45/0": "2165304d3e13e5d8", "2/tesla_hw45/1": "25c78d66e0131b56",
  "2/tesla_stand_in/0": "2165304d3e13e5d8", "2/tesla_stand_in/1": "16e93b6c843bf039", "2/tesla_stand_in/2": "16e93b6c843bf039",
}


class TDrive(Drive):
  """test_auto_lane_change.Drive with the Tesla HW4.5 CarParams (no radar), Tesla torque in Nm and the personality in selfdriveState."""

  def __init__(self, mode=MODE_AUTO, personality=None, settle=BLINDSPOT_CLEAR_TIME):
    self.personality = personality
    super().__init__(cp=hw45_CP(), mode=mode, radar=False, settle=settle)
    self.cs.kovaSteerPause = False

  def step(self, n=1):
    for _ in range(n):
      m = model_ahead(self.offset)
      sm = {"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm}
      if self.personality is not None:
        sm["selfdriveState"] = SimpleNamespace(personality=self.personality)
      self.alc.update(sm, m, self.dh.lane_change_state, self.lane_change_prob)
      self.dh.update(self.cs, self.cc.latActive, self.lane_change_prob, self.alc)
      self.alc.publish_state(self.dh.lane_change_state)
      self.states.append((self.dh.lane_change_state, self.dh.lane_change_direction, self.alc.state))
    return self.dh.lane_change_state

  def torque(self, nm, pressed=None):
    self.cs.steeringTorque = nm
    self.cs.steeringPressed = abs(nm) > 1.0 if pressed is None else pressed

  def start(self, side="left"):
    self.blinker(side)
    self.seconds(1.1)
    assert self.dh.lane_change_state == LCS.laneChangeStarting and self.alc.active_auto
    self.lane_change_prob = 0.9

  def started_frame(self):
    return next(i for i, s in enumerate(self.states) if s[0] == LCS.laneChangeStarting)


# ---- ② which cars ---------------------------------------------------------------------------------------------------
def test_support():
  hw45 = hw45_CP()
  assert tesla_auto_lane_change_supported(hw45) and tesla_auto_lane_change_supported(hw45_CP(alpha_long=True))
  assert not auto_lane_change_supported(hw45)  # the Hyundai judgement as before
  for cp in (get_params(CAR.TESLA_MODEL_3, gen1_fingerprint()), get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint()),
             car_params(False, "tesla"), car_params(True), car_params(False), car_params(True, "toyota")):
    assert not tesla_auto_lane_change_supported(cp)
  assert auto_lane_change_supported(car_params(True)) and not auto_lane_change_supported(car_params(False))
  dashcam = hw45_CP()
  dashcam.dashcamOnly = True
  assert not tesla_auto_lane_change_supported(dashcam)
  # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:07:04 'A', 글 1581220832192110684): 'On steering input' (1) judged too, no automatic start in it
  # KOVA 2부c: '조향 개입 시'(1)도 judged·자동 시작(enabled)은 '자동'만(이름 그대로)
  for mode, judged, enabled in ((MODE_AUTO, True, True), (MODE_NUDGE, True, False), (MODE_OFF, False, False)):
    alc = AutoLaneChange(hw45, mode=mode)
    assert (alc.tesla_bsm, alc.supported, alc.judged(), alc.enabled, alc.blindspot.supported) == (True, False, judged, enabled, True)
  assert (TESLA_OPPOSITE_STEER_TORQUE, TESLA_OPPOSITE_STEER_FRAMES, TESLA_NEAR_LINE) == (1.0, 6, 0.5)
  assert TESLA_OPPOSITE_STEER_FRAMES * DT_MDL == pytest.approx(0.3)


# ---- ③ what KovaLink shows --------------------------------------------------------------------------------------------
def judge(cp, blind_spot=None):
  facts = sc.car_facts(cp)
  if blind_spot is not None:
    facts = replace(facts, blind_spot=blind_spot)
  catalog = load_bundled_catalog()
  values = {s["key"]: (max(s["options"]) if s.get("options") else s.get("defaultValue")) for s in catalog["settings"]}
  values.update({LANE: 2, BLINKER: 2, LABS: 1})
  out = {}
  for saved in (False, True):
    states = sc.condition_states(facts, release_branch=False, longitudinal_saved=saved, disengage_on_accelerator=False)
    out[saved] = (states, sc.evaluate(catalog["settings"], values, states, catalog["conditions"]))
  return out


def test_automatic_shows_and_the_one_touch_two_stay_unsupported():
  for alpha in (False, True):
    new, base = judge(hw45_CP(alpha)), judge(hw45_CP(alpha), blind_spot=False)  # base: the blind-spot monitor as before (unsupported)
    for saved in (False, True):
      states, result = new[saved]
      b_states, b_result = base[saved]
      assert states["blindSpotMonitor"] == sc.MET and b_states["blindSpotMonitor"] == sc.UNSUPPORTED
      assert {k: v for k, v in states.items() if k != "blindSpotMonitor"} == {k: v for k, v in b_states.items() if k != "blindSpotMonitor"}
      assert result[LANE]["hiddenOptions"] == [] and [o["value"] for o in b_result[LANE]["hiddenOptions"]] == [2]
      assert result[LANE]["effective"] == 2 and b_result[LANE]["effective"] == 1
      for key in (HOLD, TAP):
        assert result[key]["visibility"] == b_result[key]["visibility"] == "unsupported" and result[key]["effective"] == 0
        assert {d.get("condition") for d in result[key]["hiddenBy"]} >= {"blinkerOutput", "adrvBlinkerHold"}
        assert "blindSpotMonitor" not in {d.get("condition") for d in result[key]["hiddenBy"]}
      for key in result:
        if key not in (LANE, HOLD, TAP):
          assert result[key] == b_result[key], key  # every other setting as before
      assert {k: v for k, v in result[LANE].items() if k not in ("hiddenOptions", "effective")} == \
        {k: v for k, v in b_result[LANE].items() if k not in ("hiddenOptions", "effective")}


def test_the_one_touch_two_never_run_on_this_car():
  values = {LANE: 2, BLINKER: 2, HOLD: 1, LABS: 1, TAP: 1}
  hw45 = hw45_CP()
  assert sc.car_effective(bundled_setting(HOLD), values, hw45) == 0
  assert sc.car_effective(bundled_setting(TAP), values, hw45) == 0
  assert not running_one_touch_hold(FakeParams(values), hw45) and not running_one_touch_tap_off(FakeParams(values), hw45)
  alc = AutoLaneChange(hw45, FakeParams(values))
  assert alc.mode == MODE_AUTO and alc.enabled and not alc.hold_on and not alc.tap_off_on and not alc.blinker_output


# ---- ④ the automatic start ----------------------------------------------------------------------------------------------
@pytest.mark.parametrize("personality,delay", [(P.aggressive, 0.7), (P.standard, 1.0), (P.relaxed, 1.3), (P.moreRelaxed, 1.5)])
def test_automatic_start_after_the_personality_delay(personality, delay):
  d = TDrive(personality=personality)
  d.lane_change_prob = 0.9  # the model keeps a started lane change going
  d.blinker("left")
  d.seconds(2.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and d.alc.active_auto
  assert d.dh.desire == log.Desire.laneChangeLeft
  assert (d.started_frame() + 1) * DT_MDL == pytest.approx(delay, abs=DT_MDL)
  assert d.alc.speed_min(9.0) == pytest.approx(30 / 3.6)  # 30 km/h engaged in 2, as Hyundai


def test_one_automatic_lane_change_per_turn_signal_and_speed_and_cruise():
  d = TDrive()
  d.start()
  d.lane_change_prob = 0.0
  d.seconds(3.0)
  assert d.dh.lane_change_state == LCS.off and d.alc.block_reason(LCD.left) == "used"
  slow = TDrive()
  slow.cs.vEgo = 29 / 3.6
  slow.blinker("left")
  slow.seconds(2.0)
  assert slow.dh.lane_change_state == LCS.off  # below 30 km/h no lane change state at all
  aol = TDrive()
  aol.cc.enabled = False  # always-on steering without cruise
  aol.blinker("left")
  aol.seconds(2.0)
  assert aol.dh.lane_change_state == LCS.preLaneChange and aol.alc.block_reason(LCD.left) == "not_engaged"


# ---- ⑤ the blind spot ---------------------------------------------------------------------------------------------------
def test_blind_spot_in_the_last_3_s_keeps_it_waiting():
  d = TDrive()
  d.cs.leftBlindspot = True
  d.blinker("left")
  d.seconds(2.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.block_reason(LCD.left) == "blindspot"  # the stock blocked alert
  d.cs.leftBlindspot = False
  d.seconds(2.9)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.state == AutoState.waiting
  assert d.alc.block_reason(LCD.left) == "blindspot_wait"
  d.seconds(0.2)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  other = TDrive()
  other.cs.rightBlindspot = True  # the other side does not hold it
  other.blinker("left")
  other.seconds(1.1)
  assert other.dh.lane_change_state == LCS.laneChangeStarting


def test_stale_signal_keeps_it_waiting():
  d = TDrive()
  d.cs.blindspotFresh = False
  d.blinker("left")
  d.seconds(3.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.block_reason(LCD.left) == "no_blindspot"
  assert d.alc.state == AutoState.waiting
  d.cs.steeringPressed, d.cs.steeringTorque = True, 1.5  # the nudge waits as well in 2
  d.seconds(0.5)
  assert d.dh.lane_change_state == LCS.preLaneChange
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0
  d.cs.blindspotFresh = True
  d.seconds(2.9)
  assert d.dh.lane_change_state == LCS.preLaneChange  # 3 s of a live clear signal again
  d.seconds(0.2)
  assert d.dh.lane_change_state == LCS.laneChangeStarting


def test_no_radar_and_no_side_cells_hold_nothing():
  d = TDrive()
  assert not d.alc.radar.has_radar and not d.alc.front_cells.has_radar
  d.blinker("left")
  d.seconds(1.1)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  reports = {r.source: r for r in d.alc.reports(LCD.left)}
  assert not reports["radar_tracks"].available and not reports["rear_cells"].available and not reports["front_cells"].available
  assert reports["blindspot"].available and reports["model_lane"].available


# ---- ⑥ the pause and the hold ---------------------------------------------------------------------------------------------
def test_no_start_during_the_pause_then_by_the_rules():
  d = TDrive()
  d.cs.kovaSteerPause = True
  d.blinker("left")
  d.seconds(3.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.block_reason(LCD.left) == "steer_pause"
  assert not lane_change_available(d.alc, d.cs, LCD.left)
  d.cs.kovaSteerPause = False
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting  # the turn signal has been on past the delay, the side clear


def hold_lane_auto():
  t = HoldLane(mode=MODE_AUTO)
  t.seconds(3.0)  # the harness 0x399 frames: the blind spot clear and live for 3 s
  return t


def test_tesla_chain_automatic_start_and_the_hold_keeps_starts_back():
  t = hold_lane_auto()
  t.blinker("right")
  rows = t.seconds(1.1)
  assert rows[-1][:2] == (LCS.laneChangeStarting, LCD.right) and t.alc.active_auto and not any(r.pause for r in rows)
  t.lane_change_prob = 0.9
  row = t.end_against()  # (2) of the pause rule: the hold as before
  assert row.hold and t.alc.steer_hold
  # stopped() of an automatic lane change before crossing steers back once steering runs again (the Hyundai path, unchanged)
  assert t.alc.returning and t.alc.return_dir == LCD.right
  t.seconds(1.5)
  t.blinker(None)
  t.frames(4)
  t.blinker("right")
  rows = t.seconds(3.0)
  assert all(r.state == LCS.preLaneChange and r.hold and r.pause for r in rows)  # no start during the hold
  t.lane_change_prob = 0.01
  t.frames(2)
  assert not t.alc.steer_hold and t.alc.steer_hold_end == "model_end"


def test_tesla_chain_nudge_in_2_is_judged_and_its_hold_has_no_return():
  t = hold_lane_auto()
  t.blinker("right")
  t.frames(4)
  rows = t.frames(4, RIGHT_NUDGE)
  assert rows[-1][:2] == (LCS.laneChangeStarting, LCD.right) and not t.alc.active_auto and t.alc.active_dir == LCD.right
  t.lane_change_prob = 0.9
  t.end_against()
  assert t.alc.steer_hold and not t.alc.returning  # stopped() returns only automatic ones (as Hyundai)


@pytest.mark.parametrize("cancel", ["blindspot", "brake"])
def test_tesla_chain_cancel_during_the_pause_returns_once_steering_is_back(cancel):
  # (1) of the pause rule keeps the lane change going; a blind spot or braking before crossing cancels it as Hyundai: the return
  # waits while the car does not steer (the pause, 0x488 NONE) and steers once the pause ends
  t = hold_lane_auto()
  t.blinker("right")
  t.seconds(1.1)
  assert t.dh.lane_change_state == LCS.laneChangeStarting and t.alc.active_auto
  t.lane_change_prob = 0.9
  rows = t.frames(4, RIGHT_HARD) + t.frames(4, LIGHT_HOLD)  # the same side, harder: the pause, the lane change goes on
  assert all(r.pause and r.state == LCS.laneChangeStarting for r in rows)
  base_values = t.car.values
  extra = {"DAS_statusGen2": {"DAS_blindSpotRearRight": 1}} if cancel == "blindspot" else {"ESP_status": {"ESP_driverBrakeApply": 2}}
  t.car.values = lambda epas: merge(base_values(epas), extra)
  rows = t.frames(2, LIGHT_HOLD)
  assert rows[-1].state == LCS.off and t.alc.returning and t.alc.return_dir == LCD.right
  assert all(r.pause and r.types <= {0} for r in rows)  # the car does not steer yet
  t.car.values = base_values
  rows = t.frames(4, LIGHT_HOLD)
  assert all(r.pause and r.types <= {0} for r in rows) and t.alc.returning
  rows = t.seconds(1.5)  # let go: the pause ends 1.0 s later, then the return steers
  assert rows[-1].types == {1} and not rows[-1].pause and t.alc.returning


# ---- ⑦ before the start --------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("what", ["brake", "opposite", "dm"])
def test_brake_opposite_or_monitoring_before_the_start(what):
  d = TDrive()
  d.blinker("left")
  d.seconds(0.5)
  if what == "brake":
    d.cs.brakePressed = True
  elif what == "opposite":
    d.torque(-1.2)  # right, against the left turn signal (steeringPressed above 1 Nm)
  else:
    d.dm.alertLevel = DM.AlertLevel.one
  d.step()
  d.cs.brakePressed = False
  d.torque(0.0)
  d.seconds(3.0)
  assert d.dh.lane_change_state == LCS.preLaneChange
  assert d.alc.block_reason(LCD.left) == ("driver_monitoring" if what == "dm" else "cancelled")


# ---- ⑧ ⑨ ⑩ after the start ----------------------------------------------------------------------------------------------
@pytest.mark.parametrize("cancel", ["blindspot", "brake"])
def test_cancel_before_the_gate_steers_back(cancel):
  d = TDrive()
  d.start()
  d.offset = -0.6  # 1.2 m from the line
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.tesla_near
  if cancel == "blindspot":
    d.cs.leftBlindspot = True
  else:
    d.cs.brakePressed = True
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning and d.alc.state == AutoState.returning
  assert d.alc.return_curvature(model_ahead(d.offset), d.cs.vEgo) > 0  # back to the right


def test_nudge_in_2_cancels_on_the_blind_spot_not_on_braking():
  d = TDrive()
  d.blinker("left")
  d.seconds(0.3)
  d.torque(1.5)
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.active_auto
  d.torque(0.0)
  d.lane_change_prob = 0.9
  d.offset = -0.6
  d.cs.brakePressed = True
  d.seconds(0.3)
  assert d.dh.lane_change_state == LCS.laneChangeStarting  # the driver drives it (as Hyundai)
  d.cs.brakePressed = False
  d.cs.leftBlindspot = True
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning


def test_opposite_torque_6_frames_cancels_5_do_not():
  d = TDrive()
  d.start()
  d.offset = -0.6
  d.torque(-TESLA_OPPOSITE_STEER_TORQUE)  # 1.0 Nm right, against the left lane change
  for _ in range(TESLA_OPPOSITE_STEER_FRAMES - 1):
    d.step()
    assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning


@pytest.mark.parametrize("nm", [0.9, 0.99])
def test_opposite_torque_under_1_nm_does_not_cancel(nm):
  d = TDrive()
  d.start()
  d.offset = -0.6
  d.torque(-nm, pressed=False)
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and d.alc.opposite_frames == 0


def test_opposite_torque_counts_again_after_a_gap_and_the_same_side_is_no_cancel():
  d = TDrive()
  d.start()
  d.offset = -0.6
  for nm, n in ((-1.2, 3), (0.0, 1), (-1.2, 5)):
    d.torque(nm)
    d.step(n)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and d.alc.opposite_frames == 5
  d.torque(2.0)  # the same side: the driver pushes on
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and d.alc.opposite_frames == 0
  d.torque(-1.2)
  d.step(TESLA_OPPOSITE_STEER_FRAMES)
  assert d.dh.lane_change_state == LCS.off and d.alc.returning


def test_opposite_torque_is_not_counted_during_the_pause_or_the_hold():
  d = TDrive()
  d.start()
  d.offset = -0.6
  d.cs.kovaSteerPause = True  # the pause starts without torque against (else 3차 (2) ends it at once)
  d.step()
  d.torque(-1.5, pressed=False)  # during the pause: the 3차 rule (2) needs steeringPressed against, kept apart here
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and d.alc.opposite_frames == 0 and not d.alc.returning
  d.cs.kovaSteerPause = False
  d.step(TESLA_OPPOSITE_STEER_FRAMES)  # counts from the end of the pause
  assert d.dh.lane_change_state == LCS.off and d.alc.returning
  h = TDrive()
  h.start()
  h.alc.steer_hold = True  # the hold (set by 3차 (2) on the car) keeps the count at 0 as well
  h.torque(-1.5, pressed=False)
  h.seconds(1.0)
  assert h.alc.opposite_frames == 0 and h.dh.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize("cancel", ["blindspot", "brake", "opposite"])
def test_within_half_a_metre_of_the_line_nothing_cancels(cancel):
  d = TDrive()
  d.start()
  d.offset = -(LANE_WIDTH / 2 - TESLA_NEAR_LINE) + 0.01  # 0.51 m from the line: open
  d.step()
  assert not d.alc.tesla_near
  d.offset = -(LANE_WIDTH / 2 - TESLA_NEAR_LINE) - 0.05  # 0.45 m: the gate closes (until the lane change ends)
  d.step()
  assert d.alc.tesla_near and not d.alc.crossed
  d.offset = -1.0  # the model's lines smear back (0.8 m from the line): still closed
  d.step()
  if cancel == "blindspot":
    d.cs.leftBlindspot = True
  elif cancel == "brake":
    d.cs.brakePressed = True
  else:
    d.torque(-1.5)
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
  d.lane_change_prob = 0.0
  d.seconds(0.5)
  assert d.dh.lane_change_state == LCS.off and not d.alc.tesla_near


def test_just_outside_the_gate_still_cancels():
  d = TDrive()
  d.start()
  d.offset = -(LANE_WIDTH / 2 - TESLA_NEAR_LINE) + 0.01
  d.step()
  d.cs.leftBlindspot = True
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning


def test_after_crossing_nothing_cancels():
  d = TDrive()
  d.start()
  d.offset = -0.6
  d.step()
  d.offset = LANE_WIDTH - 1.9  # the model relabels the lines: crossed
  d.step()
  assert d.alc.crossed
  d.cs.leftBlindspot = True
  d.cs.brakePressed = True
  d.seconds(0.5)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


# ---- ⑪ ⑫ 'On steering input' and Off on this car ------------------------------------------------------------------------
def test_nudge_mode_on_this_car_is_as_before():
  # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:07:04 'A', 글 1581220832192110684): the asserts of the new behaviour,
  # the scene and the name as before - judged in 1, the nudge waits 3 s after the blind spot (waiting), it never started here
  # KOVA 2부c: 장면·이름 그대로, assert 만 새 동작 — 1 도 judged, 사각지대 꺼진 뒤 3초 기다림(기다림 표시), 여기선 시작 0 이라 지켜볼 것 0
  d = TDrive(mode=MODE_NUDGE)
  assert d.alc.judged() and not d.alc.enabled
  d.blinker("left")
  d.seconds(3.0)
  assert d.dh.lane_change_state == LCS.preLaneChange  # no automatic start
  d.cs.leftBlindspot = True
  d.torque(1.5)
  d.step()
  assert d.dh.lane_change_state == LCS.preLaneChange  # the stock DesireHelper blind-spot check at the nudge, as before
  d.cs.leftBlindspot = False
  d.step()
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.state == AutoState.waiting  # 2부c: the 3 s after the blind spot
  assert d.alc.active_dir == LCD.none
  d.torque(-1.5)
  d.lane_change_prob = 0.9
  d.cs.leftBlindspot = True
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and not d.alc.returning  # 2부c: still waiting, nothing started to watch


def test_off_on_this_car():
  d = TDrive(mode=MODE_OFF)
  d.blinker("left")
  d.seconds(2.0)
  d.torque(1.5)
  d.seconds(1.0)
  assert all(s[0] == LCS.off for s in d.states)


# ---- ⑪ ⑫ ⑬ every frame as the base ---------------------------------------------------------------------------------------
CASES = [(car, mode) for car in CARS for mode in (MODE_OFF, MODE_NUDGE, MODE_AUTO) if not (car == "tesla_hw45" and mode == MODE_AUTO)]


@pytest.mark.parametrize("seed", range(3))
@pytest.mark.parametrize("car,mode", CASES)
def test_every_frame_as_the_base(seed, car, mode):
  assert run_full(random_world(seed), AutoLaneChange(CARS[car](), mode=mode)) == BASE[f"{seed}/{car}/{mode}"]


@pytest.mark.parametrize("seed", range(3))
def test_tesla_automatic_in_a_random_world_starts_only_by_the_rules(seed):
  rows = random_world(seed)
  alc, dh = AutoLaneChange(hw45_CP(), mode=MODE_AUTO), DesireHelper()
  clear = [0, 0]
  starts = 0
  for cs, lat, prob, engaged, offset in rows:
    for i, occupied in enumerate((cs.leftBlindspot, cs.rightBlindspot)):
      clear[i] = clear[i] + 1 if cs.blindspotFresh and not occupied else 0
    before = dh.lane_change_state
    sm = {"carState": cs, "carControl": SimpleNamespace(enabled=engaged, latActive=lat),
          "driverMonitoringState": SimpleNamespace(disableReason=DM.DisableReason.none, alertLevel=DM.AlertLevel.none)}
    alc.update(sm, model_ahead(offset), dh.lane_change_state, prob)
    dh.update(cs, lat, prob, alc)
    if dh.lane_change_state == LCS.laneChangeStarting and before == LCS.preLaneChange:
      starts += 1
      side = 0 if dh.lane_change_direction == LCD.left else 1
      assert clear[side] * DT_MDL >= BLINDSPOT_CLEAR_TIME and lat and cs.cruiseState.available  # every start, the nudge too
      if alc.active_auto:
        assert engaged and cs.vEgo >= alc_mod.AUTO_LANE_CHANGE_MIN_SPEED
  assert starts
