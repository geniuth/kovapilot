#!/usr/bin/env python3
"""KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:07:04 'A 현대기아랑 같은 방법이면되', 글 1581220832192110684; the 12/11 tests 'A'
17:18:33, 글 1581223724072439919): 'On steering input' (1) on the Tesla Model Y HW4.5 judged as on the Hyundai cars with a blind-spot
monitor. The turn signal alone starts nothing (the automatic start stays 'Automatic' (2)); the nudge starts a lane change only once the
blind spot on that side has been clear for BLINDSPOT_CLEAR_TIME with its signal alive and the model sees a lane there (until then the turn
signal stays on and the state shows waiting); the lane change the nudge started is watched until it crosses: steering the other way
(TESLA_OPPOSITE_STEER_TORQUE Nm for TESLA_OPPOSITE_STEER_FRAMES model frames, not during the pause or the hold) or the blind spot on that side
(unless the driver keeps steering into it) cancels it and steers back to the original lane; braking, the cruise off, steering off and
LANE_CHANGE_TIME_MAX start no return; within TESLA_NEAR_LINE of the line or after crossing nothing cancels and the curve assist ramps out.
The pause rules (1)-(3) and the hold are as before with the nudge after a clear blind spot. The Hyundai cars with a blind-spot monitor in
0, 1 and 2, the Tesla HW4.5 in 0 and 2 and the other Teslas in 1 (the stock nudge) are frame by frame as the base 1c8f987f3 (sha256 of the
modeld lane change output in a random and a curve world: p2c/s/golden2.py and golden3.py run the same functions on both copies), and what
KovaLink shows (the setting conditions) is as there (p2c/s/golden_judge.py).
KOVA 2부c: 테슬라 HW4.5 '조향 개입 시'도 현대처럼 — 깜빡이만으론 안 감 · 밀기는 그쪽 사각지대 3초·신호 살아 있음·모델 옆 차로 뒤에만
(그 전엔 깜빡이 켠 채 기다림 표시) · 시작 뒤 선 넘기 전 반대 핸들(1.0 Nm 모델 장 6, 쉼·붙듦 중 셈 0)·그쪽 사각지대(운전자가 그쪽으로 밀면
그대로) = 취소+원래 차로로 · 브레이크·크루즈 해제·조향 꺼짐·10초 = 되돌아가기 0 · 0.5 m 문·넘은 뒤 취소 0·커브 보탬 빠짐 · 쉼·붙듦 그대로 ·
현대 0·1·2·테슬라 HW4.5 0·2·다른 테슬라 1 = 바탕 1c8f987f3 sha256 · 설정 표시 바뀜 0."""
import hashlib
import json
from types import SimpleNamespace

import pytest

from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, get_params
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import hw45_CP
from opendbc.car.tesla.values import CAR
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral.auto_lane_change import (ASSIST_RATE_DEG_S, BLINDSPOT_CLEAR_TIME, MODE_AUTO, MODE_NUDGE, MODE_OFF,
                                                         TESLA_NEAR_LINE, TESLA_OPPOSITE_STEER_FRAMES, TESLA_OPPOSITE_STEER_TORQUE,
                                                         AutoLaneChange, AutoState, curvature_per_degree)
from openpilot.kovapilot.tests.test_auto_lane_change import LANE_WIDTH, LCD, LCS, car_params, model, random_world
from openpilot.kovapilot.tests.test_tesla_alc_near_gate_1212 import NEAR, V, CurveDrive, curve_world, run_curve
from openpilot.kovapilot.tests.test_tesla_auto_lane_change_1212 import TDrive, judge, model_ahead, run_full
from openpilot.kovapilot.tests.test_tesla_steer_hold_1211 import HoldLane
from openpilot.kovapilot.tests.test_tesla_steer_yield_1211 import RIGHT_HARD, RIGHT_NUDGE
from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_TIME_MAX

CLEAR_FRAMES = round(BLINDSPOT_CLEAR_TIME / DT_MDL)  # 60 model frames


class NDrive(TDrive):
  """test_tesla_auto_lane_change_1212.TDrive (the Tesla HW4.5 CarParams, the blind spot clear and live for 3 s when a test starts) in
  'On steering input' (1), the model lane on the left switchable (left_lane) and the nudge."""

  def __init__(self, mode=MODE_NUDGE):
    super().__init__(mode=mode)

  def step(self, n=1):
    for _ in range(n):
      m = model(self.offset, left_lane=self.left_lane)
      m.action = SimpleNamespace(desiredCurvature=0.0)
      sm = {"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm}
      self.alc.update(sm, m, self.dh.lane_change_state, self.lane_change_prob)
      self.dh.update(self.cs, self.cc.latActive, self.lane_change_prob, self.alc)
      self.alc.publish_state(self.dh.lane_change_state)
      self.states.append((self.dh.lane_change_state, self.dh.lane_change_direction, self.alc.state))
    return self.dh.lane_change_state

  def nudge(self, side="left"):
    """The driver steers toward the turn signal side for one model frame (1.5 Nm, steeringPressed); left torque is positive."""
    self.torque(1.5 if side == "left" else -1.5)
    self.step()
    self.torque(0.0)

  def start(self, side="left"):
    self.blinker(side)
    self.seconds(0.3)
    assert self.dh.lane_change_state == LCS.preLaneChange
    self.nudge(side)
    direction = LCD.left if side == "left" else LCD.right
    assert self.dh.lane_change_state == LCS.laneChangeStarting and self.alc.active_dir == direction and not self.alc.active_auto
    self.lane_change_prob = 0.9
    self.seconds(0.3)  # the driver let go more than DRIVER_PUSH_HOLD_TIME ago


# ---- which mode, which car ------------------------------------------------------------------------------------------------
def test_nudge_mode_is_judged_without_the_automatic_start():
  for mode, judged, enabled in ((MODE_OFF, False, False), (MODE_NUDGE, True, False), (MODE_AUTO, True, True)):
    alc = AutoLaneChange(hw45_CP(), mode=mode)
    assert (alc.tesla_bsm, alc.supported, alc.judged(), alc.enabled, alc.blindspot.supported) == (True, False, judged, enabled, True)
  for cp in (car_params(False, "tesla"), get_params(CAR.TESLA_MODEL_3, gen1_fingerprint()), car_params(False)):
    assert not AutoLaneChange(cp, mode=MODE_NUDGE).judged()  # the other Teslas and the cars without a blind-spot monitor: the stock nudge
  assert AutoLaneChange(car_params(True), mode=MODE_NUDGE).judged()  # the Hyundai cars as before


# ---- the start ------------------------------------------------------------------------------------------------------------
def test_the_turn_signal_alone_starts_nothing():
  d = NDrive()
  d.blinker("left")
  d.seconds(5.0)
  assert all(s[0] == LCS.preLaneChange and s[2] == AutoState.none for s in d.states)  # no automatic start, nothing pending
  d.nudge("left")
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.active_auto  # the nudge starts it (the side lane clear)


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_nudge_waits_until_the_blind_spot_has_been_clear_for_3_s(side):
  d = NDrive()
  d.blinker(side)
  d.seconds(0.5)
  push = 1.5 if side == "left" else -1.5
  setattr(d.cs, f"{side}Blindspot", True)
  d.torque(push)
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.preLaneChange  # pushing into the blind spot: no start
  setattr(d.cs, f"{side}Blindspot", False)
  d.torque(0.0)
  d.step(CLEAR_FRAMES - 3)
  d.torque(push)
  for _ in range(2):  # the blind spot off 2.90 s and 2.95 s: the nudge waits, the turn signal stays on and the state shows it
    d.step()
    assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.state == AutoState.waiting
    assert d.alc.side_reason(d.alc.blinker_dir) == "blindspot_wait"
  d.step()  # 3.0 s
  direction = LCD.left if side == "left" else LCD.right
  assert (d.dh.lane_change_state, d.dh.lane_change_direction) == (LCS.laneChangeStarting, direction)
  assert d.alc.active_dir == direction and not d.alc.active_auto  # watched as a nudge


def test_a_stale_signal_keeps_the_nudge_waiting():
  d = NDrive()
  d.blinker("left")
  d.cs.blindspotFresh = False  # the 0x399 frame lost
  d.torque(1.5)
  d.seconds(2.0)
  assert all(s[0] == LCS.preLaneChange and s[2] == AutoState.waiting for s in d.states)
  assert d.alc.side_reason(LCD.left) == "no_blindspot"
  d.cs.blindspotFresh = True  # alive again: clear for 3 s from now
  d.step(CLEAR_FRAMES - 1)
  assert d.dh.lane_change_state == LCS.preLaneChange
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.active_auto


def test_no_lane_in_the_model_keeps_the_nudge_waiting():
  d = NDrive()
  d.left_lane = False  # the model sees no lane on the left
  d.blinker("left")
  d.torque(1.5)
  d.seconds(2.0)
  assert all(s[0] == LCS.preLaneChange and s[2] == AutoState.waiting for s in d.states)
  assert d.alc.side_reason(LCD.left) == "model_lane_wait" and d.alc.side_reason(LCD.right) == ""


# ---- after the start --------------------------------------------------------------------------------------------------------
def test_the_blind_spot_before_the_gate_cancels_and_steers_back():
  d = NDrive()
  d.start("left")
  d.offset = -0.6  # 1.2 m from the line: the gate open
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.tesla_near
  d.cs.leftBlindspot = True
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning and d.alc.state == AutoState.returning and d.alc.return_dir == LCD.left
  assert d.alc.return_curvature(model_ahead(d.offset), d.cs.vEgo) > 0  # back to the right


def test_the_driver_steering_into_the_blind_spot_wins():
  d = NDrive()
  d.start("left")
  d.offset = -0.6
  d.torque(1.5)  # the driver keeps steering left
  d.cs.leftBlindspot = True
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning  # openpilot does not steer against the driver
  d.torque(0.0)
  d.seconds(0.3)  # let go: the blind spot cancels it before the gate
  assert d.dh.lane_change_state == LCS.off and d.alc.returning


@pytest.mark.parametrize("gap,closed", [(TESLA_NEAR_LINE + 0.01, False), (TESLA_NEAR_LINE - 0.01, True)])
def test_the_gate_edge(gap, closed):
  d = NDrive()
  d.start("left")
  d.offset = -(LANE_WIDTH / 2 - gap)  # the car centre `gap` m from the left line
  d.step()
  assert d.alc.tesla_near == closed and not d.alc.crossed
  d.cs.leftBlindspot = True
  d.step()
  if closed:
    assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
  else:
    assert d.dh.lane_change_state == LCS.off and d.alc.returning


def test_after_crossing_nothing_cancels():
  d = NDrive()
  d.start("left")
  d.offset = -0.6
  d.step()
  d.offset = LANE_WIDTH - 1.9  # the model relabels the lines: crossed
  d.step()
  assert d.alc.crossed
  d.cs.leftBlindspot = True
  d.torque(-1.5)
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


def test_opposite_torque_6_frames_cancel_5_do_not():
  d = NDrive()
  d.start("left")
  d.offset = -0.6
  d.torque(-TESLA_OPPOSITE_STEER_TORQUE)  # 1.0 Nm right, against the left lane change
  for _ in range(TESLA_OPPOSITE_STEER_FRAMES - 1):
    d.step()
    assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning and d.alc.return_dir == LCD.left


def test_opposite_torque_is_not_counted_during_the_pause_or_the_hold():
  d = NDrive()
  d.start("left")
  d.offset = -0.6
  d.cs.kovaSteerPause = True  # the pause starts without torque against (else (2) of the pause rule ends it at once)
  d.step()
  d.torque(-1.5, pressed=False)
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and d.alc.opposite_frames == 0 and not d.alc.returning
  d.cs.kovaSteerPause = False
  d.step(TESLA_OPPOSITE_STEER_FRAMES)  # counts from the end of the pause
  assert d.dh.lane_change_state == LCS.off and d.alc.returning
  h = NDrive()
  h.start("left")
  h.alc.steer_hold = True  # the hold keeps the count at 0 as well
  h.torque(-1.5, pressed=False)
  h.seconds(1.0)
  assert h.alc.opposite_frames == 0 and h.dh.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize("how", ["brake", "cruise_off", "steering_off", "time_max"])
def test_braking_the_cruise_off_steering_off_and_the_time_limit_start_no_return(how):
  d = NDrive()
  d.start("left")
  d.offset = -0.6  # the gate open
  if how == "brake":
    d.cs.brakePressed = True
  elif how == "cruise_off":
    d.cc.enabled = False  # disengaged with always-on steering (latActive stays)
  elif how == "steering_off":
    d.cc.enabled = d.cc.latActive = False
  d.seconds(LANE_CHANGE_TIME_MAX + 1.0 if how == "time_max" else 1.0)
  if how in ("brake", "cruise_off"):
    assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning  # the driver drives it, as the Hyundai nudge
  else:
    assert d.dh.lane_change_state == LCS.off and not d.alc.returning and d.alc.state != AutoState.returning


def test_the_assist_after_the_nudge_ramps_out_at_the_gate():
  d = CurveDrive(mode=MODE_NUDGE)
  d.blinker("right")
  d.seconds(0.3)
  d.torque(-1.5)  # the nudge to the right
  d.step()
  d.torque(0.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.active_auto and d.alc.active_dir == LCD.right
  d.lane_change_prob = 0.9
  d.to_gap(1.5)  # the gate open
  d.seconds(2.0)
  top = d.assists[-1]
  assert not d.alc.tesla_near and top > 0.0 and top == pytest.approx(d.target())  # toward the right (target) lane, as the Hyundai nudge
  step = ASSIST_RATE_DEG_S * DT_MDL * curvature_per_degree(d.alc.vm, V)
  d.to_gap(NEAR)
  n = len(d.assists)
  d.seconds(2.0)
  out = d.assists[n:]
  assert d.alc.tesla_near and not d.alc.crossed and d.dh.lane_change_state == LCS.laneChangeStarting and d.target() > 0.0
  assert out[0] == pytest.approx(top - step) and out[-1] == 0.0


# ---- the pause rules and the hold in 1 ----------------------------------------------------------------------------------------
def test_the_pause_rules_and_the_hold_after_a_clear_blind_spot():
  t = HoldLane()  # 'On steering input', the opendbc Tesla carstate and car controller
  t.seconds(BLINDSPOT_CLEAR_TIME)
  t.blinker("right")
  t.frames(4)
  rows = t.frames(4, RIGHT_NUDGE)
  assert rows[-1][:2] == (LCS.laneChangeStarting, LCD.right) and not t.alc.active_auto
  t.lane_change_prob = 0.9
  rows = t.seconds(1.0, RIGHT_HARD)
  assert all(r.pause and r.state == LCS.laneChangeStarting for r in rows)  # (1) the same side harder: it goes on
  t.seconds(1.5)  # let go: the pause ends 1.0 s later
  row = t.end_against()  # (2) against it: off, the hold
  assert row.hold and t.alc.steer_hold and not t.alc.returning  # no return of a nudge (as before)
  t.seconds(1.5)
  t.blinker(None)
  t.frames(4)
  t.blinker("right")
  rows = t.frames(4) + t.frames(10, RIGHT_NUDGE)
  assert all(r.state == LCS.preLaneChange and r.hold and r.pause for r in rows)  # (3) no start during the hold
  t.lane_change_prob = 0.01
  t.frames(2)
  assert not t.alc.steer_hold and t.alc.steer_hold_end == "model_end"
  rows = t.frames(4, RIGHT_NUDGE)
  assert rows[-1][:2] == (LCS.laneChangeStarting, LCD.right)  # after it the nudge starts one again (the blind spot clear all along)


# ---- every frame as the base 1c8f987f3 ---------------------------------------------------------------------------------------
# run_full(random_world(seed)) and run_curve(curve_world()) on the base 1c8f987f3 (p2c/s/golden2.py and golden3.py, the same functions; worker
# 12/12 17:35, p2c/out/golden2_base.json, golden3_base.json; the changed copy gives the same and differs only in tesla_hw45 mode 1)
CARS = {"hyundai_bsm": lambda: car_params(True), "tesla_hw45": hw45_CP, "tesla_gen1": lambda: get_params(CAR.TESLA_MODEL_3, gen1_fingerprint()),
        "tesla_stand_in": lambda: car_params(False, "tesla")}
BASE_RANDOM = {
  "0/hyundai_bsm/0": "2165304d3e13e5d8", "0/hyundai_bsm/1": "3b20350db834388c", "0/hyundai_bsm/2": "4e31b547b6a9bfd3",
  "0/tesla_hw45/0": "2165304d3e13e5d8", "0/tesla_hw45/2": "4932ef1fc4692ecd", "0/tesla_gen1/1": "ca0216fbcca116b3",
  "0/tesla_stand_in/1": "ca0216fbcca116b3",
  "1/hyundai_bsm/0": "2165304d3e13e5d8", "1/hyundai_bsm/1": "db6cc77d41b1a6e1", "1/hyundai_bsm/2": "71b3c20e42477b83",
  "1/tesla_hw45/0": "2165304d3e13e5d8", "1/tesla_hw45/2": "e1af86b47b07a6fc", "1/tesla_gen1/1": "cc0e809470638881",
  "1/tesla_stand_in/1": "cc0e809470638881",
  "2/hyundai_bsm/0": "2165304d3e13e5d8", "2/hyundai_bsm/1": "819db0636f233cb3", "2/hyundai_bsm/2": "395d30901a5808e5",
  "2/tesla_hw45/0": "2165304d3e13e5d8", "2/tesla_hw45/2": "173c547d3f5be401", "2/tesla_gen1/1": "16e93b6c843bf039",
  "2/tesla_stand_in/1": "16e93b6c843bf039",
}
BASE_CURVE = {
  "hyundai_bsm/0": "20ef4282876435d4", "hyundai_bsm/1": "10dce09325fbdc7a", "hyundai_bsm/2": "25af184e3e779efa",
  "tesla_hw45/0": "20ef4282876435d4", "tesla_hw45/2": "206044a555693cfb", "tesla_gen1/1": "18d22846d3db51d3",
}


@pytest.mark.parametrize("seed", range(3))
@pytest.mark.parametrize("case", sorted({k.split("/", 1)[1] for k in BASE_RANDOM}))
def test_every_frame_as_the_base_in_a_random_world(seed, case):
  car, mode = case.split("/")
  assert run_full(random_world(seed), AutoLaneChange(CARS[car](), mode=int(mode))) == BASE_RANDOM[f"{seed}/{case}"]


@pytest.mark.parametrize("case", sorted(BASE_CURVE))
def test_every_frame_as_the_base_in_the_curve_world(case):
  car, mode = case.split("/")
  assert run_curve(curve_world()[0], AutoLaneChange(CARS[car](), mode=int(mode))) == BASE_CURVE[case]


# the settings KovaLink shows: test_tesla_auto_lane_change_1212.judge on the base 1c8f987f3 (p2c/s/golden_judge.py, worker 12/12 17:44,
# p2c/out/gjudge_base.json; the changed copy gives the same; the Hyundai cars by the judge replay of their carParams, p2c/s/judge2.py)
BASE_JUDGE = {"tesla_gen1_m3": "d6317944a3b152ab", "tesla_gen1_my": "d6317944a3b152ab", "tesla_hw45": "6c2e0e9382509419",
              "tesla_hw45_long": "da1b13ceb67887af"}
JUDGE_CARS = {"tesla_hw45": lambda: hw45_CP(False), "tesla_hw45_long": lambda: hw45_CP(True),
              "tesla_gen1_m3": lambda: get_params(CAR.TESLA_MODEL_3, gen1_fingerprint()),
              "tesla_gen1_my": lambda: get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint())}


@pytest.mark.parametrize("car", sorted(JUDGE_CARS))
def test_what_kovalink_shows_is_as_the_base(car):
  got = hashlib.sha256(json.dumps(judge(JUDGE_CARS[car]()), sort_keys=True, default=str).encode()).hexdigest()[:16]
  assert got == BASE_JUDGE[car]
