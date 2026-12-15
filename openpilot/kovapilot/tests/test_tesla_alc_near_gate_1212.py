#!/usr/bin/env python3
"""KOVA kova_teslasettingsimpl_1212 2부b (janpoo 12/12 16:12:31 '1.A 2.B', 글 1581207106931920937): the near-line gate of 'Automatic' on
the Tesla Model Y HW4.5 (TESLA_NEAR_LINE, tesla_near) for the curve assist and every return as well. Once the car centre has come within
0.5 m of the target-side line, the assist ramps out by ASSIST_RATE_DEG_S as after crossing, and a lane change that DesireHelper drops
(steering off or paused, LANE_CHANGE_TIME_MAX, (2) of the pause rule) starts no return to the original lane: it just ends (no desire, no
AutoLaneChange curvature, the model keeps its lane); the cruise off with steering on was a cancel within the gate already (2부). While the
gate is open the same events return and the assist adds as before (0.51 m open, 0.49 m closed). The Hyundai cars with a blind-spot
monitor (the assist and the returns near the line in a curve world) and 'On steering input' (1) and Off (0) on this car are frame by
frame as the base 093d6099c (sha256 of the modeld lane change output, p2b/s/golden3.py runs these functions on both copies).
KOVA 2부b: 테슬라 '자동'의 선 0.5 m 문 = 커브 보탬·모든 되돌아가기 시작에도 — 문 닫힌 뒤 보탬은 빠져나가고 해제·10초·쉼 ② 로 떨어져도
원래 차로로 안 감(문 열림은 그대로) · 0.49/0.51 m 경계 · 현대 HAS_BSM·테슬라 '조향 개입 시'·'끔' = 바탕 sha256."""
import hashlib
import json
from collections import Counter
from types import SimpleNamespace

import pytest

from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, get_params
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import hw45_CP
from opendbc.car.tesla.values import CAR
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.hud.lane_display import lane_change_available
from openpilot.kovapilot.lateral.auto_lane_change import (ASSIST_RATE_DEG_S, MODE_AUTO, MODE_NUDGE, MODE_OFF, TESLA_NEAR_LINE,
                                                         AutoLaneChange, AutoState, curvature_per_degree, lane_change_assist)
from openpilot.kovapilot.tests.test_auto_lane_change import DM, LANE_WIDTH, LCD, LCS, Drive, car_params
from openpilot.kovapilot.tests.test_lane_change_curve_1203 import curved_model
from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_TIME_MAX, DesireHelper

K = 1.0 / 200.0  # 1/m: a 200 m right curve with the model following it (test_lane_change_curve_1203, drive 000007cf segment 26)
V = 14.7  # m/s (53 km/h)
NEAR, FAR = 0.45, 1.2  # m from the line where the curve world's lane changes stop (the gate closed / open)
ENDS = ("steering_off", "cruise_off", "time_max", "blindspot", "brake", "opposite", "pause")


class CurveDrive(Drive):
  """test_auto_lane_change.Drive in the curve K at V with the assist each model frame after DesireHelper as modeld (modeld.py:541);
  the Tesla HW4.5 CarParams by default (no radar, steeringTorque in Nm, the pause field)."""

  def __init__(self, cp=None, mode=MODE_AUTO):
    self.assists = []
    super().__init__(cp=cp or hw45_CP(), mode=mode, radar=False)
    self.cs.vEgo, self.cs.kovaSteerPause = V, False

  def step(self, n=1):
    for _ in range(n):
      m = curved_model(self.offset, k=K, curvature=K)
      sm = {"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm}
      self.alc.update(sm, m, self.dh.lane_change_state, self.lane_change_prob)
      self.dh.update(self.cs, self.cc.latActive, self.lane_change_prob, self.alc)
      self.alc.publish_state(self.dh.lane_change_state)
      self.assists.append(self.alc.assist_curvature(m, self.cs.vEgo, self.dh.lane_change_state))
      self.states.append((self.dh.lane_change_state, self.dh.lane_change_direction, self.alc.state))
    return self.dh.lane_change_state

  def torque(self, nm, pressed=None):
    self.cs.steeringTorque = nm
    self.cs.steeringPressed = abs(nm) > 1.0 if pressed is None else pressed

  def start(self, side="right"):
    self.blinker(side)
    self.seconds(1.1)
    assert self.dh.lane_change_state == LCS.laneChangeStarting and self.alc.active_auto
    self.lane_change_prob = 0.9

  def to_gap(self, gap):
    """The car centre `gap` m from the right line of the current lane (the right lane change of these tests)."""
    self.offset = LANE_WIDTH / 2 - gap

  def target(self):
    return lane_change_assist(curved_model(self.offset, k=K, curvature=K), LCD.right, V, K)


# ---- ⓐ the assist ramps out once the gate has closed ------------------------------------------------------------------------
def test_assist_ramps_out_once_the_gate_closes():
  d = CurveDrive()
  d.start()
  d.to_gap(1.5)  # the gate open
  d.seconds(2.0)
  top = d.assists[-1]
  assert not d.alc.tesla_near and top > 0.0 and top == pytest.approx(d.target())  # toward the right (target) lane, as before
  step = ASSIST_RATE_DEG_S * DT_MDL * curvature_per_degree(d.alc.vm, V)
  d.to_gap(NEAR)
  n = len(d.assists)
  d.seconds(2.0)
  out = d.assists[n:]
  assert d.alc.tesla_near and not d.alc.crossed and d.dh.lane_change_state == LCS.laneChangeStarting
  assert d.target() > 0.0  # with the gate open it would still add here
  assert out[0] == pytest.approx(top - step) and out[-1] == 0.0
  assert all(b == pytest.approx(max(a - step, 0.0), abs=1e-9) for a, b in zip(out, out[1:], strict=False))  # as after crossing
  d.to_gap(1.0)  # the model's lines smear back: closed until that lane change ends
  d.seconds(1.0)
  assert d.alc.tesla_near and all(a == 0.0 for a in d.assists[-20:])


@pytest.mark.parametrize("gap,closed", [(TESLA_NEAR_LINE + 0.01, False), (TESLA_NEAR_LINE - 0.01, True)])
def test_the_assist_at_the_gate_edge(gap, closed):
  d = CurveDrive()
  d.start()
  d.to_gap(1.5)
  d.seconds(2.0)
  d.to_gap(gap)
  d.seconds(2.0)
  assert d.alc.tesla_near == closed and d.target() > 0.0
  assert d.assists[-1] == (0.0 if closed else pytest.approx(d.target()))


# ---- ⓑ ⓒ ⓓ a lane change DesireHelper drops (or the cruise off cancels) -------------------------------------------------------
def drop(d, how):
  """One way a lane change in progress ends; the frames until DesireHelper is off (at most LANE_CHANGE_TIME_MAX + 1 s)."""
  if how == "steering_off":  # the cruise off without always-on steering: lateral control off, DesireHelper stopped()
    d.cc.enabled = d.cc.latActive = False
  elif how == "cruise_off":  # the cruise off with always-on steering: AutoLaneChange.abort_reason not_engaged
    d.cc.enabled = False
  elif how == "pause_against":  # (2) of the pause rule from torque against it (left): end_with_steer_hold, stopped()
    d.cs.kovaSteerPause = True
    d.torque(1.5)
  for _ in range(round((LANE_CHANGE_TIME_MAX + 1.0) / DT_MDL)):  # time_max: DesireHelper's own limit, stopped()
    d.step()
    if d.dh.lane_change_state != LCS.laneChangeStarting or how == "cruise_off":
      return


@pytest.mark.parametrize("how", ["steering_off", "cruise_off", "time_max", "pause_against"])
@pytest.mark.parametrize("gap,closed", [(TESLA_NEAR_LINE + 0.01, False), (TESLA_NEAR_LINE - 0.01, True)])
def test_a_drop_returns_only_while_the_gate_is_open(how, gap, closed):
  d = CurveDrive()
  d.start()
  d.to_gap(gap)
  d.step()
  assert d.alc.tesla_near == closed and not d.alc.crossed and d.dh.lane_change_state == LCS.laneChangeStarting
  drop(d, how)
  if how == "cruise_off" and closed:  # no cancel within the gate (2부): it goes on, no return
    assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
    return
  assert d.dh.lane_change_state == LCS.off and d.dh.desire == log.Desire.none
  if not closed:  # as before: back to the original lane once steering runs
    assert d.alc.returning and d.alc.return_dir == LCD.right and d.alc.state == AutoState.returning
    return
  # within the gate: it just ends — no return, no curvature of AutoLaneChange, the model keeps its lane
  assert not d.alc.returning and d.alc.state == AutoState.none and d.alc.active_dir == LCD.none and d.alc.assist_out == 0.0
  assert d.alc.return_curvature(curved_model(d.offset, k=K, curvature=K), V) is None
  assert d.alc.steer_hold == (how == "pause_against")  # (2) keeps its hold as before
  d.cc.enabled = d.cc.latActive = True  # steering back (engaging again with the signal on renews it: the blinkerresume rule, unchanged)
  d.cs.kovaSteerPause = False
  d.torque(0.0)
  d.seconds(2.0)
  assert not d.alc.returning and all(s[2] != AutoState.returning for s in d.states[-40:])
  assert d.alc.return_curvature(curved_model(d.offset, k=K, curvature=K), V) is None


def test_hyundai_near_the_line_as_before():
  # no gate on the Hyundai cars (tesla_near is never set): the assist goes on near the line and a drop there returns (the base path)
  d = CurveDrive(car_params(True))
  d.start()
  d.to_gap(0.3)
  d.seconds(1.0)
  assert not d.alc.tesla_near and not d.alc.crossed and d.assists[-1] == pytest.approx(d.target()) and d.target() > 0.0
  d.cc.enabled = d.cc.latActive = False
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning


# ---- ⓔ ⓕ a curve world: Hyundai and 1 / 0 on this car as the base --------------------------------------------------------------
def curve_world():
  """A scripted drive in the curve K at V; rows as random_world (carState, latActive, model lane change probability, cruise engaged,
  offset) and a tag per row (the way it ends, the gap). Left and right, every way of ENDS and crossing, once stopping FAR and once
  NEAR m from the line: 4 s in the lane, the turn signal (the automatic start after 1.0 s), a short nudge at 1.5 s (the start in 1),
  2 s to that gap, the end, 3 s back to the lane centre with the signal off."""
  rows, tags = [], []
  cs0 = {"vEgo": V, "leftBlinker": False, "rightBlinker": False, "steeringPressed": False, "steeringTorque": 0.0, "leftBlindspot": False,
         "rightBlindspot": False, "blindspotFresh": True, "brakePressed": False, "cruiseState": SimpleNamespace(available=True),
         "kovaSteerPause": False}
  for side in ("left", "right"):
    sign = -1.0 if side == "left" else 1.0  # right positive offsets; left torque is positive
    on = {"leftBlinker": side == "left", "rightBlinker": side == "right"}
    for how in (*ENDS, "cross"):
      for gap in (FAR, NEAR):
        tag = (side, how, gap)

        def add(n, offset, lat=True, prob=0.0, engaged=True, _tag=tag, **cs):
          for i in range(n):
            rows.append((SimpleNamespace(**{**cs0, **cs}), lat, prob, engaged, offset(i) if callable(offset) else offset))
            tags.append(_tag)
        far = sign * (LANE_WIDTH / 2 - gap)
        add(80, 0.0)
        add(30, 0.0, **on)
        add(2, 0.0, prob=0.9, steeringPressed=True, steeringTorque=-sign * 1.5, **on)
        add(40, lambda i, far=far: far * (i + 1) / 40, prob=0.9, **on)
        pos = far
        if how == "steering_off":
          add(20, far, lat=False, prob=0.9, engaged=False, **on)
        elif how == "cruise_off":
          add(20, far, prob=0.9, engaged=False, **on)
        elif how == "time_max":
          add(220, far, prob=0.9, **on)
        elif how == "blindspot":
          add(20, far, prob=0.9, **{f"{side}Blindspot": True}, **on)
        elif how == "brake":
          add(6, far, prob=0.9, brakePressed=True, **on)
        elif how == "opposite":
          add(15, far, prob=0.9, steeringPressed=True, steeringTorque=sign * 400.0, **on)
        elif how == "pause":
          add(10, far, prob=0.9, kovaSteerPause=True, steeringPressed=True, steeringTorque=sign * 1.5, **on)
        else:  # past the line, the model relabels the lines, into the new lane centre
          add(10, lambda i, far=far, gap=gap, sign=sign: far + sign * (gap + 0.4) * (i + 1) / 10, prob=0.9, **on)
          add(40, lambda i, sign=sign: -sign * (LANE_WIDTH / 2 - 0.4) * (1 - (i + 1) / 40), prob=0.9, **on)
          pos = 0.0
        add(60, lambda i, pos=pos: pos * (1 - (i + 1) / 60))
  return rows, tags


def run_curve(rows, alc, record=False):
  """modeld's lane change output frame by frame in the curve world (modeld.py:515-551 order, as test_tesla_auto_lane_change_1212.run_full
  with curved_model): DesireHelper, kovaAutoLaneChange, the blocked alert, the availability left and right, the assist, the return or
  settle curvature, the hold; sha256 (record: the rows and the returning flag before and after DesireHelper too)."""
  dh = DesireHelper()
  out, rec = [], []
  last = None
  for cs, lat, prob, engaged, offset in rows:
    m = curved_model(offset, k=K, curvature=K)
    sm = {"carState": cs, "carControl": SimpleNamespace(enabled=engaged, latActive=lat),
          "driverMonitoringState": SimpleNamespace(disableReason=DM.DisableReason.none, alertLevel=DM.AlertLevel.none)}
    alc.update(sm, m, dh.lane_change_state, prob)
    near, was = bool(getattr(alc, "tesla_near", False)), bool(alc.returning)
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
    if record:
      rec.append((near, was, bool(alc.returning), assist))
  digest = hashlib.sha256(json.dumps(out).encode()).hexdigest()[:16]
  return (digest, rec) if record else digest


CARS = {"hyundai_bsm": lambda: car_params(True), "hyundai_nobsm": lambda: car_params(False), "tesla_hw45": hw45_CP,
        "tesla_gen1": lambda: get_params(CAR.TESLA_MODEL_3, gen1_fingerprint())}
CASES = [(car, mode) for car in CARS for mode in (MODE_OFF, MODE_NUDGE, MODE_AUTO) if not (car == "tesla_hw45" and mode == MODE_AUTO)]
# run_curve(curve_world()) on the base 093d6099c (p2b/s/golden3.py, these functions read from this file; worker 12/12 16:38, p2b/out/golden3_base.json;
# the changed copy gives the same 11 and differs only in tesla_hw45 mode 2, the new behaviour)
BASE = {
  "hyundai_bsm/0": "20ef4282876435d4", "hyundai_bsm/1": "10dce09325fbdc7a", "hyundai_bsm/2": "25af184e3e779efa",
  "hyundai_nobsm/0": "20ef4282876435d4", "hyundai_nobsm/1": "18d22846d3db51d3", "hyundai_nobsm/2": "18d22846d3db51d3",
  "tesla_gen1/0": "20ef4282876435d4", "tesla_gen1/1": "18d22846d3db51d3", "tesla_gen1/2": "18d22846d3db51d3",
  # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:07:04 'A', 글 1581220832192110684): tesla_hw45/1 the new behaviour
  # KOVA 2부c: 테슬라 HW4.5 '조향 개입 시' 값만 새 동작(p2c/s/golden3.py 고친 판, 바탕 1c8f987f3 과 다른 것은 이것뿐)
  "tesla_hw45/0": "20ef4282876435d4", "tesla_hw45/1": "022475c5ef340ecf",
}


@pytest.mark.parametrize("car,mode", CASES)
def test_curve_world_as_the_base(car, mode):
  assert run_curve(curve_world()[0], AutoLaneChange(CARS[car](), mode=mode)) == BASE[f"{car}/{mode}"]


@pytest.mark.parametrize("car", ["hyundai_bsm", "tesla_hw45"])
def test_curve_world_returns_and_assist_near_the_line(car):
  rows, tags = curve_world()
  _, rec = run_curve(rows, AutoLaneChange(CARS[car](), mode=MODE_AUTO), record=True)
  returns = Counter((tag[2], tag[1]) for tag, (_, was, now, _) in zip(tags, rec, strict=True) if now and not was)
  far = {how for gap, how in returns if gap == FAR}
  near = {how for gap, how in returns if gap == NEAR}
  assert far == set(ENDS)  # every end before the gate returns, on both cars
  near_assist = [abs(a) for tag, (gate, _, _, a) in zip(tags, rec, strict=True) if tag[2] == NEAR and tag[1] != "cross" and a != 0.0]
  if car == "hyundai_bsm":
    assert near == set(ENDS) and near_assist  # no gate on the Hyundai cars (the base path, above)
  else:
    assert near == set()  # the Tesla gate: no return within 0.5 m of the line
    assert all(abs(a) <= abs(p) + 1e-12 for (gate, _, _, a), (_, _, _, p) in zip(rec[1:], rec, strict=False) if gate)  # it only ramps out
