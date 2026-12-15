"""KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A', 글 1580904340313481348): after the driver ended a lane change
against it during the Tesla Model Y HW4.5 steering pause ((2) of 3차), openpilot does not take the wheel back until the model ends
that lane change ('붙듦', the hold): modeld AutoLaneChange.end_with_steer_hold -> modelV2.meta.kovaSteerHold -> controlsd
CarControl.kovaSteerHold (with latActive) -> the opendbc Tesla car controller steers as in the pause (NONE) and carState.kovaSteerPause
stays true. It ends on the first of: the model lane change probability below 0.02 once 0.5 s has passed since the start (DesireHelper's
model end), 10 s since the start, openpilot steering off; then the pause rule takes the wheel back (at once and slowly when the
driver has let go for 1.0 s). latActive stays true (the same turn signal starts no new one), the alert keeps its 3 s, (3) keeps a
start back, (1) has no hold, other cars and the pause-free nudge are as before (the base digests of 3차).
KOVA kova_teslasoftovimpl_1211 4차: ② 뒤 붙듦 — 모델 확률 < 0.02(시작 뒤 0.5초 지나서)·시작 뒤 10초·조향 끝까지 다시 안 잡음(조향 0·쉼으로 보임) ·
풀리면 쉼 규칙 · 같은 깜빡이 다시 0 · 글 3초 · ③ 차단 · ① 붙듦 0 · 다른 차·쉼 없는 밀기 = 바탕 그대로.
"""
from collections import namedtuple
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import CLEAR
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.steer_yield import steer_yield_alert, steer_yield_frames
from openpilot.kovapilot.hud.lane_display import lane_change_available
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, MODE_NUDGE, STEER_HOLD_END_PROB, AutoLaneChange
from openpilot.kovapilot.tests.test_auto_lane_change import LCD, LCS, Drive, car_params, model, random_world, run_sequence
from openpilot.kovapilot.tests.test_tesla_steer_yield_1211 import (BASE_DIGESTS, LEFT_HARD, LEFT_HOLD, RIGHT_HARD, RIGHT_NUDGE, TeslaCar,
                                                                   _digest)
from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_START_TIME, LANE_CHANGE_TIME_MAX, DesireHelper

OP = Path(__file__).resolve().parents[2]
DM = log.DriverMonitoringState
Row = namedtuple("Row", "state direction desire pause hold car_pause types shown disengage")


class HoldCar(TeslaCar):
  def step(self, epas, lat_active=True, hold=False, angle=0.0):
    """one carstate update and car controller step with CarControl.kovaSteerHold: (carState, steer_pause, [our 0x488 types])"""
    CC = structs.CarControl()
    CC.enabled = lat_active
    CC.latActive = lat_active
    CC.kovaSteerHold = hold
    CC.actuators.steeringAngleDeg = angle
    CS = self.h.belt(1, 1, self.values(epas))
    _, sends = self.h.CI.apply(CC.as_reader(), self.h.t)
    return CS, self.h.CI.CS.steer_pause, [dat[2] >> 5 for addr, dat, _ in sends if addr == 0x488]


class HoldLane:
  """modeld (AutoLaneChange + DesireHelper, 20 Hz) -> controlsd (CarControl.kovaSteerHold = latActive and meta.kovaSteerHold of the
  last model frame) -> the Tesla carstate and car controller (100 Hz) -> selfdrived's alert count (the step before's latActive)."""

  def __init__(self, mode=MODE_NUDGE):
    self.car = HoldCar()
    self.alc = AutoLaneChange(self.car.h.CI.CP, mode=mode)
    self.dh = DesireHelper()
    self.cc = SimpleNamespace(enabled=True, latActive=True)
    self.dm = SimpleNamespace(disableReason=DM.DisableReason.none, alertLevel=DM.AlertLevel.none)
    self.lane_change_prob = 0.0
    self.meta_hold = False
    self.yf, self.lat_prev = 0, True
    self.n, self.start_n = 0, None
    self.steps = []  # every car step: (carState.kovaSteerPause, the alert shown)
    self.frames(10)

  def blinker(self, side):
    self.car.lamps = (int(side == "left"), int(side == "right"))

  def frames(self, n, epas=CLEAR):
    out = []
    for _ in range(n):
      types, shown = set(), False
      for _ in range(5):
        cs, car_pause, sent = self.car.step(epas, self.cc.latActive, self.cc.latActive and self.meta_hold)
        types |= set(sent)
        self.yf = steer_yield_frames(self.yf, bool(cs.kovaSteerPause), self.lat_prev)
        self.lat_prev = self.cc.latActive
        self.steps.append((bool(cs.kovaSteerPause), steer_yield_alert(self.yf)))
        shown = shown or self.steps[-1][1]
      before = self.dh.lane_change_state
      sm = {"carState": cs, "carControl": self.cc, "driverMonitoringState": self.dm}
      self.alc.update(sm, model(), self.dh.lane_change_state, self.lane_change_prob)
      self.dh.update(cs, self.cc.latActive, self.lane_change_prob, self.alc)
      self.meta_hold = bool(self.alc.steer_hold)  # modelV2.meta.kovaSteerHold
      if self.dh.lane_change_state == LCS.laneChangeStarting and before != LCS.laneChangeStarting:
        self.start_n = self.n
      self.n += 1
      out.append(Row(self.dh.lane_change_state, self.dh.lane_change_direction, self.dh.desire, bool(cs.kovaSteerPause),
                     self.meta_hold, bool(car_pause), types, shown, bool(cs.steeringDisengage)))
    return out

  def seconds(self, t, epas=CLEAR):
    return self.frames(int(round(t / DT_MDL)), epas)

  def start_right(self):
    # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:18:33 'A', 글 1581223724072439919): the start scene only,
    # the nudge once the blind spot has been clear 3 s (BLINDSPOT_CLEAR_TIME; 'On steering input' is judged on this car now), asserts as before
    # KOVA 2부c: 시작 장면만 — 측후방 3초 빈 뒤 밀기('조향 개입 시'도 judged), 쉼·붙듦 규칙 assert 그대로
    self.seconds(3.0)
    self.blinker("right")
    assert self.frames(4)[-1].state == LCS.preLaneChange
    rows = self.frames(4, RIGHT_NUDGE)
    assert rows[-1][:2] == (LCS.laneChangeStarting, LCD.right) and not any(r.pause for r in rows)
    self.lane_change_prob = 0.9

  def end_against(self):
    """(2): the driver grabs the wheel hard against the lane change"""
    rows = self.frames(1, LEFT_HARD)
    assert rows[0].state == LCS.off and rows[0].hold and rows[0].car_pause
    return rows[0]


def test_fields_and_wiring():
  assert log.ModelDataV2.MetaData.schema.fields["kovaSteerHold"].proto.ordinal.explicit == 18
  assert structs.CarControl.schema.fields["kovaSteerHold"].proto.ordinal.explicit == 25
  assert STEER_HOLD_END_PROB == 0.02 and LANE_CHANGE_START_TIME == 0.5 and LANE_CHANGE_TIME_MAX == 10.0
  modeld = (OP / "selfdrive/modeld/modeld.py").read_text()
  assert modeld.index("DH.update(driver_cs, sm['carControl'].latActive, lane_change_prob, ALC)") < \
    modeld.index("modelv2_send.modelV2.meta.kovaSteerHold = bool(getattr(ALC, \"steer_hold\", False))")
  controlsd = (OP / "selfdrive/controls/controlsd.py").read_text()
  alive = controlsd.index("    if self.sm.alive['modelV2']:\n      # KOVA kova_adrvhold2_1209")
  wire = controlsd.index("      CC.kovaSteerHold = CC.latActive and bool(getattr(model_v2.meta, \"kovaSteerHold\", False))")
  assert alive < wire < controlsd.index("    if not CC.latActive:\n      self.LaC.reset()")
  # the hold never makes latActive false (that would let the same turn signal start again, desire_helper prev_one_blinker)
  lat = controlsd[controlsd.index("    CC.latActive = steering_requested(ss)"):controlsd.index("    CC.kovaAlwaysOnLateralEngaged")]
  assert "Hold" not in lat
  desire = (OP / "selfdrive/controls/lib/desire_helper.py").read_text()
  assert "    self.prev_one_blinker = one_blinker and lateral_active\n" in desire
  assert "          alc.end_with_steer_hold(self.lane_change_timer)\n" in desire


def test_hold_until_the_model_ends_then_steering_at_once():
  t = HoldLane()
  t.start_right()
  t.end_against()
  rows = t.seconds(3.0)  # hands off, the model still in its lane change
  assert all(r.hold and r.pause and r.types <= {0} and r.state == LCS.off for r in rows)
  assert not any(r.disengage for r in rows)
  assert rows[0].car_pause and not rows[-1].car_pause  # the pause itself ended 1.0 s after letting go
  t.lane_change_prob = 0.01
  rows = t.frames(3)
  assert not rows[0].hold and t.alc.steer_hold_end == "model_end"
  assert rows[0].types == {0} and rows[1].types == {1} and rows[2].types == {1}  # the next steps steer again
  assert not rows[1].pause and not rows[2].pause
  assert all(r.state == LCS.off for r in rows)


def test_hold_end_while_the_driver_holds_on_waits_for_the_pause_rule():
  t = HoldLane()
  t.start_right()
  t.end_against()
  t.seconds(1.0, LEFT_HOLD)  # the driver keeps a hand on the wheel (1.5 Nm)
  t.lane_change_prob = 0.01
  rows = t.seconds(1.0, LEFT_HOLD)
  assert not t.alc.steer_hold and t.alc.steer_hold_end == "model_end"
  assert all(r.types <= {0} and r.car_pause and r.pause for r in rows)
  rows = t.seconds(1.5)
  assert rows[0].types == {0} and rows[-1].types == {1} and not rows[-1].pause


def test_hold_ends_ten_seconds_after_the_start():
  t = HoldLane()
  t.start_right()
  t.end_against()
  held = 0
  while t.alc.steer_hold:
    held += 1
    assert held < 300
    rows = t.frames(1)
    assert rows[0].types <= {0}
  elapsed = (t.n - 1 - t.start_n) * DT_MDL
  assert LANE_CHANGE_TIME_MAX - 1e-6 <= elapsed <= LANE_CHANGE_TIME_MAX + DT_MDL + 1e-6
  assert t.alc.steer_hold_end == "time_max"
  assert t.frames(2)[-1].types == {1}


def test_hold_ends_when_steering_stops():
  t = HoldLane()
  t.start_right()
  t.end_against()
  t.seconds(0.5)
  t.cc.latActive = False  # disengaged, lateral paused or a fault (controlsd latActive false)
  rows = t.frames(1)
  assert not rows[0].hold and t.alc.steer_hold_end == "steering_off"
  t.cc.latActive = True
  rows = t.seconds(2.0)
  assert not any(r.hold for r in rows) and rows[-1].types == {1}


def test_model_end_counts_from_half_a_second_after_the_start():
  t = HoldLane()
  t.start_right()
  t.lane_change_prob = 0.0  # the model shows no lane change yet
  t.end_against()
  while t.alc.steer_hold:
    t.frames(1)
  elapsed = (t.n - 1 - t.start_n) * DT_MDL
  assert LANE_CHANGE_START_TIME - 1e-6 <= elapsed <= LANE_CHANGE_START_TIME + DT_MDL + 1e-6
  assert t.alc.steer_hold_end == "model_end"


def test_the_alert_keeps_its_3_s_through_the_hold():
  t = HoldLane()
  t.start_right()
  first = len(t.steps)
  t.end_against()
  t.seconds(4.0)
  steps = t.steps[first:]
  assert all(p for p, _ in steps)
  shown = [s for _, s in steps]
  assert not any(shown[:300]) and all(shown[300:])  # more than 3.0 s of the pause and the hold
  t.lane_change_prob = 0.01
  t.frames(2)
  assert not t.steps[-1][1] and not t.steps[-1][0]


def test_same_signal_starts_none_and_a_new_one_waits_for_the_hold():
  t = HoldLane()
  t.start_right()
  t.end_against()
  t.seconds(1.5)  # let go: the pause itself ends, the hold goes on
  rows = t.frames(10, RIGHT_NUDGE)
  assert all(r.state == LCS.off and r.hold for r in rows)  # the same turn signal: no new lane change
  t.blinker(None)
  t.frames(4)
  t.blinker("right")
  rows = t.frames(4) + t.frames(10, RIGHT_NUDGE)
  assert all(r.state == LCS.preLaneChange and r.hold and r.pause for r in rows)  # (3): no start during the hold
  assert not lane_change_available(t.alc, t.car.h.CI.CS.out, LCD.right)
  t.lane_change_prob = 0.01
  rows = t.frames(2)
  assert not rows[-1].hold and not rows[-1].pause
  rows = t.frames(4, RIGHT_NUDGE)
  assert rows[-1][:2] == (LCS.laneChangeStarting, LCD.right)


def test_same_side_pause_has_no_hold():
  t = HoldLane()
  t.start_right()
  rows = t.seconds(1.0, RIGHT_HARD) + t.seconds(1.5)
  assert all(r.state == LCS.laneChangeStarting for r in rows)
  t.lane_change_prob = 0.0
  rows += t.frames(2)
  assert rows[-1].state == LCS.off
  assert not any(r.hold for r in rows) and t.alc.steer_hold_end == ""
  assert rows[-1].types == {1}


def test_tesla_nudge_without_the_pause_never_holds():
  t = HoldLane()
  # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:18:33 'A', 글 1581223724072439919): the start scene only,
  # the nudge once the blind spot has been clear 3 s ('On steering input' is judged on this car now), the asserts as before
  # KOVA 2부c: 시작 장면만 — 측후방 3초 빈 뒤 밀기, assert 그대로
  t.seconds(3.0)
  t.blinker("right")
  rows = t.frames(6) + t.frames(4, RIGHT_NUDGE) + t.seconds(1.0)
  t.lane_change_prob = 0.9
  rows += t.seconds(1.0)
  t.lane_change_prob = 0.0
  rows += t.seconds(1.0)
  assert {r.state for r in rows} == {LCS.preLaneChange, LCS.laneChangeStarting, LCS.off}
  assert not any(r.hold or r.pause for r in rows) and all(r.types == {1} for r in rows)


@pytest.mark.parametrize("seed", range(5))
@pytest.mark.parametrize("name,cp,mode", [("hyundai_bsm_auto", lambda: car_params(True), MODE_AUTO),
                                          ("hyundai_bsm_nudge", lambda: car_params(True), MODE_NUDGE),
                                          ("tesla_nudge", lambda: car_params(False, "tesla"), MODE_NUDGE)])
def test_every_frame_as_the_base_and_no_hold(seed, name, cp, mode):
  rows = random_world(seed)
  rows_f = [(SimpleNamespace(**vars(cs), kovaSteerPause=False), lat, prob, eng, off) for cs, lat, prob, eng, off in rows]
  for r in (rows, rows_f):
    alc = AutoLaneChange(cp(), mode=mode)
    assert _digest(run_sequence(r, alc, check=False)) == BASE_DIGESTS[(seed, name)]
    assert not alc.steer_hold and alc.steer_hold_end == ""


def test_other_cars_never_hold():
  # a Hyundai automatic lane change the driver steers against: the old cancel and return, no hold
  d = Drive(mode=MODE_AUTO)
  d.lane_change_prob = 0.9
  d.blinker("left")
  d.seconds(1.5)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  d.cs.steeringPressed, d.cs.steeringTorque = True, -2.5
  d.seconds(1.0)
  assert not d.alc.steer_hold and d.alc.steer_hold_end == ""
