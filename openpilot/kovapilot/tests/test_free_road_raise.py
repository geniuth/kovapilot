"""Free road raise (janpoo 2026-12-02 10:34, 11:12 A, 11:17 A): with no lead and the model only holding its speed the
planner climbs to the set speed after 3 s, at 1.0 / 0.7 / 0.55 / 0.45 m/s^2 on levels 1-4 (kova_accelup_1207, before
0.8 / 0.5 / 0.3 / 0.3), never over the set speed, and keeps
the model value at once for each hold reason (model braking or stop, model speed plan drop, lead, curve or speed cap,
navigation turn within 12 s); the traffic signal and crossroad distances are recorded only. Without navigation guidance,
with a gap in it or a change of it the raise is the same as with guidance (kova_accelup_push_1207, janpoo 2026-12-07
14:01:23 decision 5 = A; from 12/02 12:37 and 12:51 it waited 5 s, climbed at half the acceleration, grew at most
0.15 m/s^3, faded out over the last 5 km/h, held a gap 1 s and moved at most 0.15 m/s^2 per second on a change)."""
import inspect
from types import SimpleNamespace

import numpy as np
import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.kovapilot.addon import longitudinal_planner as kova_lp  # kova_up10_1215 3부: the planner's KOVA blocks moved there
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import free_accel as fa
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.kovapilot.config import upstream_v10  # geniu 2026-12-17: the master-jh free road switches below


@pytest.fixture(autouse=True)
def _master_jh_free_road(monkeypatch):
  # geniu 2026-12-17: these check our free road raise (and the old aggressive +0.1), which upstream_v10 now turns off for comma
  # 1.0's AccelBoost; here with the master-jh switches. KOVA: 빈 길 올림 시험은 옛 스위치(AccelBoost 끔·올림 켬)로.
  monkeypatch.setattr(upstream_v10, "ACCEL_BOOST", False)
  monkeypatch.setattr(upstream_v10, "NO_FREE_ROAD_RAISE", False)

P = log.LongitudinalPersonality
DT_NS = int(DT_MDL * 1e9)
T_IDXS = list(ModelConstants.T_IDXS)


def kph(value):
  return value / 3.6


def set_model(sm, v, accel=0.0, *, stop=False, drop_mps=0.0, drop_at_s=4.0):
  model = sm["modelV2"]
  model.action.desiredAcceleration = accel
  model.action.shouldStop = stop
  speeds = [v - (drop_mps if t >= drop_at_s else 0.0) for t in T_IDXS]
  model.velocity = {"x": speeds, "y": [0.0] * len(T_IDXS), "z": [0.0] * len(T_IDXS), "t": T_IDXS}
  model.position = {"x": [0.0] * len(T_IDXS), "y": [0.0] * len(T_IDXS), "z": [0.0] * len(T_IDXS), "t": T_IDXS}
  model.orientationRate = {"x": [0.0] * len(T_IDXS), "y": [0.0] * len(T_IDXS), "z": [0.0] * len(T_IDXS), "t": T_IDXS}


V0_DEFAULT = 48 / 3.6


def drive(*, seconds=20.0, v0=V0_DEFAULT, set_kph=56.0, personality=P.standard, model_accel=0.0, event=None,
          turn_ahead=None, delay_s=0.2, nav_known=True):
  """Closed loop: the planner output becomes the car's acceleration after delay_s. event(t, sm) may change the inputs.
  nav_known may be a function of t. Returns per frame (t, v, output accel, model candidate after the raise, state)."""
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=delay_s)
  planner = LongitudinalPlanner(cp, init_v=v0)
  sm = planner_inputs(vEgo=v0, vCruise=set_kph)
  sm["selfdriveState"].personality = personality
  pipe = [0.0] * max(1, int(round(delay_s / DT_MDL)))
  v, rows = v0, []
  for i in range(int(seconds / DT_MDL)):
    t = i * DT_MDL
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, pipe[-1], v < 0.01
    set_model(sm, v, model_accel)
    sm["radarState"] = log.RadarState.new_message()
    ta = turn_ahead(t, v) if turn_ahead is not None else None
    if event is not None:
      event(t, sm)
    planner.update(sm, now_ns=1_000_000_000 + i * DT_NS, turn_ahead_m=ta,
                   nav_known=nav_known(t) if callable(nav_known) else nav_known)
    a = float(planner.output_a_target)
    rows.append((t, v, a, planner.free_raise.a_raise, planner.free_raise.state))
    pipe = [a] + pipe[:-1]
    v = max(0.0, v + pipe[-1] * DT_MDL)
  return rows


def first_raise(rows):
  return next((t for t, _, _, _, state in rows if state == fa.RaiseState.raising), None)


def test_climbs_to_set_speed_after_waiting_3s():
  rows = drive()
  start = first_raise(rows)
  assert start is not None and fa.WAIT_S < start <= fa.WAIT_S + 2 * DT_MDL
  # nothing changes while waiting: the model value (0) wins as before
  assert all(abs(a) < 1e-6 for t, _, a, _, _ in rows if t < start)
  reached = next((t for t, v, *_ in rows if v >= kph(56) - kph(1)), None)
  assert reached is not None and reached < start + 10.0
  assert max(v for _, v, *_ in rows) <= kph(56) + 0.05


# kova_accelup_1207 (janpoo 2026-12-07 11:58:11, 1. A): the raise values, before 0.3 / 0.5 / 0.8 / 0.3
@pytest.mark.parametrize("personality,accel", [(P.relaxed, 0.55), (P.standard, 0.7), (P.aggressive, 1.0),
                                               (P.moreRelaxed, 0.45)])
def test_raise_accel_by_personality(personality, accel):
  rows = drive(personality=personality, v0=kph(40), set_kph=80.0, seconds=12.0)
  top = max(r[2] for r in rows)
  assert top == pytest.approx(accel, abs=0.02)
  assert max(v for _, v, *_ in rows) <= kph(80)


@pytest.mark.parametrize("personality", [P.relaxed, P.standard])
def test_never_over_set_speed_from_just_under(personality):
  for set_kph in (30.0, 56.0, 100.0):
    for gap in (2.0, 8.0, 20.0):
      rows = drive(v0=kph(set_kph - gap), set_kph=set_kph, personality=personality, seconds=30.0)
      assert max(v for _, v, *_ in rows) <= kph(set_kph) + 0.01


def test_aggressive_overshoot_not_more_than_the_model_boost(monkeypatch):
  # aggressive adds AGGRESSIVE_ACCEL_BOOST (0.1 m/s^2) to the model value as before; the raise itself adds no overshoot
  for set_kph in (56.0, 100.0):
    raised = max(v for _, v, *_ in drive(v0=kph(set_kph - 2), set_kph=set_kph, personality=P.aggressive, seconds=30.0))
    with monkeypatch.context() as m:
      m.setattr(fa, "WAIT_S", 1e9)
      before = max(v for _, v, *_ in drive(v0=kph(set_kph - 2), set_kph=set_kph, personality=P.aggressive, seconds=30.0))
    assert raised <= before + 0.01


def test_on_set_speed_model_value_kept():
  rows = drive(v0=kph(56), set_kph=56.0, model_accel=0.0, seconds=8.0)
  assert all(raise_ is None or raise_ <= 0.02 for *_, raise_, _ in rows)
  assert max(v for _, v, *_ in rows) <= kph(56) + 1e-6


def lead(t, sm):
  ld = sm["radarState"].leadOne
  ld.present, ld.dRel, ld.vLead, ld.vLeadK, ld.vRel, ld.aLeadTau, ld.modelProb = True, 90.0, 14.0, 14.0, 0.0, 1.5, 0.9


def model_brake(t, sm):
  sm["modelV2"].action.desiredAcceleration = -0.35


def model_stop(t, sm):
  sm["modelV2"].action.shouldStop = True


def plan_drop(t, sm):
  v = sm["carState"].vEgo
  set_model(sm, v, sm["modelV2"].action.desiredAcceleration, drop_mps=kph(3.5), drop_at_s=5.5)


def curve(t, sm):
  # the model turns at 3 m/s^2 of lateral acceleration within 6 s: the vision curve offset (curve_speed.py)
  v = sm["carState"].vEgo
  sm["modelV2"].orientationRate = {"x": [0.0] * len(T_IDXS), "y": [0.0] * len(T_IDXS), "z": [3.0 / max(v, 1.0)] * len(T_IDXS),
                                   "t": T_IDXS}


def turn_close(t, v):
  return max(1.0, v * 11.0)


HOLDS = {"model_brake": (model_brake, None), "model_stop": (model_stop, None), "plan_drop": (plan_drop, None),
         "lead": (lead, None), "curve": (curve, None), "turn_within_12s": (None, turn_close)}


@pytest.mark.parametrize("name", list(HOLDS))
def test_no_raise_for_each_hold_reason(name):
  event, turn = HOLDS[name]
  rows = drive(event=event, turn_ahead=turn, seconds=10.0)
  assert first_raise(rows) is None
  assert all(raise_ is None for *_, raise_, _ in rows)


def test_plan_drop_of_3kph_or_less_does_not_hold():
  def small_drop(t, sm):
    set_model(sm, sm["carState"].vEgo, 0.0, drop_mps=kph(2.5), drop_at_s=5.0)

  def late_drop(t, sm):  # more than 3 km/h, but after 6 s
    set_model(sm, sm["carState"].vEgo, 0.0, drop_mps=kph(6.0), drop_at_s=6.5)
  assert first_raise(drive(event=small_drop, seconds=6.0)) is not None
  assert first_raise(drive(event=late_drop, seconds=6.0)) is not None


def test_turn_beyond_12s_does_not_hold():
  assert first_raise(drive(turn_ahead=lambda t, v: v * 13.0 + 5.0, seconds=6.0)) is not None


def test_speed_cap_holds():
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp, init_v=kph(45))
  sm = planner_inputs(vEgo=kph(45), vCruise=80.0)
  for i in range(int(6.0 / DT_MDL)):
    set_model(sm, kph(45))
    planner.update(sm, now_ns=1_000_000_000 + i * DT_NS, road_limit_speed_cap=kph(60), road_limit_eligible=True)
    assert planner.free_raise.state == fa.RaiseState.off and "cap" in planner.free_raise.reasons


@pytest.mark.parametrize("name", list(HOLDS))
def test_hold_reason_stops_raise_at_once(name):
  event, turn = HOLDS[name]
  t_on = 5.0
  rows = drive(v0=kph(40), set_kph=80.0, seconds=7.0, event=(lambda t, sm: event(t, sm) if t >= t_on and event else None),
               turn_ahead=(lambda t, v: turn(t, v) if t >= t_on and turn else None))
  before = [r for r in rows if r[0] < t_on]
  assert before[-1][4] == fa.RaiseState.raising and before[-1][3] > 0.2
  first = next(r for r in rows if r[0] >= t_on)
  assert first[4] == fa.RaiseState.off and first[3] is None
  # the output is back to the model or below on that same frame (lead MPC, curve offset, model braking)
  assert first[2] <= 0.0 + 1e-6


def test_wait_restarts_after_a_short_hold():
  def blink_lead(t, sm):
    if 2.0 <= t < 2.2:
      lead(t, sm)
  rows = drive(event=blink_lead, seconds=8.0)
  assert first_raise(rows) == pytest.approx(2.2 + fa.WAIT_S + DT_MDL, abs=2 * DT_MDL)


def test_disengaged_or_gas_resets():
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp, init_v=kph(45))
  sm = planner_inputs(vEgo=kph(45), vCruise=80.0)
  for i in range(int(5.0 / DT_MDL)):
    set_model(sm, kph(45))
    planner.update(sm, now_ns=1_000_000_000 + i * DT_NS, nav_known=True)
  assert planner.free_raise.state == fa.RaiseState.raising
  sm["controlsState"].longControlState = "off"
  planner.update(sm, now_ns=2_000_000_000)
  assert planner.free_raise.state == fa.RaiseState.off and planner.free_raise.a_raise is None


def test_slow_or_standing_holds():
  rows = drive(v0=kph(8), set_kph=56.0, seconds=6.0)
  assert first_raise(rows) is None


def test_missing_model_plan_holds():
  reasons = fa.hold_reasons(a_e2e=0.0, should_stop_e2e=False, model=log.ModelDataV2.new_message(),
                            radar_state=log.RadarState.new_message(), capped=False, turn_ahead_m=None, v_ego=15.0,
                            standstill=False)
  assert reasons == ("plan",)


def navigation(distance, next_gap=None, *, turn=12, source="kovaNaviV2", active=True):
  return SimpleNamespace(source=source, guidanceActive=active, offRoute=False,
                         current=SimpleNamespace(valid=True, turnType=turn, distanceM=distance),
                         next=SimpleNamespace(valid=next_gap is not None, turnType=13, distanceM=next_gap or 0.0))


def test_turn_ahead_counts_down_and_expires():
  ahead = fa.TurnAhead()
  ahead.receive(navigation(200.0), 1_000_000_000)
  assert ahead.distance(1_000_000_000, 10.0) == pytest.approx(200.0)
  assert ahead.distance(1_050_000_000, 10.0) == pytest.approx(199.5)
  assert ahead.distance(1_100_000_000, 10.0) == pytest.approx(199.0)
  assert ahead.distance(2_200_000_000, 10.0) is None  # older than 1 s
  ahead.receive(navigation(300.0, 50.0, turn=11), 3_000_000_000)  # 11 is not a turn: the next one (350 m) counts
  assert ahead.distance(3_000_000_000, 10.0) == pytest.approx(350.0)
  ahead.receive(navigation(80.0, source="kovaNaviLegacy"), 3_100_000_000)
  assert ahead.distance(3_100_000_000, 10.0) is None


def test_turn_ahead_12s_examples():
  # 40 km/h: about 133 m, 80 km/h: about 267 m (janpoo 11:17 A)
  base = {"a_e2e": 0.0, "should_stop_e2e": False, "radar_state": log.RadarState.new_message(), "capped": False,
          "standstill": False}
  sm = planner_inputs()
  set_model(sm, kph(40))
  assert "turn" in fa.hold_reasons(model=sm["modelV2"], turn_ahead_m=130.0, v_ego=kph(40), **base)
  assert "turn" not in fa.hold_reasons(model=sm["modelV2"], turn_ahead_m=140.0, v_ego=kph(40), **base)
  assert "turn" in fa.hold_reasons(model=sm["modelV2"], turn_ahead_m=265.0, v_ego=kph(80), **base)
  assert "turn" not in fa.hold_reasons(model=sm["modelV2"], turn_ahead_m=270.0, v_ego=kph(80), **base)
  assert np.isclose(kph(40) * fa.TURN_TIME_S, 133.3, atol=0.1)


# --- without navigation guidance (janpoo 2026-12-02 12:37; since kova_accelup_push_1207, decision 5 = A, as with it) -------


def nav_message(*, source="kovaNaviV2", active=True, off_route=False, current=True, turn=101, distance=800.0, signal_m=None,
                crossroad_m=None):
  """kovaNavigation as plannerd reads it; turn 101 (exit right) is not a turn, so it alone does not hold the raise."""
  msg = messaging.new_message("kovaNavigation")
  nav = msg.kovaNavigation
  nav.source = source
  nav.guidanceActive, nav.offRoute = active, off_route
  nav.current.valid = current
  nav.current.turnType = turn if current else -1
  nav.current.distanceM = distance
  if signal_m is not None:
    nav.trafficSignalDistanceM = signal_m
  if crossroad_m is not None:
    nav.crossroadDistanceM = crossroad_m
  return messaging.log_from_bytes(msg.to_bytes()).kovaNavigation


def test_no_guidance_cases():
  t0 = 1_000_000_000

  def known(navigation, now=t0):
    ahead = fa.TurnAhead()
    if navigation is not None:
      ahead.receive(navigation, t0)
    return ahead.known(now)
  assert known(nav_message())
  assert not known(nav_message(active=False))  # guidance not started in the app
  assert not known(nav_message(source="none")) and not known(nav_message(source="kovaNaviLegacy"))  # no v2 app linked
  assert not known(nav_message(current=False))  # no guide point (navcamd drops it 4 s after the last one)
  assert not known(None)  # no kovaNavigation
  assert known(nav_message(), now=t0 + 1_000_000_000) and not known(nav_message(), now=t0 + 1_000_000_001)  # over 1 s old
  assert not known(nav_message(off_route=True))
  assert not fa.guidance_known(None) and not fa.guidance_known(SimpleNamespace())


# kova_accelup_push_1207 (janpoo 2026-12-07 14:01:23, decision 5 = A): without guidance the same raise values and wait as
# with it (was test_no_guidance_waits_5s_and_climbs_at_half: half of them, 0.275 / 0.35 / 0.5 / 0.225, after 5 s)
@pytest.mark.parametrize("personality,accel", [(P.relaxed, 0.55), (P.standard, 0.7), (P.aggressive, 1.0),
                                               (P.moreRelaxed, 0.45)])
def test_no_guidance_waits_3s_and_climbs_as_with_guidance(personality, accel):
  rows = drive(personality=personality, v0=kph(40), set_kph=80.0, seconds=20.0, nav_known=False)
  start = first_raise(rows)
  assert start is not None and fa.WAIT_S < start <= fa.WAIT_S + 2 * DT_MDL
  assert all(a_raise is None for t, _, _, a_raise, _ in rows if t < start)
  assert max(r[2] for r in rows) == pytest.approx(accel, abs=0.005)
  assert rows == drive(personality=personality, v0=kph(40), set_kph=80.0, seconds=20.0, nav_known=True)


# kova_accelup_push_1207 (decision 5 = A): without guidance the raise grows at the cruise jerk limit 0.6 m/s^3 as with it
# (was test_no_guidance_raise_grows_at_most_0_15_per_second: at most 0.15 m/s^3, over 2 s at least)
@pytest.mark.parametrize("personality", [P.relaxed, P.standard, P.aggressive])
@pytest.mark.parametrize("model_accel", [0.0, -0.25, 0.1])
def test_no_guidance_raise_grows_at_most_0_6_per_second_as_with_guidance(personality, model_accel):
  rows = drive(personality=personality, v0=kph(40), set_kph=80.0, seconds=16.0, nav_known=False, model_accel=model_accel)
  start = first_raise(rows)
  assert start is not None
  steps = [(b[2] - a[2]) / DT_MDL for a, b in zip(rows, rows[1:], strict=False) if b[4] == fa.RaiseState.raising]
  assert max(steps) <= fa.RAISE_JERK + 1e-6
  raises = [(b[3] - (a[3] if a[3] is not None else b[3])) / DT_MDL for a, b in zip(rows, rows[1:], strict=False)
            if b[3] is not None]
  assert max(raises) <= fa.RAISE_JERK + 1e-6
  # it reaches the raise acceleration of the level (not half of it)
  assert max(a_raise for *_, a_raise, _ in rows if a_raise is not None) == pytest.approx(fa.raise_accel(personality))
  assert rows == drive(personality=personality, v0=kph(40), set_kph=80.0, seconds=16.0, nav_known=True,
                       model_accel=model_accel)


@pytest.mark.parametrize("personality", [P.relaxed, P.standard])
def test_no_guidance_never_over_set_speed_and_fades_out(personality):
  # kova_accelup_push_1207 (decision 5 = A): it fades out on the set speed as with guidance, what is left in SETTLE_TIME_S at
  # most (before over the last 5 km/h at half the acceleration)
  for set_kph in (30.0, 56.0, 100.0):
    for gap in (2.0, 8.0, 20.0):
      rows = drive(v0=kph(set_kph - gap), set_kph=set_kph, personality=personality, seconds=60.0, nav_known=False)
      assert max(v for _, v, *_ in rows) <= kph(set_kph) + 0.01
      for _, v, _, a_raise, _ in rows:  # the raise is at most what is left to the set speed in SETTLE_TIME_S
        assert a_raise is None or a_raise <= max(0.0, kph(set_kph) - v) / fa.SETTLE_TIME_S + 1e-6
      if gap <= 8.0:
        assert rows[-1][1] >= kph(set_kph - 1.0)  # it settles on the set speed


def test_no_guidance_aggressive_overshoot_not_more_than_the_model_boost(monkeypatch):
  for set_kph in (56.0, 100.0):
    raised = max(v for _, v, *_ in drive(v0=kph(set_kph - 2), set_kph=set_kph, personality=P.aggressive, seconds=30.0,
                                         nav_known=False))
    with monkeypatch.context() as m:
      m.setattr(fa, "WAIT_S", 1e9)  # kova_accelup_push_1207: one wait with or without guidance (was NO_NAV_WAIT_S)
      before = max(v for _, v, *_ in drive(v0=kph(set_kph - 2), set_kph=set_kph, personality=P.aggressive, seconds=30.0,
                                           nav_known=False))
    assert raised <= before + 0.01


@pytest.mark.parametrize("name", list(HOLDS))
def test_no_guidance_hold_reason_stops_raise_at_once(name):
  # the hold reasons are not softened: the same frame goes back to the model value
  event, turn = HOLDS[name]
  t_on = 9.0
  rows = drive(v0=kph(40), set_kph=80.0, seconds=11.0, nav_known=False,
               event=(lambda t, sm: event(t, sm) if t >= t_on and event else None),
               turn_ahead=(lambda t, v: turn(t, v) if t >= t_on and turn else None))
  before = [r for r in rows if r[0] < t_on]
  # kova_accelup_push_1207 (decision 5 = A): the standard raise without guidance is the one with it, 0.7 (was 0.35, half)
  assert before[-1][4] == fa.RaiseState.raising and before[-1][3] == pytest.approx(fa.raise_accel(P.standard))
  first = next(r for r in rows if r[0] >= t_on)
  assert first[4] == fa.RaiseState.off and first[3] is None
  assert first[2] <= 0.0 + 1e-6


class RaiseBefore:
  """FreeRoadRaise.update of ade198ae8 (before the guidance split), kept here to compare bit for bit."""
  def __init__(self, dt):
    self.dt = dt
    self.reset()

  def reset(self):
    self.state = fa.RaiseState.off
    self.wait_s = 0.0
    self.a_raise = None
    self.reasons = ("off",)

  def update(self, *, enabled, reasons, a_e2e, v_ego, v_cruise, personality, **_):
    if not enabled or reasons:
      self.reset()
      self.reasons = reasons if enabled else ("off",)
      return a_e2e
    self.reasons = ()
    if self.state == fa.RaiseState.off:
      self.state, self.wait_s = fa.RaiseState.waiting, 0.0
    elif self.state == fa.RaiseState.waiting:
      self.wait_s += self.dt
      if self.wait_s > 3.0:
        self.state = fa.RaiseState.raising
    if self.state != fa.RaiseState.raising:
      return a_e2e
    left = v_cruise - v_ego if np.isfinite(v_cruise) and np.isfinite(v_ego) else 0.0
    target = min(fa.raise_accel(personality), left / 2.0)
    if target <= 0.0:
      self.a_raise = None
      return a_e2e
    prev = self.a_raise if self.a_raise is not None else a_e2e
    self.a_raise = min(target, prev + 0.6 * self.dt)
    return max(a_e2e, self.a_raise)


def test_with_guidance_bit_for_bit_as_before(monkeypatch):
  import random
  rng = random.Random(1202)
  new, old = fa.FreeRoadRaise(DT_MDL), RaiseBefore(DT_MDL)
  personalities = [P.relaxed, P.standard, P.aggressive, P.moreRelaxed]
  for _ in range(20000):
    kw = {"enabled": rng.random() > 0.02, "reasons": () if rng.random() > 0.05 else ("lead",),
          "a_e2e": rng.uniform(-0.3, 0.4), "v_ego": rng.uniform(3.0, 30.0), "v_cruise": rng.uniform(3.0, 31.0),
          "personality": rng.choice(personalities)}
    assert new.update(nav_known=True, **kw) == old.update(**kw)
    assert (new.state, new.wait_s, new.a_raise, new.reasons) == (old.state, old.wait_s, old.a_raise, old.reasons)
  # closed loop through the planner, with the hold reasons
  import openpilot.kovapilot.addon.longitudinal_planner as lpm  # kova_up10_1215 3부: FreeRoadRaise is made there
  cases = [{}, {"personality": P.aggressive}, {"personality": P.relaxed, "v0": kph(54)}, {"event": model_brake},
           {"event": lambda t, sm: lead(t, sm) if 5.0 <= t < 5.5 else None},
           {"turn_ahead": lambda t, v: v * 11.0 if t >= 6.0 else None}]
  for case in cases:
    now = drive(seconds=14.0, nav_known=True, **case)
    with monkeypatch.context() as m:
      m.setattr(lpm, "FreeRoadRaise", RaiseBefore)
      before = drive(seconds=14.0, nav_known=True, **case)
    assert now == before


def test_signal_and_crossroad_distances_are_recorded_but_do_not_change_the_raise():
  import openpilot.selfdrive.controls.lib.longitudinal_planner as lpm
  import openpilot.selfdrive.controls.plannerd as plannerd
  import openpilot.kovapilot.addon.plannerd as kova_plannerd  # kova_up10_1215 3부: the moved body too
  for module in (fa, lpm, kova_lp, plannerd, kova_plannerd):
    source = inspect.getsource(module)
    assert "trafficSignalDistanceM" not in source and "crossroadDistanceM" not in source

  def run(navigation):
    cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
    planner = LongitudinalPlanner(cp, init_v=kph(40))
    sm = planner_inputs(vEgo=kph(40), vCruise=80.0)
    ahead, out = fa.TurnAhead(), []
    for i in range(int(12.0 / DT_MDL)):
      now = 1_000_000_000 + i * DT_NS
      if i % 4 == 0:
        ahead.receive(navigation, now)
      set_model(sm, kph(40))
      planner.update(sm, now_ns=now, turn_ahead_m=ahead.distance(now, kph(40)), nav_known=ahead.known(now))
      out.append((float(planner.output_a_target), planner.free_raise.a_raise, int(planner.free_raise.state)))
    return out
  for active in (True, False):
    plain, marked = nav_message(active=active), nav_message(active=active, signal_m=30.0, crossroad_m=20.0)
    assert (plain.trafficSignalDistanceM, plain.crossroadDistanceM) == (-1.0, -1.0)
    assert (marked.trafficSignalDistanceM, marked.crossroadDistanceM) == (30.0, 20.0)
    raised = run(plain)
    assert raised == run(marked)
    assert any(state == fa.RaiseState.raising for *_, state in raised)


def test_guidance_late_frames_up_to_1s_keep_the_raise():
  # one late kovaNavigation frame (7cb 07:24:00.24) or a gap of up to 1 s: the raise is as if the guidance stayed
  steady = drive(seconds=16.0, nav_known=True)
  assert any(state == fa.RaiseState.raising for *_, state in steady)
  for start, frames in ((6.0, 1), (7.0, 3), (8.0, 20), (9.0, 1)):
    gap = drive(seconds=16.0, nav_known=lambda t, s=start, n=frames: not (s - 1e-9 <= t < s + n * DT_MDL - 1e-9))
    assert gap == steady


def test_guidance_gone_after_more_than_1s_raises_as_with_guidance():
  # kova_accelup_push_1207 (decision 5 = A): no guidance hold any more (was test_guidance_gone_after_more_than_1s: gone after
  # more than 1 s missing, back at once); gone for longer, back or never seen, the raise is the same
  steady = drive(seconds=16.0, nav_known=True)
  assert any(state == fa.RaiseState.raising for *_, state in steady)
  assert drive(seconds=16.0, nav_known=lambda t: t < 6.0) == steady  # gone at 6 s, for 10 s
  assert drive(seconds=16.0, nav_known=lambda t: not 6.0 <= t < 8.5) == steady  # 2.5 s missing, then back
  assert drive(seconds=16.0, nav_known=False) == steady  # never seen
  # the hold reasons still stop the raise at once
  raiser = fa.FreeRoadRaise(DT_MDL)
  assert raiser.update(enabled=True, reasons=("lead",), a_e2e=0.0, v_ego=10.0, v_cruise=20.0,
                       personality=P.standard, nav_known=False) == 0.0
  assert raiser.state == fa.RaiseState.off and raiser.a_raise is None


def switch_rows(nav_at, *, personality=P.standard, seconds=26.0, v0=40 / 3.6, set_kph=110.0, model_accel=0.0, event=None):
  return drive(seconds=seconds, v0=v0, set_kph=set_kph, personality=personality, model_accel=model_accel, event=event,
               nav_known=nav_at)


@pytest.mark.parametrize("personality", [P.relaxed, P.standard, P.aggressive])
@pytest.mark.parametrize("first", [True, False])
def test_guidance_switch_does_not_move_the_raise(personality, first):
  # kova_accelup_push_1207 (decision 5 = A): a guidance change while raising (gone or back) leaves the raise as it is (was
  # test_guidance_switch_moves_the_raise_at_most_0_15_per_second: it moved to the other value at 0.15 m/s^2 per second)
  t_switch = 12.0
  rows = switch_rows(lambda t: first if t < t_switch else not first, personality=personality)
  before = [r for r in rows if r[0] < t_switch]
  after = [r for r in rows if r[0] >= t_switch]
  assert before[-1][4] == fa.RaiseState.raising
  assert before[-1][3] == pytest.approx(fa.raise_accel(personality))
  assert after[0][3] == pytest.approx(fa.raise_accel(personality))
  assert rows == switch_rows(lambda t: True, personality=personality)
  assert max(v for _, v, *_ in rows) <= kph(110.0) + 0.01


def test_guidance_switch_near_the_set_speed_still_settles():
  for first in (True, False):
    rows = switch_rows(lambda t, f=first: f if t < 7.0 else not f, v0=kph(52), set_kph=56.0, seconds=40.0)
    assert max(v for _, v, *_ in rows) <= kph(56.0) + 0.01
    assert rows[-1][1] >= kph(55.0)
    for _, v, _, a_raise, _ in rows:  # never more than what is left to the set speed in 2 s
      assert a_raise is None or a_raise <= max(0.0, kph(56.0) - v) / fa.SETTLE_TIME_S + 1e-6


@pytest.mark.parametrize("name", list(HOLDS))
def test_guidance_switch_hold_reason_stops_raise_at_once(name):
  event, turn = HOLDS[name]
  # the guidance is missing from 12.0; the raise stays on 0.7 as with guidance (kova_accelup_push_1207, decision 5 = A; it
  # was moving from 0.7 to 0.35 there)
  t_on = 13.5
  rows = drive(v0=kph(40), set_kph=90.0, seconds=15.0, nav_known=lambda t: t < 12.0,
               event=(lambda t, sm: event(t, sm) if t >= t_on and event else None),
               turn_ahead=(lambda t, v: turn(t, v) if t >= t_on and turn else None))
  last = [r for r in rows if r[0] < t_on][-1]
  assert last[4] == fa.RaiseState.raising and last[3] == pytest.approx(fa.raise_accel(P.standard))
  first = next(r for r in rows if r[0] >= t_on)
  assert first[4] == fa.RaiseState.off and first[3] is None and first[2] <= 0.0 + 1e-6


class RaiseCf2:
  """FreeRoadRaise.update of 356f92736 (no guidance hold), kept here to compare bit for bit with a steady guidance."""
  def __init__(self, dt):
    self.dt = dt
    self.reset()

  def reset(self):
    self.state = fa.RaiseState.off
    self.wait_s = 0.0
    self.a_raise = None
    self.reasons = ("off",)

  def update(self, *, enabled, reasons, a_e2e, v_ego, v_cruise, personality, nav_known=False):
    if not enabled or reasons:
      self.reset()
      self.reasons = reasons if enabled else ("off",)
      return a_e2e
    self.reasons = ()
    if self.state == fa.RaiseState.off:
      self.state, self.wait_s = fa.RaiseState.waiting, 0.0
    elif self.state == fa.RaiseState.waiting:
      self.wait_s += self.dt
      if self.wait_s > (3.0 if nav_known else 5.0):
        self.state = fa.RaiseState.raising
    if self.state != fa.RaiseState.raising:
      return a_e2e
    left = v_cruise - v_ego if np.isfinite(v_cruise) and np.isfinite(v_ego) else 0.0
    if nav_known:
      target = min(fa.raise_accel(personality), left / 2.0)
      step = 0.6 * self.dt
    else:
      accel = fa.raise_accel(personality) / 2  # 356f92736 no_nav_raise_accel (half), gone since decision 5 = A
      target = min(accel, accel * left / (5.0 / 3.6), left / 2.0)
      step = min(0.15, accel / 2.0) * self.dt
    if target <= 0.0:
      self.a_raise = None
      return a_e2e
    prev = self.a_raise if self.a_raise is not None else a_e2e
    self.a_raise = min(target, prev + step)
    return max(a_e2e, self.a_raise)


@pytest.mark.parametrize("nav", [True, False])
def test_steady_guidance_bit_for_bit_as_356f92736(monkeypatch, nav):
  # kova_accelup_push_1207 (decision 5 = A): with or without guidance bit for bit as 356f92736 with guidance (without it
  # this compared with the 356f92736 path without guidance)
  import random
  rng = random.Random(1203 + nav)
  new, old = fa.FreeRoadRaise(DT_MDL), RaiseCf2(DT_MDL)
  personalities = [P.relaxed, P.standard, P.aggressive, P.moreRelaxed]
  for _ in range(20000):
    kw = {"enabled": rng.random() > 0.02, "reasons": () if rng.random() > 0.05 else ("lead",),
          "a_e2e": rng.uniform(-0.3, 0.4), "v_ego": rng.uniform(3.0, 30.0), "v_cruise": rng.uniform(3.0, 31.0),
          "personality": rng.choice(personalities)}
    assert new.update(nav_known=nav, **kw) == old.update(nav_known=True, **kw)
    assert (new.state, new.wait_s, new.a_raise, new.reasons) == (old.state, old.wait_s, old.a_raise, old.reasons)
  import openpilot.kovapilot.addon.longitudinal_planner as lpm  # kova_up10_1215 3부: FreeRoadRaise is made there
  for case in ({}, {"personality": P.aggressive}, {"event": model_brake}, {"v0": kph(54)}):
    now = drive(seconds=14.0, nav_known=nav, **case)
    with monkeypatch.context() as m:
      m.setattr(lpm, "FreeRoadRaise", RaiseCf2)
      before = drive(seconds=14.0, nav_known=True, **case)
    assert now == before
