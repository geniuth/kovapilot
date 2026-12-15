"""KOVA id4-meb model yield (geniu 2026-12-15, kovapilot/longitudinal/model_yield.py): with a lead pulling away or with
nothing ahead, the model candidate is lifted towards the lowest of the other candidates (lead MPC, cruise, speed caps),
which stay in the minimum. Closed loop: the planner output becomes the car's acceleration after the actuator delay."""
from types import SimpleNamespace

import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import model_yield as my
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import HOLDS, kph, set_model
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

P = log.LongitudinalPersonality
DT_NS = int(DT_MDL * 1e9)
DELAY_S = 0.5  # the VW MEB longitudinalActuatorDelay
V0 = 50 / 3.6
LEAD_TOP = 90 / 3.6


def follow(*, scenario, seconds=20.0, v0=V0, set_kph=100.0, personality=P.standard, model_accel=0.0, enabled=True,
           monkeypatch=None, lead_accel=1.0, lead_top=LEAD_TOP, event=None, brand=None):
  """A lead at the following distance at equal speed. scenario: 'accel' (the lead accelerates from 2 s), 'leave' (gone at
  2 s), 'brake' (accelerates from 2 s, brakes from 6 s), 'none' (no lead). Returns (t, v, a, gap or None, yield state)."""
  if not enabled:
    monkeypatch.setattr(my, "YIELD_CONFIRM_S", float("inf"))
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=DELAY_S)
  if brand is not None:
    cp.brand = brand
  planner = LongitudinalPlanner(cp, init_v=v0)
  sm = planner_inputs(vEgo=v0, vCruise=set_kph)
  sm["selfdriveState"].personality = personality
  pipe = [0.0] * max(1, int(round(DELAY_S / DT_MDL)))
  v = v0
  x_lead, v_lead = get_T_FOLLOW(personality) * v0 + STOP_DISTANCE, v0
  rows = []
  for i in range(int(seconds / DT_MDL)):
    t = i * DT_MDL
    a_lead = 0.0
    if scenario in ("accel", "brake") and t >= 2.0 and v_lead < lead_top:
      a_lead = lead_accel
    if scenario == "brake" and t >= 6.0:
      a_lead = -2.0 if v_lead > 0.0 else 0.0
    v_lead = max(0.0, v_lead + a_lead * DT_MDL)
    x_lead += (v_lead - v) * DT_MDL
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, pipe[-1], False
    set_model(sm, v, model_accel)
    sm["radarState"] = log.RadarState.new_message()
    present = scenario != "none" and not (scenario == "leave" and t >= 2.0)
    if present:
      lead = sm["radarState"].leadOne
      lead.present, lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = True, x_lead, v_lead, v_lead, v_lead - v
      # radard: aLeadTau 1.5 while |aLeadK| < 0.5, else it decays to 0 (0.45 s filter; here at once)
      lead.aLeadK, lead.aLeadTau, lead.modelProb = a_lead, 1.5 if abs(a_lead) < 0.5 else 0.0, 0.9
    if event is not None:
      event(t, sm)
    planner.update(sm, now_ns=1_000_000_000 + i * DT_NS)
    a = float(planner.output_a_target)
    rows.append((t, v, a, x_lead if present else None, planner.model_yield.state))
    pipe = [a] + pipe[:-1]
    v = max(0.0, v + pipe[-1] * DT_MDL)
  return rows


def first(rows, cond):
  return next((r[0] for r in rows if cond(r)), None)


@pytest.mark.parametrize("model_accel", [0.0, 0.3])
def test_lead_accelerating_is_followed(model_accel, monkeypatch):
  rows = follow(scenario="accel", model_accel=model_accel)
  # the lead goes from 50 to 90 km/h from 2 s; the car follows within about 1.2 s and reaches 70 km/h before 11 s
  assert first(rows, lambda r: r[0] > 2.0 and r[2] > 0.3) <= 3.3
  assert first(rows, lambda r: r[1] >= kph(70)) < 11.0
  assert max(r[3] for r in rows) < 60.0  # the gap stays near the following distance
  with monkeypatch.context() as m:
    before = follow(scenario="accel", model_accel=model_accel, enabled=False, monkeypatch=m)
  # before: the model value was the minimum (0: no acceleration at all, 0.3: no more than 0.3) and the gap opened wide
  assert max(r[2] for r in before) <= model_accel + 1e-6
  assert max(r[3] for r in before) > 100.0


def _gap_ratio(rows, personality=P.standard):
  t_follow = get_T_FOLLOW(personality)
  return min(gap / (t_follow * v + STOP_DISTANCE) for _, v, _, gap, _ in rows if gap is not None)


@pytest.mark.parametrize("lead_accel", [1.0, 2.0])
def test_braking_lead_gap_as_with_the_mpc_alone(lead_accel, monkeypatch):
  # the lead accelerates, then brakes at 2 m/s^2 to a stop. The lift never asks more than the other candidates, so the
  # car keeps the gap the lead MPC keeps without a limiting model (model 2 m/s^2) and stops behind the lead.
  rows = follow(scenario="brake", seconds=28.0, lead_accel=lead_accel)
  with monkeypatch.context() as m:
    mpc_alone = follow(scenario="brake", seconds=28.0, lead_accel=lead_accel, enabled=False, monkeypatch=m, model_accel=2.0)
  assert _gap_ratio(rows) >= _gap_ratio(mpc_alone) - 0.02
  assert _gap_ratio(rows) >= 0.85
  assert rows[-1][1] < 0.1 and rows[-1][3] >= STOP_DISTANCE - 0.5


def test_lead_braking_releases_the_lift():
  rows = follow(scenario="brake", seconds=12.0)
  assert any(r[4] == my.YieldState.yielding for r in rows if 3.0 < r[0] < 6.0)
  # the lead brakes at 2 m/s^2 from 6 s: the lift is released on that frame (no longer pulling away) and is gone
  # within RELEASE_JERK; the lead MPC brakes the car meanwhile
  assert next(r for r in rows if r[0] >= 6.0)[4] != my.YieldState.yielding
  assert all(r[4] == my.YieldState.off for r in rows if r[0] > 6.0 + 1.0)
  assert first(rows, lambda r: r[0] > 6.0 and r[2] < -0.3) < 8.0


@pytest.mark.parametrize("model_accel", [0.0, 0.3])
def test_lead_leaving_accelerates_soon(model_accel, monkeypatch):
  rows = follow(scenario="leave", model_accel=model_accel)
  # the lead is gone at 2 s: the yield confirms in 0.5 s, the car accelerates soon, not after the 3 s free raise wait
  assert first(rows, lambda r: r[0] > 2.0 and r[2] > 0.3) <= 2.0 + my.YIELD_CONFIRM_S + 0.5
  assert first(rows, lambda r: r[1] >= kph(70)) < 8.5
  with monkeypatch.context() as m:
    before = follow(scenario="leave", model_accel=0.0, enabled=False, monkeypatch=m)
  assert first(before, lambda r: r[0] > 2.0 and r[2] > 0.3) >= 5.0


@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed, P.moreRelaxed])
def test_accel_never_above_personality_limit(personality):
  rows = follow(scenario="none", v0=kph(30), set_kph=120.0, personality=personality, seconds=25.0)
  for _, v, a, _, _ in rows:
    assert a <= my.yield_accel_max(personality, v) + 0.02


@pytest.mark.parametrize("personality", [P.standard, P.relaxed, P.moreRelaxed])
def test_never_over_set_speed(personality):
  for set_kph in (30.0, 56.0, 100.0):
    for gap in (2.0, 8.0, 30.0):
      rows = follow(scenario="none", v0=kph(set_kph - gap), set_kph=set_kph, personality=personality, seconds=30.0)
      assert max(r[1] for r in rows) <= kph(set_kph) + 0.1, (set_kph, gap)


def test_aggressive_overshoot_as_before(monkeypatch):
  # aggressive adds AGGRESSIVE_ACCEL_BOOST (0.1 m/s^2) to the model value as before; the yield adds no more overshoot
  for set_kph in (56.0, 100.0):
    for gap in (2.0, 8.0):
      rows = follow(scenario="none", v0=kph(set_kph - gap), set_kph=set_kph, personality=P.aggressive, seconds=30.0)
      with monkeypatch.context() as m:
        before = follow(scenario="none", v0=kph(set_kph - gap), set_kph=set_kph, personality=P.aggressive, seconds=30.0,
                        enabled=False, monkeypatch=m)
      over, over_before = max(r[1] for r in rows) - kph(set_kph), max(r[1] for r in before) - kph(set_kph)
      assert over <= max(over_before, 0.0) + kph(0.5), (set_kph, gap)


@pytest.mark.parametrize("name", [name for name in HOLDS if name != "lead"])
def test_hold_reason_returns_the_model_value_at_once(name):
  event, turn = HOLDS[name]
  t_on = 4.0

  def at(t, sm):
    if t >= t_on and event is not None:
      event(t, sm)

  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=DELAY_S)
  planner = LongitudinalPlanner(cp, init_v=kph(40))
  sm = planner_inputs(vEgo=kph(40), vCruise=100.0)
  sm["selfdriveState"].personality = P.standard  # no aggressive model boost
  v, rows = kph(40), []
  for i in range(int(5.0 / DT_MDL)):
    t = i * DT_MDL
    sm["carState"].vEgo = v
    set_model(sm, v, 0.0)
    sm["radarState"] = log.RadarState.new_message()
    at(t, sm)
    ta = turn(t, v) if turn is not None and t >= t_on else None
    planner.update(sm, now_ns=1_000_000_000 + i * DT_NS, turn_ahead_m=ta)
    rows.append((t, float(planner.output_a_target), planner.model_yield.state, planner.model_yield.a_yield))
    v += rows[-1][1] * DT_MDL
  before = [r for r in rows if r[0] < t_on]
  assert before[-1][2] == my.YieldState.yielding and before[-1][3] > 0.3
  on = next(r for r in rows if r[0] >= t_on)
  assert on[2] == my.YieldState.off and on[3] is None
  assert on[1] <= 0.0 + 1e-6  # the model value (or below) on that same frame


def test_closing_lead_never_starts_the_yield():
  rows = follow(scenario="none", seconds=6.0, event=lambda t, sm: _closing_lead(sm))
  assert all(r[4] != my.YieldState.yielding for r in rows)
  assert max(r[2] for r in rows) <= 1e-6


def _closing_lead(sm):
  v = sm["carState"].vEgo
  lead = sm["radarState"].leadOne
  lead.present, lead.dRel, lead.vLead, lead.vRel, lead.aLeadK, lead.aLeadTau, lead.modelProb = \
    True, 80.0, v - 2.0, -2.0, 0.0, 1.5, 0.9


def test_lead_dropout_for_a_frame_does_not_start_it():
  # a lead missing for under YIELD_CONFIRM_S (a radar dropout) does not start the yield
  def blink(t, sm):
    if not (2.0 <= t < 2.3):
      _closing_lead(sm)
  rows = follow(scenario="none", seconds=4.0, event=blink)
  assert all(r[4] != my.YieldState.yielding for r in rows)


def test_off_with_the_stock_planner_only():
  rows = follow(scenario="leave", brand="tesla", seconds=6.0)
  assert all(r[4] == my.YieldState.off for r in rows)


def test_lead_pulling_away_thresholds():
  def lead(**kw):
    base = {"present": True, "dRel": 40.0, "vRel": 0.0, "aLeadK": 0.0}
    return SimpleNamespace(**(base | kw))
  v, tf = 15.0, 1.45
  assert my.lead_pulling_away(SimpleNamespace(present=False), v, tf, STOP_DISTANCE, active=False)
  assert not my.lead_pulling_away(lead(), v, tf, STOP_DISTANCE, active=False)  # equal speed: not pulling away
  assert my.lead_pulling_away(lead(vRel=0.6), v, tf, STOP_DISTANCE, active=False)
  assert my.lead_pulling_away(lead(aLeadK=0.4, vRel=-0.2), v, tf, STOP_DISTANCE, active=False)
  assert not my.lead_pulling_away(lead(aLeadK=0.4, vRel=-0.5), v, tf, STOP_DISTANCE, active=False)
  assert not my.lead_pulling_away(lead(vRel=1.0, dRel=20.0), v, tf, STOP_DISTANCE, active=False)  # too close
  # keep: equal speed at the following distance is kept; closing or braking is not
  assert my.lead_pulling_away(lead(), v, tf, STOP_DISTANCE, active=True)
  assert not my.lead_pulling_away(lead(vRel=-0.5), v, tf, STOP_DISTANCE, active=True)
  assert not my.lead_pulling_away(lead(aLeadK=-0.8), v, tf, STOP_DISTANCE, active=True)
  assert not my.lead_pulling_away(lead(dRel=float("nan"), vRel=1.0), v, tf, STOP_DISTANCE, active=False)


def test_yield_accel_max_by_personality_and_speed():
  assert my.yield_accel_max(P.standard, kph(30)) == pytest.approx(1.6)
  assert my.yield_accel_max(P.standard, kph(60)) == pytest.approx(1.35)
  assert my.yield_accel_max(P.standard, kph(100)) == pytest.approx(1.1)
  assert my.yield_accel_max(P.moreRelaxed, kph(100)) == pytest.approx(0.7)
  assert my.yield_accel_max(None, kph(30)) == pytest.approx(1.6)  # unknown: standard
