"""kova_accelup_1207 (janpoo 2026-12-07 11:58:11 '전체적으로 각 운전 성향별 가속도를 조금씩 올렸으면해 목표 속도까지 도달하기에
4단계에서도 너무 느린 느낌', 12:48:08 '1. A'): every driving personality accelerates a little more towards the set speed.

- Free road raise (free_accel.RAISE_ACCEL) 1.0 / 0.7 / 0.55 / 0.45 m/s^2 on levels 1-4 (before 0.8 / 0.5 / 0.3 / 0.3), the
  same with or without navigation guidance (kova_accelup_push_1207, janpoo 14:01:23 decision 5 = A; before, half of it
  without guidance, 0.4 / 0.25 / 0.15 / 0.15).
- Cruise acceleration cap (personality_weights.CRUISE_ACCEL_LIMITS) of levels 3 and 4: 1.6 to 1.1 and 1.3 to 0.9 m/s^2 between
  40 and 80 km/h (before 1.4 to 0.9 and 1.1 to 0.7); levels 1 and 2 ACCEL_MAX, the deceleration a_min unchanged.
- Launch cap (LAUNCH_PROFILE accel_cap) of levels 2-4: 2.0 / 1.6 / 1.3 m/s^2 (before 1.8 / 1.4 / 1.1); the rises, the turn
  tables, the waits and jerks of the raise, the MPC weights and the cruise jerk limits are unchanged.
- A lead still holds the raise as before: the narrower lead rule (janpoo 12:48:08 '2. A') was left out because a far lead
  that slows down then ends the raise within one frame (simulated jerk up to 18 m/s^3, NOTE 12:58 judgement).

KOVA: 칸별 가속 조금 올림(12/07 kova_accelup_1207) — 빈 길 올림 1.0/0.7/0.55/0.45(안내와 관계없이 같음), 3·4칸 크루즈 상한 1.6→1.1·1.3→0.9,
출발 상한 2~4칸 2.0/1.6/1.3. 칸 순서·감속·회전 표·앞차 쉼은 그대로.
"""
from contextlib import contextmanager
import dataclasses

import pytest
from opendbc.car.interfaces import ACCEL_MAX

from openpilot.cereal import log
import openpilot.kovapilot.config.personality_weights as pw
from openpilot.kovapilot.longitudinal import free_accel as fa
from openpilot.kovapilot.longitudinal import model_yield
from openpilot.kovapilot.longitudinal.launch_profile import TurnReaction
from openpilot.kovapilot.tests.test_free_road_raise import drive, kph
import openpilot.selfdrive.controls.lib.longitudinal_planner as lp


@pytest.fixture(autouse=True)
def _free_raise_alone(monkeypatch):
  # KOVA id4-meb model yield (geniu 2026-12-15): these tests check the free road raise alone; the model yield is off here
  # (it never confirms) and is tested with the free road raise in test_model_yield_1215.py
  monkeypatch.setattr(model_yield, "YIELD_CONFIRM_S", float("inf"))

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
RAISE = {P.aggressive: 1.0, P.standard: 0.7, P.relaxed: 0.55, P.moreRelaxed: 0.45}
RAISE_BEFORE = {P.aggressive: 0.8, P.standard: 0.5, P.relaxed: 0.3, P.moreRelaxed: 0.3}
DECEL = {P.aggressive: -0.8, P.standard: -0.5, P.relaxed: -0.4, P.moreRelaxed: -0.3}
CRUISE = {P.aggressive: (ACCEL_MAX, ACCEL_MAX), P.standard: (ACCEL_MAX, ACCEL_MAX), P.relaxed: (1.6, 1.1), P.moreRelaxed: (1.3, 0.9)}
CRUISE_BEFORE = {P.aggressive: (ACCEL_MAX, ACCEL_MAX), P.standard: (ACCEL_MAX, ACCEL_MAX), P.relaxed: (1.4, 0.9),
                 P.moreRelaxed: (1.1, 0.7)}
LAUNCH = {P.aggressive: (None, 2.0), P.standard: (2.0, 2.0), P.relaxed: (1.3, 1.6), P.moreRelaxed: (0.8, 1.3)}  # (rise, cap)
LAUNCH_CAP_BEFORE = {P.aggressive: 2.0, P.standard: 1.8, P.relaxed: 1.4, P.moreRelaxed: 1.1}


def key(table, level):
  return next(k for k in table if int(k) == int(level))


@contextmanager
def values_before(monkeypatch):
  """The values of 3d89349d7 (before kova_accelup_1207) in the same tables."""
  with monkeypatch.context() as m:
    for level in LEVELS:
      m.setitem(fa.RAISE_ACCEL, key(fa.RAISE_ACCEL, level), RAISE_BEFORE[level])
      k = key(pw.CRUISE_ACCEL_LIMITS, level)
      m.setitem(pw.CRUISE_ACCEL_LIMITS, k, pw.CruiseAccelLimits(DECEL[level], *CRUISE_BEFORE[level]))
      k = key(pw.LAUNCH_PROFILE, level)
      m.setitem(pw.LAUNCH_PROFILE, k, dataclasses.replace(pw.LAUNCH_PROFILE[k], accel_cap=LAUNCH_CAP_BEFORE[level]))
    m.setattr(fa, "RAISE_ACCEL_DEFAULT", 0.5)
    yield


def test_raise_values_by_level():
  for level in LEVELS:
    assert fa.raise_accel(level) == RAISE[level]
  # kova_accelup_push_1207 (janpoo 14:01:23, decision 5 = A): the same with or without guidance, no half of it any more
  assert not hasattr(fa, "no_nav_raise_accel") and not hasattr(fa, "NO_NAV_RAISE_ACCEL")
  # unknown or missing: standard, as before
  assert fa.raise_accel(None) == fa.RAISE_ACCEL_DEFAULT == fa.raise_accel(P.standard)
  values = [RAISE[level] for level in LEVELS]
  assert values == sorted(values, reverse=True) and len(set(values)) == 4  # level 1 most, level 4 least
  for level in LEVELS:
    assert RAISE[level] > RAISE_BEFORE[level]  # a little more on every level


def test_cruise_and_launch_caps_by_level():
  for level in LEVELS:
    low, high = CRUISE[level]
    assert pw.CRUISE_ACCEL_LIMITS[level].a_min == DECEL[level]  # slowing down unchanged
    for v_kph, cap in ((0, low), (30, low), (40, low), (60, (low + high) / 2), (80, high), (130, high)):
      a_min, a_max = pw.cruise_accel_limits(level, kph(v_kph))
      assert a_min == DECEL[level]
      assert a_max == pytest.approx(cap, abs=1e-9)
    rise, cap = LAUNCH[level]
    assert (pw.LAUNCH_PROFILE[level].jerk, pw.LAUNCH_PROFILE[level].accel_cap) == (rise, cap)
    assert cap >= LAUNCH_CAP_BEFORE[level] and cap <= ACCEL_MAX
  # levels 3 and 4: the cruise cap up to 40 km/h is the launch cap of the level (the design of kova_personaccel_1204)
  for level in (P.relaxed, P.moreRelaxed):
    assert pw.cruise_accel_limits(level, kph(40))[1] == pytest.approx(pw.LAUNCH_PROFILE[level].accel_cap)
  assert tuple(pw.CRUISE_ACCEL_LIMITS[P.standard]) == (lp.A_CRUISE_MIN, ACCEL_MAX, ACCEL_MAX)  # level 2 as before


def test_turn_tables_and_other_values_unchanged():
  assert pw.TURN_PROFILE == {P.aggressive: TurnReaction(None, 2.0), P.standard: TurnReaction(1.6, 1.6),
                             P.relaxed: TurnReaction(1.0, 1.2), P.moreRelaxed: TurnReaction(0.6, 0.9)}
  assert {int(k): tuple(v) for k, v in pw.TURN_CRUISE_ACCEL_LIMITS.items()} == {
    0: (-0.8, ACCEL_MAX, ACCEL_MAX), 1: (-0.5, ACCEL_MAX, ACCEL_MAX), 2: (-0.4, 1.2, 0.8), 3: (-0.3, 0.9, 0.6)}
  assert {int(k): v for k, v in pw.TURN_MPC_JERK_FACTOR.items()} == {0: 0.5, 1: 1.0, 2: 1.0, 3: 1.0}
  assert {int(k): v for k, v in pw.MPC_JERK_FACTOR.items()} == {0: 0.3, 1: 0.8, 2: 0.85, 3: 0.9}
  for level in LEVELS:
    r = pw.LAUNCH_PROFILE[level]
    assert (r.start_hold_ns, r.lead_hold_ns, r.creep_accel) == (0, None, None)  # kova_relaunch_1207, unchanged
    assert r.turn == pw.TURN_PROFILE[level]
  assert (fa.WAIT_S, fa.RAISE_JERK, fa.SETTLE_TIME_S) == (3.0, 0.6, 2.0)
  # kova_accelup_push_1207 (decision 5 = A): no separate wait, jerk, ramp, fade, hold or switch rate without guidance (were
  # 5.0 s, 0.15 m/s^3, 2.0 s, 5 km/h, 1.0 s, 0.15 m/s^2 per second)
  assert not [name for name in dir(fa) if name.startswith("NO_NAV_") or name in ("NAV_LOST_HOLD_S", "NAV_SWITCH_RATE")]
  assert (fa.MODEL_DECEL_MIN, fa.TURN_TIME_S) == (-0.3, 12.0)
  assert lp.J_CRUISE_VALS == [1.6, 1.2, 0.8, 0.6] and lp.J_CRUISE_BP == [0., 10.0, 25., 40.]
  assert lp.A_CRUISE_MIN == -0.5
  # id4-meb 2026-12-16: the aggressive-only 0.1 m/s^2 boost is replaced by upstream v1.0 AccelBoost (test_accel_boost_1216.py)
  assert not hasattr(lp, "AGGRESSIVE_ACCEL_BOOST")


def reach(rows, set_kph):
  return next((t for t, v, *_ in rows if v >= kph(set_kph - 1.0)), None)


@pytest.mark.parametrize("nav", (True, False))
def test_climb_is_sooner_on_every_level_and_keeps_the_order(nav, monkeypatch):
  # closed loop (test_free_road_raise.drive), no lead, the model holding its speed: 60 -> 80 km/h
  new, before = {}, {}
  for level in LEVELS:
    rows = drive(personality=level, v0=kph(60), set_kph=80.0, seconds=60.0, nav_known=nav)
    with values_before(monkeypatch):
      rows_before = drive(personality=level, v0=kph(60), set_kph=80.0, seconds=60.0, nav_known=nav)
    new[level], before[level] = reach(rows, 80.0), reach(rows_before, 80.0)
    assert new[level] is not None and before[level] is not None
    assert new[level] < before[level]
    raised = max(a_raise for *_, a_raise, _ in rows if a_raise is not None)
    assert raised == pytest.approx(RAISE[level], abs=1e-6)  # kova_accelup_push_1207 (decision 5 = A): with or without guidance
    top, top_before = max(v for _, v, *_ in rows), max(v for _, v, *_ in rows_before)
    assert top <= max(top_before, kph(80.0)) + 0.01  # not further over the set speed than before (level 1: the model boost)
  times = [new[level] for level in LEVELS]
  assert times[0] < times[1] < times[2] < times[3]  # level 1 first, level 4 last


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("nav", (True, False))
def test_slowing_down_is_as_before(level, nav, monkeypatch):
  # 100 -> 80 km/h: every frame until the car is at the set speed is the one of before (output, raise, state)
  rows = drive(personality=level, v0=kph(100), set_kph=80.0, seconds=30.0, nav_known=nav)
  with values_before(monkeypatch):
    rows_before = drive(personality=level, v0=kph(100), set_kph=80.0, seconds=30.0, nav_known=nav)
  until = next(i for i, (_, v, *_) in enumerate(rows_before) if v <= kph(80.0))
  assert until > 20
  assert rows[:until] == rows_before[:until]
  assert min(a for _, _, a, *_ in rows) == pytest.approx(min(a for _, _, a, *_ in rows_before), abs=1e-9)


def far_faster_lead(t, sm):
  ld = sm["radarState"].leadOne
  v = sm["carState"].vEgo
  ld.present, ld.dRel, ld.vLead, ld.vLeadK, ld.vRel, ld.radar, ld.modelProb = True, 100.0, v + kph(30), v + kph(30), kph(30), True, 1.0


@pytest.mark.parametrize("level", LEVELS)
def test_a_lead_still_holds_the_raise(level):
  # janpoo 12:48:08 '2. A' (a far, faster lead would not hold) is not in: any lead holds the raise as before
  rows = drive(personality=level, v0=kph(60), set_kph=80.0, seconds=12.0, event=far_faster_lead)
  assert all(a_raise is None and state == fa.RaiseState.off for *_, a_raise, state in rows)
  reasons = fa.hold_reasons(a_e2e=0.0, should_stop_e2e=False, model=None, radar_state=log.RadarState.new_message(
    leadOne={"present": True, "dRel": 100.0, "vLead": 30.0}), capped=False, turn_ahead_m=None, v_ego=15.0, standstill=False)
  assert "lead" in reasons
