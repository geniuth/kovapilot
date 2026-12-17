"""Reaching the set speed follows the driving personality (kova_personaccel_1204, janpoo 2026-12-04 00:48 '설정 속도에 맞추기
위한 가속과 감속은 driving personality에 따라 변화되지? 아니라면 변화될 수 있게 해줘. 추천 가속도는 너가 정해').

Before, the planner cruise candidate towards carState.vCruise (longitudinal_planner.get_cruise_accel) was clipped to
A_CRUISE_MIN -0.5 and ACCEL_MAX 2.0 m/s^2 on every level, so slowing down to a lower set speed took at most 0.5 m/s^2 on every
level. Now personality_weights.CRUISE_ACCEL_LIMITS clips it: slowing down at most 0.8 / 0.5 / 0.4 / 0.3 m/s^2, accelerating
at most 2.0 / 2.0 / 1.6 / 1.3 m/s^2 up to 40 km/h and 2.0 / 2.0 / 1.1 / 0.9 m/s^2 from 80 km/h (kova_accelup_1207, janpoo
2026-12-07 11:58:11 '1. A'; 1.4 / 1.1 and 0.9 / 0.7 before, kova_launchaccel_1205; 1.2 / 0.9 and 0.8 / 0.6 before that).
Standard (level 2), the time
before selfdriveState is received and a forced deceleration keep A_CRUISE_MIN and ACCEL_MAX, so level 2 is frame for frame as
before. The cruise jerk limits, the speed caps and the plannerd CameraRuntime / CurveLimits values do not change.

KOVA: 설정 속도에 맞추는 감속(1~4칸 0.8/0.5/0.4/0.3)과 가속 상한(3칸 1.6→1.1, 4칸 1.3→0.9(12/07 kova_accelup_1207, 전 1.4→0.9·1.1→0.7,
12/05 전 1.2→0.8·0.9→0.6), 1·2칸 2.0)이 주행 성향을 따른다.
2칸·selfdriveState 못 받음·강제 감속은 지금과 프레임마다 같다.
"""
import inspect
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass

import numpy as np
import pytest
from opendbc.car.interfaces import ACCEL_MAX
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.kovapilot.addon import plannerd as kova_plannerd  # kova_up10_1215 3부: plannerd's KOVA body moved there
from openpilot.common.realtime import DT_MDL
import openpilot.kovapilot.config.personality_weights as pw
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import set_model
from openpilot.selfdrive.controls import plannerd
import openpilot.kovapilot.addon.longitudinal_planner as lp  # kova_up10_1215 3부: the planner's KOVA blocks moved there
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_FORCE_DECEL_MIN  # kova_up10_1215 4부: comma #39574 followed
from openpilot.selfdrive.controls.lib.longitudinal_planner import (A_CRUISE_MIN, A_SPEED_CAP_MIN, CRUISE_ACCEL_RESPONSE_TIME,
                                                                   J_CRUISE_BP, J_CRUISE_VALS, LongitudinalPlanner, get_cruise_accel)
from openpilot.kovapilot.config import upstream_v10  # geniu 2026-12-17: the master-jh free road switches below


@pytest.fixture(autouse=True)
def _master_jh_free_road(monkeypatch):
  # geniu 2026-12-17: these check our free road raise (and the old aggressive +0.1), which upstream_v10 now turns off for comma
  # 1.0's AccelBoost; here with the master-jh switches. KOVA: 빈 길 올림 시험은 옛 스위치(AccelBoost 끔·올림 켬)로.
  monkeypatch.setattr(upstream_v10, "ACCEL_BOOST", False)
  monkeypatch.setattr(upstream_v10, "NO_FREE_ROAD_RAISE", False)

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
KPH = 1 / 3.6
SEC = 1_000_000_000
DT_NS = int(DT_MDL * 1e9)
DELAY_S = 0.5  # the planner output acts on the car after this (as test_cap_over_set_speed)
CHANGE_S = 2.0  # the set speed changes here
# the values chosen for janpoo's '추천 가속도는 너가 정해' (kova_personaccel_1204); levels 3 and 4 accelerate more since kova_launchaccel_1205
DECEL = {P.aggressive: -0.8, P.standard: -0.5, P.relaxed: -0.4, P.moreRelaxed: -0.3}
ACCEL = {P.aggressive: {0: 2.0, 40: 2.0, 60: 2.0, 80: 2.0, 130: 2.0},
         P.standard: {0: 2.0, 40: 2.0, 60: 2.0, 80: 2.0, 130: 2.0},
         # kova_accelup_1207 (janpoo 2026-12-07 11:58:11, 1. A): levels 3 and 4 1.6 to 1.1 and 1.3 to 0.9 (before 1.4 to 0.9,
         # 1.1 to 0.7)
         P.relaxed: {0: 1.6, 30: 1.6, 40: 1.6, 60: 1.35, 70: 1.225, 80: 1.1, 130: 1.1},
         P.moreRelaxed: {0: 1.3, 30: 1.3, 40: 1.3, 60: 1.1, 70: 1.0, 80: 0.9, 130: 0.9}}
SCENES = ((100.0, 80.0), (80.0, 60.0), (60.0, 80.0), (80.0, 100.0))  # km/h, set speed from -> to


@dataclass
class Row:
  t: float
  v: float
  a: float
  cruise: float
  a_cap: float | None
  source: int
  # kova_up10_1215 4부: the speed the cruise candidate was planned from - comma 1.0 #39589 (janpoo 12/16 09:20:35 '6. a') hands
  # get_cruise_accel the predicted speed v_desired_filter, so its jerk limit J_CRUISE(v) is that speed's. KOVA: 크루즈 후보가 쓴 속도(예측 속도).
  v_plan: float = 0.0


def at(value, t):
  return value(t) if callable(value) else value


def accel_cap(personality, v_kph):
  table = ACCEL[personality]
  return float(np.interp(v_kph, [40.0, 80.0], [table[40], table[80]]))


@contextmanager
def as_before(monkeypatch):
  """The rule switched off: every level gets A_CRUISE_MIN and ACCEL_MAX, the cruise candidate of f6dae7fa9."""
  with monkeypatch.context() as m:
    m.setattr(lp, "cruise_accel_limits", lambda personality, v_ego: (A_CRUISE_MIN, ACCEL_MAX), raising=False)
    yield


def drive(*, v0_kph, set_kph, personality=P.standard, seconds=30.0, model_accel=0.0, fixed=False, camera_cap=None,
          force_decel=False, seen=None, event=None, monkeypatch=None):
  """Closed loop at 20 Hz without a lead: the planner output becomes the car's acceleration after DELAY_S (fixed: the car
  keeps v0, open loop). set_kph, personality, model_accel and camera_cap (km/h or None) may be functions of t; camera_cap is
  a stock navigation camera cap planned for A_SPEED_CAP_MIN. seen: selfdriveState received or not (a SubMaster's seen), None
  without it. event(t, sm) may change the inputs. With monkeypatch the rule is switched off (as_before)."""
  with as_before(monkeypatch) if monkeypatch is not None else nullcontext():
    cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=DELAY_S)
    v = v0_kph * KPH
    plan = LongitudinalPlanner(cp, init_v=v)
    sm = planner_inputs(vEgo=v, vCruise=at(set_kph, 0.0))
    pipe = [0.0] * int(round(DELAY_S / DT_MDL))
    rows = []
    for i in range(int(seconds / DT_MDL)):
      t = i * DT_MDL
      cs = sm["carState"]
      cs.vEgo, cs.aEgo, cs.vCruise, cs.standstill = v, pipe[-1], at(set_kph, t), v < 0.01
      sm["selfdriveState"].personality = at(personality, t)
      sm["controlsState"].forceDecel = force_decel
      if seen is not None:
        sm.seen = {"selfdriveState": at(seen, t)}
      set_model(sm, v, at(model_accel, t))
      if event is not None:
        event(t, sm)
      a_prev = float(plan.output_a_target)
      cap = at(camera_cap, t)
      plan.update(sm, now_ns=SEC + i * DT_NS, camera_speed_cap=None if cap is None else cap * KPH, camera_eligible=True,
                  camera_decel_mps2=-A_SPEED_CAP_MIN)
      a = float(plan.output_a_target)
      # the predicted speed update used: the filter after it minus this frame's step (longitudinal_planner.update's last line)
      v_plan = float(plan.v_desired_filter.x) - DT_MDL * (a + a_prev) / 2.0
      rows.append(Row(t, v, a, float(plan.a_cruise), plan.a_speed_cap, int(plan.mpc.source), v_plan))
      pipe = [a] + pipe[:-1]
      if not fixed:
        v = max(0.0, v + pipe[-1] * DT_MDL)
  return rows


def step_set(before_kph, after_kph):
  return lambda t: before_kph if t < CHANGE_S else after_kph


def jerk_excess(values, speeds):
  """How far the frame to frame change goes over the cruise jerk limit at that speed (m/s^3, <= 0 inside)."""
  return max((abs(b - a) / DT_MDL - float(np.interp(v, J_CRUISE_BP, J_CRUISE_VALS))
              for a, b, v in zip(values, values[1:], speeds[1:], strict=False)), default=0.0)


def reach_time(rows, set_kph):
  return next((r.t - CHANGE_S for r in rows if r.t >= CHANGE_S and abs(r.v / KPH - set_kph) <= 1.0), None)


def over_set(rows, before_kph, after_kph):
  """How far (km/h) the car goes over the set speed once it got there: raised, from the first frame within 1 km/h under it;
  lowered, from the first frame at or under it."""
  up = after_kph > before_kph
  start = next(r.t for r in rows if r.t >= CHANGE_S and (r.v / KPH >= after_kph - 1.0 if up else r.v / KPH <= after_kph))
  return max(r.v / KPH - after_kph for r in rows if r.t >= start)


def test_limits_table():
  # (가) slowing down to a lower set speed and (나) the acceleration cap, m/s^2 by level and speed
  for level in LEVELS:
    limits = pw.CRUISE_ACCEL_LIMITS[level]
    assert limits.a_min == DECEL[level]
    for v_kph, a_max in ACCEL[level].items():
      a_min, cap = pw.cruise_accel_limits(level, v_kph * KPH)
      assert a_min == DECEL[level]
      assert cap == pytest.approx(a_max, abs=1e-9)
  assert pw.CRUISE_ACCEL_MAX_BP == pytest.approx((40 * KPH, 80 * KPH))


def test_standard_row_is_as_before():
  # level 2 is A_CRUISE_MIN and ACCEL_MAX exactly, at every speed
  assert tuple(pw.CRUISE_ACCEL_LIMITS[P.standard]) == (A_CRUISE_MIN, ACCEL_MAX, ACCEL_MAX)
  for v in (0.0, 5.0, 11.1, 15.0, 22.3, 40.0, float("nan"), float("inf")):
    assert pw.cruise_accel_limits(P.standard, v) == (A_CRUISE_MIN, ACCEL_MAX)
  # get_cruise_accel's own defaults stay as they were (its other callers pass their own limits)
  params = inspect.signature(get_cruise_accel).parameters
  assert params["a_min"].default == A_CRUISE_MIN and params["a_max"].default == ACCEL_MAX


def test_unknown_or_missing_is_standard():
  standard = pw.cruise_accel_limits(P.standard, 25.0)
  for value in (None, 7, -1, "relaxed", 2.0):
    assert pw.cruise_accel_limits(value, 25.0) == standard
  sm = planner_inputs()
  sm["selfdriveState"].personality = P.relaxed
  assert pw.received_personality(sm) == P.relaxed  # no seen (a test dict): the message as it is
  sm.seen = {"selfdriveState": False}
  assert pw.received_personality(sm) is None  # not received yet: the default 0 would read as aggressive
  sm.seen = {"selfdriveState": True}
  assert pw.received_personality(sm) == P.relaxed
  assert pw.received_personality({}) is None


@pytest.mark.parametrize("level", LEVELS)
def test_slowing_to_a_lower_set_speed_by_level(level, monkeypatch):
  # (가) 100 -> 80 km/h, no lead, the model only holding its speed: the cruise candidate slows the car at most DECEL
  rows = drive(v0_kph=100.0, set_kph=step_set(100.0, 80.0), personality=level, seconds=30.0)
  floor = min(r.a for r in rows)
  assert floor == pytest.approx(DECEL[level], abs=1e-9)
  assert sum(1 for r in rows if abs(r.a - DECEL[level]) < 1e-9) >= 20  # held there, not a single frame
  assert all(r.source == LongitudinalPlanSource.cruise for r in rows if r.a < -0.05)
  before = drive(v0_kph=100.0, set_kph=step_set(100.0, 80.0), personality=level, seconds=30.0, monkeypatch=monkeypatch)
  assert min(r.a for r in before) == pytest.approx(A_CRUISE_MIN, abs=1e-9)  # every level -0.5 before
  if level == P.standard:
    assert rows == before


def test_slowing_down_orders_the_levels():
  # a stronger level reaches the lower set speed sooner: 100 -> 80 km/h
  times = [reach_time(drive(v0_kph=100.0, set_kph=step_set(100.0, 80.0), personality=level, seconds=40.0), 80.0)
           for level in LEVELS]
  assert None not in times
  assert times[0] < times[1] < times[2] < times[3]


@pytest.mark.parametrize("level", LEVELS)
def test_acceleration_cap_by_level(level, monkeypatch):
  # (나) open loop at 30 / 60 / 90 km/h, set 130, the model asking 2.0 m/s^2: the output stays under the level's cap
  # (kova_accelup_1207: the model asks 2.0 (was 1.8) and the capped levels are those under ACCEL_MAX (was 'under 1.5'), as
  # level 3 has 1.6 at 30 km/h now)
  for v_kph in (30.0, 60.0, 90.0):
    rows = drive(v0_kph=v_kph, set_kph=130.0, personality=level, seconds=6.0, model_accel=2.0, fixed=True)
    before = drive(v0_kph=v_kph, set_kph=130.0, personality=level, seconds=6.0, model_accel=2.0, fixed=True,
                   monkeypatch=monkeypatch)
    cap = accel_cap(level, v_kph)
    assert max(r.a for r in rows) <= cap + 1e-6  # carState.vEgo is a float32
    if cap < ACCEL_MAX:
      assert rows[-1].a == pytest.approx(cap, abs=1e-6)
      assert rows[-1].source == LongitudinalPlanSource.cruise
      assert before[-1].a > cap + 0.2  # before: the model value
    else:
      assert rows == before  # levels 1 and 2: ACCEL_MAX as before


@pytest.mark.parametrize("scene", SCENES)
@pytest.mark.parametrize("model_accel", (0.0, 1.5))
def test_standard_frame_for_frame_as_before(scene, model_accel, monkeypatch):
  # level 2 is the planner of f6dae7fa9 frame for frame (output, cruise candidate, cap, source)
  before_kph, after_kph = scene
  kw = {"v0_kph": before_kph, "set_kph": step_set(before_kph, after_kph), "personality": P.standard, "seconds": 30.0,
        "model_accel": model_accel}
  assert drive(**kw) == drive(**kw, monkeypatch=monkeypatch)


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("scene", SCENES)
@pytest.mark.parametrize("model_accel", (0.0, 1.5))
def test_no_overshoot_and_jerk_within_the_cruise_limits(level, scene, model_accel, monkeypatch):
  # closed loop, the model holding its speed or asking 1.5 m/s^2 (then only the cruise candidate holds the car back): the set
  # speed is reached, the car does not go further over it than before, and the output moves no faster than before (the cruise
  # jerk limits). Measured exception (kova_personaccel_1204, kept): level 1 slowing down at 0.8 dips further under the lowered
  # set speed (1.8 km/h, before 1.1) and, with the model asking 1.5 m/s^2, comes back over it by 0.8 km/h (before 0.5).
  before_kph, after_kph = scene
  kw = {"v0_kph": before_kph, "set_kph": step_set(before_kph, after_kph), "personality": level, "seconds": 55.0,
        "model_accel": model_accel}
  rows, before = drive(**kw), drive(**kw, monkeypatch=monkeypatch)
  assert reach_time(rows, after_kph) is not None
  over, over_before = over_set(rows, before_kph, after_kph), over_set(before, before_kph, after_kph)
  lowered_level_1 = level == P.aggressive and after_kph < before_kph and model_accel > 0
  assert over <= max(over_before, 0.0) + (0.35 if lowered_level_1 else 0.05)
  assert over <= 1.0 or over <= over_before + 0.05  # under 1 km/h over the set, or not more than before
  # kova_up10_1215 4부: the jerk limit at the speed the cruise candidate was planned from (comma 1.0 #39589, Row.v_plan), was r.v
  speeds = [r.v_plan for r in rows]
  assert jerk_excess([r.a for r in rows], speeds) <= max(jerk_excess([r.a for r in before], [r.v_plan for r in before]), 0.0) + 1e-6


@pytest.mark.parametrize("first,second,model_accel,v0_kph,set_kph,expected", [
  (P.standard, P.moreRelaxed, 2.5, 40.0, 130.0, 0.9),  # accelerating at 2.0 -> the 4 cap (over 80 km/h by then; 0.7 before
  # kova_accelup_1207)
  (P.moreRelaxed, P.aggressive, 2.5, 60.0, 130.0, 2.0),  # accelerating at the 4 cap -> 2.0
  (P.aggressive, P.moreRelaxed, 0.0, 100.0, 60.0, -0.3),  # slowing down at 0.8 -> 0.3
  (P.moreRelaxed, P.aggressive, 0.0, 100.0, 60.0, -0.8),  # slowing down at 0.3 -> 0.8
])
def test_level_change_while_driving_within_the_jerk_limit(first, second, model_accel, v0_kph, set_kph, expected):
  # the distance button changes the level while the cruise candidate is at its limit: the output follows within the jerk limit
  rows = drive(v0_kph=v0_kph, set_kph=set_kph, personality=lambda t: first if t < 6.0 else second, seconds=14.0,
               model_accel=model_accel)
  # kova_up10_1215 4부: the jerk limit at the speed the cruise candidate was planned from (comma 1.0 #39589, Row.v_plan), was r.v
  assert jerk_excess([r.a for r in rows], [r.v_plan for r in rows]) <= 1e-6
  start = next(r.a for r in rows if r.t >= 6.0)
  assert abs(start - expected) > 0.4  # it was at the other level's limit
  assert any(abs(r.a - expected) < 1e-6 for r in rows if r.t > 6.0)


@pytest.mark.parametrize("level", (P.aggressive, P.relaxed, P.moreRelaxed))
def test_before_selfdrive_state_is_received_standard(level, monkeypatch):
  # a SubMaster that has not seen selfdriveState yet: the cruise candidate uses standard (as before), once seen the level
  kw = {"v0_kph": 100.0, "set_kph": step_set(100.0, 80.0), "personality": level, "seconds": 20.0}
  not_seen = drive(**kw, seen=False)
  assert not_seen == drive(**kw, seen=False, monkeypatch=monkeypatch)
  assert min(r.a for r in not_seen) == pytest.approx(A_CRUISE_MIN, abs=1e-9)
  assert min(r.a for r in drive(**kw, seen=True)) == pytest.approx(DECEL[level], abs=1e-9)


@pytest.mark.parametrize("level", LEVELS)
def test_forced_deceleration_keeps_the_standard_limits(level, monkeypatch):
  # controlsState.forceDecel (driver monitoring, soft disable): v_cruise 0 and the same floor on every level (the personality
  # limits do not apply). kova_up10_1215 4부: that floor is comma 1.0's A_FORCE_DECEL_MIN -1.2 m/s^2 (#39574, janpoo 12/16 09:20:35
  # '5. a'); before it was A_CRUISE_MIN -0.5. KOVA: 강제 감속 하한 -0.5 → 순정 1.0 -1.2(5 A 답).
  kw = {"v0_kph": 60.0, "set_kph": 80.0, "personality": level, "seconds": 12.0, "force_decel": True}
  rows = drive(**kw)
  assert rows == drive(**kw, monkeypatch=monkeypatch)
  assert min(r.a for r in rows) == pytest.approx(A_FORCE_DECEL_MIN, abs=1e-9)


@pytest.mark.parametrize("level", LEVELS)
def test_camera_cap_candidate_unchanged(level, monkeypatch):
  # a stock navigation camera cap (planned up to 1.2 m/s^2) from 80 km/h down to 60: while it is followed the cap candidate and
  # the output are those of before on every level (the cap keeps A_SPEED_CAP_MIN and its own limits). Released at the cruise
  # jerk limit, it rises the same way and ends once it reaches the cruise candidate: on levels 3 and 4 that is lower, so it
  # ends sooner and the free road raise may start that much earlier; levels 1 and 2 stay as before all the way.
  kw = {"v0_kph": 80.0, "set_kph": 80.5, "personality": level, "seconds": 30.0,
        "camera_cap": lambda t: 60.0 if CHANGE_S <= t < 18.0 else None}
  rows, before = drive(**kw), drive(**kw, monkeypatch=monkeypatch)
  following = [(r.t, r.v, r.a, r.a_cap) for r in rows if r.t < 18.0]
  assert following == [(r.t, r.v, r.a, r.a_cap) for r in before if r.t < 18.0]
  assert min(r.a for r in rows if CHANGE_S <= r.t < 18.0) == pytest.approx(A_SPEED_CAP_MIN, abs=1e-9)
  released = [(a.a_cap, b.a_cap) for a, b in zip(rows, before, strict=True) if a.t >= 18.0 and a.a_cap is not None]
  assert released and all(a == b for a, b in released)  # the same release while it lasts
  end = next(r.t for r in rows if r.t >= 18.0 and r.a_cap is None)
  end_before = next(r.t for r in before if r.t >= 18.0 and r.a_cap is None)
  if level in (P.aggressive, P.standard):
    assert rows == before
  else:
    assert end < end_before
    assert max(r.v for r in rows) <= 80.5 * KPH + 0.01


def test_cruise_constants_and_plannerd_runtimes_unchanged():
  # the constants other users keep (plannerd CameraRuntime / CurveLimits, the speed caps) are not touched
  assert A_CRUISE_MIN == -0.5
  assert A_SPEED_CAP_MIN == -1.2
  assert J_CRUISE_VALS == [1.6, 1.2, 0.8, 0.6] and J_CRUISE_BP == [0., 10.0, 25., 40.]
  assert CRUISE_ACCEL_RESPONSE_TIME == 1.0
  source = inspect.getsource(plannerd.main) + inspect.getsource(kova_plannerd)
  assert "CameraRuntime(profile, decel_limit_mps2=-A_CRUISE_MIN" in source
  assert "CurveLimits(decel_mps2=-A_CRUISE_MIN" in source
