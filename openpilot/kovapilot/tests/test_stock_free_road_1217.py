"""Clear road acceleration as comma 1.0 (geniu 2026-12-17, after the 12/16 drive: '순정버전하고 똑같이 세팅해줘', '빈 길 가속까지 순정').

upstream_v10.ACCEL_BOOST on: comma AccelBoost (standard +0.15 m/s^2 and 10 % of the model's acceleration, aggressive +0.3 and
20 %, relaxed and the fourth level none) while the model's plan runs ahead of the current speed; the master-jh aggressive +0.1 is
gone. upstream_v10.NO_FREE_ROAD_RAISE on: our free road raise (3 s wait, then up to 1.0 / 0.7 / 0.55 / 0.45 m/s^2 towards the set
speed) is off, as comma has none. So the clear road acceleration follows the model: sooner and stronger when it plans to speed
up, but no climb to the set speed when it only holds its speed.

KOVA: 빈 길 가속 = 콤마 1.0(AccelBoost, 우리 3초 뒤 올림 끔). 모델이 가속을 계획하면 더 빨리, 속도만 유지하면 설정 속도로 올리지 않음.
"""
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config import upstream_v10
from openpilot.kovapilot.longitudinal import free_accel as fa
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib.accel_boost import get_accel_boost
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants

P = log.LongitudinalPersonality
T_IDXS = list(ModelConstants.T_IDXS)
DT_NS = int(DT_MDL * 1e9)
KPH = 1 / 3.6


def set_model(sm, v, accel, v_set):
  """A model planning `accel` up to the set speed (or holding its speed when 0), its positions integrated from the speeds."""
  model = sm["modelV2"]
  model.action.desiredAcceleration = accel
  model.action.shouldStop = False
  speeds = [min(v + accel * t, max(v, v_set)) if accel > 0.0 else v for t in T_IDXS]
  positions, x = [0.0], 0.0
  for i in range(1, len(T_IDXS)):
    x += (speeds[i] + speeds[i - 1]) / 2 * (T_IDXS[i] - T_IDXS[i - 1])
    positions.append(x)
  zeros = [0.0] * len(T_IDXS)
  model.velocity = {"x": speeds, "y": zeros, "z": zeros, "t": T_IDXS}
  model.position = {"x": positions, "y": zeros, "z": zeros, "t": T_IDXS}
  model.orientationRate = {"x": zeros, "y": zeros, "z": zeros, "t": T_IDXS}


def drive(personality, model_accel, *, v0_kph=60.0, set_kph=100.0, seconds=20.0, delay_s=0.5):
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=delay_s)
  planner = LongitudinalPlanner(cp, init_v=v0_kph * KPH)
  sm = planner_inputs(vEgo=v0_kph * KPH, vCruise=set_kph)
  sm["selfdriveState"].personality = personality
  pipe = [0.0] * int(round(delay_s / DT_MDL))
  v, rows = v0_kph * KPH, []
  for i in range(int(seconds / DT_MDL)):
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, pipe[-1], False
    set_model(sm, v, model_accel, set_kph * KPH)
    sm["radarState"] = log.RadarState.new_message()
    planner.update(sm, now_ns=1_000_000_000 + i * DT_NS, turn_ahead_m=None, nav_known=True)
    a = float(planner.output_a_target)
    rows.append((i * DT_MDL, v, a, planner.free_raise.state, planner.free_raise.a_raise))
    pipe = [a] + pipe[:-1]
    v += pipe[-1] * DT_MDL
  return rows


def speed_at(rows, t):
  return next(r[1] for r in rows if r[0] >= t)


def test_the_switches_follow_comma_1_0():
  assert upstream_v10.ACCEL_BOOST and upstream_v10.NO_FREE_ROAD_RAISE
  assert [get_accel_boost(p) for p in (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)] == \
    [(0.3, 0.2), (0.15, 0.1), (0.0, 0.0), (0.0, 0.0)]


def test_no_free_road_raise_and_accel_boost_on_a_planned_climb():
  rows = {p: drive(p, 0.3) for p in (P.aggressive, P.standard, P.relaxed)}
  for p, run in rows.items():
    assert all(state == fa.RaiseState.off and a_raise is None for *_, state, a_raise in run), p
  # steady part of the climb (the model's 0.3 is the lowest candidate): 0.3 + boost
  for p, expected in ((P.aggressive, 0.3 * 1.2 + 0.3), (P.standard, 0.3 * 1.1 + 0.15), (P.relaxed, 0.3)):
    steady = [a for t, v, a, *_ in rows[p] if 6.0 <= t <= 9.0]
    assert abs(sum(steady) / len(steady) - expected) < 0.03, (p, sum(steady) / len(steady))
  assert speed_at(rows[P.aggressive], 10.0) > speed_at(rows[P.standard], 10.0) > speed_at(rows[P.relaxed], 10.0)


def test_a_model_holding_its_speed_is_not_lifted_to_the_set_speed():
  # comma 1.0 has no climb of its own: with the model only holding (its plan not ahead of the speed) AccelBoost is a third
  # (plan ahead 0 between -0.5 and 1.0 m/s), standard 0.05 m/s^2 - the free road raise reached the set speed here before
  run = drive(P.standard, 0.0)
  assert all(state == fa.RaiseState.off for *_, state, _ in run)
  assert speed_at(run, 19.0) < 66 * KPH
  assert all(a < 0.1 for t, v, a, *_ in run if t > 2.0)
