"""KOVA id4-meb (geniu 2026-12-16): upstream openpilot v1.0 AccelBoost (#39248, #39440) and the MPC following the model's
predicted lead acceleration (#39445, #39542, #39558). The closed-loop safety cases are upstream's adversarial maneuvers in
selfdrive/test/longitudinal_maneuvers/test_longitudinal.py; these check the KOVA adaptations and the wiring."""
import numpy as np
import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib import accel_boost as ab
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants

P = log.LongitudinalPersonality
T = ModelConstants.T_IDXS
LT = ModelConstants.LEAD_T_IDXS


@pytest.mark.parametrize("personality, expected", [(P.aggressive, (0.3, 0.2)), (P.standard, (0.15, 0.1)), (P.relaxed, (0.0, 0.0)),
                                                   (P.moreRelaxed, (0.0, 0.0)), (None, (0.15, 0.1))])
def test_boost_by_personality(personality, expected):
  assert ab.get_accel_boost(personality) == expected


def boost_sm(v, plan_ahead, personality=P.standard, seen=True):
  model = log.ModelDataV2.new_message()
  model.position = {"x": [(v + plan_ahead) * t for t in T], "y": [0.0] * len(T), "z": [0.0] * len(T), "t": T}
  sm = {"modelV2": model, "carState": car.CarState.new_message(vEgo=v),
        "selfdriveState": log.SelfdriveState.new_message(personality=personality)}
  return _SM(sm, seen)


class _SM(dict):
  def __init__(self, d, seen):
    super().__init__(d)
    self.seen = {"selfdriveState": seen}


def settle(boost, sm, a, curve=0.0, seconds=5.0):
  out = None
  for _ in range(int(seconds / DT_MDL)):
    out = boost.update(sm, a, curve)
  return out


def test_boost_with_the_plan_ahead():
  b = ab.AccelBoost()
  assert settle(b, boost_sm(20.0, 1.5), 0.5) == pytest.approx(0.5 + 0.1 * 0.5 + 0.15, abs=0.01)
  b = ab.AccelBoost()
  assert settle(b, boost_sm(20.0, 1.5, P.aggressive), -0.4) == pytest.approx(-0.4 + 0.3, abs=0.01)  # bias only when slowing


@pytest.mark.parametrize("personality", [P.relaxed, P.moreRelaxed])
def test_no_boost_relaxed(personality):
  assert settle(ab.AccelBoost(), boost_sm(20.0, 1.5, personality), 0.5) == pytest.approx(0.5)


def test_no_boost_before_selfdrive_state_reads_standard():
  # selfdriveState not received yet: its default 0 would read aggressive; received_personality gives standard
  b = ab.AccelBoost()
  assert settle(b, boost_sm(20.0, 1.5, P.aggressive, seen=False), 0.0) == pytest.approx(0.15, abs=0.01)


def test_no_boost_with_the_plan_behind_curve_or_no_plan():
  assert settle(ab.AccelBoost(), boost_sm(20.0, -1.0), 0.5) == pytest.approx(0.5)
  assert settle(ab.AccelBoost(), boost_sm(20.0, 1.5), 0.5, curve=-0.2) == pytest.approx(0.5)
  sm = boost_sm(20.0, 1.5)
  sm["modelV2"] = log.ModelDataV2.new_message()  # no plan
  assert settle(ab.AccelBoost(), sm, 0.5) == pytest.approx(0.5)


def test_bias_drops_at_once_when_the_plan_slows():
  b = ab.AccelBoost()
  settle(b, boost_sm(20.0, 1.5), 0.0)
  out = settle(b, boost_sm(20.0, -1.0), 0.0, seconds=1.0)
  assert out < 0.01
  b.reset()
  assert b.bias_filter.x == 0.0


def radar_lead(d=40.0, v=20.0, a=0.0, prob=0.9):
  rs = log.RadarState.new_message()
  ld = rs.leadOne
  ld.present, ld.dRel, ld.vLead, ld.vLeadK, ld.vRel, ld.aLeadK, ld.aLeadTau, ld.modelProb, ld.radar = \
    True, d, v, v, v - 20.0, a, 1.5, prob, True
  return rs.as_reader()


def model_leads(a, n=6):
  md = log.ModelDataV2.new_message()
  md.init("leadsV3", 3)
  for ld in md.leadsV3:
    ld.prob, ld.t, ld.a = 0.9, LT[:n], [a] * n
  return md.as_reader()


def mpc_accel(model, radar, frames=20):
  mpc = LongitudinalMpc()
  mpc.set_weights(prev_accel_constraint=True)
  for _ in range(frames):
    mpc.set_cur_state(20.0, 0.0)
    mpc.update(model, radar, personality=P.standard)
  leads = model.leadsV3 if model is not None else []
  return float(mpc.a_solution[1]), mpc.process_lead(leads[0] if len(leads) else None, radar.leadOne)


def test_model_lead_acceleration_is_followed():
  a_radar, xv_radar = mpc_accel(None, radar_lead(d=30.0))
  a_fused, xv_fused = mpc_accel(model_leads(1.5), radar_lead(d=30.0))
  assert xv_fused[-1, 1] > xv_radar[-1, 1] + 5.0  # the lead predicted faster
  assert a_fused > a_radar + 0.05


@pytest.mark.parametrize("model, prob", [(model_leads(1.5), 0.0), (model_leads(1.5, n=0), 0.9), (None, 0.9),
                                         (log.ModelDataV2.new_message().as_reader(), 0.9)])
def test_radar_only_without_a_supported_model_lead(model, prob):
  # cut-in and low speed tracks carry modelProb 0; a model without the lead accel trajectory or without leads stays radar only
  _, xv_radar = mpc_accel(None, radar_lead(d=30.0, prob=prob), frames=1)
  _, xv = mpc_accel(model, radar_lead(d=30.0, prob=prob), frames=1)
  np.testing.assert_allclose(xv, xv_radar)


def test_falls_back_to_radar_when_braking_is_needed():
  # 15 m behind a lead 8 m/s slower and braking: the model wrongly predicting acceleration is not followed
  _, xv_radar = mpc_accel(None, radar_lead(d=15.0, v=12.0, a=-3.0), frames=1)
  _, xv_fused = mpc_accel(model_leads(2.0), radar_lead(d=15.0, v=12.0, a=-3.0), frames=1)
  np.testing.assert_allclose(xv_fused, xv_radar)


@pytest.mark.parametrize("op_long", [True, False])
def test_planner_gives_the_model_to_the_mpc_only_with_openpilot_longitudinal(op_long):
  cp = car.CarParams.new_message(openpilotLongitudinalControl=op_long, pcmCruise=not op_long, longitudinalActuatorDelay=0.5)
  pl = LongitudinalPlanner(cp, init_v=20.0)
  seen = []
  orig = pl.mpc.update
  pl.mpc.update = lambda model, radar, personality: (seen.append(model), orig(model, radar, personality=personality))[1]
  sm = planner_inputs(vEgo=20.0)
  pl.update(sm)
  assert (seen[0] is not None) == op_long
