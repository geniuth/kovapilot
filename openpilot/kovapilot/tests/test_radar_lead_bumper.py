"""A radar point at or behind our front bumper (dRel 0) is never matched to the model lead (selfdrive/controls/radard.py
match_vision_to_track): when it is the best match the model lead is used. From the 2026-12-01 drive 000007c0: Hyundai CAN-FD
group 3 reported a car beside us and a lead with a too long OBJECT_LENGTH at dRel 0.0, they were taken as the lead and the
planner showed "BRAKE! Risk of Collision". A real object ahead, radar or model only, still leads and still raises the FCW."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log, messaging
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls import radard
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from openpilot.selfdrive.controls.radard import KalmanParams, Track, get_lead, match_vision_to_track


def vision_lead(x, y=0.0, v=0.0, prob=0.99):
  return SimpleNamespace(prob=prob, x=[x], y=[y], v=[v], a=[0.0], xStd=[0.5], yStd=[0.5], vStd=[0.5])


def tracks(*points, v_ego=0.5):
  """points: (id, dRel, yRel, vRel)"""
  out = {}
  for i, d, y, v_rel in points:
    t = Track(i, v_ego + v_rel, KalmanParams(DT_MDL))
    t.update(d, y, v_rel, v_ego + v_rel)
    out[i] = t
  return out


# measured scenes (radarState and radarTracks of 000007c0): ego m/s, model lead x/y/v, radar points (id, dRel, yRel, vRel)
SCENES = {
  "side_car_standing": (0.4, vision_lead(6.2, -0.1, 0.1), [(8781, 0.0, 3.3, -0.3)]),           # 08:25:27, left lane car 3.2 m aside
  "side_car_passing": (0.3, vision_lead(5.5, 0.1, 0.3), [(13013, 0.0, 3.2, 9.0)]),              # 08:46:36, passing on the left
  "lead_too_long": (0.7, vision_lead(6.1, -0.25, 0.1), [(8904, 0.0, 0.2, -0.6)]),  # 08:25:51, stock SCC lead 4.0 m
  "side_car_float_zero": (0.5, vision_lead(6.2, -0.1, 0.1), [(2151, 1.6653345369377348e-16, 3.3, -0.3)]),  # 0 after float rounding
}


@pytest.mark.parametrize("scene", sorted(SCENES))
def test_point_at_the_bumper_is_not_matched(scene):
  v_ego, lead, points = SCENES[scene]
  matched = match_vision_to_track(v_ego, lead, tracks(*points, v_ego=v_ego))
  assert matched is None or matched.dRel > radard.MATCH_MIN_DREL
  out = get_lead(v_ego, True, tracks(*points, v_ego=v_ego), lead, v_ego, lead.prob, low_speed_override=True)
  assert out["present"] and out["dRel"] > 1.0


def test_only_points_at_the_bumper_give_the_model_lead():
  v_ego, lead, points = SCENES["side_car_standing"]
  out = get_lead(v_ego, True, tracks(*points, v_ego=v_ego), lead, v_ego, lead.prob, low_speed_override=True)
  assert not out["radar"]
  assert out["dRel"] == pytest.approx(6.2 - radard.RADAR_TO_CAMERA)


def test_point_at_the_bumper_best_match_gives_the_model_lead_not_a_farther_track():
  # 16:36:22 (000007c3): the best match is at the bumper, a side lane car 8.9 m ahead must not become the lead instead
  v_ego = 0.6
  lead = vision_lead(6.4, -0.3, 0.1)
  out = get_lead(v_ego, True, tracks((1, 0.0, 0.3, -0.6), (2, 8.9, -3.4, -0.6), v_ego=v_ego), lead, v_ego, lead.prob)
  assert not out["radar"]
  assert out["dRel"] == pytest.approx(6.4 - radard.RADAR_TO_CAMERA)


def test_close_object_ahead_still_matched():
  # 2 m ahead in our path, the model sees it 3.6 m from the camera: the radar point leads
  v_ego = 3.0
  out = get_lead(v_ego, True, tracks((5, 2.0, -0.1, -3.0), v_ego=v_ego), vision_lead(3.6, 0.0, 0.0), v_ego, 0.99)
  assert out["radar"] and out["radarTrackId"] == 5 and out["dRel"] == pytest.approx(2.0)


def test_one_radar_step_ahead_still_matched():
  # 0.1 m (one group 3 step) ahead is in front of the bumper
  v_ego = 1.0
  out = get_lead(v_ego, True, tracks((6, 0.1, 0.0, -1.0), v_ego=v_ego), vision_lead(1.8, 0.0, 0.0), v_ego, 0.99)
  assert out["radar"] and out["radarTrackId"] == 6


def mpc_crash_cnt(lead_dict, v_ego, frames=5):
  mpc = LongitudinalMpc()
  mpc.set_weights(prev_accel_constraint=True)
  rs = messaging.new_message("radarState").radarState
  for k, v in lead_dict.items():
    setattr(rs.leadOne, k, v)
  for _ in range(frames):
    mpc.set_cur_state(v_ego, 0.0)
    mpc.update(None, rs.as_reader(), personality=log.LongitudinalPersonality.standard)
  return mpc.crash_cnt


@pytest.mark.parametrize("use_radar", [True, False])
def test_real_danger_still_raises_fcw(use_radar):
  # 15 m/s towards a stopped car 8 m ahead (radar and model agree, or the radar point is missing): crash_cnt > 2 is the FCW
  v_ego = 15.0
  points = [(3, 8.0, 0.0, -15.0), (4, 0.0, 3.3, 0.0)] if use_radar else [(4, 0.0, 3.3, 0.0)]  # plus a car beside us
  lead = vision_lead(8.0 + radard.RADAR_TO_CAMERA, 0.0, 0.0)
  out = get_lead(v_ego, True, tracks(*points, v_ego=v_ego), lead, v_ego, lead.prob, low_speed_override=True)
  assert out["present"] and out["dRel"] == pytest.approx(8.0, abs=0.01) and out["radar"] == use_radar
  assert mpc_crash_cnt(out, v_ego) > 2


@pytest.mark.parametrize("scene", sorted(SCENES))
def test_measured_scene_no_fcw(scene):
  v_ego, lead, points = SCENES[scene]
  out = get_lead(v_ego, True, tracks(*points, v_ego=v_ego), lead, v_ego, lead.prob, low_speed_override=True)
  assert mpc_crash_cnt(out, v_ego) <= 2
