"""KOVA lane centering (steering.lane_centering, kovapilot/lateral/lane_centering.py), kova_lanemode2_1202.

The carrot Rust centering tests (ajouatom/openpilot 1792e639 controlsd/src/centering.rs) ported to the 20 Hz modeld step,
the KOVA conditions one by one, the setting 0 (curvature untouched), the return after a cancelled lane change, the cluster
LKA icon hold and the setting. kova_lanemode3_1202: nothing pulls further out once the car is past the lane centre to the
left or to the outside of a curve (the carrot curve tests with the car on the centre put it 5 cm inside).
kova_lkaicona_1203: the cluster LKA icon shows both lane lines seen while steering, not this correction (setting on or off).

KOVA: carrot Rust 가운데 보정 시험을 20 Hz로 옮김 + 끄는 조건 하나하나 + 메뉴 0 + 복귀 + LKA 아이콘 + 메뉴
+ 이미 가운데보다 왼쪽·커브 바깥이면 그쪽으로 더 안 당김. LKA 아이콘은 보정 대신 양쪽 차선 봄(메뉴와 상관없음)."""
import json
import math
from pathlib import Path

import numpy as np
import pytest

from openpilot.cereal import custom  # KOVA kova_up10_1215 3부: our capnp types are in custom.capnp
from openpilot.kovapilot.lateral import lane_centering as lc
from openpilot.kovapilot.lateral.lane_centering import (ACCEL_MAX, ACCEL_RATE_MAX, CURVE_CAP_GAIN, DT, CenteringIcon, Centering,
                                                       Inputs, LaneCentering, Sample, State, corrected_curvature)

ROOT = Path(__file__).resolve().parents[2]
CTRL_STEPS = 5  # controls (car) steps of 0.01 s per 20 Hz model frame in the closed-loop sims

# modelV2's x grid is quadratic in index up to ~192 m
XS = np.array([192. * (i / 32.) ** 2 for i in range(33)])


def straight(centre, path):
  """A straight lane 3.5 m wide whose centre is `centre` m right of the car, the model's path `path` m right everywhere."""
  return np.full(33, centre - 1.75), np.full(33, centre + 1.75), np.full(33, float(path))


def curve(curvature, inside, car_in=0.):
  """A curve of `curvature` (+ right, the same side as + y): lane centre and car on it, the path `inside` m to the inside.
  KOVA: car_in moves the car that much to the inside of the lane centre (- to the outside), lane and path together."""
  c = curvature * XS * XS / 2.
  shift = -car_in * math.copysign(1., curvature)
  return (c - 1.75 + shift, c + 1.75 + shift,
          c + inside * math.copysign(1., curvature) * np.minimum(XS / 10., 1.) + shift)


def sample(speed, lines, **kw):
  s = Sample(strength=1., allowed=True, speed=speed, model_curvature=0., lane_x=XS, left_y=lines[0], right_y=lines[1],
             left_prob=0.9, right_prob=0.9, path_x=XS, path_y=lines[2])
  for k, v in kw.items():
    setattr(s, k, v)
  return s


def settle(c, s, seconds):
  out = 0.
  for _ in range(int(round(seconds / DT))):
    out = c.update(s)
  return out


# *** carrot centering.rs tests ***

def test_steers_toward_the_centre_when_the_model_holds_beside_it():
  # carrot 00000ccb without a lead: centre 0.19 m beside the car and the path; the correction follows the centre's side
  for side in (-1., 1.):
    lines = straight(0.19 * side, 0.)
    c = Centering()
    curvature = settle(c, sample(70. / 3.6, lines), 1.5)
    assert curvature * side > 0., curvature
    # 2 s lookahead at 70 km/h: 2 x 0.19 / 2^2 = 0.095 m/s^2, plus a little integral
    assert 0.09 < c.accel * side < 0.12, c.accel


def test_steers_out_of_a_curve_the_model_cuts_and_past_the_straight_cap():
  # 50 km/h on a 150 m radius (1.29 m/s^2), the path 0.5 m inside; KOVA: the car 5 cm inside the centre (on it or outside
  # nothing pulls further out, test_kova_nothing_pulls_further_out_of_a_curve)
  speed = 50. / 3.6
  for k in (1. / 150., -1. / 150.):
    c = Centering()
    correction = settle(c, sample(speed, curve(k, 0.5, car_in=0.05), model_curvature=k), 3.)
    assert correction * k < 0., (k, correction)  # toward the outside
    road = abs(k) * speed ** 2
    assert abs(c.accel) > ACCEL_MAX, c.accel
    assert abs(c.accel) <= ACCEL_MAX + CURVE_CAP_GAIN * road + 1e-12, c.accel


def test_a_path_that_jitters_from_frame_to_frame_moves_the_correction_slowly():
  # a curve the model cuts 0.4 m inside, its path jumping +-0.12 m from one 20 Hz frame to the next (carrot PHEV 0000000f seg 14)
  speed, k, strength = 46. / 3.6, 1. / 120., 1.5
  c = Centering()
  seed = 12345
  accels = []
  for frame in range(400):
    seed = (seed * 1103515245 + 12345) & 0xFFFFFFFF
    jitter = ((seed >> 16) / 65535. - 0.5) * 0.24
    c.update(sample(speed, curve(k, 0.4 + jitter, car_in=0.05), strength=strength, model_curvature=k))
    if frame >= 200:
      accels.append(c.accel)
  fastest = max(abs(b - a) / DT for a, b in zip(accels, accels[1:], strict=False))
  assert fastest <= ACCEL_RATE_MAX * strength + 1e-9, fastest
  steady = Centering()
  settle(steady, sample(speed, curve(k, 0.4, car_in=0.05), strength=strength, model_curvature=k), 20.)
  assert abs(steady.accel) > 0.1, steady.accel
  assert abs(np.mean(accels) - steady.accel) < 0.03, (np.mean(accels), steady.accel)


def test_a_curve_driven_on_its_centre_gets_next_to_nothing():
  c = Centering()
  settle(c, sample(50. / 3.6, curve(1. / 150., 0.), model_curvature=1. / 150.), 3.)
  assert abs(c.accel) < ACCEL_MAX / 20., c.accel


def test_a_path_far_off_the_lane_on_a_straight_is_still_taken_for_bad_lines():
  assert settle(Centering(), sample(70. / 3.6, straight(-0.8, 0.)), 3.) == 0.


@pytest.mark.parametrize(("speed_kph", "car_offset", "path_offset", "active"), [
  (30.0, 0.90, 0.45, True),
  (29.9, 0.90, 0.45, False),
  (70.0, 1.01, 0.45, False),
  (70.0, 0.90, 0.61, False),
])
def test_car_offset_gate_does_not_widen_the_path_gate(speed_kph, car_offset, path_offset, active):
  lines = straight(-car_offset, path_offset - car_offset)
  controller = Centering()
  settle(controller, sample(speed_kph / 3.6, lines), 3.0)
  assert (abs(controller.accel) > 0.) == active
  assert abs(controller.accel) <= ACCEL_MAX


def test_a_centred_path_and_car_get_nothing():
  assert settle(Centering(), sample(70. / 3.6, straight(0., 0.)), 3.) == 0.


def test_the_correction_never_exceeds_its_lateral_acceleration_cap():
  c = Centering()
  speed = 50. / 3.6
  curvature = settle(c, sample(speed, straight(-0.55, 0.)), 30.)
  assert abs(c.accel) <= ACCEL_MAX + 1e-12
  assert abs(curvature * speed ** 2) <= ACCEL_MAX + 1e-12


def test_ramps_in_over_a_second_and_out_when_conditions_end():
  lines = straight(-0.19, 0.)
  c = Centering()
  first = c.update(sample(70. / 3.6, lines))
  full = settle(c, sample(70. / 3.6, lines), 1.)
  assert abs(first) < abs(full) * 0.05, (first, full)
  off = sample(70. / 3.6, lines, allowed=False)
  half = settle(c, off, 0.25)
  assert 0. < abs(half) < abs(full) * 0.6
  assert settle(c, off, 0.3) == 0.


def test_does_nothing_when_switched_off_slow_curved_or_unsure_of_the_lane():
  lines = straight(-0.19, 0.)
  wide = (np.full(33, -3.), lines[1], lines[2])
  for why, s in (("off", sample(70. / 3.6, lines, strength=0.)),
                 ("slow", sample(25. / 3.6, lines)),
                 ("a curve tighter than 50 m", sample(50. / 3.6, lines, model_curvature=0.03)),
                 ("faint line", sample(70. / 3.6, lines, left_prob=0.3)),
                 ("lane too wide", sample(70. / 3.6, wide)),
                 ("not allowed", sample(70. / 3.6, lines, allowed=False))):
    assert settle(Centering(), s, 3.) == 0., why


def simulate(strength, model_seconds, seconds):
  """carrot simulate(): a model that steers by pure pursuit toward its own line 0.19 m beside the lane centre, a first-order
  steering lag of 0.25 s, 70 km/h. The car moves at 100 Hz, the model and the centring run at 20 Hz (modeld). Returns the
  car's offset from the centre after `seconds` and the largest overshoot to the other side."""
  v = 70. / 3.6
  preferred = 0.19
  look = v * model_seconds
  y, psi, curvature = preferred, 0., 0.
  c = Centering()
  overshoot = 0.
  target = 0.
  dt = DT / CTRL_STEPS
  for step in range(int(round(seconds / dt))):
    if step % CTRL_STEPS == 0:
      left = -y - psi * XS - 1.75
      right = -y - psi * XS + 1.75
      frac = np.minimum(XS / look, 1.)
      path = (preferred - y) * frac - psi * XS * (1. - frac)
      model = 2. * ((preferred - y) - psi * look) / look ** 2
      s = Sample(strength=strength, allowed=True, speed=v, model_curvature=model, lane_x=XS, left_y=left, right_y=right,
                 left_prob=0.9, right_prob=0.9, path_x=XS, path_y=path)
      target = model + c.update(s)
    curvature += (target - curvature) * dt / 0.25
    psi += v * curvature * dt
    y += v * psi * dt
    overshoot = max(overshoot, -y)
  return y, overshoot


def simulate_curve(strength, curvature, speed, inside, model_seconds, lag, seconds, start=None):
  """carrot simulate_curve(_from): a model that cuts a curve of `curvature` toward its own line `inside` m to the inside,
  pure pursuit `model_seconds` ahead, a first-order steering lag of `lag` s; the car at 100 Hz, the model and the centring
  at 20 Hz. Returns the car's offset toward the inside after `seconds` and the furthest it went toward the outside."""
  start = inside if start is None else start
  sign = math.copysign(1., curvature)
  preferred = inside * sign
  look = speed * model_seconds
  y, psi, steer = start * sign, 0., curvature
  c = Centering()
  outside = 0.
  target = curvature
  dt = DT / CTRL_STEPS
  for step in range(int(round(seconds / dt))):
    if step % CTRL_STEPS == 0:
      centre = -y - psi * XS + curvature * XS * XS / 2.
      path = centre + y + (preferred - y) * np.minimum(XS / look, 1.)
      model = curvature + 2. * ((preferred - y) - psi * look) / look ** 2
      s = Sample(strength=strength, allowed=True, speed=speed, model_curvature=model, lane_x=XS, left_y=centre - 1.75,
                 right_y=centre + 1.75, left_prob=0.9, right_prob=0.9, path_x=XS, path_y=path)
      target = model + c.update(s)
    steer += (target - steer) * dt / lag
    psi += speed * (steer - curvature) * dt
    y += speed * psi * dt
    outside = max(outside, -y * sign)
  return y * sign, outside


def test_a_model_that_cuts_a_firm_curve_is_drawn_toward_the_centre():
  # carrot 00000cdf segment 11: 50 km/h, a 150 m radius (1.29 m/s^2), the model 0.35 m inside, 30 s, both directions
  speed = 50. / 3.6
  for k in (1. / 150., -1. / 150.):
    off, _ = simulate_curve(0., k, speed, 0.35, 1.5, 0.3, 30.)
    assert abs(off - 0.35) < 0.02, off
    on, outside = simulate_curve(1., k, speed, 0.35, 1.5, 0.3, 30.)
    raised, outside_raised = simulate_curve(2., k, speed, 0.35, 1.5, 0.3, 30.)
    assert on < 0.6 * off, on
    # strength 2 (carrot 200 %, not in the KOVA menu): carrot swung 9 cm past the centre to the outside here, KOVA cuts
    # the pull outward once the car is past it
    assert raised < 0.6 * off, (raised, on)
    # 100 % (the setting 1) stays inside the centre: never more than 5 cm past it toward the outside
    assert outside < 0.05, outside
    assert outside_raised < 0.05, outside_raised


def test_a_hard_cut_with_sure_lines_is_held_inside_the_lane():
  # carrot PHEV 0000000f seg 64: 55 km/h, a 95 m radius, the model heading 1.6 m inside, the car starting on the centre
  speed = 55. / 3.6
  for k in (1. / 95., -1. / 95.):
    off, _ = simulate_curve(0., k, speed, 1.6, 1.5, 0.3, 30., start=0.)
    assert off > 1.5, off
    on, outside = simulate_curve(1.5, k, speed, 1.6, 1.5, 0.3, 30., start=0.)
    assert on < 0.7, on
    assert outside < 0.05, outside


def test_unsure_lines_keep_the_tight_limits():
  lines = curve(1. / 95., 1.2)
  s = sample(55. / 3.6, lines, model_curvature=1. / 95., left_prob=0.55, right_prob=0.55)
  assert settle(Centering(), s, 3.) == 0.
  sure = sample(55. / 3.6, curve(1. / 95., 1.2, car_in=0.05), model_curvature=1. / 95., left_prob=0.8, right_prob=0.8)
  assert settle(Centering(), sure, 3.) != 0.


def test_a_lane_the_model_swaps_for_its_neighbour_holds_the_correction_off():
  here = curve(1. / 150., 0.4, car_in=0.05)
  nxt = (here[0] - 0.8, here[1] - 0.8, here[2])
  at = lambda lines: sample(55. / 3.6, lines, model_curvature=1. / 150.)  # noqa: E731
  c = Centering()
  settle(c, at(here), 3.)
  assert abs(c.accel) > 0.05
  after = settle(c, at(nxt), 0.5)
  chasing = settle(Centering(), at(nxt), 3.)
  assert abs(after) < abs(chasing) * 0.5, (after, chasing)


def test_a_slower_or_quicker_steering_lag_changes_little():
  # 0.2-0.6 s of steering lag must not undo the correction or swing the car out of the curve
  speed = 50. / 3.6
  for lag in (0.2, 0.3, 0.45, 0.6):
    for k in (1. / 150., -1. / 150.):
      on, outside = simulate_curve(1., k, speed, 0.35, 1.5, lag, 30.)
      assert on < 0.15 and outside < 0.05, (lag, k, on, outside)


def test_a_model_holding_beside_the_centre_is_brought_to_it_without_swinging_past():
  uncorrected, _ = simulate(0., 1.5, 30.)
  assert abs(uncorrected - 0.19) < 0.01, uncorrected
  corrected, overshoot = simulate(1., 1.5, 30.)
  assert abs(corrected) < 0.05, corrected
  assert overshoot < 0.05, overshoot


def test_a_stiffer_model_needs_and_gets_more_from_a_higher_setting():
  default, _ = simulate(1., 1., 30.)
  raised, overshoot = simulate(2., 1., 30.)
  assert abs(raised) < abs(default), (raised, default)
  assert raised < 0.12 and overshoot < 0.05, (raised, overshoot)


def test_time_values_are_seconds_at_20_hz():
  assert DT == 0.05
  c = Centering()
  lines = straight(-0.19, 0.)
  for _ in range(19):
    c.update(sample(70. / 3.6, lines))
  assert c.blend < 1.
  c.update(sample(70. / 3.6, lines))
  assert c.blend == pytest.approx(1.)  # ramp in: 1 s = 20 frames
  off = sample(70. / 3.6, lines, allowed=False)
  for _ in range(10):
    c.update(off)
  assert c.blend == 0.  # ramp out: 0.5 s = 10 frames


# *** KOVA: nothing pulls further out once the car is past the lane centre (kova_lanemode3_1202, janpoo 12/02 1 A) ***

def test_kova_outer_sides():
  s = sample(70. / 3.6, straight(0., 0.))
  assert lc.outer_sides(s, None) == ()
  assert lc.outer_sides(s, 0.) == ()
  assert lc.outer_sides(s, 0.01) == (lc.LEFT,)  # the centre 1 cm right of the car: the car is left of it
  assert lc.outer_sides(s, -0.01) == ()  # right of the centre on a straight road: nothing
  speed = 50. / 3.6
  right_curve = sample(speed, straight(0., 0.), model_curvature=0.6 / speed ** 2)  # 0.6 m/s^2 to the right
  assert lc.outer_sides(right_curve, 0.01) == (lc.LEFT,)  # left = the centre line side and the outside of this curve
  assert lc.outer_sides(right_curve, -0.01) == ()
  left_curve = sample(speed, straight(0., 0.), model_curvature=-0.6 / speed ** 2)
  assert lc.outer_sides(left_curve, -0.01) == (lc.RIGHT,)
  assert lc.outer_sides(left_curve, 0.01) == (lc.LEFT,)
  gentle = sample(speed, straight(0., 0.), model_curvature=-0.45 / speed ** 2)  # under 0.5 m/s^2: not a curve outside
  assert lc.outer_sides(gentle, -0.01) == ()


@pytest.mark.parametrize("k", (1. / 150., -1. / 150.))
@pytest.mark.parametrize("car_out", (0.002, 0.05, 0.2))
def test_kova_nothing_pulls_further_out_of_a_curve(k, car_out):
  # the model cuts 0.5 m inside: carrot pulls out; with the car already outside the centre KOVA pulls nothing outward
  speed = 50. / 3.6
  c = Centering()
  outward = []
  for _ in range(int(round(5. / DT))):
    corr = c.update(sample(speed, curve(k, 0.5, car_in=-car_out), model_curvature=k))
    outward.append(corr * k < 0.)
    assert corr * k >= 0. and c.accel * k >= 0., (corr, c.accel)
    assert c.integral * k >= 0.  # the integral grows toward the centre (the inside) only
  assert c.acting and c.cut and not any(outward)
  # the same lane with the car 5 cm inside: the pull out is there (carrot)
  inside = Centering()
  assert settle(inside, sample(speed, curve(k, 0.5, car_in=0.05), model_curvature=k), 3.) * k < 0.
  assert not inside.cut


@pytest.mark.parametrize("car_left", (0.002, 0.05, 0.2))
def test_kova_nothing_pulls_further_left_of_the_centre(car_left):
  # a straight road, the car left of the centre, the model's path 0.3 m right of the centre: carrot pulls left, KOVA does not
  c = Centering()
  for _ in range(int(round(5. / DT))):
    corr = c.update(sample(70. / 3.6, straight(car_left, car_left + 0.3)))
    assert corr >= 0. and c.accel >= 0., (corr, c.accel)
    assert c.integral >= 0.
  assert c.acting and c.cut


def test_kova_the_cut_leaves_the_pull_back_to_the_centre_bit_for_bit(monkeypatch):
  # car left of the centre / outside a curve, the model's path toward the centre: the correction is carrot's, untouched
  speed = 50. / 3.6
  cases = [sample(70. / 3.6, straight(0.3, 0.)),  # left of the centre, pulled right
           sample(70. / 3.6, straight(-0.3, 0.)),  # right of the centre, pulled left
           sample(speed, curve(1. / 150., -0.3, car_in=-0.1), model_curvature=1. / 150.),  # outside, the path outer still
           sample(speed, curve(-1. / 150., -0.3, car_in=-0.1), model_curvature=-1. / 150.)]

  def seq(s):
    c = Centering()
    out = [c.update(s) for _ in range(int(round(5. / DT)))]
    return out, c
  kova = [seq(s) for s in cases]
  monkeypatch.setattr(lc, "outer_sides", lambda sample, car: ())
  carrot = [seq(s)[0] for s in cases]
  for (out, c), ref in zip(kova, carrot, strict=True):
    assert out == ref  # the same floats
    assert any(x != 0. for x in out) and not c.cut


def test_kova_the_cut_acts_in_the_same_frame_and_the_pull_comes_back_slowly():
  speed, k = 50. / 3.6, 1. / 150.
  c = Centering()
  settle(c, sample(speed, curve(k, 0.5, car_in=0.05), model_curvature=k), 3.)
  assert c.accel < -0.1  # pulling out (to the left)
  # the car drifts 1 cm past the centre to the outside: 0 at once, not over the 0.5 s smoothing
  assert c.update(sample(speed, curve(k, 0.5, car_in=-0.01), model_curvature=k)) == 0.
  assert c.cut and c.accel == 0. and c.blend == 1.
  # inside again: from 0, at most 0.4 m/s^2 per second
  before = c.accel
  for _ in range(10):
    c.update(sample(speed, curve(k, 0.5, car_in=0.05), model_curvature=k))
    assert abs(c.accel - before) <= ACCEL_RATE_MAX * DT + 1e-12
    before = c.accel
  assert c.accel * k < 0. and not c.cut


def test_kova_the_cut_also_acts_while_ramping_out():
  c = Centering()
  settle(c, sample(70. / 3.6, straight(-0.3, 0.)), 3.)  # right of the centre, pulled left
  assert c.accel < -0.05
  # blocked (driver, turn signal ...) and the car is now left of the centre: the left pull still ramping out is cut
  assert c.update(sample(70. / 3.6, straight(0.05, -0.3), allowed=False)) == 0.
  assert c.cut and 0. < c.blend < 1.


def test_kova_the_integral_does_not_wind_up_toward_an_outer_side(monkeypatch):
  # with the real gain the car's offset already integrates toward the centre; a reversed gain shows the guard holds it
  monkeypatch.setattr(lc, "INTEGRAL_GAIN", -lc.INTEGRAL_GAIN)
  c = Centering()
  settle(c, sample(70. / 3.6, straight(0.3, 0.)), 3.)  # left of the centre: the reversed gain would wind to the left
  assert c.integral == 0. and c.integral_held
  c = Centering()
  settle(c, sample(70. / 3.6, straight(-0.3, 0.)), 3.)  # right of the centre: nothing outer, it winds (reversed: right)
  assert c.integral > 0. and not c.integral_held


def test_kova_lane_centering_never_pulls_further_left():
  lines = straight(0.05, 0.35)  # the car 5 cm left of the centre, the path 0.3 m right of it (carrot pulls left)
  lcn = LaneCentering(setting=1)
  accels = [lcn.step(inputs(left_y=lines[0], right_y=lines[1], path_y=lines[2])) for _ in range(int(round(5. / DT)))]
  assert all(a >= 0. for a in accels) and lcn.accel >= 0.
  assert lcn.state == State.active and lcn.centering.cut


# *** KOVA conditions (LaneCentering) ***

def inputs(**kw):
  lines = straight(0.3, 0.)
  i = Inputs(lat_active=True, v_ego=70. / 3.6, steering_pressed=False, driver_blinker=False, lane_change=False,
             auto_lane_change=False, returning=False, nav_turn_signal=False, desire=0., model_curvature=0., lane_x=XS,
             left_y=lines[0], right_y=lines[1], left_prob=0.9, right_prob=0.9, path_x=XS, path_y=lines[2])
  for k, v in kw.items():
    setattr(i, k, v)
  return i


def run(lcn, i, seconds):
  out = []
  for _ in range(int(round(seconds / DT))):
    out.append(lcn.step(i))
  return out


def test_centre_right_of_the_car_gives_a_curvature_to_the_right():
  # modelV2 y and the openpilot curvature both grow to the right (auto_lane_change.return_curvature)
  lcn = LaneCentering(setting=1)
  out = run(lcn, inputs(), 3.)
  assert out[-1] > 0. and lcn.accel > 0.
  assert lcn.state == State.active
  lcn = LaneCentering(setting=1)
  lines = straight(-0.3, 0.)
  out = run(lcn, inputs(left_y=lines[0], right_y=lines[1]), 3.)
  assert out[-1] < 0.


BLOCKS = (
  ("steering_pressed", True, "steering", lc.DRIVER_STEER_HOLD_S),
  ("driver_blinker", True, "blinker", lc.LANE_CHANGE_HOLD_S),
  ("lane_change", True, "lane_change", lc.LANE_CHANGE_HOLD_S),
  ("auto_lane_change", True, "lane_change", lc.LANE_CHANGE_HOLD_S),
  ("returning", True, "returning", lc.LANE_CHANGE_HOLD_S),
  ("nav_turn_signal", True, "nav_turn_signal", lc.LANE_CHANGE_HOLD_S),
  ("desire", 0.25, "desire", lc.LANE_CHANGE_HOLD_S),
)


@pytest.mark.parametrize("field,value,reason,hold", BLOCKS)
def test_each_condition_takes_it_out_within_half_a_second_and_holds_after(field, value, reason, hold):
  lcn = LaneCentering(setting=1)
  run(lcn, inputs(), 3.)
  assert lcn.state == State.active
  blocked = run(lcn, inputs(**{field: value}), 2.)
  assert lcn.reason == reason
  assert all(x == 0. for x in blocked[int(round(lc.RAMP_OUT_S / DT)) - 1:]), blocked
  assert abs(blocked[0]) > 0.
  assert lcn.state == State.idle
  # after it ends: nothing for the hold, then it ramps in again
  after = run(lcn, inputs(), hold)
  assert all(x == 0. for x in after), (field, after)
  assert lcn.reason.endswith("_hold")
  again = run(lcn, inputs(), 2.)
  assert again[-1] > 0. and lcn.reason == ""


def test_desire_below_the_carrot_threshold_does_not_block():
  lcn = LaneCentering(setting=1)
  assert run(lcn, inputs(desire=0.19), 3.)[-1] > 0.


def test_not_steering_resets_at_once():
  # always-on steering without cruise is latActive too: the same; without latActive it is 0 at once (carrot resets it)
  lcn = LaneCentering(setting=1)
  run(lcn, inputs(), 3.)
  assert run(lcn, inputs(lat_active=False), DT) == [0.]
  assert lcn.reason == "lat" and lcn.state == State.idle and lcn.centering.blend == 0. and lcn.centering.integral == 0.


@pytest.mark.parametrize("why,kw", (
  ("slow", {"v_ego": 29. / 3.6}),
  ("faint line", {"left_prob": 0.45}),
  ("sharp curve", {"model_curvature": 1. / 45.}),
  ("curve tighter than 80 m with unsure lines", {"model_curvature": 1. / 70., "left_prob": 0.55, "right_prob": 0.55}),
))
def test_carrot_geometry_conditions(why, kw):
  lcn = LaneCentering(setting=1)
  run(lcn, inputs(), 3.)
  out = run(lcn, inputs(**kw), 1.)
  assert out[-1] == 0., why
  assert lcn.state == State.idle


def test_setting_off_is_exactly_zero_and_untouched():
  lcn = LaneCentering(setting=0)
  assert all(x == 0. for x in run(lcn, inputs(), 3.))
  assert lcn.state == State.off and lcn.accel == 0.
  for k in (0.0, 1e-4, -3.3e-3, 0.0123456789):
    assert corrected_curvature(k, 0.) is k  # the same value, bit for bit
  assert corrected_curvature(1e-3, 1e-4) == pytest.approx(1.1e-3)


def test_setting_read_once_a_second(monkeypatch):
  values = iter([1] * 100)
  monkeypatch.setattr(lc, "read_setting", lambda params: next(values))
  lcn = LaneCentering(params=object())
  assert lcn.setting == 1
  calls = []
  monkeypatch.setattr(lc, "read_setting", lambda params: calls.append(1) or 0)
  for _ in range(lc.SETTING_POLL_FRAMES - 1):
    lcn.poll_setting()
  assert lcn.setting == 1 and calls == []
  lcn.poll_setting()
  assert lcn.setting == 0 and calls == [1]


def test_read_setting_never_raises():
  assert lc.read_setting(None) == lc.SETTING_DEFAULT == 0


def _model_msg(centre=0.3, prob=0.9, k=0.0):
  from openpilot.cereal import messaging
  msg = messaging.new_message('modelV2')
  md = msg.modelV2
  lines = md.init('laneLines', 4)
  for n, y in enumerate((centre - 5.25, centre - 1.75, centre + 1.75, centre + 5.25)):
    lines[n].x = XS.tolist()
    lines[n].y = (y + k * XS * XS / 2.).tolist()
  md.laneLineProbs = [0.5, prob, prob, 0.5]
  md.position.x = XS.tolist()
  md.position.y = (k * XS * XS / 2.).tolist()
  md.action.desiredCurvature = k
  md.meta.desireState = [1.] + [0.] * 7
  return msg


class _SM(dict):
  pass


def _sm(lat_active=True):
  from openpilot.cereal import messaging
  cc = messaging.new_message('carControl')
  cc.carControl.latActive = lat_active
  return _SM(carControl=cc.carControl)


def _cs(**kw):
  from openpilot.cereal import messaging
  cs = messaging.new_message('carState').carState
  for k, v in kw.items():
    setattr(cs, k, v)
  return cs


class _ALC:
  def __init__(self, returning=False):
    from openpilot.cereal import log
    self.returning = returning
    self.active_dir = log.LaneChangeDirection.none


def test_update_modeld_with_a_model_message_and_meta():
  from openpilot.cereal import log
  lcn = LaneCentering(setting=1)
  msg = _model_msg()
  out = 0.
  for _ in range(60):
    out = lcn.update_modeld(_sm(), msg.modelV2, _cs(), log.LaneChangeState.off, _ALC(), 70. / 3.6)
  assert out > 0.
  kmeta = custom.KovaModelMeta.new_message()  # kova_up10_1215 5부 B: our meta fields are in kovaModelMeta
  lcn.publish(kmeta)
  assert kmeta.kovaLaneCentering == custom.KovaLaneCentering.active
  assert kmeta.kovaLaneCenteringAccel == pytest.approx(lcn.accel, rel=1e-6)
  # each modeld condition
  for why, args in (("lane change", (_sm(), _cs(), log.LaneChangeState.preLaneChange, _ALC())),
                    ("returning", (_sm(), _cs(), log.LaneChangeState.off, _ALC(returning=True))),
                    ("blinker", (_sm(), _cs(leftBlinker=True), log.LaneChangeState.off, _ALC())),
                    ("steering", (_sm(), _cs(steeringPressed=True), log.LaneChangeState.off, _ALC())),
                    ("not steering", (_sm(False), _cs(), log.LaneChangeState.off, _ALC()))):
    lcn = LaneCentering(setting=1)
    for _ in range(60):
      lcn.update_modeld(_sm(), msg.modelV2, _cs(), log.LaneChangeState.off, _ALC(), 70. / 3.6)
    sm, cs, state, alc = args
    outs = [lcn.update_modeld(sm, msg.modelV2, cs, state, alc, 70. / 3.6) for _ in range(12)]
    assert outs[-1] == 0., why
  # the navigation turn signal and the model desire
  lcn = LaneCentering(setting=1)
  for _ in range(60):
    lcn.update_modeld(_sm(), msg.modelV2, _cs(), log.LaneChangeState.off, _ALC(), 70. / 3.6)
  # kova_up10_1215 5부 B: modeld's kovaModelMeta carries the navigation turn signal (was modelV2.meta.kovaTurnSignal)
  kmeta = custom.KovaModelMeta.new_message(kovaTurnSignal=custom.KovaTurnSignal.left)
  outs = [lcn.update_modeld(_sm(), msg.modelV2, _cs(), log.LaneChangeState.off, _ALC(), 70. / 3.6, kmeta) for _ in range(12)]
  assert outs[-1] == 0. and lcn.reason == "nav_turn_signal"
  kmeta.kovaTurnSignal = custom.KovaTurnSignal.none
  msg.modelV2.meta.desireState = [0.7, 0., 0., 0.3, 0., 0., 0., 0.]
  lcn.update_modeld(_sm(), msg.modelV2, _cs(), log.LaneChangeState.off, _ALC(), 70. / 3.6, kmeta)
  assert lcn.reason == "desire"


def test_update_modeld_off_reads_nothing():
  lcn = LaneCentering(setting=0)
  assert lcn.update_modeld(None, None, None, None, None, 20.) == 0.
  assert lcn.state == State.off


def test_modeld_order_and_return_overwrite():
  # modeld: the correction after the model curvature (prev_action = action, uncorrected) and before the return, which still
  # overwrites desiredCurvature; applied only when not 0 (setting 0: the curvature is never written)
  # kova_up10_1215 5부: modeld calls its lane change parts in kovapilot/addon/modeld.py - the order read through both, modeld first
  src = (ROOT / "selfdrive/modeld/modeld.py").read_text() + (ROOT / "kovapilot/addon/modeld.py").read_text()
  a = src.index("prev_action = action\n")
  b = src.index("centering = LCN.update_modeld(sm, modelv2_send.modelV2, driver_cs, DH.lane_change_state, ALC, v_ego, kova_meta)")
  c = src.index("if centering != 0.0:\n      modelv2_send.modelV2.action.desiredCurvature = corrected_curvature(action.desiredCurvature, centering)")
  d = src.index("return_curvature = ALC.return_curvature(modelv2_send.modelV2, v_ego, last_curvature)")
  e = src.index("if return_curvature is not None:\n      modelv2_send.modelV2.action.desiredCurvature = return_curvature")
  f = src.index("DH.update(driver_cs, sm['carControl'].latActive, lane_change_prob, ALC)")
  g = src.index("kova_meta.kovaTurnSignal = NB.update(")  # kova_up10_1215 5부 B: into kovaModelMeta
  assert a < f < g < b < c < d < e
  # kova_lcfix_1203: the lane change assist in a curve (AutoLaneChange.assist_curvature) is the third write, between the two
  assert src.count("modelv2_send.modelV2.action.desiredCurvature =") == 3


def test_returning_keeps_the_return_curvature():
  # while returning the correction is 0 and the return overwrites the curvature anyway
  lcn = LaneCentering(setting=1)
  run(lcn, inputs(), 3.)
  outs = run(lcn, inputs(returning=True), 1.)
  assert outs[-1] == 0.
  model, ret = 0.001, -0.002
  desired = corrected_curvature(model, outs[-1])
  desired = ret if ret is not None else desired
  assert desired == ret


# *** cluster LKA icon (hudControl.laneCentering) ***
# kova_lkaicona_1203 (janpoo 12/03 10:35 "A로 하자", plan A): the icon means "openpilot steers with the lane lines seen".
# Both lane lines next to the car (modelV2.laneLineProbs 1 and 2) above 0.5 for more than 1 s: green; not for more than
# 1 s: gray (one line only is not seen); not steering: off at once. The same with steering.lane_centering on or off.
# Before (kova_lanemode2_1202) it was green only while this correction acted, so always gray with the setting off.

ICON_FRAMES = int(round(lc.ICON_HOLD_S / 0.01))  # controlsd steps (100 Hz) in ICON_HOLD_S
BOTH = (0.1, 0.9, 0.9, 0.1)
LEFT_ONLY = (0.1, 0.9, 0.2, 0.1)
RIGHT_ONLY = (0.1, 0.2, 0.9, 0.1)
NO_LINES = (0.9, 0.1, 0.1, 0.9)  # the outer lines (0 and 3) do not count


def test_icon_green_after_more_than_a_second_gray_after_more_than_a_second():
  icon = CenteringIcon()
  frames = int(round(lc.ICON_HOLD_S / 0.01))
  assert not icon.update(True, False)
  out = [icon.update(True, True) for _ in range(frames + 1)]
  assert not any(out[:frames]) and out[frames]
  # a short gap (under 1 s) keeps it green
  assert all(icon.update(True, False) for _ in range(frames - 1))
  assert icon.update(True, True)
  out = [icon.update(True, False) for _ in range(frames + 1)]
  assert all(out[:frames]) and not out[frames]
  # lines seen again under 1 s keeps it gray
  assert not any(icon.update(True, True) for _ in range(frames))


def test_icon_off_without_steering_and_gray_again_from_its_start():
  icon = CenteringIcon()
  assert not any(icon.update(True, False) for _ in range(500))  # lines never seen: never green
  for _ in range(200):
    icon.update(True, True)
  assert icon.green
  assert not icon.update(False, True)  # not steering: off (the camera's icon goes out, opendbc)
  assert not icon.update(True, True)  # from the start of steering gray again until 1 s


def test_icon_lines_seen_needs_both_lines_above_the_threshold():
  from openpilot.kovapilot.hud import lane_display
  assert lane_display.LKA_ICON_LINE_PROB == lane_display.LANE_SHOW_PROB == 0.5  # the cluster lane line threshold
  seen = lane_display.lka_icon_lines_seen
  assert seen(BOTH) and seen([0., 0.51, 0.51, 0.])
  assert not seen(LEFT_ONLY) and not seen(RIGHT_ONLY) and not seen(NO_LINES)
  assert not seen([0., 0.5, 0.9, 0.]) and not seen([0., 0.9, 0.5, 0.])  # 0.5 itself is not above
  assert not seen([0., math.nan, 0.9, 0.])
  assert not seen([0.9, 0.9]) and not seen([])  # fewer than 3 lines: not seen


class _SubMaster(dict):
  """What controlsd.publish() reads of its SubMaster."""
  def __init__(self, msgs):
    super().__init__(msgs)
    self.alive = dict.fromkeys(msgs, True)
    self.valid = {**dict.fromkeys(msgs, True), "driverAssistance": False}
    self.logMonoTime = dict.fromkeys(msgs, 0)

  def all_checks(self, services=None):
    return True


def _controls():
  """controlsd.Controls with only what publish() needs (test_driver_condition._controls_cc does this for state_control)."""
  from unittest.mock import MagicMock
  from opendbc.car.structs import car
  from openpilot.cereal import log
  from openpilot.kovapilot.hud.lane_display import LaneLineDisplay
  from openpilot.selfdrive.controls import controlsd
  c = object.__new__(controlsd.Controls)
  c.CP = car.CarParams.new_message(steerControlType="angle")
  c.curvature = c.desired_curvature = 0.
  c.calibrated_pose = c.standstill_hold = c.angle_command_filter = None
  c.steer_limited_by_safety = False
  c.lane_lines = LaneLineDisplay()
  c.lane_centering_icon = CenteringIcon()
  c.LoC = MagicMock(long_control_state="off")
  c.LoC.pid.p = c.LoC.pid.i = c.LoC.pid.f = 0.
  c.pm = MagicMock()
  c.sm = _SubMaster({"carState": car.CarState.new_message(vEgo=20., canValid=True),
                     "longitudinalPlan": log.LongitudinalPlan.new_message(),
                     "selfdriveState": log.SelfdriveState.new_message(),
                     "kovaNavigation": None,
                     "modelV2": log.ModelDataV2.new_message(),
                     "driverMonitoringState": log.DriverMonitoringState.new_message(),
                     # kova_up10_1215 5부 B: our fields of these four messages in their kova messages
                     "kovaDriverMonitoring": custom.KovaDriverMonitoring.new_message(),
                     "kovaSelfdriveState": custom.KovaSelfdriveState.new_message(),
                     "kovaModelMeta": custom.KovaModelMeta.new_message(),
                     "kovaLongitudinalPlan": custom.KovaLongitudinalPlan.new_message()})
  return c


def _first_difference(a, b):
  """The first step where two icon runs differ, None when the same (a short failure message: with CI=1 pytest would
  ndiff the whole lists, which takes minutes)."""
  assert len(a) == len(b)
  return next((i for i, (x, y) in enumerate(zip(a, b, strict=True)) if x != y), None)


def _icons(c, frames, probs=BOTH, lat_active=True, centering="off"):
  """frames controlsd steps (0.01 s each) with modelV2.laneLineProbs probs and modelV2.meta.kovaLaneCentering centering
  ('off' is the setting off): hudControl.laneCentering of the carControl sent each step."""
  from opendbc.car.structs import car
  from openpilot.cereal import log
  model = c.sm["modelV2"]
  model.laneLineProbs = list(probs)
  c.sm["kovaModelMeta"].kovaLaneCentering = centering  # kova_up10_1215 5부 B: our meta fields are in kovaModelMeta
  out = []
  for _ in range(frames):
    c.pm.reset_mock()
    CC = car.CarControl.new_message(enabled=lat_active, latActive=lat_active)
    c.publish(CC, log.ControlsState.LateralAngleState.new_message())
    service, msg = c.pm.send.call_args.args
    assert service == "carControl"
    out.append(msg.carControl.hudControl.laneCentering)
  return out


def test_controlsd_icon_green_after_both_lines_seen_for_more_than_a_second():
  c = _controls()  # the lane centering setting off (state 'off'), its default
  out = _icons(c, ICON_FRAMES + 1)
  assert not any(out[:ICON_FRAMES]) and out[ICON_FRAMES]
  assert all(_icons(c, 500))


def test_controlsd_icon_keeps_green_through_a_short_gap_gray_after_more_than_a_second():
  c = _controls()
  assert _icons(c, ICON_FRAMES + 1)[-1]
  for gap in (NO_LINES, LEFT_ONLY, RIGHT_ONLY, ()):
    assert all(_icons(c, ICON_FRAMES - 1, gap)), gap  # under 1 s: still green
    assert all(_icons(c, 1))
  out = _icons(c, ICON_FRAMES + 1, NO_LINES)
  assert all(out[:ICON_FRAMES]) and not out[ICON_FRAMES]
  assert not any(_icons(c, ICON_FRAMES))  # seen again for only 1 s: still gray
  assert _icons(c, 1) == [True]


@pytest.mark.parametrize("probs", (LEFT_ONLY, RIGHT_ONLY, NO_LINES, (0.9, 0.9), ()),
                         ids=("left_only", "right_only", "no_lines", "two_lines", "empty"))
def test_controlsd_icon_gray_with_one_line_or_none_also_while_the_centering_acts(probs):
  c = _controls()
  assert not any(_icons(c, 5 * ICON_FRAMES, probs, centering="active"))


def test_controlsd_icon_off_at_once_without_steering():
  c = _controls()
  assert _icons(c, ICON_FRAMES + 1)[-1]
  assert _icons(c, 1, lat_active=False) == [False]  # at once, with the lines still seen (opendbc: the camera's icon)
  assert not any(_icons(c, 300, lat_active=False))
  out = _icons(c, ICON_FRAMES + 1)  # steering again: gray until the lines were seen for more than 1 s again
  assert not any(out[:ICON_FRAMES]) and out[ICON_FRAMES]


def test_controlsd_icon_gray_without_a_live_model():
  c = _controls()
  assert _icons(c, ICON_FRAMES + 1)[-1]
  c.sm.alive["modelV2"] = False  # the last laneLineProbs are not trusted: not seen
  out = _icons(c, ICON_FRAMES + 1)
  assert all(out[:ICON_FRAMES]) and not out[ICON_FRAMES]


def test_controlsd_icon_the_same_with_the_lane_centering_on_or_off():
  # setting off: modelV2.meta.kovaLaneCentering always 'off'. On: here 'active' exactly while the lines are not both seen
  # and 'idle' while they are, so the old rule (green while the correction acts) would draw the opposite
  pattern = [BOTH] * 150 + [LEFT_ONLY] * 60 + [BOTH] * 40 + [NO_LINES] * 150 + [RIGHT_ONLY] * 120 + [BOTH] * 200
  off, on = _controls(), _controls()
  icons_off = [_icons(off, 1, probs)[0] for probs in pattern]
  icons_on = [_icons(on, 1, probs, centering="idle" if probs == BOTH else "active")[0] for probs in pattern]
  assert _first_difference(icons_off, icons_on) is None
  assert any(icons_off) and not all(icons_off)


class _PlanAHold:
  """The count behind the approved plan A numbers (kova_lkaicon_1203 lka2.py Hold with 'A_lines', carControl 100 Hz):
  both laneLineProbs 1 and 2 above 0.5 wanted (fewer than 3 lines: not), a change only after more than 100 steps, off at
  once without steering."""
  def __init__(self):
    self.on, self.n = False, 0

  def update(self, steering, probs):
    p = list(probs)
    ll = (p[1], p[2]) if len(p) >= 3 else (0., 0.)
    want = ll[0] > 0.5 and ll[1] > 0.5
    if not steering:
      self.on, self.n = False, 0
      return False
    if want != self.on:
      self.n += 1
      if self.n > 100:
        self.on, self.n = want, 0
    else:
      self.n = 0
    return self.on


def test_controlsd_icon_matches_the_plan_a_count():
  rng = np.random.default_rng(1203)
  choices = (BOTH, BOTH, BOTH, LEFT_ONLY, RIGHT_ONLY, NO_LINES, (0.1, 0.5, 0.9, 0.1), (0.1, 0.5001, 0.5001, 0.1),
             (0.9, 0.9), ())
  states = ("off", "idle", "active", "fading")
  c, ref = _controls(), _PlanAHold()
  got, want = [], []
  for _ in range(60):
    probs = choices[rng.integers(len(choices))]
    lat = bool(rng.random() < 0.85)
    frames = int(rng.integers(1, 250))
    got += _icons(c, frames, probs, lat_active=lat, centering=states[rng.integers(len(states))])
    want += [ref.update(lat, probs) for _ in range(frames)]
  assert _first_difference(got, want) is None
  assert 0 < sum(got) < len(got)


def test_controlsd_fills_the_hud_field():
  src = (ROOT / "kovapilot/addon/controlsd.py").read_text()  # kova_up10_1215 3부: controlsd's addon
  assert "hudControl.laneCentering = self.lane_centering_icon.update(" in src
  # kova_lkaicona_1203: from the lane lines, not from the lane centering state
  assert "CC.latActive, self.sm.alive['modelV2'] and lka_icon_lines_seen(model.laneLineProbs))" in src
  assert "kovaLaneCentering" not in src


# *** setting and log ***

def test_setting_in_the_catalog():
  catalog = json.loads((ROOT / "kovapilot/config/kova_params.json").read_text())
  setting = {s["key"]: s for s in catalog["settings"]}["steering.lane_centering"]
  assert setting["groupId"] == "steering"
  assert (setting["type"], setting["control"], setting["options"], setting["defaultValue"]) == ("enum", "switch", [0, 1], 0)
  assert setting["applyPolicy"] == "immediate"


def test_log_fields():
  from openpilot.cereal import messaging
  # kova_up10_1215 5부 B: our lane centering fields are kovaModelMeta's (were modelV2.meta)
  msg = messaging.new_message('kovaModelMeta')
  msg.kovaModelMeta.kovaLaneCentering = "fading"
  msg.kovaModelMeta.kovaLaneCenteringAccel = -0.12
  assert msg.kovaModelMeta.kovaLaneCentering == custom.KovaLaneCentering.fading
  for value, name in lc.STATE_NAMES.items():
    assert getattr(custom.KovaLaneCentering, name) == value, name
