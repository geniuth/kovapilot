"""Speed camera ramp from 600 m (geniu 2026-12-16, after the 12/16 drive on master-jh-v1.0).

With a camera first reported about 800 m ahead, profile 1 (finish at 75 % of the first distance) and profile 2 (50 %) brought the
speed down to the camera's limit by about 600 m / 400 m in a short stretch at the cruise deceleration. plannerd's speed cameras
(CAMERA_APPROACH_START_M) now start at 600 m whatever the profile (at once when first reported closer, earlier when the cruise
deceleration needs more room) and spread the slowdown evenly down to CAMERA_MIN_FINISH_M before the camera; the way back up after
it is still the profile's. Estimated distances (stock navigation), road limits and speed bumps are as before.

KOVA: 과속 카메라는 프로필과 상관없이 600 m 부터 100 m 앞까지 고르게 천천히 줄임(통과 뒤 복귀는 프로필대로).
"""
from openpilot.kovapilot.bridges.camera_runtime import CAMERA_APPROACH_START_M, CAMERA_KIND, CAMERA_MIN_FINISH_M, CameraRuntime
from openpilot.kovapilot.navigation.camera_profile import STOCK_NAVI_DECEL_MPS2
from openpilot.kovapilot.navigation.vehicle_navi import VEHICLE_SOURCE
from openpilot.kovapilot.tests.test_camera_decel_1207 import KPH, MS, RESPONSE_S, SEC, drive, message, speed_at
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, A_SPEED_CAP_MIN, J_CRUISE_VALS


def runtime(profile, start=CAMERA_APPROACH_START_M):
  """plannerd speed_runtime(CAMERA_KIND, ...) at the 0.5 s delay; start=None: before this change."""
  return CameraRuntime(profile, decel_limit_mps2=-A_CRUISE_MIN, jerk_limit_mps3=min(J_CRUISE_VALS), response_time_s=RESPONSE_S,
                       estimated_distance_sources={VEHICLE_SOURCE: STOCK_NAVI_DECEL_MPS2}, kind=CAMERA_KIND,
                       min_finish_m=CAMERA_MIN_FINISH_M, max_decel_mps2=-A_SPEED_CAP_MIN, approach_start_m=start)


def first_cap_distance(rows, v0_mps):
  """Distance to the camera of the first frame whose cap is below the speed (the car slows down from there)."""
  return next(r[1] for r in rows if r[3] is not None and r[3] < v0_mps - 0.05)


def test_constants():
  assert CAMERA_APPROACH_START_M == 600.0 and CAMERA_MIN_FINISH_M == 100.0


def test_every_profile_starts_at_600_and_spreads_down_to_100():
  for profile in (1, 2, 3):
    rows = drive(runtime(profile), v0_kph=80, target_kph=60, d0_m=800)
    start = first_cap_distance(rows, 80 * KPH)
    assert 560.0 <= start <= CAMERA_APPROACH_START_M, (profile, start)
    plan = rows[-1][4] or next(r[4] for r in reversed(rows) if r[4] is not None)
    assert not plan.hurried
    # gradual: still clearly above the limit half way, at the limit by 100 m (not by 600 / 400 m as profile 1 / 2 before)
    assert 63 * KPH < speed_at(rows, 350.0) < 77 * KPH, profile
    assert speed_at(rows, 250.0) > 60 * KPH + 0.3, profile
    assert speed_at(rows, CAMERA_MIN_FINISH_M) <= 60 * KPH + 0.3, profile


def test_softer_than_before_for_profiles_1_and_2():
  for profile in (1, 2):
    old = drive(runtime(profile, None), v0_kph=80, target_kph=60, d0_m=800, planner=True, seconds=50)
    new = drive(runtime(profile), v0_kph=80, target_kph=60, d0_m=800, planner=True, seconds=50)
    old_min = min(r[5] for r in old)
    new_min = min(r[5] for r in new)
    assert old_min < -0.45 and new_min > -0.32, (profile, old_min, new_min)
    assert speed_at(old, 400.0) <= 60 * KPH + 0.3  # before: already at the limit 400 m before the camera
    assert speed_at(new, 400.0) > 65 * KPH
    for rows in (old, new):
      assert speed_at(rows, 0.0) <= 60 * KPH + 0.5


def test_far_report_waits_for_600_and_close_report_starts_at_once():
  rows = drive(runtime(1), v0_kph=80, target_kph=60, d0_m=2000, seconds=110)
  assert 560.0 <= first_cap_distance(rows, 80 * KPH) <= CAMERA_APPROACH_START_M
  assert speed_at(rows, 650.0) > 80 * KPH - 0.1
  assert speed_at(rows, CAMERA_MIN_FINISH_M) <= 60 * KPH + 0.3
  # first reported at 400 m: starts at once whatever the profile (profile 3 waited for its latest start before) and still
  # reaches the limit by 100 m
  runs = [drive(runtime(profile), v0_kph=80, target_kph=60, d0_m=400, seconds=40) for profile in (1, 2, 3)]
  before = [[r[2:4] for r in rows if r[1] > 0.0] for rows in runs]
  assert before[0] == before[1] == before[2]
  rows = runs[0]
  assert first_cap_distance(rows, 80 * KPH) > 370.0
  assert speed_at(rows, CAMERA_MIN_FINISH_M) <= 60 * KPH + 0.3
  old = drive(runtime(3, None), v0_kph=80, target_kph=60, d0_m=400, seconds=40)
  assert first_cap_distance(old, 80 * KPH) < first_cap_distance(rows, 80 * KPH) - 20.0


def test_a_bigger_drop_starts_earlier_than_600_when_the_cruise_deceleration_needs_it():
  rows = drive(runtime(1), v0_kph=110, target_kph=60, d0_m=1200, seconds=80)
  start = first_cap_distance(rows, 110 * KPH)
  assert start > CAMERA_APPROACH_START_M + 50.0
  assert speed_at(rows, CAMERA_MIN_FINISH_M) <= 60 * KPH + 0.3
  plan = next(r[4] for r in reversed(rows) if r[4] is not None)
  assert not plan.hurried


def test_recovery_after_the_camera_is_still_the_profile():
  # the car at the cap reaches the camera at its limit either way; from there the caps are the profile's as before
  for profile in (1, 2, 3):
    old = drive(runtime(profile, None), v0_kph=80, target_kph=60, d0_m=800)
    new = drive(runtime(profile), v0_kph=80, target_kph=60, d0_m=800)
    after_old = [r[3] for r in old if r[1] < 0.0]
    after_new = [r[3] for r in new if r[1] < 0.0]
    assert after_old and after_new
    n = min(len(after_old), len(after_new))
    # (the frame the camera is passed differs by a frame or two between the two drives)
    assert all((a is None) == (b is None) and (a is None or abs(a - b) < 0.1) for a, b in zip(after_old[:n], after_new[:n], strict=True)), profile


def test_stock_navigation_estimate_as_before():
  for profile in (1, 2, 3):
    caps = []
    for start in (None, CAMERA_APPROACH_START_M):
      rt = runtime(profile, start)
      seen = []
      for i, distance in enumerate((700.0, 690.0, 680.0, 660.0, 640.0, 620.0)):
        rt.update(message(i + 1, distance, SEC + i * 100 * MS, target_mps=50 * KPH, source=VEHICLE_SOURCE))
        seen.append((rt.speed_cap(SEC + i * 100 * MS + 50 * MS, 80 * KPH, 90 * KPH), rt.cap_decel_mps2))
      caps.append(seen)
    assert caps[0] == caps[1]
