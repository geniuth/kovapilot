"""Speed camera deceleration fix A (kova_camdecelfix_1207, janpoo 12/07 23:49:35 '1. A 2. A').

kova_camdecel_1207 found a camera at 60 km/h passed at 74 km/h 100 m before it (12/07 20:14:46, 96 km/h, 586 m): plannerd reads
the camera socket a few ms after modelV2 (its now), so a report observed in those ms was 'expired' (negative age), the approach
was dropped and started again from the speed of the moment, 6 to 8 times in 21 s; and the cruise deceleration (0.5 m/s^2)
could not reach 60 km/h by 100 m from 586 m at 96 km/h anyway. Now a report up to MAX_CAMERA_FUTURE_NS ahead is fresh (age 0),
plannerd's speed cameras finish at least CAMERA_MIN_FINISH_M before the camera, and an approach the cruise deceleration cannot
bring there starts at once and plans the deceleration it needs (x1.15, at most 1.2 m/s^2, also when even that is short), never
above the cruise deceleration ramp. Road limits, speed bumps and the stock navigation estimate keep their finish and deceleration.

KOVA: 보고 빠짐(0.25 초 안 '미래' 보고는 나이 0)·과속 카메라 끝점 늘 100 m 이상·0.5 로 모자랄 때만 필요한 만큼 1.2 m/s² 까지.
"""
import inspect
from pathlib import Path

import pytest
from opendbc.car.structs import car

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.camera_runtime import (BUMP_KIND, CAMERA_EVENT_SERVICE, CAMERA_KIND, CAMERA_MIN_FINISH_M, ROAD_LIMIT_KIND,
                                                      ROAD_LIMIT_SOURCE, CameraRuntime)
from openpilot.kovapilot.bridges.camera_shadow import HURRY_MARGIN, HURRY_STEP_MPS2, CameraShadow
from openpilot.kovapilot.navigation import camera_input
from openpilot.kovapilot.navigation.camera_input import MAX_CAMERA_AGE_NS, MAX_CAMERA_FUTURE_NS, CameraInput, CameraInputs
from openpilot.kovapilot.navigation.camera_profile import STOCK_NAVI_DECEL_MPS2, speed_ramp, target_distance
from openpilot.kovapilot.navigation.vehicle_navi import VEHICLE_SOURCE
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import set_model
from openpilot.selfdrive.controls.lib.longitudinal_planner import (A_CRUISE_MIN, A_SPEED_CAP_MIN, CRUISE_ACCEL_RESPONSE_TIME,
                                                                   J_CRUISE_VALS, LongitudinalPlanner)

SEC = 1_000_000_000
MS = 1_000_000
FRAME_NS = int(DT_MDL * 1e9)
KPH = 1 / 3.6
DELAY_S = 0.5  # longitudinalActuatorDelay (plannerd response = CRUISE_ACCEL_RESPONSE_TIME + this)
RESPONSE_S = CRUISE_ACCEL_RESPONSE_TIME + DELAY_S
APP = "kova_navi_app"
REPORT_NS = 105 * MS  # the app's report interval in the 12/07 rlogs


def runtime(profile=1, *, new=True, kind=CAMERA_KIND):
  """plannerd speed_runtime(kind, ...) at this delay: the speed camera kind gets the two new values, the other kinds none."""
  estimated = {CAMERA_KIND: {VEHICLE_SOURCE: STOCK_NAVI_DECEL_MPS2}, ROAD_LIMIT_KIND: {ROAD_LIMIT_SOURCE: STOCK_NAVI_DECEL_MPS2},
               BUMP_KIND: None}[kind]
  extra = {"min_finish_m": CAMERA_MIN_FINISH_M, "max_decel_mps2": -A_SPEED_CAP_MIN} if new and kind == CAMERA_KIND else {}
  return CameraRuntime(profile, decel_limit_mps2=-A_CRUISE_MIN, jerk_limit_mps3=min(J_CRUISE_VALS), response_time_s=RESPONSE_S,
                       estimated_distance_sources=estimated, kind=kind, **extra)


def shadow(profile, *, new=True):
  extra = {"min_finish_m": CAMERA_MIN_FINISH_M, "max_decel_mps2": -A_SPEED_CAP_MIN} if new else {}
  return CameraShadow(profile, decel_limit_mps2=-A_CRUISE_MIN, jerk_limit_mps3=min(J_CRUISE_VALS), response_time_s=RESPONSE_S, **extra)


def message(seq, distance_m, observed_ns, *, target_mps=60 * KPH, source=APP, event_id="camera-1", state="present"):
  event = messaging.new_message(CAMERA_EVENT_SERVICE, valid=True, logMonoTime=observed_ns)
  event.kovaCameraEvents.init("events", 1)  # kova_up10_1215 5부 B: the list is its events field
  event.kovaCameraEvents.events[0] = {"source": source, "session": "s1", "eventId": event_id, "sequence": seq, "observedMonoTime": observed_ns,
                               "state": state, "roadMatch": True, "verifiedSinglePoint": True, "distanceM": distance_m,
                               "targetMps": target_mps}
  return event.as_reader()


def report(seq, distance_m, observed_ns, *, target_mps=60 * KPH, source=APP):
  return CameraInput(source, "s1", "camera-1", seq, observed_ns, observed_ns, "present", True, distance_m, target_mps)


def needed_decel(ego_mps, target_mps, distance_m):
  """kova_camdecel_1207 sim_cd.py sample_adaptive: (needed x 1.15 up to 1.2, or None when 0.5 reaches the latest finish)."""
  finish_m = max(100.0, 20.0, target_mps * 2.0)
  room_m = distance_m - finish_m - ego_mps * RESPONSE_S
  if room_m <= 1.0:
    return 1.2
  for k in range(15):
    a = 0.5 + 0.05 * k
    if speed_ramp(ego_mps, target_mps, a, max_jerk_mps3=0.6).distance_m <= room_m:
      return None if k == 0 else min(1.2, a * 1.15)
  return 1.2


def drive(rt, *, v0_kph, target_kph, d0_m, late=(), follow="cap", seconds=90.0, planner=False):
  """20 Hz frames; the app reports every REPORT_NS (observed = sent, distance exact), read at the frame after them — a report in
  `late` (its index) is sent 4-6 ms after the modelV2 of the frame that reads it (the read comes a few ms after modelV2, as
  plannerd). follow='cap': the car is at the cap (never faster), 'const': it keeps its speed (the same drive for two runtimes);
  planner=True: the planner follows the cap and its output is the car's acceleration after DELAY_S. Rows (t, distance to the
  camera, speed, cap, approach object, planner output, cap decel)."""
  v = v0_kph * KPH
  x = 0.0
  plan = None
  if planner:
    cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=DELAY_S)
    plan = LongitudinalPlanner(cp, init_v=v)
    sm = planner_inputs(vEgo=v, vCruise=v0_kph)
    sm["selfdriveState"].personality = log.LongitudinalPersonality.standard
    pipe = [0.0] * int(round(DELAY_S / DT_MDL))
  sends = []
  t_ns, k = 13 * MS, 0
  while t_ns < seconds * SEC:
    frame = -(-t_ns // FRAME_NS)  # the first frame at or after it
    sends.append(frame * FRAME_NS + (4 + k % 3) * MS if k in late else t_ns)
    t_ns += REPORT_NS
    k += 1
  rows, seq, nxt = [], 0, 0
  for i in range(int(seconds / DT_MDL)):
    now = i * FRAME_NS
    read_until = now + 6 * MS
    while nxt < len(sends) and sends[nxt] <= read_until:
      seq += 1
      observed = sends[nxt]
      distance = d0_m - (x + v * (observed - now) / SEC)
      rt.update(message(seq, max(distance, 0.0), observed, target_mps=target_kph * KPH,
                        state="present" if distance > 0 else "passed"))
      nxt += 1
    cap = rt.speed_cap(now, v, v0_kph * KPH)
    a = None
    if planner:
      cs = sm["carState"]
      cs.vEgo, cs.aEgo, cs.vCruise = v, pipe[-1], v0_kph
      set_model(sm, v, 0.0)
      plan.update(sm, now_ns=now, camera_speed_cap=cap, camera_eligible=True, camera_decel_mps2=rt.cap_decel_mps2)
      a = float(plan.output_a_target)
    rows.append((now / SEC, d0_m - x, v, cap, rt.policy.approaches.get("camera-1"), a, rt.cap_decel_mps2))
    if planner:
      pipe = [a] + pipe[:-1]
      v = max(0.0, v + pipe[-1] * DT_MDL)
    elif cap is not None and follow == "cap":
      v = min(v, cap)
    x += v * DT_MDL
    if d0_m - x < -20:
      break
  return rows


def speed_at(rows, distance_m):
  return next(r[2] for r in rows if r[1] <= distance_m)


def starts(rows):
  """Approach objects of camera-1 in order (a new one after the first = a start again)."""
  seen = []
  for row in rows:
    if row[4] is not None and (not seen or seen[-1] is not row[4]):
      seen.append(row[4])
  return seen


def test_report_a_few_ms_ahead_is_fresh_and_keeps_the_approach(monkeypatch):
  # ① CameraInputs: up to MAX_CAMERA_FUTURE_NS ahead is fresh, further ahead or older than MAX_CAMERA_AGE_NS expired as before
  now = 10 * SEC
  for observed, fresh in ((now + 5 * MS, True), (now + MAX_CAMERA_FUTURE_NS, True), (now + MAX_CAMERA_FUTURE_NS + 1, False),
                          (now, True), (now - MAX_CAMERA_AGE_NS, True), (now - MAX_CAMERA_AGE_NS - 1, False)):
    inputs = CameraInputs()
    assert inputs.put(report(1, 300.0, observed)) is None
    current, excluded = inputs.current(now)
    assert (list(current) == ["camera-1"]) == fresh, observed - now
    assert excluded == ([] if fresh else [{"source": APP, "reason": "expired"}])
  assert MAX_CAMERA_FUTURE_NS == 250 * MS
  # CameraRuntime: a report 5 ms after the frame keeps the same approach and its cap; the old rule dropped it for that frame
  for new in (True, False):
    with monkeypatch.context() as m:
      if not new:
        m.setattr(camera_input, "MAX_CAMERA_FUTURE_NS", 0)  # the rule before: a report observed after now is 'expired'
      rt = runtime(1)
      rt.update(message(1, 586.0, 1 * SEC))
      first = rt.speed_cap(1 * SEC + 50 * MS, 26.67, 30.0)
      plan = rt.policy.approaches["camera-1"]
      rt.update(message(2, 583.2, 1 * SEC + 105 * MS))
      cap = rt.speed_cap(1 * SEC + 100 * MS, 26.6, 30.0)
      if new:
        assert rt.policy.approaches["camera-1"] is plan and plan.progress_m >= 0.0
        assert cap is not None and first is not None and cap <= first
        assert rt._traveled_since(1 * SEC + 105 * MS) == 0.0  # no negative travel: the reported distance as it is
        assert plan.start_distance_m - plan.progress_m == pytest.approx(583.2)
      else:
        assert cap is None and "camera-1" not in rt.policy.approaches
  # more than MAX_CAMERA_FUTURE_NS ahead: excluded as before (the approach goes)
  rt = runtime(1)
  rt.update(message(1, 586.0, 1 * SEC))
  assert rt.speed_cap(1 * SEC + 50 * MS, 26.67, 30.0) is not None
  rt.update(message(2, 580.0, 1 * SEC + 400 * MS))
  assert rt.speed_cap(1 * SEC + 100 * MS, 26.6, 30.0) is None and not rt.policy.approaches


@pytest.mark.parametrize("profile", (1, 2, 3))
@pytest.mark.parametrize("target_kph", (30, 60, 80))
def test_camera_finish_at_least_100_m(profile, target_kph):
  # ② the speed camera finish is at least 100 m before the camera whatever the profile (the profile 1 and 2 ones further out stay)
  target = target_kph * KPH
  ego = target + 20 * KPH
  for initial in (900.0, 150.0):
    sh = shadow(profile)
    sh.update(report(1, initial, SEC))
    finish = sh.observe(SEC, ego, ego, None)["cameras"][0]["target_distance_m"]
    assert finish >= CAMERA_MIN_FINISH_M
    assert finish == max(target_distance(profile, initial, target), CAMERA_MIN_FINISH_M) or sh.approaches["camera-1"].hurried
  # driven to the camera at the cap: the cap reaches the limit by 100 m and the old finish is never later than the new one
  rows = drive(runtime(profile), v0_kph=target_kph + 20, target_kph=target_kph, d0_m=900.0)
  assert speed_at(rows, CAMERA_MIN_FINISH_M) <= target + 1e-6
  old = drive(runtime(profile, new=False), v0_kph=target_kph + 20, target_kph=target_kph, d0_m=900.0)
  reach = next(r[1] for r in rows if r[2] <= target + 1e-6)
  reach_old = next(r[1] for r in old if r[2] <= target + 1e-6)
  assert reach >= reach_old - 1e-6
  assert len(starts(rows)) == 1


@pytest.mark.parametrize("v0_kph,d0_m", ((96, 586.0), (100, 500.0), (100, 300.0), (80, 200.0)))
def test_short_room_starts_now_and_plans_the_needed_deceleration(v0_kph, d0_m):
  # ③ 0.5 m/s^2 cannot reach 60 km/h by 100 m: the approach starts on receipt for every profile and plans the needed
  # deceleration x1.15 (sim_cd sample_adaptive), at most 1.2 (also when even 1.2 is short: janpoo '2. A')
  ego, target = v0_kph * KPH, 60 * KPH
  expected = needed_decel(ego, target, d0_m)
  assert expected is not None
  for profile in (1, 2, 3):
    rt = runtime(profile)
    rt.update(message(1, d0_m, SEC))
    assert rt.speed_cap(SEC + 50 * MS, ego, ego + 3.0) is not None
    plan = rt.policy.approaches["camera-1"]
    assert plan.hurried and plan.start_distance_m == d0_m
    assert plan.decel_limit_mps2 == pytest.approx(expected) and plan.decel_limit_mps2 <= -A_SPEED_CAP_MIN
    assert rt.cap_decel_mps2 == plan.decel_limit_mps2
    result = rt.policy.observe(SEC + 50 * MS, ego, ego, None)["cameras"][0]
    assert result["target_distance_m"] == max(CAMERA_MIN_FINISH_M, 2 * target)
    assert result["target_feasible"] == (speed_ramp(ego, target, 1.2, max_jerk_mps3=0.6).distance_m
                                         <= d0_m - CAMERA_MIN_FINISH_M - ego * RESPONSE_S)
  assert HURRY_STEP_MPS2 == 0.05 and HURRY_MARGIN == 1.15
  # the planner follows that deceleration (beyond A_CRUISE_MIN, never beyond it or A_SPEED_CAP_MIN); the old runtime stays at 0.5
  rows = drive(runtime(1), v0_kph=v0_kph, target_kph=60, d0_m=d0_m, planner=True, seconds=60.0)
  old = drive(runtime(1, new=False), v0_kph=v0_kph, target_kph=60, d0_m=d0_m, planner=True, seconds=60.0)
  first = starts(rows)[0]  # the drive's first report is read a frame later (a little nearer than d0_m)
  decel = needed_decel(ego, target, first.start_distance_m)
  assert first.hurried and first.decel_limit_mps2 == pytest.approx(decel)
  lowest, lowest_old = min(r[5] for r in rows), min(r[5] for r in old)
  assert -decel - 1e-6 <= lowest < A_CRUISE_MIN - 0.01
  assert lowest_old >= A_CRUISE_MIN - 1e-6
  assert speed_at(rows, CAMERA_MIN_FINISH_M) < speed_at(old, CAMERA_MIN_FINISH_M)
  if decel < 1.2:  # the needed deceleration fits: at the limit by 100 m
    assert speed_at(rows, CAMERA_MIN_FINISH_M) <= target + 0.3 * KPH
  # its cap is never above the old (0.5 m/s^2) cap on the same drive, and it starts once
  same = drive(runtime(1, new=False), v0_kph=v0_kph, target_kph=60, d0_m=d0_m, follow="const")
  new_caps = drive(runtime(1), v0_kph=v0_kph, target_kph=60, d0_m=d0_m, follow="const")
  for (_, d, _, cap_old, *_), (_, d_new, _, cap, *_) in zip(same, new_caps, strict=True):
    assert d == d_new
    if cap_old is not None:
      assert cap is not None and cap <= cap_old + 1e-9
  assert len(starts(rows)) == 1 and len(starts(new_caps)) == 1


@pytest.mark.parametrize("profile,v0_kph,d0_m", ((1, 80, 800.0), (1, 96, 900.0), (2, 80, 800.0), (2, 100, 988.0)))
def test_enough_room_keeps_the_ramp_byte_for_byte(profile, v0_kph, d0_m):
  # ④ when 0.5 m/s^2 reaches the limit by 100 m and the profile finish is 100 m or further: the same ramp, cap and deceleration
  assert needed_decel(v0_kph * KPH, 60 * KPH, d0_m) is None
  assert target_distance(profile, d0_m, 60 * KPH) >= CAMERA_MIN_FINISH_M
  rows = drive(runtime(profile), v0_kph=v0_kph, target_kph=60, d0_m=d0_m)
  old = drive(runtime(profile, new=False), v0_kph=v0_kph, target_kph=60, d0_m=d0_m)
  assert [r[:4] for r in rows] == [r[:4] for r in old]
  assert [r[6] for r in rows] == [r[6] for r in old]
  plan = next(r[4] for r in rows if r[4] is not None and r[4].ramp is not None)
  plan_old = next(r[4] for r in old if r[4] is not None and r[4].ramp is not None)
  assert plan.ramp == plan_old.ramp and not plan.hurried and plan.limit_ramp is None


def test_bumps_road_limits_and_stock_navigation_as_before():
  # ⑤ speed bumps and road limits get no new values from plannerd; the stock navigation estimate keeps its finish and 1.2
  for kind in (BUMP_KIND, ROAD_LIMIT_KIND):
    rt = runtime(2, kind=kind)
    assert rt.policy.min_finish_m == 0.0 and rt.policy.max_decel_mps2 is None
  bump = runtime(3, kind=BUMP_KIND)
  bump.update(message(1, 60.0, SEC, target_mps=30 * KPH, event_id="bump-1"))
  assert bump.speed_cap(SEC + 50 * MS, 50 * KPH, 60 * KPH) is not None
  plan = bump.policy.approaches["bump-1"]
  assert plan.min_finish_m == 0.0 and not plan.hurried and bump.cap_decel_mps2 == -A_CRUISE_MIN
  assert bump.policy.observe(SEC + 50 * MS, 50 * KPH, 50 * KPH, None)["cameras"][0]["target_distance_m"] == 20.0
  for profile in (1, 2, 3):
    caps = []
    for new in (True, False):
      rt = runtime(profile, new=new)
      seen = []
      for i, distance in enumerate((100.0, 95.0, 90.0, 80.0, 60.0, 40.0)):
        rt.update(message(i + 1, distance, SEC + i * 100 * MS, target_mps=50 * KPH, source=VEHICLE_SOURCE))
        seen.append((rt.speed_cap(SEC + i * 100 * MS + 50 * MS, 80 * KPH, 90 * KPH), rt.cap_decel_mps2))
      caps.append(seen)
      plan = rt.policy.approaches["camera-1"]
      assert plan.estimated_distance and not plan.hurried
    assert caps[0] == caps[1]
    assert caps[0][0][1] == STOCK_NAVI_DECEL_MPS2
  # plannerd: only the speed camera kind gets the 100 m finish and A_SPEED_CAP_MIN
  source = (Path(__file__).resolve().parents[2] / "kovapilot" / "addon" / "plannerd.py").read_text()
  assert "camera_kind = kind == CAMERA_KIND" in source
  assert "kind=kind, min_finish_m=CAMERA_MIN_FINISH_M if camera_kind else 0.0," in source
  assert "max_decel_mps2=-A_SPEED_CAP_MIN if camera_kind else None," in source
  assert "approach_start_m=CAMERA_APPROACH_START_M if camera_kind else None) if profile and isfinite(delay) and delay >= 0.0 else None" in source
  assert CAMERA_MIN_FINISH_M == 100.0 and -A_SPEED_CAP_MIN == 1.2
  assert "min_finish_m" in inspect.signature(CameraRuntime.__init__).parameters


def test_recorded_scene_reports_ahead_of_the_frame(monkeypatch):
  # ⑥ 12/07 20:14:46 꼴: 96 -> 60 km/h, the app's first report 586 m, a report every 0.105 s, some 4-6 ms after the modelV2 of
  # the frame that reads them: one approach to the end, at the limit 100 m before the camera; the old rule starts again
  late = set(range(3, 200, 7))
  rows = drive(runtime(1), v0_kph=96, target_kph=60, d0_m=586.0, late=late)
  assert len(starts(rows)) == 1
  plan = starts(rows)[0]
  assert plan.hurried and plan.decel_limit_mps2 == pytest.approx(0.55 * 1.15)
  assert all(r[3] is None or r[3] <= 60 * KPH + 1e-6 for r in rows if r[1] <= CAMERA_MIN_FINISH_M and r[1] > 0)
  assert speed_at(rows, CAMERA_MIN_FINISH_M) <= 60 * KPH + 1e-6
  with monkeypatch.context() as m:
    m.setattr(camera_input, "MAX_CAMERA_FUTURE_NS", 0)  # the rule before
    old = drive(runtime(1), v0_kph=96, target_kph=60, d0_m=586.0, late=late)
  assert len(starts(old)) > 1
  closed = drive(runtime(1), v0_kph=96, target_kph=60, d0_m=586.0, late=late, planner=True, seconds=60.0)
  assert len(starts(closed)) == 1 and speed_at(closed, CAMERA_MIN_FINISH_M) <= 60 * KPH + 0.3 * KPH
  assert min(r[5] for r in closed) >= -0.55 * 1.15 - 1e-6
