"""A speed camera, road limit or speed bump cap the planner follows keeps its deceleration while the car is still faster than
the cap, after the set speed came down to or under it (kova_limitsync2_1203, janpoo 12/03 21:52 '크루즈 속도는 바로 반영하자',
23:33 / 23:45).

Road limit sync 2 (navigation.road_speed_limit_sync, kova_limitsync_1203) sets the cluster number to the road limit 3 s after it
appears, and carState.vCruise is that number x the wheel / cluster ratio (about 4 % under the limit on the Ioniq 9). The road
limit cap (stock navigation, planned up to 1.2 m/s^2) was then at or over the set speed: camera_shadow dropped it
(shadow.select_candidate: 0 < cap < set speed) and so did the planner, and the cruise candidate (at most A_CRUISE_MIN -0.5 m/s^2)
took over in the middle of the slowdown. Now camera_shadow passes on an approach or hold cap the car is still faster than, and
the planner keeps following one it followed on the last frame while the car is faster than it; reached, it is let go as before
and the cruise candidate takes the car on to the set speed. A cap at or over the set speed is never newly taken up (no flicker),
and the recovery ramps still end at the set speed.

KOVA: 설정 속도가 도로 제한(카메라·방지턱) 상한 밑으로 내려가도 차가 상한보다 빠른 동안은 그 감속(최대 1.2)을 이어 쓰고, 상한에 닿으면
지금처럼 놓는다. 상한이 설정 밑이거나 차가 상한보다 느리면·동기화 0·1이면 바탕과 같다.
"""
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass

import numpy as np
import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges import camera_shadow
from openpilot.kovapilot.bridges.camera_runtime import ROAD_LIMIT_KIND, ROAD_LIMIT_SOURCE, CameraRuntime
from openpilot.kovapilot.bridges.camera_shadow import CameraShadow
from openpilot.kovapilot.navigation.camera_input import CameraInput
from openpilot.kovapilot.navigation.camera_profile import STOCK_NAVI_DECEL_MPS2
from openpilot.kovapilot.navigation.navcamd import NavCamera, camera_message
from openpilot.kovapilot.navigation.vehicle_navi import HDA_INFO_4A3_ADDR
from openpilot.kovapilot.tests.test_camera_recovery_set_speed import FRAME_NS, PASS_NS, passed_camera
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import set_model
from openpilot.kovapilot.tests.test_nav_speed_limit_group import can_event, hda_info
import openpilot.kovapilot.addon.longitudinal_planner as lp  # kova_up10_1215 3부: the planner's KOVA blocks moved there
from openpilot.selfdrive.controls.lib.longitudinal_planner import (A_CRUISE_MIN, A_SPEED_CAP_MIN, CRUISE_ACCEL_RESPONSE_TIME,
                                                                   J_CRUISE_BP, J_CRUISE_VALS, LongitudinalPlanner)
from openpilot.kovapilot.config import upstream_v10  # geniu 2026-12-17: the master-jh free road switches below


@pytest.fixture(autouse=True)
def _master_jh_free_road(monkeypatch):
  # geniu 2026-12-17: these check our free road raise (and the old aggressive +0.1), which upstream_v10 now turns off for comma
  # 1.0's AccelBoost; here with the master-jh switches. KOVA: 빈 길 올림 시험은 옛 스위치(AccelBoost 끔·올림 켬)로.
  monkeypatch.setattr(upstream_v10, "ACCEL_BOOST", False)
  monkeypatch.setattr(upstream_v10, "NO_FREE_ROAD_RAISE", False)

SEC = 1_000_000_000
DT_NS = int(DT_MDL * 1e9)
KPH = 1 / 3.6
RATIO = 80.5 / 84  # carState.vCruise / cluster set number (rlog 7d1 19:52: cluster 84, vCruise 80.5)
DELAY_S = 0.5  # longitudinalActuatorDelay of the closed loop (the planner output acts on the car after this)
SYNC_S = 3.0  # road limit sync 2 lowers the cluster number to the limit 3 s after it appears


@dataclass
class Row:
  t: float
  v: float
  a: float
  cap: float | None
  source: str | None
  a_cap: float | None
  cruise: float


def road_limit_runtime():
  # plannerd speed_runtime(ROAD_LIMIT_KIND, {ROAD_LIMIT_SOURCE: STOCK_NAVI_DECEL_MPS2}) with the profile 2 (7d1)
  return CameraRuntime(2, decel_limit_mps2=-A_CRUISE_MIN, jerk_limit_mps3=min(J_CRUISE_VALS),
                       response_time_s=CRUISE_ACCEL_RESPONSE_TIME + DELAY_S,
                       estimated_distance_sources={ROAD_LIMIT_SOURCE: STOCK_NAVI_DECEL_MPS2}, kind=ROAD_LIMIT_KIND)


@contextmanager
def rule_off(monkeypatch):
  """The rule switched off (as before): camera_shadow passes no cap on at or over the set speed, the planner keeps none."""
  with monkeypatch.context() as m:
    m.setattr(camera_shadow, "OVER_SET_SPEED_CANDIDATES", (), raising=False)
    m.setattr(lp, "CAMERA_EVENT_SOURCES", (), raising=False)
    yield


def inputs(**car_state):
  sm = planner_inputs(**car_state)
  sm["selfdriveState"].personality = log.LongitudinalPersonality.standard
  return sm


def planner():
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=DELAY_S)
  return LongitudinalPlanner(cp, init_v=25.0)


def drive(*, v0_kph, set_kph, limit_kph, seconds, monkeypatch=None):
  """Closed loop at 20 Hz: the stock navigation road limit (navcamd every 100 ms) -> the road limit runtime -> the planner,
  whose output becomes the car's acceleration after DELAY_S. set_kph(t) is carState.vCruise (wheel units), limit_kph(t) the
  0x4A3 limit (None: no road limit). With monkeypatch the rule is switched off (rule_off)."""
  with rule_off(monkeypatch) if monkeypatch is not None else nullcontext():
    cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=DELAY_S)
    v = v0_kph * KPH
    plan = LongitudinalPlanner(cp, init_v=v)
    sm = inputs(vEgo=v, vCruise=set_kph(0.0))
    nav = NavCamera((0, HDA_INFO_4A3_ADDR), session="s", road_limit=True)
    runtime = road_limit_runtime()
    pipe = [0.0] * int(round(DELAY_S / DT_MDL))
    rows = []
    for i in range(int(seconds / DT_MDL)):
      t, now = i * DT_MDL, SEC + i * DT_NS
      cs = sm["carState"]
      cs.vEgo, cs.aEgo, cs.vCruise = v, pipe[-1], set_kph(t)
      set_model(sm, v, 0.0)
      if i % 2 == 0 and limit_kph(t) is not None:
        nav.handle_can(can_event(hda_info(limit_kph(t), 1), now))
        nav.update_speed(now, v)
        message = camera_message(nav.step(now))
        message.logMonoTime = now
        runtime.update(message.as_reader())
      cruise = set_kph(t) * KPH
      cap = runtime.speed_cap(now, v, cruise)
      plan.update(sm, now_ns=now, road_limit_speed_cap=cap, road_limit_eligible=True, road_limit_decel_mps2=runtime.cap_decel_mps2)
      a = float(plan.output_a_target)
      rows.append(Row(t, v, a, cap, plan.speed_cap_source, plan.a_speed_cap, cruise))
      pipe = [a] + pipe[:-1]
      v = max(0.0, v + pipe[-1] * DT_MDL)
  return rows


def sync2(before_kph, limit_kph):
  """carState.vCruise: before_kph until road limit sync 2 sets the cluster number to the limit SYNC_S after it appears."""
  return lambda t: before_kph if t < SYNC_S else limit_kph * RATIO


def reached(rows, limit_kph):
  return next((r.t for r in rows if r.v <= limit_kph * KPH + 0.05), None)


def max_jerk_excess(rows):
  """How far the frame to frame change of the output goes over the cruise jerk limit at that speed (m/s^3, <= 0 inside)."""
  return max((abs(b.a - a.a) / DT_MDL - float(np.interp(b.v, J_CRUISE_BP, J_CRUISE_VALS))
              for a, b in zip(rows, rows[1:], strict=False)), default=0.0)


def test_camera_shadow_passes_on_an_approach_cap_only_while_the_car_is_faster():
  shadow = CameraShadow(1)  # profile 1 starts the approach at once
  for seq, distance in ((1, 400.0), (2, 340.0)):
    t = seq * 100_000_000
    shadow.update(CameraInput(source="kova_navi_app", session="a", event_id="camera1", sequence=seq, observed_ns=t,
                              received_ns=t, state="present", road_match=True, distance_m=distance, target_mps=15.0))
    report = shadow.observe(t, 25.0, 30.0, None)
  cap = report["selected_candidate"]["speed_mps"]
  assert 15.0 < cap < 25.0
  # the set speed under the cap: passed on while the car is faster than it, as before (none) once it is not
  assert shadow.observe(200_000_001, 25.0, cap - 1.0, None)["selected_candidate"]["speed_mps"] == pytest.approx(cap)
  assert shadow.observe(200_000_002, cap - 0.01, cap - 1.0, None)["selected_candidate"] is None
  # under the set speed it is selected as before, whatever the car speed
  assert shadow.observe(200_000_003, 10.0, 30.0, None)["selected_candidate"]["speed_mps"] == pytest.approx(cap)


def test_a_recovery_ramp_still_ends_at_the_set_speed():
  # the recovery cut to a set speed under the car speed is not passed on (it ends there, kova_limitsync_1203)
  shadow = passed_camera(2)
  report = shadow.observe(PASS_NS + FRAME_NS, 20.0, 14.0, None)
  assert [row["phase"] for row in report["cameras"]] == ["recovery"]
  assert report["selected_candidate"] is None and not shadow.recoveries


@pytest.mark.parametrize(("v0", "before", "limit"), [(75.0, 80.5, 60), (80.0, 91 * RATIO, 40)])
def test_road_limit_sync_2_keeps_the_road_limit_deceleration(monkeypatch, v0, before, limit):
  # rlog 7d1 shapes: 19:52 (75 km/h, set 80.5, app limit 60) and 19:43 (80 km/h, cluster 91, limit 40); sync 2 after 3 s
  set_kph, limit_kph = sync2(before, limit), (lambda t: limit)
  new = drive(v0_kph=v0, set_kph=set_kph, limit_kph=limit_kph, seconds=40.0)
  old = drive(v0_kph=v0, set_kph=set_kph, limit_kph=limit_kph, seconds=40.0, monkeypatch=monkeypatch)
  assert [r.a for r in new if r.t < SYNC_S] == [r.a for r in old if r.t < SYNC_S]
  # the set speed is under the cap from SYNC_S on; while the car is faster than the cap the road limit cap stays followed
  kept = [r for r in new if r.t >= SYNC_S and r.cap is not None and r.v > r.cap + 0.1]
  assert kept and all(r.source == "road_limit" and r.a_cap is not None and r.cruise < r.cap for r in kept)
  # as before kova_limitsync2_1203 the runtime passed no cap once the set speed was under it and the cruise candidate took over
  assert all(r.cap is None for r in old if r.t >= SYNC_S)
  # stronger: the limit is reached sooner, never past A_SPEED_CAP_MIN, the output within the cruise jerk limits
  t_new, t_old = reached(new, limit), reached(old, limit)
  assert t_new is not None and t_old is not None and t_new < t_old - 1.0
  assert min(r.a for r in new) >= A_SPEED_CAP_MIN - 1e-6
  assert min(r.a for r in new if r.t >= SYNC_S) < min(r.a for r in old if r.t >= SYNC_S + 1.0) - 0.3
  assert max_jerk_excess(new) <= 1e-6
  # reached, the cap is let go and the cruise candidate ends on the set speed
  assert all(r.source is None for r in new if r.t >= t_new + 2.0)
  assert new[-1].v == pytest.approx(limit * RATIO * KPH, abs=0.05)


def test_a_cap_let_go_is_not_taken_up_again():
  # open loop: the car 1.5 m/s over a road limit cap coming down to 60 km/h, then hovering 0.05 m/s around it
  plan, sm = planner(), inputs(vEgo=25.0, vCruise=80.5)
  rows = []
  for i in range(int(14.0 / DT_MDL)):
    t = i * DT_MDL
    cap = max(60.0, 75.0 - 2.5 * t) * KPH
    v = cap + 1.5 if t < 6.0 else cap + (0.05 if i % 2 else -0.05)
    cs = sm["carState"]
    cs.vEgo, cs.vCruise = v, 80.5 if t < SYNC_S else 60 * RATIO
    set_model(sm, v, 0.0)
    plan.update(sm, now_ns=SEC + i * DT_NS, road_limit_speed_cap=cap, road_limit_eligible=True,
                road_limit_decel_mps2=STOCK_NAVI_DECEL_MPS2)
    rows.append(Row(t, v, float(plan.output_a_target), cap, plan.speed_cap_source, plan.a_speed_cap, cs.vCruise * KPH))
  # followed (not let go) for the whole time the car is faster than it, the set speed under it
  held = [r for r in rows if SYNC_S + 1.0 <= r.t < 6.0]
  assert held and all(r.source == "road_limit" and r.a_cap is not None and r.a_cap < A_CRUISE_MIN for r in held)
  let_go = next(r.t for r in rows if r.t > 6.0 and r.source is None)
  # once let go, never followed again while it is over the set speed, and the output stays within the cruise jerk limits
  assert all(r.source is None for r in rows if r.t >= let_go)
  assert max_jerk_excess([r for r in rows if r.t >= SYNC_S]) <= 1e-6


def test_the_driver_lowering_the_set_speed_under_a_camera_cap():
  # the same planner rule for a speed camera cap (camera_decel_mps2 of a stock navigation camera)
  plan, sm = planner(), inputs(vEgo=25.0, vCruise=100.0)
  lowest_after = 0.0
  for i in range(80):
    sm["carState"].vCruise = 100.0 if i < 20 else 50.0  # the driver lowers the set speed under the camera cap (60 km/h)
    plan.update(sm, now_ns=SEC + i * DT_NS, camera_speed_cap=60 * KPH, camera_eligible=True,
                camera_decel_mps2=STOCK_NAVI_DECEL_MPS2)
    if i >= 20:
      assert plan.speed_cap_source == "camera"
      lowest_after = min(lowest_after, plan.a_speed_cap)
  assert lowest_after == pytest.approx(-STOCK_NAVI_DECEL_MPS2)


def test_a_cap_at_or_over_the_set_speed_is_not_newly_taken_up():
  plan, sm = planner(), inputs(vEgo=25.0, vCruise=50.0)
  for i in range(40):
    plan.update(sm, now_ns=SEC + i * DT_NS, road_limit_speed_cap=60 * KPH, road_limit_eligible=True,
                road_limit_decel_mps2=STOCK_NAVI_DECEL_MPS2, bump_speed_cap=55 * KPH, bump_eligible=True)
    assert plan.speed_cap_source is None and plan.a_speed_cap is None


def run_open_loop(monkeypatch=None, **caps):
  """Planner only, the car at 25 m/s, the set speed 100 km/h then 50 km/h under the given caps after 1 s: output per frame."""
  with rule_off(monkeypatch) if monkeypatch is not None else nullcontext():
    plan, sm = planner(), inputs(vEgo=25.0, vCruise=100.0)
    out = []
    for i in range(80):
      sm["carState"].vCruise = 100.0 if i < 20 else 50.0
      plan.update(sm, now_ns=SEC + i * DT_NS, **caps)
      out.append((float(plan.output_a_target), plan.speed_cap_source, plan.a_speed_cap))
  return out


@pytest.mark.parametrize("caps", [{"curve_speed_cap": 60 * KPH, "curve_eligible": True},
                                  {"nav_turn_speed_cap": 60 * KPH, "nav_turn_eligible": True},
                                  {"road_limit_speed_cap": None, "road_limit_eligible": True}])
def test_other_caps_over_the_set_speed_as_before(monkeypatch, caps):
  # curve and navigation turn caps (their limiter ends them at the set speed anyway) and no cap: as before
  assert run_open_loop(**caps) == run_open_loop(monkeypatch, **caps)


@pytest.mark.parametrize("case", ["no_limit", "sync_0", "sync_1", "car_under_the_cap", "limit_ends_sync_0"])
def test_unchanged_cases_are_as_before(monkeypatch, case):
  scenarios = {
    # no road limit at all, the set speed comes down as with sync 2
    "no_limit": {"v0_kph": 75.0, "set_kph": sync2(80.5, 60), "limit_kph": lambda t: None},
    # the cap stays under the set speed (sync 0 keeps it, sync 1 only raises it)
    "sync_0": {"v0_kph": 75.0, "set_kph": lambda t: 80.5, "limit_kph": lambda t: 60},
    "sync_1": {"v0_kph": 75.0, "set_kph": lambda t: 80.5 if t < SYNC_S else 100 * RATIO, "limit_kph": lambda t: 60},
    # the car is slower than the cap when the set speed comes under it
    "car_under_the_cap": {"v0_kph": 55.0, "set_kph": sync2(80.5, 60), "limit_kph": lambda t: 60},
    # the limit ends (60, then 100 over the set speed): the recovery back to the set speed
    "limit_ends_sync_0": {"v0_kph": 75.0, "set_kph": lambda t: 80.5, "limit_kph": lambda t: 60 if t < 12.0 else 100},
  }
  new = drive(seconds=30.0, **scenarios[case])
  old = drive(seconds=30.0, monkeypatch=monkeypatch, **scenarios[case])
  assert [(r.v, r.a, r.cap, r.source) for r in new] == [(r.v, r.a, r.cap, r.source) for r in old]
