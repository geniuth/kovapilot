"""KOVA kova_limitexactimpl_1214 (janpoo 12/14 00:21:53 '제한 60이 됬는데 차속은 63 ... 입력된 제한 속도에 맞춰 크루즈 속도를 딱
맞췄으면해', 00:42:45 '휠 속도 말고 계기판 속도에 맞추면 되겠어', 00:49:36 '2. 같이 바꿔 3. 더함'): the speed camera, section and speed bump
caps on the set speed's cluster basis - a limit L holds the car where the cluster shows L (IONIQ 9 rlog 00000815 seg 119: set 75 ->
planner 71.5, ratio 0.953; camera 60 -> wheel 59.98, cluster 63).
- set_speed_ratio = carState.vCruise / vCruiseCluster (the ratio card gives the set speed) inside [0.90, 1.00], else None;
- camera 60 / 70 -> wheel 60 / 70 x the ratio (cluster 60 / 70) and the comma screen 60 / 70; a section 110 and a bump 30 the same;
  curve and navigation turn caps as before;
- the ratio frozen at an event's first report: a ratio moving every frame (+-0.005) starts no approach again and moves no cap; within
  2 km/h of the target it is taken again once and the cap only goes lower (never up, no new approach);
- ratio 1 (the planner's set speed is the cluster number: no cluster speed, Tesla) or none: caps and the screen as before, bit for bit;
- the accelerator still gives no cap; plannerd gives the ratio to the camera and bump runtimes only (the road limit as before);
- kovaNavigation.appSpeedKph: the app's current speed (v2 speed current_kph, UDP 7706 nPosSpeed) recorded only, -1 without one, a
  message without it keeps its logged bytes, nothing but navcamd writes or reads it.
KOVA: 카메라·구간·방지턱 상한 = 설정 속도와 같은 계기판 기준 새 시험 — 비율·60/70/110/30·화면 숫자·얼림·흔들림·한 번 다시 잼(올림 0)·
비율 1 = 바이트까지 같음·악셀·도로 제한 그대로·앱 속도 칸(기록만).
"""
import math
from pathlib import Path

import pytest
from opendbc.car.structs import car

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.camera_runtime import BUMP_KIND, REMEASURE_MPS, camera_cruise_speed
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.longitudinal.cluster_speed import CAP_RATIO_MAX, CAP_RATIO_MIN, set_speed_ratio
from openpilot.kovapilot.navigation.navcamd import NavCamera, navigation_message
from openpilot.kovapilot.tests.test_camera_decel_1207 import FRAME_NS, KPH, MS, REPORT_NS, SEC, message, runtime
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_limit_display_1211 import HYUNDAI, TESLA, inputs, shown
from openpilot.kovapilot.tests.test_navcamd_v2 import PHONE, WIFI, App, legacy
from openpilot.selfdrive.car.cruise import VCruiseHelper

OPENPILOT = Path(__file__).resolve().parents[2]
RATIO = 71.475 / 75.0  # 0.953: set 75 -> planner 71.475 (seg 119)


def cs(v_cruise, v_cruise_cluster):
  return car.CarState.new_message(vCruise=v_cruise, vCruiseCluster=v_cruise_cluster)


def constant(ratio):
  return lambda frame, v_mps: ratio


def drive(rt, *, set_kph, target_kph, d0_m, ratio, event_id="camera-1", section=False, seconds=90.0):
  """20 Hz frames, a report every REPORT_NS; ratio(frame, wheel m/s) = the set speed's ratio of the frame, given to the runtime
  as plannerd does (None: no valid one); the car at the cap, never faster (test_camera_decel_1207 follow='cap'), from the wheel
  set speed. A section is present at 0 m (inside the zone) all along. Rows (t, distance, wheel m/s, cap, approach, trim)."""
  v = set_kph * (ratio(0, None) or 1.0) * KPH
  x, rows, seq, sent = 0.0, [], 0, 13 * MS
  for i in range(int(seconds / DT_MDL)):
    now = i * FRAME_NS
    r = ratio(i, v)
    rt.cluster_ratio = r
    while sent <= now + 6 * MS:
      seq += 1
      distance = 0.0 if section else d0_m - (x + v * (sent - now) / SEC)
      rt.update(message(seq, max(distance, 0.0), sent, target_mps=target_kph * KPH, event_id=event_id,
                        state="present" if section or distance > 0 else "passed"))
      sent += REPORT_NS
    cap = rt.speed_cap(now, v, set_kph * (r or 1.0) * KPH)
    rows.append((now / SEC, 0.0 if section else d0_m - x, v, cap, rt.policy.approaches.get(event_id),
                 rt.event_ratios.get(event_id, [None, None])[1]))
    if cap is not None:
      v = min(v, cap)
    x += v * DT_MDL
    if not section and d0_m - x < -20:
      break
  return rows


def before_pass(rows):
  return [row for row in rows if row[1] > 0 and row[3] is not None]


def cap_at(rows, distance_m):
  return next(row[3] for row in rows if row[1] <= distance_m)


# ---- the ratio ----------------------------------------------------------------------------------------------------------------
def test_the_ratio_is_the_one_card_gives_the_set_speed():
  helper = VCruiseHelper(car.CarParams.new_message(pcmCruise=False))
  helper.v_cruise_kph = 75.0
  state = car.CarState.new_message(vEgo=57.2 * KPH, vEgoCluster=60.0 * KPH, cruiseState={"available": True})
  for _ in range(3000):
    helper.update_v_cruise(state, True, True)
  out = cs(float(helper.planner_v_cruise_kph), float(helper.v_cruise_cluster_kph))
  assert helper.cluster_ratio.ratio == pytest.approx(57.2 / 60.0, rel=1e-4)
  assert set_speed_ratio(out) == pytest.approx(helper.cluster_ratio.ratio, rel=1e-6)


def test_ratio_window_and_invalid_inputs():
  assert (CAP_RATIO_MIN, CAP_RATIO_MAX) == (0.9, 1.0)
  assert set_speed_ratio(cs(71.475, 75.0)) == pytest.approx(0.953)
  assert set_speed_ratio(cs(100.0, 100.0)) == 1.0  # the planner's set speed is the cluster number: exactly 1
  for planner, cluster in ((100.0, 0.0), (255.0, 255.0), (-1.0, -1.0), (math.nan, 75.0), (71.0, math.nan), (0.0, 75.0),
                           (math.inf, 75.0), (63.0, 75.0), (76.0, 75.0)):
    assert set_speed_ratio(cs(planner, cluster)) is None, (planner, cluster)


# ---- the caps -----------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("limit", [60, 70])
def test_camera_holds_the_car_at_the_limit_on_the_cluster(limit):
  rt = runtime(1)
  rows = drive(rt, set_kph=75.0, target_kph=limit, d0_m=600.0, ratio=constant(RATIO))
  hold = cap_at(rows, 50.0)
  assert hold == pytest.approx(limit * KPH * RATIO, rel=1e-6)  # 60: wheel 57.2
  assert hold / KPH / RATIO == pytest.approx(limit, abs=1e-3)  # the cluster shows the limit
  assert "camera-1" not in rt.event_ratios  # passed: its ratio goes


def test_section_110_and_bump_30_the_same():
  rows = drive(runtime(1), set_kph=120.0, target_kph=110, d0_m=0.0, ratio=constant(0.967), event_id="section-1", section=True,
               seconds=40.0)
  assert rows[-1][3] == pytest.approx(110 * KPH * 0.967, rel=1e-6)  # wheel 106.4 = cluster 110
  rows = drive(runtime(1, kind=BUMP_KIND), set_kph=50.0, target_kph=30, d0_m=300.0, ratio=constant(0.94), event_id="bump-1")
  assert cap_at(rows, 5.0) == pytest.approx(30 * KPH * 0.94, rel=1e-6)  # wheel 28.2 = cluster 30


def test_a_ratio_moving_every_frame_starts_no_approach_again_and_moves_no_cap():
  rows = before_pass(drive(runtime(1), set_kph=75.0, target_kph=60, d0_m=600.0,
                           ratio=lambda frame, v: RATIO + (0.005 if frame % 2 == 0 else -0.005)))
  assert len({id(row[4]) for row in rows}) == 1  # one approach all the way
  caps = [row[3] for row in rows]
  assert all(b <= a for a, b in zip(caps, caps[1:], strict=False))  # never up
  assert len({row[3] for row in rows if row[1] < 90.0}) == 1  # the hold does not move


def test_taken_again_once_near_the_target_only_lower():
  # the first report at 75 (0.960), the target reached at 60 (0.953): the 0.4 km/h the first ratio leaves is taken off once
  rt = runtime(1)

  def ratio(frame, v):
    entry = rt.event_ratios.get("camera-1")
    if entry is not None and entry[1] is not None:
      return 0.93  # moves after it was taken again change nothing
    return 0.960 if v is None or v / KPH > 62.0 else 0.953
  rows = drive(rt, set_kph=75.0, target_kph=60, d0_m=600.0, ratio=ratio)
  kept = before_pass(rows)
  trims = [row[5] for row in kept]
  first = next(i for i, trim in enumerate(trims) if trim is not None)
  assert len(set(trims[first:])) == 1 and trims[first] == pytest.approx(0.953 / 0.960)  # once, and kept
  assert abs(kept[first][2] - 60 * KPH * 0.960) <= REMEASURE_MPS  # within 2 km/h of the first target
  assert len({id(row[4]) for row in kept}) == 1  # the approach goes on
  caps = [row[3] for row in kept]
  assert all(b <= a for a, b in zip(caps, caps[1:], strict=False))  # never up
  assert cap_at(rows, 50.0) == pytest.approx(60 * KPH * 0.953, rel=1e-6)  # cluster 60
  # a higher ratio near the target: nothing changes (never raised)
  higher = lambda frame, v: 0.950 if v is None or v / KPH > 59.0 else 0.960  # noqa: E731
  assert cap_at(drive(runtime(1), set_kph=75.0, target_kph=60, d0_m=600.0, ratio=higher), 50.0) == pytest.approx(60 * KPH * 0.950, rel=1e-6)


@pytest.mark.parametrize("case", [{"target_kph": 60, "d0_m": 600.0},
                                  {"target_kph": 110, "d0_m": 0.0, "event_id": "section-1", "section": True}])
def test_ratio_1_or_none_as_before_bit_for_bit(case):
  rows = drive(runtime(1), set_kph=120.0, ratio=constant(None), **case)
  other = drive(runtime(1), set_kph=120.0, ratio=constant(1.0), **case)
  assert [row[:4] for row in other] == [row[:4] for row in rows]
  bump = [drive(runtime(1, kind=BUMP_KIND), set_kph=50.0, target_kph=30, d0_m=300.0, ratio=constant(r), event_id="bump-1")
          for r in (None, 1.0)]
  assert [row[:4] for row in bump[0]] == [row[:4] for row in bump[1]]


def test_the_accelerator_still_gives_no_cap():
  rt = runtime(1)
  rt.cluster_ratio = RATIO
  rt.update(message(1, 400.0, 0))
  assert camera_cruise_speed(planner_inputs(gasPressed=True, vCruise=71.475), 145, 255, KPH) is None
  assert rt.speed_cap(0, 20.0, None) is None


def test_plannerd_gives_the_ratio_to_the_camera_and_bump_runtimes_only():
  source = (OPENPILOT / "selfdrive" / "controls" / "plannerd.py").read_text(encoding="utf-8")
  assert "ratio = set_speed_ratio(sm['carState'])" in source and "for runtime in (camera, bump):" in source
  assert source.count(".cluster_ratio") == 1  # the road limit runtime keeps None: its targets as before
  for name in ("kovapilot/longitudinal/road_limit_sync.py", "kovapilot/bridges/road_limit_sync.py", "selfdrive/car/cruise.py"):
    assert "set_speed_ratio" not in (OPENPILOT / name).read_text(encoding="utf-8"), name  # the road limit sync number as before


# ---- the comma screen ---------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("limit", [60, 70])
def test_the_screen_shows_the_limit(limit):
  sm = inputs(v_cruise_kph=71.475, cluster_kph=75.0)
  assert shown(HYUNDAI, [{"camera_speed_cap": limit * KPH * RATIO, "camera_eligible": True}] * 5, sm=sm)[-1] == (limit, ld.CAMERA)


def test_the_screen_bump_cluster_curve_as_before():
  bump = {"bump_speed_cap": 30 * KPH * 0.94, "bump_eligible": True}
  assert shown(HYUNDAI, [bump] * 5, sm=inputs(v_cruise_kph=47.0, cluster_kph=50.0))[-1] == (30, ld.BUMP)
  curve = {"curve_speed_cap": 50 * KPH, "curve_eligible": True}
  assert shown(HYUNDAI, [curve] * 5, sm=inputs(v_cruise_kph=71.475, cluster_kph=75.0))[-1] == (50, ld.CURVE)  # the wheel number
  for CP in (HYUNDAI, TESLA):  # ratio 1: as before
    assert shown(CP, [{"camera_speed_cap": 57.2 * KPH, "camera_eligible": True}] * 5)[-1] == (57, ld.CAMERA)
  display = ld.LimitDisplay(HYUNDAI, DT_MDL)
  display.update({}, followed=True, source="camera", recovery=False, caps={"camera": 60 * KPH}, v_cruise=100 * KPH)
  assert (display.kph, display.reason) == (60, ld.CAMERA)  # inputs without carState: as before


# ---- the app's speed ----------------------------------------------------------------------------------------------------------
def reader(state):
  return messaging.log_from_bytes(navigation_message(state).to_bytes()).kovaNavigation


def logged(state):
  message_ = navigation_message(state)
  message_.logMonoTime = 0
  return message_.to_bytes()


def test_app_speed_from_v2_and_udp_7706_recorded_only():
  nav = NavCamera(None, session="s")
  app = App(nav)
  app.send("speed", {"current_kph": 60.8, "road_limit_kph": 60}, SEC)
  nav.step(SEC)
  state = nav.navigation(SEC)
  assert state["appSpeedKph"] == 60.8 and reader(state).appSpeedKph == pytest.approx(60.8, abs=1e-4)
  for t, value in enumerate((None, True, "60", -1, 301, math.nan), start=2):
    app.send("speed", {"road_limit_kph": 60} | ({} if value is None else {"current_kph": value}), t * SEC)
    nav.step(t * SEC)
    state = nav.navigation(t * SEC)
    assert "appSpeedKph" not in state and reader(state).appSpeedKph == -1.0, value
  udp = NavCamera(None, session="u")
  assert udp.receive(legacy(nPosSpeed=61.5), PHONE, SEC, WIFI) == "accepted"
  udp.step(SEC)
  state = udp.navigation(SEC)
  assert state["source"] == "kovaNaviLegacy" and state["appSpeedKph"] == 61.5
  udp.receive(legacy(), PHONE, 2 * SEC, WIFI)
  udp.step(2 * SEC)
  assert "appSpeedKph" not in udp.navigation(2 * SEC)


def test_app_speed_keeps_the_logged_bytes_and_nothing_else_reads_it():
  fields = {f.name: f for f in log.KovaNavigation.schema.node.struct.fields}
  assert fields["appSpeedKph"].ordinal.explicit == 24 and fields["appSpeedKph"].slot.offset == 9
  assert log.KovaNavigation.schema.node.struct.dataWordCount == 5  # the free half word: no message grows
  state = {"source": "kovaNaviLegacy", "lastReceivedMonoTime": SEC}
  assert logged(state) == logged(state | {"appSpeedKph": -1.0})
  users = sorted(str(path.relative_to(OPENPILOT)) for path in OPENPILOT.rglob("*.py")
                 if "tests" not in path.parts and "appSpeedKph" in path.read_text(encoding="utf-8", errors="ignore"))
  assert users == ["kovapilot/navigation/navcamd.py"]  # written there, read nowhere (no control, no screen, no KovaLink field)
