"""구간단속 고침 셋 (kova_sectionfix_1214, janpoo 12/13 23:21:55 글 1581677557642825950 '구간단속 구간에서 속도조절이 안되는 것 같은데
현재 주행 로그에서 검토해줘', 12/14 00:05:17 글 1581688469355499736 'a. A b. A c.A', 00:19:27 글 1581692035864334401 'd.A').

a. The app's section inside it (block type 2 or 3) is a section event up to 50 km before its end (kova_navi_udp.SECTION_REPORT_MAX_M),
   UDP and v2 alike, so the limit cap holds from the zone's start: on 12/13 the app reported 13.6 km left at 23:20:07, the cap came
   only at 4.9 km left (23:25:19). Every other item keeps 5 km, and within 5 km the items and the event bytes are those of before;
   the planner side is as it was (distance 0 inside: the in-section ramp, an app section the stock zone hands over to keeps its ramp,
   no cap while the accelerator is pressed).
b. Slower than the target average so far (the time for it used up: any speed keeps the average under it) the target is the upper
   bound and 'ok', not "CAN'T MEET" (12/13 23:27:41: 888 m left, average 100.9, limit 110, set 105); a target the lower bound cannot
   meet stays 'cannotMeet'.
c. The section pieces are stacked one per line right of the limit display's place, whether it shows or not (janpoo 12/14 00:42:17,
   00:50:43 'A'), the same on the driving and the comma four clock page (comma 3/3X right of the limit box); too narrow, the line under
   the set speed as before. The clock hides only while its ink overlaps the block and comes back in the same place (d. A, the 12/11
   limit display rule), route guidance goes below it, nothing under an alert; outside a zone the clock page is as before. Drawn
   headless with the real widgets, as test_limit_display_clock_1211. kova_sectionfix_1214_p2 (janpoo 12/14 05:27:32 'f.'): the clock
   page draws the block only with the set speed number or the limit display, the comma four's without its box (lines marked so).
KOVA: a 앱 구간(블록 2·3) 상한을 남은 50 km 안부터(그 밖 항목은 5 km·바이트 그대로, 플래너 쪽 그대로) · b 이미 목표 평균보다 천천히 왔으면
위 상한·ok(진짜 못 맞춤은 그대로) · c 구간 표시는 제한 표시 자리 오른쪽에 조각마다 한 줄(운전·시계 화면 같음, 겹칠 때만 시계 숨김·길 안내 그 밑).
"""
import os
import random
from types import SimpleNamespace

import numpy as np
import pytest

import raylib_nb as rl

from openpilot.kovapilot.bridges.camera_runtime import camera_cruise_speed
from openpilot.kovapilot.display import section_hud
from openpilot.kovapilot.display.screen_mode import SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING
from openpilot.kovapilot.display.section_hud import MIN_SIZE, RIGHT_MARGIN, section_pieces
from openpilot.kovapilot.gateway.navigation_status import section_average_fields
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.navigation import kova_navi_udp, kova_navi_v2
from openpilot.kovapilot.navigation.camera_profile import speed_ramp
from openpilot.kovapilot.navigation.kova_navi_udp import MAX_DISTANCE_M, SECTION_REPORT_MAX_M, AppSection, SdiItem, parse_packet, select_items
from openpilot.kovapilot.navigation.navcamd import NavCamera, camera_message
from openpilot.kovapilot.navigation.vehicle_navi import SECTION_SOURCE
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_clock_view import ALERTS, app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import H, RECT, page  # noqa: F401 (the fixture)
from openpilot.kovapilot.tests.test_navcamd_v2 import App
from openpilot.kovapilot.tests.test_section_average_1213 import Drive, navigation_reader, reader
from openpilot.kovapilot.tests.test_stock_section_1208 import APP, FD, FRAME_NS, KPH, NO_ITEM, PHONE, SEC, STEP_NS, WIFI, drive, legacy, runtime, zone
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_SPEED_CAP_MIN, J_CRUISE_VALS
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

headless = pytest.mark.skipif(os.environ.get("RAYLIB_BACKEND") != "headless", reason="draws with the headless raylib backend")
JERK = min(J_CRUISE_VALS)
STEP_MPS = -A_SPEED_CAP_MIN * FRAME_NS / SEC  # the most a 1.2 m/s^2 cap comes down in a frame
LONG = {"nSdiType": 4, "nSdiSpeedLimit": 110, "nSdiDist": 12_000, "nSdiBlockType": 2, "nSdiBlockDist": 12_000}  # 12 km left, 110


def old_select_items(values):
  """kova_navi_udp.select_items of 8d39107d7 (before this change), copied as it was: every item within MAX_DISTANCE_M."""
  def item(kind, speed_kph, distance_m):
    if not kova_navi_udp.MIN_LIMIT_KPH <= speed_kph <= kova_navi_udp.MAX_LIMIT_KPH or not 0 < distance_m <= MAX_DISTANCE_M:
      return None
    return SdiItem(kind, float(speed_kph), float(distance_m))
  items = []
  sdi_type, limit = values["nSdiType"], values["nSdiSpeedLimit"]
  if limit > 0 and (sdi_type in kova_navi_udp.CAMERA_TYPES or sdi_type in kova_navi_udp.REAR_CAMERA_TYPES or sdi_type == kova_navi_udp.SECTION_TYPE):
    if values["nSdiBlockType"] in kova_navi_udp.SECTION_BLOCK_TYPES:
      items.append(item("section", limit, values["nSdiBlockDist"]))
    elif sdi_type == kova_navi_udp.SECTION_TYPE:
      items.append(item("section", limit, values["nSdiDist"]))
    elif sdi_type in kova_navi_udp.REAR_CAMERA_TYPES:
      items.append(item("rear_camera", limit, values["nSdiDist"]))
    else:
      items.append(item("camera", limit, values["nSdiDist"]))
  if values["roadcate"] > 1:
    if values["nSdiPlusType"] == kova_navi_udp.BUMP_TYPE:
      items.append(item("bump", kova_navi_udp.BUMP_SPEED_KPH, values["nSdiPlusDist"]))
    elif sdi_type == kova_navi_udp.BUMP_TYPE:
      items.append(item("bump", kova_navi_udp.BUMP_SPEED_KPH, values["nSdiDist"]))
  return [item for item in items if item is not None]


def old_way(monkeypatch):
  """The events of before: navcamd's UDP and v2 paths take the 8d39107d7 select_items."""
  monkeypatch.setattr(kova_navi_udp, "select_items", old_select_items)
  monkeypatch.setattr(kova_navi_v2, "select_items", old_select_items)


def sections(events):
  return [(e["state"], e["distanceM"], round(e["targetMps"] * 3.6, 6)) for e in events if e["eventId"].startswith("section-")]


def caps_of(rows):
  return [cap for _, _, cap, *_ in rows]


def steady_down(caps):
  return all(0.0 <= a - b <= STEP_MPS + 1e-9 for a, b in zip(caps, caps[1:], strict=False))


# ---- a: the app's section event from the zone's start ---------------------------------------------------------------------------
@pytest.mark.parametrize("block", [2, 3])
def test_a_app_section_12_km_is_present_from_the_start_udp_and_v2(block):
  udp = NavCamera(None, session="s")
  far = legacy(**{**LONG, "nSdiBlockType": block})
  assert parse_packet(far).items == (SdiItem("section", 110.0, 12_000.0),) and parse_packet(far).section == AppSection(110, 12_000.0)
  assert udp.receive(far, PHONE, SEC, WIFI) == "accepted"
  assert sections(udp.step(SEC)) == [("present", 0.0, 110.0)]  # inside the zone: distance 0, its limit
  v2 = NavCamera(None, session="s")
  App(v2).send("speed", {"road_limit_kph": 110, "sdi": {"type": 4, "speed_limit_kph": 110, "distance_m": 12_000, "block_type": block,
                                                         "block_distance_m": 12_000}}, SEC)
  assert sections(v2.step(SEC)) == [("present", 0.0, 110.0)]
  zone_v2 = NavCamera(None, session="s")  # v2 'section' (active): the same SDI fields (kova_navi_v2.sdi_values)
  App(zone_v2).send("speed", {"road_limit_kph": 110, "section": {"active": True, "speed_limit_kph": 110, "remaining_distance_m": 12_000}}, SEC)
  assert sections(zone_v2.step(SEC)) == [("present", 0.0, 110.0)]
  assert zone_v2.navigation(SEC)["sectionAverage"]["remainingM"] == 12_000.0  # the zone average as before


def test_a_beyond_50_km_is_dropped_as_before():
  assert SECTION_REPORT_MAX_M == 50_000
  for distance, present in ((50_000, True), (50_001, False)):
    values = {**LONG, "nSdiDist": distance, "nSdiBlockDist": distance}
    assert bool(parse_packet(legacy(**values)).items) is present, distance
    nav = NavCamera(None, session="s")
    nav.receive(legacy(**values), PHONE, SEC, WIFI)
    assert bool(sections(nav.step(SEC))) is present and ("sectionAverage" in nav.navigation(SEC)) is present, distance
    v2 = NavCamera(None, session="s")
    App(v2).send("speed", {"road_limit_kph": 110, "section": {"active": True, "speed_limit_kph": 110, "remaining_distance_m": distance}}, SEC)
    assert bool(sections(v2.step(SEC))) is present, distance


@pytest.mark.parametrize("values", [
  {"nSdiType": 1, "nSdiSpeedLimit": 60},  # a camera
  {"nSdiType": 75, "nSdiSpeedLimit": 60},  # a rear camera
  {"nSdiType": 4, "nSdiSpeedLimit": 110},  # type 4 without a block: the zone's start camera ahead
  {"nSdiPlusType": 22, "roadcate": 6},  # a speed bump
], ids=["camera", "rear_camera", "section_ahead", "bump"])
def test_a_other_items_beyond_5_km_are_dropped_as_before(values):
  key = "nSdiPlusDist" if "nSdiPlusType" in values else "nSdiDist"
  for distance, kept in ((5_000, True), (5_001, False), (12_000, False)):
    packet = parse_packet(legacy(**values, **{key: distance}))
    assert bool(packet.items) is kept and packet.section is None, (values, distance)
    nav = NavCamera(None, session="s")
    nav.receive(legacy(**values, **{key: distance}), PHONE, SEC, WIFI)
    assert bool(nav.step(SEC)) is kept, (values, distance)


def random_values(rng, top):
  return {"nSdiType": rng.choice([-1, 0, 1, 2, 3, 4, 7, 8, 22, 75, 76]), "nSdiSpeedLimit": rng.choice([0, 5, 30, 60, 80, 110, 200, 255]),
          "nSdiDist": rng.randint(-5, top), "nSdiBlockType": rng.choice([-1, 0, 1, 2, 3]), "nSdiBlockDist": rng.randint(-5, top),
          "nSdiPlusType": rng.choice([-1, 7, 22]), "nSdiPlusDist": rng.randint(-5, top), "roadcate": rng.choice([0, 1, 2, 6])}


def test_a_items_are_those_of_before_but_the_far_section_inside():
  rng = random.Random(1214)
  for _ in range(20_000):  # every distance within 5 km: exactly the items of before
    values = random_values(rng, MAX_DISTANCE_M)
    assert select_items(values) == old_select_items(values), values
  far = 0
  for _ in range(20_000):  # up to 60 km: the same but a section inside it 5-50 km before its end, first as before
    values = random_values(rng, 60_000)
    new, old = select_items(values), old_select_items(values)
    extra = [item for item in new if item.kind == "section" and item.distance_m > MAX_DISTANCE_M]
    assert [item for item in new if item not in extra] == old, values
    if extra:
      far += 1
      assert new.index(extra[0]) == 0 and len(extra) == 1 and values["nSdiBlockType"] in (2, 3), values
      assert extra[0] == SdiItem("section", float(values["nSdiSpeedLimit"]), float(values["nSdiBlockDist"])), values
      assert MAX_DISTANCE_M < values["nSdiBlockDist"] <= SECTION_REPORT_MAX_M and 10 <= values["nSdiSpeedLimit"] <= 200, values
  assert far > 1000


def udp_drive(script, seconds=60.0, kph=100.0):
  """navcamd every STEP_NS at kph, the app's packet (legacy, script(t s)) every second: [(events, kovaCameraEvents bytes)]."""
  nav = NavCamera(None, session="s")
  out = []
  for step in range(int(seconds * SEC / STEP_NS)):
    now = step * STEP_NS
    nav.update_speed(now, kph * KPH)
    if now % SEC == 0:
      nav.receive(legacy(**script(now // SEC)), PHONE, now, WIFI)
    events = nav.step(now)
    message = camera_message(events)
    message.logMonoTime = now
    out.append((events, message.to_bytes()))
  return out


def near_script(t):
  """a camera, a section inside it 4.8 km before its end (block 2, then 3), a rear camera and a speed bump: all within 5 km."""
  if t < 15:
    values = {"nSdiType": 1, "nSdiSpeedLimit": 60, "nSdiDist": 900 - 28 * t}
  elif t < 35:
    values = {"nSdiType": 4, "nSdiSpeedLimit": 80, "nSdiDist": 4_800 - 28 * (t - 15), "nSdiBlockType": 2 if t < 30 else 3,
              "nSdiBlockDist": 4_800 - 28 * (t - 15)}
  elif t < 45:
    values = {"nSdiType": 75, "nSdiSpeedLimit": 60, "nSdiDist": 300 - 28 * (t - 35)}
  else:
    values = NO_ITEM
  return {**values, "nSdiPlusType": 22, "nSdiPlusDist": max(1, 400 - 28 * (t % 20))} if 20 <= t < 40 else values


def test_a_within_5_km_the_event_bytes_are_those_of_before(monkeypatch):
  new = udp_drive(near_script)
  old_way(monkeypatch)
  old = udp_drive(near_script)
  assert [message for _, message in new] == [message for _, message in old]
  assert {event["eventId"].split("-")[0] for events, _ in new for event in events} == {"camera", "section", "rear_camera", "bump"}


def test_a_beyond_5_km_only_the_section_events_are_new(monkeypatch):
  def script(t):  # 12 km left, then a speed bump within 5 km beside it
    return {**LONG, "nSdiBlockDist": 12_000 - 28 * t, **({"nSdiPlusType": 22, "nSdiPlusDist": 400 - 28 * (t - 20)} if 20 <= t < 34 else {})}
  new = udp_drive(script)
  old_way(monkeypatch)
  old = udp_drive(script)
  assert all(sections(events) == [("present", 0.0, 110.0)] for events, _ in new)  # every step, from the first
  assert not any(sections(events) for events, _ in old)

  def others(run):
    """the other events, their ids by order of appearance (the section takes its number before them now) and without the sequence
    (it counts the section events too, still rising: camera_input takes them)"""
    names, rows = {}, []
    for events, _ in run:
      row = []
      for event in events:
        if not event["eventId"].startswith("section-"):
          name = names.setdefault(event["eventId"], f"{event['eventId'].rsplit('-', 1)[0]}#{len(names)}")
          row.append({**{key: value for key, value in event.items() if key != "sequence"}, "eventId": name})
      rows.append(row)
    return rows
  assert others(new) == others(old) and any(others(new))
  sequences = [event["sequence"] for events, _ in new for event in events]
  assert sequences == sorted(sequences) and len(set(sequences)) == len(sequences)


def test_a_inside_a_long_app_section_the_cap_comes_down_to_its_limit(monkeypatch):
  """117.4 km/h (set 121, 12/13 23:20:17 after the accelerator) inside a 12 km app section 110: the cap from 117.4 down to 110 on
  the in-section ramp (at most 1.2 m/s^2, jerk 0.6 m/s^3 in and out), the car that follows it at 110 when the ramp ends; before
  this change no cap at all (the section 12 km left gave no event)."""
  def make():
    nav = NavCamera(None, session="s")

    def feed(now, v):
      nav.update_speed(now, v)
      if now % SEC == 0:
        nav.receive(legacy(**{**LONG, "nSdiBlockDist": 12_000 - 32 * (now // SEC)}), PHONE, now, WIFI)
      return nav.step(now)
    return feed
  rows, _ = drive(make(), seconds=15, v0_kph=117.4, cruise_kph=121.0)
  caps, speeds = caps_of(rows), [v for _, v, *_ in rows]
  ramp = speed_ramp(117.4 * KPH, 110 * KPH, -A_SPEED_CAP_MIN, max_jerk_mps3=JERK)
  assert caps[0] == pytest.approx(117.4 * KPH) and caps[-1] == pytest.approx(110 * KPH, abs=1e-5) and steady_down(caps)
  assert all(cap is not None and 110 * KPH - 1e-5 <= cap for cap in caps)
  reached_s = next(t for t, v, *_ in rows if v <= 110 * KPH + 1e-5) / SEC
  assert 3.0 < ramp.duration_s < 4.5 and abs(reached_s - ramp.duration_s) <= 1.0  # [셈] about 3.7 s from 117.4 to 110
  assert min(speeds) >= 110 * KPH - 1e-5
  old_way(monkeypatch)
  old_rows, _ = drive(make(), seconds=15, v0_kph=117.4, cruise_kph=121.0)
  assert all(cap is None for cap in caps_of(old_rows))


def test_a_no_cap_while_the_accelerator_is_pressed_then_down_from_the_cars_speed():
  """12/13 23:20:07 into the zone at 102.7 (set 106, under the limit), 23:20:10-17 the accelerator (no cruise speed: camera_cruise_speed
  None), then set 121 at 117.4: after the release the cap comes from the car's speed down to the zone's 110."""
  assert camera_cruise_speed(planner_inputs(gasPressed=True), 145, 255, 1 / 3.6) is None
  nav, rt = NavCamera(None, session="s"), runtime()
  caps = []
  for index in range(int(20 * SEC / FRAME_NS)):
    now, t = index * FRAME_NS, index * FRAME_NS / SEC
    v = (102.7 if t < 3 else min(117.4, 102.7 + (t - 3) * 2.2) if t < 10 else 117.4) * KPH
    cruise = 106.0 if t < 3 else None if t < 10 else 121.0
    if now % STEP_NS == 0:
      nav.update_speed(now, v)
      if now % SEC == 0:
        nav.receive(legacy(**{**LONG, "nSdiBlockDist": 13_600 - 30 * int(t)}), PHONE, now, WIFI)
      message = camera_message(nav.step(now))
      message.logMonoTime = now
      rt.update(message.as_reader())
    caps.append((t, rt.speed_cap(now, v, None if cruise is None else cruise * KPH)))
  assert all(cap is None for t, cap in caps if t < 3)  # set 106 under the cap 110: nothing to take
  assert all(cap is None for t, cap in caps if 3 <= t < 10)  # the accelerator: no cap
  after = [cap for t, cap in caps if t >= 10]  # released: from the car's speed down to 110 on the ramp, at most 1.2 m/s^2
  assert after[0] == pytest.approx(117.4 * KPH) and steady_down(after) and after[-1] == pytest.approx(110 * KPH, abs=1e-5)
  ramp = speed_ramp(117.4 * KPH, 110 * KPH, -A_SPEED_CAP_MIN, max_jerk_mps3=JERK)
  reached = next(t for t, cap in caps if t >= 10 and cap <= 110 * KPH + 1e-5)
  assert abs(reached - 10 - ramp.duration_s) <= 0.5  # [셈] about 3.7 s after the release


def test_a_an_early_app_section_takes_over_the_stock_zone_ramp_at_the_same_limit(monkeypatch):
  """The stock zone 110 (car-section) at 118 km/h, set 121; 2 s later the app's section 110 with 12 km left: now it ends the stock
  section and takes over its ramp (camera_shadow._enter_section, the same limit: no new start), frame by frame the caps the stock
  zone alone gave (as before, when 12 km left gave no app event)."""
  def make():
    nav = NavCamera(FD, session="s")

    def feed(now, v):
      nav.update_speed(now, v)
      nav.receive(legacy(**(LONG if now >= 2 * SEC else NO_ITEM)), PHONE, now, WIFI)
      zone(nav, now, 100, 110)
      return nav.step(now)
    return feed
  rows, sent = drive(make(), seconds=15, v0_kph=118.0, cruise_kph=121.0)
  stock = [(e["state"], e["observedMonoTime"]) for e in sent if e["source"] == SECTION_SOURCE]
  assert stock and max(t for state, t in stock if state == "present") < 2 * SEC
  app_sections = [e["observedMonoTime"] for e in sent if e["source"] == APP and e["eventId"].startswith("section-") and e["state"] == "present"]
  assert min(app_sections) == 2 * SEC
  assert len({id(approaches["section-1"]) for *_, approaches, _ in rows if "section-1" in approaches}) == 1
  caps = caps_of(rows)
  assert caps[-1] == pytest.approx(110 * KPH, abs=1e-5) and steady_down(caps)
  old_way(monkeypatch)
  old_rows, old_sent = drive(make(), seconds=15, v0_kph=118.0, cruise_kph=121.0)
  assert not [e for e in old_sent if e["source"] == APP and e["eventId"].startswith("section-")]
  assert [row[1:4] for row in rows] == [row[1:4] for row in old_rows]


# ---- b: slower than the target average so far ---------------------------------------------------------------------------------
def test_b_slower_than_the_target_average_so_far_is_ok_at_the_upper_bound():
  # 12/13 23:27:41 (kova_sectionchk_1213 out/z2_1s.txt): limit 110, set 105, 455 s, 12,737 m, 888 m left, average 100.9 -> cannotMeet
  drive_ = Drive(length_m=12_737.0 + 888.0, limit=110, set_speed=105.0)
  kph = 12_737.0 / 455.0 * 3.6
  before = drive_.run(454.0, kph)
  assert before["state"] == "ok" and before["targetKph"] == 105  # time at 108 still left
  record = drive_.run(1.2, kph)  # recomputed at 455.1 s: 455.0 s since the start, the time at 108 used up
  assert record["elapsedS"] == pytest.approx(455.1, abs=0.05) and record["traveledM"] == pytest.approx(12_740, abs=5)
  assert record["remainingM"] == pytest.approx(883, abs=5) and record["averageKph"] == pytest.approx(100.8, abs=0.1)
  assert (record["traveledM"] + record["remainingM"]) / (108 / 3.6) - record["elapsedS"] < 0
  assert record["state"] == "ok" and record["targetKph"] == 105  # the upper bound min(set 105, 110 + 20)
  assert [text for text, _ in section_pieces(reader(record), short=True)] == ["AVG 101", " • 0.9 km", " • TARGET 105"]
  sent = section_average_fields(navigation_reader({"source": "none", "sectionAverage": record}))["sectionAverage"]
  assert (sent["state"], sent["targetKph"]) == ("ok", 105)
  while (record := drive_.run(1.0, kph))["remainingM"] > 200:  # on to the end: ok at 105 every second
    assert record["state"] == "ok" and record["targetKph"] == 105, record
  free = Drive(length_m=12_737.0 + 888.0, limit=110)  # no set speed known (cruise off): the upper bound is limit + 20
  assert free.run(460.0, kph)["targetKph"] == 130 and free.record()["state"] == "ok"


def test_b_a_target_the_lower_bound_cannot_meet_stays_cannot_meet():
  record = Drive().run(144, 100)  # limit 80, 5 km, the first 4 km at 100: the last 1 km would need 41.5 km/h
  assert record["state"] == "cannotMeet" and record["targetKph"] == 64
  assert (record["traveledM"] + record["remainingM"]) / (78 / 3.6) - record["elapsedS"] > 0  # time left, too little
  assert section_pieces(reader(record))[-1] == (" • CAN'T MEET", True)


# ---- c: the section block right of the limit display's place, on the driving and the clock page ----------------------------------
OK = {"active": True, "zoneId": 1, "limitKph": 110, "targetAverageKph": 108, "averageKph": 100.9, "averageSource": "comma",
      "carAverageRaw": 0, "remainingM": 888.0, "elapsedS": 455.0, "traveledM": 12_737.0, "targetKph": 105, "state": "ok",
      "applied": False, "startSeen": True, "gap": False}
SCENES = {"ok": OK, "cannot_meet": {**OK, "state": "cannotMeet", "targetKph": 88},
          "start_unknown": {**OK, "state": "startUnknown", "startSeen": False, "targetKph": 103},
          "unknown": {**OK, "state": "unknown", "averageKph": -1.0, "targetKph": 0}}


class Navigation:
  """stands in for SectionHud's own SubMaster: the kovaNavigation it reads, record None: none received"""
  def __init__(self):
    self.record = None

  def update(self, timeout=0):
    pass

  def __getitem__(self, name):
    return navigation_reader({"source": "none", **({"sectionAverage": self.record} if self.record is not None else {})})

  @property
  def alive(self):
    return {"kovaNavigation": self.record is not None}

  valid = alive


def lines(page, view=None):  # noqa: F811
  navigation = Navigation()
  (view or page.view)._hud_renderer._kova_section.sm = navigation
  return navigation


def spy_boxes(monkeypatch):
  """(screen mode, box) of every section block or line drawn"""
  drawn = []
  for name in ("_stack", "_draw"):
    real = getattr(section_hud.SectionHud, name)

    def draw(self, *args, real=real):
      box = real(self, *args)
      if box is not None:
        drawn.append((ui_state.screen_mode, (box.x, box.y, box.width, box.height)))
      return box
    monkeypatch.setattr(section_hud.SectionHud, name, draw)
  return drawn


def box_pixels(screen, box) -> int:
  """lit pixels inside a box (BOX_COLOR is a dark box, the text white)"""
  area = screen[int(box[1]):int(box[1] + box[3]), int(box[0]):int(box[0] + box[2])].astype(int)
  return int((area.min(axis=2) > 180).sum())


def limit_place(rect, set_kph):
  """where limit_hud.LimitHud.draw_mici puts the limit display: right of the set speed number, under it when that does not fit"""
  set_text = str(round(set_kph)) if 0 < set_kph < 255 else "–"
  x = rect.x + 17 + measure_text_cached(gui_app.font(FontWeight.DISPLAY), set_text, 112).x + 8
  return (rect.x + 9, rect.y + 156) if x + 136 > rect.x + rect.width else (x, rect.y + 6)


def plain(value):
  """a raylib value as a tuple to compare"""
  if hasattr(value, "baseSize"):
    return ("font", value.baseSize, value.glyphCount)
  for fields in (("x", "y", "width", "height"), ("x", "y"), ("r", "g", "b", "a")):
    if all(hasattr(value, name) for name in fields):
      return tuple(getattr(value, name) for name in fields)
  return value


def recorded(app, monkeypatch, draw):  # noqa: F811
  """the raylib calls of section_hud while draw() runs in a new frame, and what it returned"""
  calls = []
  with monkeypatch.context() as patch:
    for name in ("draw_rectangle_rounded", "draw_text_ex"):
      real = getattr(section_hud.rl, name)
      patch.setattr(section_hud.rl, name, lambda *args, real=real, name=name: calls.append((name, tuple(map(plain, args)))) or real(*args))
    next(app)
    returned = draw()
  return calls, returned


@headless
@pytest.mark.parametrize("scene", sorted(SCENES))
def test_c_the_block_sits_right_of_the_limit_displays_place_on_both_pages(page, monkeypatch, scene):  # noqa: F811
  drawn = spy_boxes(monkeypatch)
  driving = page.new_view()
  for view in (page.view, driving):
    lines(page, view).record = SCENES[scene]
  boxes = {}
  for limit in ((0, ld.NONE), (30, ld.CAMERA)):
    page.feed.limit = limit
    for _ in range(80):  # the set speed after engaging is gone (shown again with the limit display)
      ui_state.screen_mode = SCREEN_MODE_CLOCK
      count = len(drawn)
      screen = page.frame()
      on_clock = drawn[count:]  # kova_sectionfix_1214_p2: what the clock page drew in its last frame
      ui_state.screen_mode = SCREEN_MODE_DRIVING
      driving.render(RECT)
    clock = [box for mode, box in drawn if mode == SCREEN_MODE_DRIVING][-1]
    # kova_sectionfix_1214_p2 (f): on the clock page only with the limit display here (the set speed gone), the same drawing on both pages
    assert on_clock == ([(SCREEN_MODE_CLOCK, clock)] if limit[1] != ld.NONE else [])
    assert box_pixels(screen, clock) > 30 or limit[1] == ld.NONE
    boxes[limit] = clock
  assert boxes[(0, ld.NONE)] == boxes[(30, ld.CAMERA)]  # the same place with or without the limit display (e. A)
  rect, box = page.view._content_rect, boxes[(0, ld.NONE)]
  x, y = limit_place(rect, page.feed.set_kph)
  assert (box[0], box[1]) == pytest.approx((x + 136 + 8, y), abs=1e-3) and box[0] + box[2] <= rect.x + rect.width - RIGHT_MARGIN and box[3] <= 112
  top = page.view._hud_renderer.render_clock_top(page.view._content_rect)
  assert (top[-1].x, top[-1].y, top[-1].width, top[-1].height) == box  # its box goes back with the others
  driving.close()


@headless
@pytest.mark.parametrize("set_kph, stacked", [(80.0, ["AVG 101", "0.9 km", "TARGET 105"]), (105.0, ["AVG 101", "0.9 km", "TARGET", "105"]),
                                              (100.0, ["AVG 101", "0.9 km", "TARGET", "105"]), (115.0, ["AVG 101", "0.9 km", "TARGET", "105"]),
                                              (0.0, ["AVG 101", "0.9 km", "TARGET 105"])], ids=["80", "105", "100", "115", "off"])
def test_c_one_piece_per_line_within_its_place(app, page, monkeypatch, set_kph, stacked):  # noqa: F811
  page.feed.set_kph = set_kph
  lines(page).record = OK
  for _ in range(80):
    page.frame()
  hud, rect = page.view._hud_renderer, page.view._content_rect
  calls, returned = recorded(app, monkeypatch, lambda: hud._kova_section.draw_mici(rect, ui_state, hud._kova_limit))
  texts = [args for name, args in calls if name == "draw_text_ex"]
  assert [args[1] for args in texts] == stacked  # one piece per line, the widest broken at its last space when it would not fit
  sizes = {args[3] for args in texts}
  assert len(sizes) == 1 and MIN_SIZE <= sizes.pop() <= 28
  assert [args[5][3] for args in texts][-1] == section_hud.DIM_COLOR.a and texts[0][5][3] == section_hud.TEXT_COLOR.a  # the target dim
  x, y = limit_place(rect, set_kph)
  box = returned[0]
  assert (box.x, box.y) == pytest.approx((x + 136 + 8, y), abs=1e-3) and box.x + box.width <= rect.x + rect.width - RIGHT_MARGIN and box.height <= 112
  assert all(args[2][0] == texts[0][2][0] and box.y <= args[2][1] < box.y + box.height for args in texts)  # left aligned, inside it


@headless
def test_c_too_narrow_falls_back_to_the_line_of_before(app, page, monkeypatch):  # noqa: F811
  page.feed.set_kph = 105.0
  lines(page).record = OK
  for _ in range(80):
    page.frame()
  hud, narrow = page.view._hud_renderer, rl.Rectangle(SIDE_PANEL_WIDTH, 0, 400, H)  # 29 px right of the limit display's place
  new, returned = recorded(app, monkeypatch, lambda: hud._kova_section.draw_mici(narrow, ui_state, hud._kova_limit))
  old, _ = recorded(app, monkeypatch, lambda: old_draw(hud._kova_section, narrow.x + 9, narrow.y + 150, 28, narrow.width - 18,
                                                       section_pieces(reader(OK), short=True)))
  # kova_sectionfix_1214_p2: its text as before, without the box (comma four)
  assert new and new == [call for call in old if call[0] != "draw_rectangle_rounded"] and len(old) == len(new) + 1
  assert (returned[0].x, returned[0].y) == (narrow.x + 9, narrow.y + 150)  # one line under the set speed


@headless
def test_c_comma_3x_right_of_the_limit_box(app, monkeypatch):  # noqa: F811
  hud = section_hud.SectionHud()
  hud.sm = Navigation()
  hud.sm.record = OK
  state = SimpleNamespace(started=True, is_metric=True)
  calls, _ = recorded(app, monkeypatch, lambda: hud.draw_big(rl.Rectangle(0, 0, 2160, 1080), state))
  box = next(args[0] for name, args in calls if name == "draw_rectangle_rounded")
  texts = [args for name, args in calls if name == "draw_text_ex"]
  assert box[:2] == (60 + (172 - 200) // 2 + 200 + 24 + 220 + 24, 45) and box[3] <= 204  # 24 px right of the limit box, top aligned
  speed_left = 2160 / 2 - measure_text_cached(gui_app.font(FontWeight.BOLD), "888", 176).x / 2 - 24  # the current speed in the middle
  assert box[0] + box[2] <= speed_left + 1e-3  # clear of it
  sizes = {args[3] for args in texts}
  assert [args[1] for args in texts] == ["SECTION AVG 101", "0.9 km", "TARGET 105"] and len(sizes) == 1 and 36 <= sizes.pop() <= 44


@headless
def test_c_the_clock_hides_only_while_overlapped_and_comes_back_in_the_same_place(page):  # noqa: F811
  page.offsets.append((60, 16))  # the clock at the top: under the block (x 440-528, y 6-100)
  navigation = lines(page)
  for _ in range(80):
    page.frame()
  place = page.view._clock_view.offset
  assert place == (60, 16) and page.glyphs[-1] == gui_app.frame
  page.calls.clear()
  navigation.record = OK
  covered = []
  for _ in range(20):
    page.frame()
    covered.append(gui_app.frame)
  # kova_sectionfix_1214_p2 (f): no block without the set speed number or the limit display, so nothing over the clock
  assert set(covered) <= set(page.glyphs)
  assert sum(1 for c in page.calls if c[1] == "render_clear_of") == 0
  navigation.record = None  # out of the zone
  page.frame()
  assert page.glyphs[-1] == gui_app.frame and page.view._clock_view.offset == place  # back in the same place


@headless
def test_c_both_show_when_they_do_not_overlap(page, monkeypatch):  # noqa: F811
  page.offsets.append((16, 91))  # the clock at the bottom: its ink from y 110, the block ends above it
  navigation = lines(page)
  for _ in range(80):
    clock_only = page.frame()
  navigation.record = OK
  both = page.frame()
  assert page.glyphs[-1] == gui_app.frame  # the clock drawn
  monkeypatch.setattr(page.view._clock_view, "_draw", lambda rect, offset: None)
  block_only = page.frame()
  a, b = clock_only[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0, block_only[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0
  assert a.any() and not b.any()  # kova_sectionfix_1214_p2 (f): no block without the set speed number or the limit display
  assert np.array_equal(both[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0, a | b)


@headless
def test_c_route_guidance_goes_below_the_block(app, page, monkeypatch):  # noqa: F811
  page.feed.route, page.feed.set_kph = True, 0.0  # kova_sectionfix_1214_p2 (f): the block with the limit display, no set speed number
  navigation = lines(page)
  drawn = spy_boxes(monkeypatch)
  for _ in range(80):
    page.frame()
  assert page.calls[-1][:2] == ("ClockRouteView", "render") and page.calls[-1][2][0] is page.view._content_rect  # its whole area
  navigation.record, page.feed.limit = OK, (30, ld.CAMERA)
  page.frame()
  area, box = page.calls[-1][2][0], drawn[-1][1]
  assert page.calls[-1][:2] == ("ClockRouteView", "render") and area.y == pytest.approx(box[1] + box[3] - 8)  # 8 px under its box
  assert abs(area.y + area.height - H) < 1e-3
  real_route = page.view._clock_route_view._render
  monkeypatch.setattr(page.view._clock_route_view, "_render", lambda rect: None)
  block = page.frame()[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0  # the block alone
  monkeypatch.setattr(page.view._clock_route_view, "_render", real_route)
  next(app)  # route guidance alone in the same area
  page.feed()
  page.view._clock_route_view.render(area)
  route = np.flipud(rl.cpu.screen()[..., :3])[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0
  rows_block, rows_route = np.nonzero(block.any(axis=1))[0], np.nonzero(route.any(axis=1))[0]
  assert len(rows_block) and len(rows_route) and rows_block.max() < rows_route.min()  # the block above, route guidance below
  navigation.record, page.feed.limit = None, (0, ld.NONE)
  page.frame()
  assert page.calls[-1][2][0] is page.view._content_rect  # out of the zone: the whole area again


@headless
@pytest.mark.parametrize("kind", sorted(ALERTS))
def test_c_nothing_under_an_alert(page, monkeypatch, kind):  # noqa: F811
  drawn = spy_boxes(monkeypatch)
  navigation = lines(page)
  navigation.record = OK
  for _ in range(80):
    page.frame()
  assert drawn
  page.feed.alert = ALERTS[kind]
  for _ in range(15):
    page.frame()
  count = len(drawn)
  hidden = []
  for _ in range(20):
    page.frame()
    hidden.append(gui_app.frame)
  assert len(drawn) == count and not set(page.glyphs) & set(hidden)  # no block, the clock hidden as before


@headless
def test_c_outside_a_zone_the_clock_page_is_as_before(page, monkeypatch):  # noqa: F811
  navigation = lines(page)
  hud = page.view._hud_renderer
  page.feed.limit, page.feed.set_kph = (30, ld.CAMERA), 90.0
  for record in (None, {**OK, "active": False}):  # none received, or not in a zone
    navigation.record = record
    for _ in range(10):
      page.frame()
      new = [(b.x, b.y, b.width, b.height) for b in hud.render_clock_top(page.view._content_rect)]
      with monkeypatch.context() as patch:  # the code of before: no section line on the clock page
        patch.setattr(hud._kova_section, "draw_mici", lambda *a: [])
        old = [(b.x, b.y, b.width, b.height) for b in hud.render_clock_top(page.view._content_rect)]
      assert new == old and len(new) >= 2


def old_draw(self, x, y, size, max_width, pieces):
  """SectionHud._draw of 8d39107d7 (before this change), copied as it was: nothing returned."""
  font = gui_app.font(section_hud.FontWeight.SEMI_BOLD)
  width = sum(section_hud.measure_text_cached(font, text, int(size)).x for text, _ in pieces)
  if width > max_width:
    size *= max_width / width
  size = int(size)
  widths = [section_hud.measure_text_cached(font, text, size).x for text, _ in pieces]
  height = section_hud.measure_text_cached(font, pieces[0][0], size).y
  pad = size * 0.3
  rl.draw_rectangle_rounded(rl.Rectangle(x, y, sum(widths) + 2 * pad, height + pad), 0.4, 8, section_hud.BOX_COLOR)
  left = x + pad
  for (text, dim), text_width in zip(pieces, widths, strict=True):
    rl.draw_text_ex(font, text, rl.Vector2(left, y + pad / 2), size, 0, section_hud.DIM_COLOR if dim else section_hud.TEXT_COLOR)
    left += text_width
