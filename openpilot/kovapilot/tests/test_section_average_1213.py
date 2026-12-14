"""구간단속 평균 맞춤 1단계 = 셈·표시·기록만 (kova_sectionavgimpl_1213, janpoo 12/13 09:24:50 글 1581466897386442837 '넣는 것을
검토해줘 평균이 높을 때는 낮추는 것 까지 검토', 10:05:12 글 1581477056167022774 '1. A 2.B 3. B 4.A 5.A 6.A 7.B 좋아').

The section zone average navcamd counts every step (navigation/section_average.py): the plan's numbers (limit 80, 5 km, the first
2 km at 60 -> 97, at 100 -> 68, the first 4 km at 100 -> the lower bound 64 'cannot meet'), no raising without a seen start, the
0x4B4 values, an app section beyond 5 km counted with no event, a tunnel bridged by wheel distance, the end starting over, cruise
off and on, a limit change falling back, 1 km/h per 2 s, the KovaLink JSON of the CONTRACT, the screen line, and the camera events
step by step the same as without it (stage 1 changes no control).
KOVA: 구간 평균 1단계 시험 — 숫자 예·시작 모름·0x4B4 값·앱 5 km 넘음·터널·끝·크루즈·제한 바뀜·2초 1 km/h·KovaLink 약속·화면 줄·
이벤트 그대로.
"""
import json
from types import SimpleNamespace

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.display.section_hud import SectionHud, section_pieces
from openpilot.kovapilot.gateway.navigation_status import section_average_fields
from openpilot.kovapilot.gateway.telemetry import road_scene
from openpilot.kovapilot.navigation.kova_navi_udp import AppSection, parse_packet
from openpilot.kovapilot.navigation.navcamd import NavCamera, navigation_message
from openpilot.kovapilot.navigation.section_average import ACTUAL_PER_VEGO, SectionAverage
from openpilot.kovapilot.tests.test_navcamd_v2 import PHONE, WIFI, App, legacy
from openpilot.kovapilot.tests.test_navi_wire_bytes import BEFORE_LENGTH, LANE_PICTURE_BYTES, capnp_bytes, guided_state
from openpilot.kovapilot.tests.test_stock_section_1208 import FD, zone

SEC = 1_000_000_000
STEP = SEC // 10  # navcamd STEP_NS
CONTRACT_KEYS = ["limitKph", "targetAverageKph", "averageKph", "averageSource", "remainingM", "elapsedS", "traveledM", "targetKph",
                 "state", "applied"]


class Drive:
  """navcamd's 0.1 s steps through a zone: wheel distance from vEgo (GPS = vEgo x 1.011), the app's report every second
  (its section while some of it is left, then no section)."""

  def __init__(self, length_m=5000.0, limit=80, set_speed=None, start_seen=True):
    self.sa, self.length, self.limit, self.set_speed = SectionAverage(), length_m, limit, set_speed
    self.now, self.odo, self.actual, self.report = 0, 0.0, 0.0, None
    if start_seen:  # the app reported no section just before the zone
      self.sa.update(0, 0.0, None, None, (None, 0), set_speed)

  def run(self, seconds, kph, app=True, car=None, car_limit=None, limit=None):
    for _ in range(round(seconds * 10)):
      self.now += STEP
      self.actual += kph / 3.6 * 0.1
      self.odo += kph / 3.6 / ACTUAL_PER_VEGO * 0.1
      if app and (self.report is None or self.now - self.report[1] >= SEC):
        left = self.length - self.actual
        self.report = (AppSection(limit or self.limit, left) if left > 0 else None, self.now)
      self.sa.update(self.now, self.odo, car, car_limit, self.report if app else None, self.set_speed)
    return self.record()

  def record(self):
    return self.sa.record(self.now, self.odo)


def navigation_reader(state):
  return messaging.log_from_bytes(navigation_message(state).to_bytes()).kovaNavigation


def reader(record):
  return navigation_reader({"source": "none", "sectionAverage": record}).sectionAverage


def test_slow_first_2_km_raises_the_target_and_fast_lowers_it():
  # the plan's example (kova_sectionavg_1213 3): limit 80, 5 km, target average 78 -> 230.8 s for the zone
  slow, fast = Drive(), Drive()
  slow.run(120, 60)  # 2 km at 60 km/h: 3 km left in 110.8 s -> 97.5
  fast.run(72, 100)  # 2 km at 100 km/h: 3 km left in 158.8 s -> 68.0
  for drive, expected, average in ((slow, 97, 60), (fast, 68, 100)):
    record = drive.record()
    assert record["state"] == "ok" and record["startSeen"] and record["averageSource"] == "comma", record
    assert abs(record["targetKph"] - expected) <= 1, record
    assert record["remainingM"] == pytest.approx(3000, abs=20) and record["traveledM"] == pytest.approx(2000, abs=20)
    assert record["averageKph"] == pytest.approx(average, abs=0.5) and record["targetAverageKph"] == 78
    assert record["applied"] is False


def test_fast_first_4_km_cannot_meet_at_the_lower_bound():
  record = Drive().run(144, 100)  # 4 km at 100 km/h: the last 1 km would need 41.5 km/h
  assert record["state"] == "cannotMeet" and record["targetKph"] == 64  # limit x 0.8
  assert section_pieces(reader(record))[-1] == (" • CAN'T MEET", True)


def test_start_not_seen_only_lowers_by_the_average_never_raises():
  high = Drive(start_seen=False).run(30, 80, car=88, car_limit=80)  # 0x4B4 88 / 1.03 = 85.4 above 78
  assert high["state"] == "startUnknown" and not high["startSeen"] and high["targetKph"] == 73  # max(64, 78 - 5)
  assert "elapsedS" not in high and "traveledM" not in high
  low = Drive(start_seen=False).run(60, 60, car=70, car_limit=80)  # slow: a seen start would raise it, this one does not
  assert low["state"] == "startUnknown" and low["targetKph"] == 80  # the limit, never above
  assert [text for text, _ in section_pieces(reader(low))] == ["SECTION AVG 68", " • 4.0 km"]  # no target
  app_only = Drive(start_seen=False).run(30, 80)  # no average at all
  assert app_only["state"] == "unknown" and section_pieces(reader(app_only)) == [("SECTION 80", False)]


def test_0x4b4_values():
  sa = SectionAverage()
  sa.update(0, 0.0, 0, 80.0, None)  # 0: outside a zone
  sa.update(STEP, 1.0, 83, 80.0, None)  # the car's zone starts while the comma is on: seen
  record = sa.record(STEP, 1.0)
  assert record["carAverageRaw"] == 83 and record["averageSource"] == "car" and record["startSeen"] and record["limitKph"] == 80
  assert record["averageKph"] == pytest.approx(83 / 1.03)
  sa.update(2 * STEP, 2.0, 510, 80.0, None)  # 510 is no average: not used, the zone held like a lost frame
  assert sa.record(2 * STEP, 2.0)["carAverageRaw"] == 0 and sa.record(2 * STEP, 2.0)["averageSource"] != "car"
  sa.update(3 * STEP, 3.0, 83, 80.0, None)
  sa.update(4 * STEP, 4.0, 0, 80.0, None)  # 0 again: the end
  assert sa.record(4 * STEP, 4.0) is None
  sa.update(5 * STEP, 5.0, 84, 80.0, None)  # starts over: a new zone
  assert sa.record(5 * STEP, 5.0)["zoneId"] == 2
  for average, limit in ((510, 80.0), (511, 80.0), (83, 0.0), (83, 255.0), (83, 30.0), (None, 80.0)):
    other = SectionAverage()
    other.update(0, 0.0, average, limit, None)  # 510 / 511, limit 0 / 255 / 30: no zone
    assert other.record(0, 0.0) is None, (average, limit)
  lost = SectionAverage()
  lost.update(0, 0.0, 83, 80.0, None)
  lost.update(3 * SEC, 1.0, None, None, None)  # 0x4B4 lost: held 3 s without a remaining distance, then the end
  assert lost.record(3 * SEC, 1.0) is not None
  lost.update(3 * SEC + STEP, 1.0, None, None, None)
  assert lost.record(3 * SEC + STEP, 1.0) is None


def test_navcamd_counts_the_car_zone_on_every_drive():
  nav = NavCamera(FD, session="s", vehicle_cameras=False)  # no camera profile: no stock events, the average still counted
  for step in range(30):
    now = step * STEP
    nav.update_speed(now, 22.0)
    zone(nav, now, average=0 if step < 10 else 83, limit=80)
    events = nav.step(now)
    assert not events
  record = nav.navigation(29 * STEP)["sectionAverage"]
  assert record["carAverageRaw"] == 83 and record["startSeen"] and record["elapsedS"] == pytest.approx(1.9)
  assert record["traveledRawM"] == pytest.approx(22.0 * 1.9, abs=0.1)


def test_app_section_beyond_5_km_is_counted_with_its_event_from_the_start():
  nav = NavCamera(None, session="s")
  far = legacy(nSdiType=4, nSdiSpeedLimit=80, nSdiDist=12000, nSdiBlockType=2, nSdiBlockDist=12000)
  assert [(i.kind, i.distance_m) for i in parse_packet(far).items] == [("section", 12000.0)] and parse_packet(far).section == AppSection(80, 12000.0)
  assert nav.receive(far, PHONE, SEC, WIFI) == "accepted"
  assert [e["state"] for e in nav.step(SEC) if e["eventId"].startswith("section-")] == ["present"]  # from the start, 50 km (kova_sectionfix_1214)
  assert nav.navigation(SEC)["sectionAverage"]["remainingM"] == 12000.0
  near = legacy(nSdiType=4, nSdiSpeedLimit=80, nSdiDist=3000, nSdiBlockType=2, nSdiBlockDist=3000)
  nav.receive(near, PHONE, 2 * SEC, WIFI)
  assert [e["state"] for e in nav.step(2 * SEC) if e["eventId"].startswith("section-")] == ["present"]
  assert nav.navigation(2 * SEC)["sectionAverage"]["zoneId"] == 1
  approach = legacy(nSdiType=4, nSdiSpeedLimit=80, nSdiDist=1500)  # type 4 without a block: the start camera ahead
  assert parse_packet(approach).section is None and parse_packet(approach).items
  # v2: its section with the average fields kept as sent (recorded only)
  v2 = NavCamera(None, session="s")
  section = {"active": True, "speed_limit_kph": 80, "remaining_distance_m": 12000, "average_kph": 81.5,
             "overall_average_kph": 79.25, "remaining_time_sec": 540, "progress": 0.25}
  sdi = {"type": 4, "speed_limit_kph": 80, "block_type": 2, "block_distance_m": 12000, "block_average_kph": 82.0,
         "block_time_sec": 300}
  App(v2).send("speed", {"road_limit_kph": 80, "section": section, "sdi": sdi}, SEC)
  assert [e["state"] for e in v2.step(SEC) if e["eventId"].startswith("section-")] == ["present"]  # v2 the same (kova_sectionfix_1214)
  record = v2.navigation(SEC)["sectionAverage"]
  assert (record["remainingM"], record["appAverageKph"], record["appOverallAverageKph"], record["appRemainingTimeS"],
          record["appProgress"], record["appBlockAverageKph"], record["appBlockTimeS"]) == (12000.0, 81.5, 79.25, 540.0, 0.25,
                                                                                            82.0, 300.0)
  assert record["averageSource"] == "none"  # the app's averages are not used


def test_tunnel_gap_is_bridged_by_wheel_distance():
  drive = Drive()
  before = drive.run(60, 80)
  during = drive.run(10, 80, app=False)  # the app lost for 10 s
  assert during["zoneId"] == before["zoneId"] and during["gap"] and during["startSeen"]
  assert during["remainingM"] == pytest.approx(before["remainingM"] - 10 * 80 / 3.6, abs=5)
  after = drive.run(5, 80)
  assert after["zoneId"] == before["zoneId"] and not after["gap"] and after["elapsedS"] == pytest.approx(74.9, abs=0.2)
  assert after["traveledM"] == pytest.approx(drive.actual, abs=5)


def test_end_starts_over():
  drive = Drive(length_m=2000.0)
  assert drive.run(85, 90) is None  # 2000 m at 90 km/h: the app reports no section at its end
  drive.length = drive.actual + 3000.0  # the next section
  record = drive.run(3, 90)
  assert record["zoneId"] == 2 and record["startSeen"] and record["elapsedS"] < 3


def test_cruise_off_and_on_keeps_counting():
  drive = Drive(set_speed=110.0)
  drive.run(60, 60)
  drive.set_speed = 0.0  # cruise off: no set speed
  off = drive.run(30, 60)
  drive.set_speed = 90.0
  on = drive.run(30, 60)
  assert off["zoneId"] == on["zoneId"] and on["elapsedS"] == pytest.approx(119.9, abs=0.2)
  assert on["targetKph"] <= 90  # min(set speed, limit + 20)
  drive.set_speed = 110.0
  assert 90 < drive.run(30, 60)["targetKph"] <= 100


def test_limit_change_inside_falls_back_to_unknown():
  drive = Drive()
  drive.run(30, 80)
  record = drive.run(3, 80, limit=60)
  assert record["state"] == "unknown" and record["targetKph"] == 0 and record["limitKph"] == 60
  assert section_pieces(reader(record)) == [("SECTION 60", False)]


def test_target_moves_1_kph_at_most_every_2_s():
  drive = Drive(set_speed=80.0)
  assert drive.run(60, 60)["targetKph"] == 80  # held at the set speed
  drive.set_speed = None
  targets = [(drive.now, drive.run(0.1, 60)["targetKph"]) for _ in range(300)]
  changes = [(now, value, previous) for (now, value), (_, previous) in zip(targets[1:], targets, strict=False) if value != previous]
  assert len(changes) >= 5 and all(abs(value - previous) == 1 for _, value, previous in changes)
  assert all(later - earlier >= 2 * SEC for (earlier, _, _), (later, _, _) in zip(changes, changes[1:], strict=False))


def test_kovalink_json_follows_the_contract():
  record = Drive().run(120, 60)
  value = section_average_fields(navigation_reader({"source": "none", "sectionAverage": record}))["sectionAverage"]
  assert list(value) == CONTRACT_KEYS
  assert (value["limitKph"], value["targetAverageKph"], value["averageSource"], value["state"], value["applied"]) == \
    (80, 78, "comma", "ok", False)
  assert type(value["remainingM"]) is int and type(value["targetKph"]) is int and abs(value["targetKph"] - 97) <= 1
  assert value["averageKph"] == round(value["averageKph"], 1) and value["elapsedS"] == pytest.approx(119.9, abs=0.1)
  json.dumps(value)
  car = Drive(start_seen=False).run(10, 80, car=85, car_limit=80)
  value = section_average_fields(navigation_reader({"source": "none", "sectionAverage": car}))["sectionAverage"]
  assert (value["elapsedS"], value["traveledM"], value["state"], value["averageSource"]) == (None, None, "start_unknown", "car")
  unknown = section_average_fields(navigation_reader({"source": "none", "sectionAverage": Drive(start_seen=False).run(3, 80)}))
  assert unknown["sectionAverage"]["averageKph"] is None and unknown["sectionAverage"]["targetKph"] is None
  assert unknown["sectionAverage"]["averageSource"] is None and unknown["sectionAverage"]["state"] == "unknown"
  cannot = section_average_fields(navigation_reader({"source": "none", "sectionAverage": Drive().run(144, 100)}))
  assert cannot["sectionAverage"]["state"] == "cannot_meet" and cannot["sectionAverage"]["targetKph"] == 64
  # outside a zone: the key left out, in the road scene too (and with a stale kovaNavigation)
  assert section_average_fields(navigation_reader(NavCamera(None, session="s").navigation(SEC))) == {}

  class Sample(dict):
    valid = {"carState": True, "selfdriveState": True, "modelV2": True, "kovaNavigation": True}
    alive = valid
    logMonoTime = {"carState": SEC, "selfdriveState": 1, "modelV2": 1, "kovaNavigation": SEC}

  state = SimpleNamespace(vEgo=20., steeringAngleDeg=0., vCruise=90., vCruiseCluster=90., gearShifter="drive", leftBlinker=False,
                          rightBlinker=False, brakePressed=False, leftBlindspot=False, rightBlindspot=False)
  inside = Sample(carState=state, kovaNavigation=navigation_reader({"source": "none", "sectionAverage": record}))
  assert road_scene(inside, SEC + 1, 0)["sectionAverage"]["limitKph"] == 80
  assert "sectionAverage" not in road_scene(Sample(carState=state, kovaNavigation=navigation_reader({"source": "none"})), SEC + 1)
  inside.logMonoTime = {**inside.logMonoTime, "kovaNavigation": 0}  # 1 s old
  assert "sectionAverage" not in road_scene(inside, SEC + 1, 0)


def test_screen_line():
  ok = Drive().run(120, 60)
  assert section_pieces(reader(ok)) == [("SECTION AVG 60", False), (" • 3.0 km", False), (f" • TARGET {ok['targetKph']}", True)]
  assert section_pieces(reader(ok), short=True)[0] == ("AVG 60", False)
  assert section_pieces(navigation_reader({"source": "none"}).sectionAverage) == []  # outside a zone
  assert SectionHud().section(SimpleNamespace(started=False)) is None  # offroad: nothing read


def test_camera_events_step_by_step_as_without_the_section_average():
  # stage 1 changes no control: what plannerd reads from navcamd (kovaCameraEvents) is the same with the section average left out
  def run(count):
    nav = NavCamera(FD, session="s")
    if not count:
      nav.section_average.update = lambda *args, **kwargs: None
    app = App(nav)
    steps, states = [], []
    for step in range(400):
      now = step * STEP
      nav.update_speed(now, 22.0)
      zone(nav, now, average=0 if step < 30 else 81, limit=80)
      if step % 10 == 0:
        speed = {"road_limit_kph": 80, "sdi": {"type": 1, "distance_m": max(1, 900 - 2 * step), "speed_limit_kph": 60}}
        if step >= 150:  # 5.2 km left at first (no section event, as before), 5 km or less from step 230
          speed["section"] = {"active": True, "speed_limit_kph": 80, "remaining_distance_m": 5500 - 22 * step // 10}
        app.send("speed", speed, now)
      steps.append(nav.step(now))
      state = nav.navigation(now)
      state.pop("sectionAverage", None)
      states.append(state)
    return steps, states, nav

  base_steps, base_states, _ = run(False)
  new_steps, new_states, nav = run(True)
  assert new_steps == base_steps and new_states == base_states
  assert any(steps for steps in new_steps) and nav.navigation(399 * STEP)["sectionAverage"]["limitKph"] == 80


def test_logged_kova_navigation_grows_by_one_pointer_only():
  # the sectionAverage pointer: every kovaNavigation is 8 bytes longer than the pinned bytes (test_navi_wire_bytes LOGGED, which
  # this change breaks on purpose — kept as it is, RESULT 정할 것); outside a zone nothing else is written
  guided = guided_state()
  guided.pop("selectedRoadLimitKph")
  states = {"capnp_v2": guided, "capnp_none": NavCamera(None, session="s").navigation(SEC),
            "capnp_legacy": {"source": "kovaNaviLegacy", "lastReceivedMonoTime": SEC}}
  for name, state in states.items():
    assert "sectionAverage" not in state
    assert len(capnp_bytes(state)) == BEFORE_LENGTH[name] + LANE_PICTURE_BYTES + 8, name
    assert not navigation_reader(state).sectionAverage.active
