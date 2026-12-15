"""kova_nmirrorimpl_1215: nMirror2 (UDP 3843) — what is caught, the values it gives and how the app is looked for.

janpoo 12/15 13:13:31 '외부 앱은 먼저 잡히는 걸로', 13:39:22 '정보는 데이터가 있다면 쓰고 없으면 못쓰는거지뭐', 13:47:56 '최소의 탐색으로
바로 찾을 수있게 … 설정에서 굳이 켜고 끄는 것 없이 항상', 13:52:12 '같은 네트워크에 존재하긴해'.
KOVA: nMirror 값은 수정 TMAP 과 같은 규칙으로 바로 감속에 씀, 잡힌 폰 하나만, 찾기는 방송·게이트웨이·이웃 → 10초 뒤 /24 한 번 → 1분에 한 번.
"""
import asyncio
import ipaddress
import json

import aiohttp
from aiohttp.test_utils import TestClient, TestServer
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.navigation import kova_navi_nmirror as nm
from openpilot.kovapilot.navigation.kova_navi_udp import AppSection
from openpilot.kovapilot.navigation.kova_navi_v2_server import create_app
from openpilot.kovapilot.navigation.navcamd import NavCamera, camera_message, navigation_message
from openpilot.kovapilot.navigation.vehicle_navi import HDA_INFO_4A3_ADDR
from openpilot.kovapilot.tests.test_kova_navi_v2 import requirements
from openpilot.kovapilot.tests.test_navcamd import can_event, hda_info
from openpilot.kovapilot.tests.test_navcamd_v2 import legacy, present

SEC = 1_000_000_000
WIFI = ipaddress.IPv4Network("192.168.43.0/24")
NETWORKS = (WIFI,)
PHONE = ("192.168.43.20", 40001)
OTHER = ("192.168.43.21", 40002)
WLAN0 = ("wlan0", ipaddress.IPv4Interface("192.168.43.100/24"))
EMPTY = b'{"active":0,"road_limit":{}}'  # what the app sends without guidance (geniuth 29791020)


def road(**values):
  return json.dumps({"active": 1, "road_limit": values}).encode()


def feed(nav, data, now_ns, address=PHONE):
  nav.receive_nmirror([(data, address)], now_ns, NETWORKS)


def kinds(events):
  return [(e["eventId"].rsplit("-", 1)[0], e["state"], round(e["distanceM"]), round(e["targetMps"] * 3.6)) for e in events]


def logged(events) -> bytes:
  message = camera_message(events)
  message.logMonoTime = 0
  return message.to_bytes()


class FakeSock:
  def __init__(self):
    self.sent = []

  def sendto(self, data, address):
    self.sent.append((data, address))

  def close(self):
    pass


# ---- caught or not
@pytest.mark.parametrize("data", [EMPTY, b'{"active":1}', b'{"road_limit":[1]}', b'{"road_limit":"80"}', b"[1, 2]", b"\xff\xfe",
                                  b"not json", b"x" * 4097])
def test_an_empty_or_odd_road_limit_is_no_catch(data):
  nav = NavCamera(None, session="s")
  feed(nav, data, SEC)
  nav.step(SEC)
  assert nav.navigation(SEC)["source"] == "none" and nav.choice.caught is None and nav.nmirror.peer is None


@pytest.mark.parametrize("address", [("203.0.113.9", 40000), ("127.0.0.1", 40000), ("100.64.0.7", 40000),
                                     ("192.168.44.20", 40000), ("192.168.43.255", 40000), ("192.168.43.0", 40000)])
def test_public_loopback_tailscale_another_subnet_and_broadcast_senders_are_rejected(address):
  nav = NavCamera(None, session="s")
  assert nav.nmirror.receive(road(road_limit_speed=60), address, SEC, 0.0, 0.0, NETWORKS, nav.app.tracker) == "rejected_address"
  feed(nav, road(road_limit_speed=60), SEC, address)
  nav.step(SEC)
  assert nav.navigation(SEC)["source"] == "none"


def test_the_first_phone_stays_and_another_address_is_dropped():
  nav = NavCamera(None, session="s")
  feed(nav, road(road_limit_speed=60), SEC)
  feed(nav, road(road_limit_speed=100, cam_type=1, cam_limit_speed=30, cam_limit_speed_left_dist=200), SEC + 1, OTHER)
  assert nav.step(SEC + 2) == []
  state = nav.navigation(SEC + 2)
  assert nav.nmirror.peer == PHONE[0] and nav.nmirror.dropped == 1
  assert state["source"] == "kovaNmirror" and state["roadLimitKph"] == 60 and state["selectedRoadLimitKph"] == 60


def test_lost_4_s_after_the_last_non_empty_road_limit_even_with_empty_ones_coming():
  nav = NavCamera(None, session="s")
  feed(nav, road(road_limit_speed=60, cam_type=1, cam_limit_speed=60, cam_limit_speed_left_dist=900), SEC)
  for second in range(2, 6):
    feed(nav, EMPTY, second * SEC)
  nav.step(5 * SEC)
  assert nav.navigation(5 * SEC)["source"] == "kovaNmirror"  # 4 s after the last road_limit
  events = nav.step(5 * SEC + SEC // 10)
  assert nav.navigation(5 * SEC + SEC // 10)["source"] == "none" and nav.choice.caught is None and nav.nmirror.peer is None
  assert [e["state"] for e in events] == ["clear"]  # the camera 900 m ahead is not followed on
  # caught again by the next road_limit, from any phone on the subnet
  feed(nav, road(road_limit_speed=50), 6 * SEC, OTHER)
  nav.step(6 * SEC)
  assert nav.nmirror.peer == OTHER[0] and nav.navigation(6 * SEC)["roadLimitKph"] == 50


def test_a_socket_error_loses_the_app_at_once():
  nav = NavCamera(None, session="s")
  feed(nav, road(road_limit_speed=60), SEC)
  nav.receive_nmirror(None, SEC + 1, NETWORKS)
  nav.step(SEC + 2)
  assert nav.choice.caught is None and nav.navigation(SEC + 2)["source"] == "none"


# ---- the values (janpoo 13:39:22: what comes is used, what does not come is not)
def test_a_60_kph_camera_300_m_ahead_is_the_camera_event_of_the_same_tmap_camera():
  tmap, mirror = NavCamera(None, session="s"), NavCamera(None, session="s")
  assert tmap.receive(legacy(nSdiType=1, nSdiSpeedLimit=60, nSdiDist=300), PHONE, SEC, WIFI) == "accepted"
  feed(mirror, road(road_limit_speed=80, cam_type=1, cam_limit_speed=60, cam_limit_speed_left_dist=300), SEC)
  for now in (SEC, SEC + SEC // 5):
    tmap.update_speed(now, 15.0)
    mirror.update_speed(now, 15.0)
    expected, events = tmap.step(now), mirror.step(now)
    assert events == expected and logged(events) == logged(expected)
  assert present(events) == [("present", 297, 60)]  # 3 m of wheel distance in 0.2 s


def test_road_limit_80_is_the_selected_limit_and_the_stock_one_is_not_used():
  nav = NavCamera((0, HDA_INFO_4A3_ADDR), session="s")
  nav.handle_can(can_event(HDA_INFO_4A3_ADDR, hda_info(60, 1), 0, SEC))
  nav.step(SEC)
  assert nav.navigation(SEC)["selectedRoadLimitKph"] == 60  # the car navigation while no app is caught
  feed(nav, road(road_limit_speed=80, is_highway=False), SEC + 1)
  nav.handle_can(can_event(HDA_INFO_4A3_ADDR, hda_info(60, 1), 0, SEC + 2))
  nav.step(SEC + 3)
  state = nav.navigation(SEC + 3)
  assert state["source"] == "kovaNmirror" and state["roadLimitKph"] == 80 and state["selectedRoadLimitKph"] == 80
  reader = messaging.log_from_bytes(navigation_message(state).to_bytes()).kovaNavigation
  assert str(reader.source) == "kovaNmirror" and reader.selectedRoadLimitKph == 80 and not reader.current.valid
  assert not reader.guidanceActive and reader.laneCount == 0  # nothing of the turn guidance
  # an unknown limit (0) keeps the stock one off while the app is caught, as with the v2 app
  feed(nav, road(road_limit_speed=0, is_highway=False), SEC + 4)
  nav.step(SEC + 5)
  assert "selectedRoadLimitKph" not in nav.navigation(SEC + 5)


def test_section_110_is_the_section_event_and_the_zone_of_the_average():
  nav = NavCamera(None, session="s")
  feed(nav, road(road_limit_speed=110, section_limit_speed=110, section_left_dist=12_000), SEC)
  assert kinds(nav.step(SEC)) == [("section", "present", 0, 110)]
  assert nav.app_section(SEC) == (AppSection(110, 12_000.0), SEC)


def test_a_bump_30_m_ahead_and_none_on_a_motorway():
  nav = NavCamera(None, session="s")
  feed(nav, road(cam_type=22, cam_limit_speed_left_dist=30, is_highway=False), SEC)
  assert kinds(nav.step(SEC)) == [("bump", "present", 30, 35)]
  motorway = NavCamera(None, session="s")
  feed(motorway, road(cam_type=22, cam_limit_speed_left_dist=30, is_highway=True), SEC)
  assert motorway.step(SEC) == []


@pytest.mark.parametrize("values", [
  {"cam_limit_speed": 5}, {"cam_limit_speed": 250}, {"cam_limit_speed_left_dist": 6000}, {"cam_limit_speed": float("nan")},
  {"cam_limit_speed_left_dist": float("inf")}, {"cam_limit_speed": "60"}, {"cam_limit_speed_left_dist": "300"},
  {"cam_limit_speed": True}, {"cam_type": 99}, {"cam_type": 1.5}, {"cam_type": "1"}, {"cam_limit_speed_left_dist": 0},
])
def test_values_out_of_range_nan_or_text_are_dropped(values):
  nav = NavCamera(None, session="s")
  feed(nav, road(**{"road_limit_speed": 80, "cam_type": 1, "cam_limit_speed": 60, "cam_limit_speed_left_dist": 300, **values}), SEC)
  assert nav.step(SEC) == []
  assert nav.navigation(SEC)["source"] == "kovaNmirror"  # still caught: a road_limit with values


@pytest.mark.parametrize("limit", [5, 250, float("nan"), float("inf"), "80", True, None])
def test_a_road_limit_out_of_range_is_none(limit):
  nav = NavCamera(None, session="s")
  feed(nav, road(road_limit_speed=limit, cam_type=-1), SEC)
  nav.step(SEC)
  state = nav.navigation(SEC)
  assert state["roadLimitKph"] == 0 and "selectedRoadLimitKph" not in state


def test_a_section_out_of_range_is_dropped():
  nav = NavCamera(None, session="s")
  feed(nav, road(section_limit_speed=110, section_left_dist=60_000), SEC)
  assert nav.step(SEC) == [] and nav.app_section(SEC) == (None, SEC)


@pytest.mark.parametrize(("hold", "released"), [(60, 60), (None, 100), (1000, 300)])
def test_a_rear_camera_is_held_the_app_hold_after_it_else_100_m(hold, released):
  nav = NavCamera(None, session="s")
  values = {"cam_type": 75, "cam_limit_speed": 50, "cam_limit_speed_left_dist": 40}
  if hold is not None:
    values["cam_rear_hold_dist"] = hold
  feed(nav, road(**values), SEC)
  assert kinds(nav.step(SEC)) == [("rear_camera", "present", 40, 50)]
  nav.odo_m = 40.0 + released - 1
  assert kinds(nav.step(SEC + SEC // 10)) == [("rear_camera", "present", 0, 50)]
  nav.odo_m = 40.0 + released + 1
  assert [e["state"] for e in nav.step(SEC + 2 * SEC // 10)] == ["passed"]


@pytest.mark.parametrize("code", [86, 87, 88, 89])
def test_rear_cameras_86_to_89_from_nmirror_only(code):
  mirror = NavCamera(None, session="s")
  feed(mirror, road(cam_type=code, cam_limit_speed=50, cam_limit_speed_left_dist=200), SEC)
  assert kinds(mirror.step(SEC)) == [("rear_camera", "present", 200, 50)]
  tmap = NavCamera(None, session="s")
  assert tmap.receive(legacy(nSdiType=code, nSdiSpeedLimit=50, nSdiDist=200), PHONE, SEC, WIFI) == "accepted"
  assert tmap.step(SEC) == []  # as before for TMAP (kova_navi_udp.REAR_CAMERA_TYPES 75 / 76)


def test_a_rear_sample_takes_its_age_once_and_a_repeat_is_counted_on():
  nav = NavCamera(None, session="s")
  nav.update_speed(0, 20.0)
  values = {"cam_type": 75, "cam_limit_speed": 50, "cam_limit_speed_left_dist": 300, "cam_rear_hold_dist": 80,
            "cam_distance_id": 7, "cam_distance_age": 1.5}
  feed(nav, road(**values), SEC)
  assert kinds(nav.step(SEC)) == [("rear_camera", "present", 270, 50)]  # 300 - 1.5 s x 20 m/s
  nav.odo_m = 10.0
  feed(nav, road(**values), 2 * SEC)  # the same sample again (heartbeat): 10 m on, the age not taken again
  assert kinds(nav.step(2 * SEC)) == [("rear_camera", "present", 260, 50)]
  feed(nav, road(**{**values, "cam_distance_id": 8, "cam_limit_speed_left_dist": 250, "cam_distance_age": 0.5}), 3 * SEC)
  assert kinds(nav.step(3 * SEC)) == [("rear_camera", "present", 240, 50)]  # a new sample: 250 - 10 m - 0.5 s x 20 m/s
  nav.odo_m = 20.0
  feed(nav, road(**{**values, "cam_distance_id": 8, "cam_limit_speed_left_dist": 250, "cam_distance_age": 0.5}), 4 * SEC)
  assert kinds(nav.step(4 * SEC)) == [("rear_camera", "present", 230, 50)]  # the same sample 10 m on
  feed(nav, road(**{**values, "cam_distance_id": None, "cam_limit_speed_left_dist": 250, "cam_distance_age": 0.5}), 5 * SEC)
  assert kinds(nav.step(5 * SEC)) == [("rear_camera", "present", 240, 50)]  # no id: each packet a new sample, its age again


@pytest.mark.parametrize("change", [{"cam_rear_hold_dist": 0}, {"cam_rear_hold_dist": -5}, {"cam_distance_age": -1},
                                    {"cam_rear_hold_dist": "60"}, {"cam_limit_speed_left_dist": float("nan")},
                                    {"cam_distance_age": float("inf")}])
def test_an_invalid_rear_sample_is_dropped(change):
  nav = NavCamera(None, session="s")
  values = {"cam_type": 75, "cam_limit_speed": 50, "cam_limit_speed_left_dist": 300, "cam_rear_hold_dist": 80, "cam_distance_age": 1}
  feed(nav, road(**{**values, **change}), SEC)
  assert nav.step(SEC) == []


def test_the_traffic_signal_distance_is_recorded_and_counted_down():
  nav = NavCamera(None, session="s")
  feed(nav, json.dumps({"road_limit": {"road_limit_speed": 50}, "traffic_signal": {"distance": 120, "isRedLightOn": 1}}).encode(), SEC)
  nav.step(SEC)
  assert nav.navigation(SEC)["trafficSignalDistanceM"] == 120.0
  nav.odo_m = 20.0
  nav.step(2 * SEC)
  assert nav.navigation(2 * SEC)["trafficSignalDistanceM"] == 100.0


# ---- GPS, commands, echo
def test_request_gps_and_commands_are_ignored_and_echo_goes_to_the_caught_phone_only():
  nav = NavCamera(None, session="s")
  link = nm.NmirrorLink()
  link.sock = FakeSock()
  document = {"road_limit": {"road_limit_speed": 60}, "request_gps": 1, "cmd": "reboot", "echo_cmd": "ls", "echo": {"n": 1}}
  feed(nav, json.dumps(document).encode(), SEC)
  feed(nav, json.dumps({"road_limit": {}, "echo": 2, "request_gps": 1}).encode(), SEC, OTHER)
  link.tick(SEC, nav.nmirror, searching=False)
  assert link.sock.sent == [(b'{"n": 1}', (PHONE[0], nm.APP_PORT)), (nm.SDP_MESSAGE, (PHONE[0], nm.APP_PORT))]
  for now in range(SEC + SEC // 20, 3 * SEC + 1, SEC // 20):
    link.tick(now, nav.nmirror, searching=False)
  # each second SDP to the caught phone, nothing else (no location)
  assert link.sock.sent[2:] == [(nm.SDP_MESSAGE, (PHONE[0], nm.APP_PORT))] * 2


# ---- the v2 app while nMirror2 is followed: receiver_busy (1013), as for a second phone
def test_a_new_v2_connection_gets_receiver_busy_while_nmirror_is_followed():
  async def check():
    nav = NavCamera(None, session="s")
    feed(nav, road(road_limit_speed=60), SEC)
    app = create_app(nav.v2, lambda address: True, clock=lambda: SEC)
    async with TestClient(TestServer(app)) as client:
      control = await client.ws_connect("/api/navi/ws/v2/control/11.2.3.3740")
      await control.send_json(requirements())
      assert (await control.receive_json(timeout=2))["code"] == "receiver_busy"
      assert (await control.receive(timeout=2)).type == aiohttp.WSMsgType.CLOSE and control.close_code == 1013
  asyncio.run(check())


# ---- finding the app
def test_probe_targets_are_the_broadcast_gateway_and_completed_neighbours_once_each(tmp_path):
  route = tmp_path / "route"
  route.write_text("\n".join(["Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT",
                              "wlan0\t00000000\t012BA8C0\t0003\t0\t0\t600\t00000000\t0\t0\t0",
                              "wlan0\t002BA8C0\t00000000\t0001\t0\t0\t600\t00FFFFFF\t0\t0\t0",
                              "wwan0\t00000000\t0101A8C0\t0003\t0\t0\t700\t00000000\t0\t0\t0"]) + "\n")
  arp = tmp_path / "arp"
  rows = ["IP address       HW type     Flags       HW address            Mask     Device",
          "192.168.43.20    0x1         0x2         aa:bb:cc:dd:ee:01     *        wlan0",
          "192.168.43.21    0x1         0x0         00:00:00:00:00:00     *        wlan0",  # incomplete
          "192.168.43.1     0x1         0x2         aa:bb:cc:dd:ee:02     *        wlan0",  # the gateway again
          "10.20.0.5        0x1         0x2         aa:bb:cc:dd:ee:03     *        eth0",
          "8.8.8.8          0x1         0x2         aa:bb:cc:dd:ee:04     *        wlan0"]  # not on the subnet
  rows += [f"192.168.43.{30 + i}    0x1         0x2         aa:bb:cc:dd:ef:{i:02x}     *        wlan0" for i in range(20)]
  arp.write_text("\n".join(rows) + "\n")
  gateway_of, neighbour_of = nm.gateways(str(route)), nm.neighbours(str(arp))
  assert gateway_of == {"wlan0": "192.168.43.1", "wwan0": "192.168.1.1"}
  assert len(neighbour_of["wlan0"]) == nm.MAX_NEIGHBOURS and "192.168.43.21" not in neighbour_of["wlan0"]
  targets = nm.probe_targets([WLAN0], gateway_of, neighbour_of)
  assert targets[:3] == ["192.168.43.255", "192.168.43.1", "192.168.43.20"] and len(targets) == len(set(targets))
  assert all(ipaddress.IPv4Address(t) in WIFI for t in targets) and "8.8.8.8" not in targets and len(targets) == 2 + 14
  assert nm.gateways(str(tmp_path / "none")) == {} and nm.neighbours(str(tmp_path / "none")) == {}


def test_the_sweep_is_the_24_but_itself():
  targets = nm.sweep_targets([WLAN0])
  assert len(targets) == 253 and "192.168.43.100" not in targets and "192.168.43.0" not in targets and "192.168.43.255" not in targets
  wide = nm.sweep_targets([("br0", ipaddress.IPv4Interface("10.1.2.3/16"))])
  assert len(wide) == 253 and wide[0] == "10.1.2.1" and wide[-1] == "10.1.2.254"
  assert len(nm.sweep_targets([("wlan1", ipaddress.IPv4Interface("192.168.5.9/28"))])) == 13


def run_finder(finder, end_s, found=(WLAN0,), gateway_of=None, change=None):
  sent = []
  gateway_of = {"wlan0": "192.168.43.1"} if gateway_of is None else gateway_of
  for tick in range(int(end_s * 20)):
    now = tick * SEC // 20
    if change is not None and now >= change[0]:
      gateway_of = change[1]
    sent += [(now, ip) for ip in finder.targets(now, list(found), gateway_of, lambda: {"wlan0": ["192.168.43.20"]})]
  return sent


def test_finder_each_second_then_one_sweep_after_10_s_then_once_a_minute():
  sent = run_finder(nm.Finder(), 140)
  first = [(now, ip) for now, ip in sent if now < 10 * SEC]
  assert len(first) == 30 and {ip for _, ip in first} == {"192.168.43.255", "192.168.43.1", "192.168.43.20"}
  sweeps = [now for now, ip in sent if ip not in ("192.168.43.255", "192.168.43.1", "192.168.43.20")]
  assert len(sweeps) == 3 * 251  # three sweeps (10 s, 70 s, 130 s) of 253 hosts, .1 and .20 also probed each second
  starts = sorted({now for now in sweeps if not [t for t in sweeps if now - SEC < t < now]})
  assert starts == [10 * SEC, 70 * SEC, 130 * SEC]
  assert max(now for now in sweeps if now < 20 * SEC) - 10 * SEC <= 3 * SEC  # about 2.5 s of loops, not all at once
  assert max(sum(1 for t, _ in sent if t == now) for now, _ in sent) <= nm.SWEEP_PER_LOOP + 3


def test_finder_starts_counting_again_when_the_network_changes():
  sent = run_finder(nm.Finder(), 20, change=(5 * SEC, {"wlan0": "192.168.43.2"}))
  sweeps = [now for now, ip in sent if ip not in ("192.168.43.255", "192.168.43.1", "192.168.43.2", "192.168.43.20")]
  assert sweeps and min(sweeps) == 15 * SEC  # 10 s from the new gateway


def test_finder_reset_starts_again():
  finder = nm.Finder()
  run_finder(finder, 12)
  finder.reset()
  assert finder.targets(13 * SEC, [WLAN0], {"wlan0": "192.168.43.1"}, dict) == ["192.168.43.255", "192.168.43.1"]
  assert finder.start_ns == 13 * SEC and finder.queue == []


def test_no_interface_no_socket(monkeypatch):
  monkeypatch.setattr(nm, "interfaces", list)
  link = nm.NmirrorLink()
  link.refresh(0, searching=True)
  assert link.sock is None and link.receive() == [] and link.networks() == ()
  link.tick(0, nm.NmirrorApp(), searching=True)
  assert link.sent == 0
