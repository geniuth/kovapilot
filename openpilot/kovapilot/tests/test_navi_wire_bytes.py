"""Bytes the comma sends to the navigation app (TMAP) and to KovaLink stay as before the kova renames (kova_rename_1202).

janpoo 2026-12-02 2B and 3A: the modules, the class and the kovaNavigation.Source names became kova names, but the
app discovery and WebSocket v2 messages, the KovaLink navigation.source words and the logged kovaNavigation bytes
(Source numbers 1 and 2) must not change. The sha256 values were taken from 1ad25bb21 (before the renames) with the
same inputs (reports/rename_1202/wire_dump.py).

KOVA: 이름을 kova로 바꾼 뒤에도 TMAP 앱·KovaLink로 나가는 바이트와 기록 바이트가 바꾸기 전(1ad25bb21)과 같은지 본다.

kova_navlanefix_1203 (janpoo 2026-12-03 21:57) added the lane picture to kovaNavigation on purpose (laneAvailable @17 ..
laneVisible @21: three lists and an Int32, one data word and three pointers more), so every logged kovaNavigation is
32 bytes longer than at 1ad25bb21 and its sha256 changed; the fields it had read back the same (base 4104947c1 against
that change with these inputs, reports/navlanefix_1203/wire_probe.py). The logged bytes are pinned from then on (LOGGED).
Frames without a lane picture send KovaLink the same bytes as before (laneGuidance is left out).
KOVA: 차로 그림 칸을 더해 기록 바이트는 메시지마다 32바이트 길어졌다(있던 칸 값은 같음). KovaLink로 나가는 바이트는 그림이 없으면 그대로다.

kova_sectionavgimpl_1213 (janpoo 2026-12-13 11:13:19, decision 1 A) added the section zone average to kovaNavigation on
purpose (sectionAverage @23: one struct pointer more), so every logged kovaNavigation is another 8 bytes longer (40 bytes
longer than at 1ad25bb21) and its sha256 changed again; the fields it had read back the same (the KovaLink JSON read back
from these bytes keeps its pinned sha256, test_kovalink_navigation_bytes_unchanged). The logged bytes are pinned from then
on (LOGGED). Outside a section zone KovaLink gets the same bytes as before (sectionAverage is left out).
KOVA: janpoo 12/13 11:13:19 정할 것 1 A(kova_sectionavgimpl_1213) — 구간 평균 칸(포인터 하나)을 더해 기록 바이트는
메시지마다 8바이트 더 길어졌다(있던 칸 값은 같음). KovaLink로 가는 바이트는 구간 밖이면 그대로다.
"""
import hashlib
import json

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.kovapilot.gateway.navigation_status import navigation_fields
from openpilot.kovapilot.navigation.kova_navi_udp import advertisement
from openpilot.kovapilot.navigation.kova_navi_v2 import build_manifest, protocol_error
from openpilot.kovapilot.navigation.navcamd import NavCamera, navigation_message
from openpilot.kovapilot.tests.test_navcamd_v2 import App

SEC = 1_000_000_000
BEFORE = {  # sha256 at 1ad25bb21 (capnp_*: the logged bytes until kova_navlanefix_1203, now LOGGED)
  "tmap_adv_off": "fff67bddec6f53ce17628b4c3ecee0f5482a57029854c36d9c261bc66f65f8c3",
  "tmap_adv_on": "9305f1bd7d64c4eb364ac16e8377d21320986f82e9a926ab41595c3aecdd8135",
  "tmap_manifest": "78bc1d6ba8cc83577e2cadc995ae538fc7d7681dcbfe5e40c6e15ad795365de0",
  "tmap_protocol_error": "6521b6bb8670422b553faf2632a5d80ff092e9d44ec29eb4495ceffaaaf7dde3",
  "kovalink_v2": "7a1f769618de8705bea4843c37be21cd47439072985af0e9339278d17b0b559e",
  "kovalink_none": "512aeaa82e5ccfb117cb5b1c9e3d1f20bafa95faee500f1b87f58fdd9e34c2c5",
  "kovalink_legacy": "00904ea6dd706f9559063846e3a41ebe8e980836e71c4f0de08e2a29cb1ab0c4",
  "capnp_v2": "d4511fa86091caf0f80108985694b1051421be1aa6b045118d72197adccc55e2",
  "capnp_none": "2f22b23bf86702ba2a3a7fe1fb0427ac45718c9762ef68278a27eba7e2e1122a",
  "capnp_legacy": "5dfd7e24e46f0480810de50724ef00f882920578c2cc9b7471551fa0d64d2dce",
}
# logged kovaNavigation from kova_sectionavgimpl_1213 on: sha256, and the length at 1ad25bb21 (the same bytes at 4104947c1)
LOGGED = {
  "capnp_v2": "ffc0ff7fa553b22af804570fb8bc5c658da734dd2fc7f31d3a7e85d36954f052",
  "capnp_none": "4cdcfb8dc1710026103819c37db263fa287c88a0a31a7c57663f0b4f84948448",
  "capnp_legacy": "dea8aa4303a5e219cd5b027892911d3422df800d766a977632804f25bc48428a",
}
BEFORE_LENGTH = {"capnp_v2": 296, "capnp_none": 96, "capnp_legacy": 96}
LANE_PICTURE_BYTES = 32  # one data word (laneDistanceM) and three list pointers
SECTION_AVERAGE_BYTES = 8  # one struct pointer (sectionAverage @23)


def sha(data: bytes) -> str:
  return hashlib.sha256(data).hexdigest()


def reader(state):
  return messaging.log_from_bytes(navigation_message(state).to_bytes()).kovaNavigation


def capnp_bytes(state) -> bytes:
  message = navigation_message(state)
  message.logMonoTime = 0
  return message.to_bytes()


def guided_state():
  nav = NavCamera(None, session="s")
  app = App(nav)
  app.send("guidance_current", {"distance_m": 300, "turn_type": 12, "main_text": "좌회전", "road_name": "테헤란로"}, SEC)
  app.send("guidance_next", {"distance_m": 900, "turn_type": 101, "road_name": "강변북로"}, SEC)
  app.send("speed", {"road_limit_kph": 50}, SEC)
  app.send("route", {"remain_distance_m": 12_300, "remain_time_sec": 840}, SEC)
  app.send("navigation_status", {"guidance_active": True, "off_route": False}, SEC)
  nav.step(SEC)
  return nav.navigation(SEC)


def test_source_numbers_stay_1_and_2():
  assert dict(log.KovaNavigation.Source.schema.enumerants) == {"none": 0, "kovaNaviV2": 1, "kovaNaviLegacy": 2, "kovaNmirror": 3}


def test_tmap_app_bytes_unchanged():
  off = advertisement(version="0.10", onroad=False, ip="192.168.43.5", v_ego_kph=0, v_cruise_kph=0.0, cruise_speed_kph=0.0,
                      active=False, sdi_dist=0)
  on = advertisement(version="0.10", onroad=True, ip="10.0.0.2", v_ego_kph=57, v_cruise_kph=80.0, cruise_speed_kph=78.5,
                     active=True, sdi_dist=123)
  assert sha(off) == BEFORE["tmap_adv_off"]
  assert sha(on) == BEFORE["tmap_adv_on"]
  assert sha(json.dumps(build_manifest("abcdef0123456789")).encode()) == BEFORE["tmap_manifest"]
  assert sha(json.dumps(protocol_error("invalid_item", "bad value", "speed")).encode()) == BEFORE["tmap_protocol_error"]


def test_kovalink_navigation_bytes_unchanged():
  # aiohttp send_json uses json.dumps with its defaults, as here
  guided = guided_state()
  none_state = NavCamera(None, session="s").navigation(SEC)
  legacy_state = {"source": "kovaNaviLegacy", "lastReceivedMonoTime": SEC}
  assert sha(json.dumps(navigation_fields(reader(guided), SEC + 250_000_000)).encode()) == BEFORE["kovalink_v2"]
  assert sha(json.dumps(navigation_fields(reader(none_state), SEC)).encode()) == BEFORE["kovalink_none"]
  assert sha(json.dumps(navigation_fields(reader(legacy_state), 2 * SEC)).encode()) == BEFORE["kovalink_legacy"]


def test_logged_kova_navigation_bytes():
  # kova_limitsync_1203 adds kovaNavigation.selectedRoadLimitKph (@22 since kova_limitsync2_1203; the road limit navcamd
  # follows, here the app's 50): the bytes of everything else stay those pinned from kova_navlanefix_1203 on (LOGGED), and the
  # new field is the only addition
  guided = guided_state()
  assert guided.pop("selectedRoadLimitKph") == 50.0
  states = {"capnp_v2": guided, "capnp_none": NavCamera(None, session="s").navigation(SEC),
            "capnp_legacy": {"source": "kovaNaviLegacy", "lastReceivedMonoTime": SEC}}
  for name, state in states.items():
    data = capnp_bytes(state)
    assert sha(data) == LOGGED[name], name
    assert len(data) == BEFORE_LENGTH[name] + LANE_PICTURE_BYTES + SECTION_AVERAGE_BYTES, name
