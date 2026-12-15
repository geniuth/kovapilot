"""kova_nmirrorimpl_1215: the external navigation apps through navcamd — the first one caught is followed alone, the other is not
looked for, kept alive or read until it is lost; nothing caught: every way looks (7705 as before + nMirror2's own).

janpoo 12/15 12:58:31 '하나의 경로에서 받기 시작되면 … 각각의 길로 대상을 찾거나 광고를 하면 성능 리소스만 잡아먹는', 13:13:31 '외부 앱은 먼저
잡히는 걸로하자', 13:47:56 '최소의 탐색으로 바로', 13:52:12 '같은 네트워크에 존재하긴해'.
KOVA: 먼저 잡힌 외부 앱 하나만 — 나머지 찾기·알림·유지·읽기 0, 끊기면 곧바로 모두 다시 찾음. 한 고리 읽는 차례 7706 → 3843 → v2(걸음).
"""
import ipaddress
import json
from types import SimpleNamespace

import pytest

from openpilot.kovapilot.navigation import kova_navi_nmirror as nm
from openpilot.kovapilot.navigation import navcamd
from openpilot.kovapilot.navigation.navcamd import NAVIGATION_SERVICE, NavCamera
from openpilot.kovapilot.tests.test_kova_navi_v2 import requirements
from openpilot.kovapilot.tests.test_navcamd_profile_off import _car_params, _Pm, _Sm
from openpilot.kovapilot.tests.test_navcamd_v2 import App, legacy, present

SEC = 1_000_000_000
WIFI = ipaddress.IPv4Network("192.168.43.0/24")
INTERFACE = ipaddress.IPv4Interface("192.168.43.100/24")
PHONE = ("192.168.43.20", 40001)
TMAP_PHONE = ("192.168.43.30", 50000)
PROBES = {"192.168.43.255", "192.168.43.1", "192.168.43.20"}  # broadcast, gateway, the neighbour


def road(**values):
  return json.dumps({"active": 1, "road_limit": values}).encode()


CAMERA = road(road_limit_speed=80, cam_type=1, cam_limit_speed=60, cam_limit_speed_left_dist=300)


# ---- NavCamera: who is followed
def test_nmirror_first_drops_7706_and_refuses_and_drops_v2():
  nav = NavCamera(None, session="s")
  idle = App(nav)  # a v2 app already connected, quiet: TMAP not caught
  nav.receive_nmirror([(CAMERA, PHONE)], SEC, (WIFI,))
  assert nav.choice.caught == "nmirror"
  assert nav.receive(legacy(nSdiType=1, nSdiSpeedLimit=30, nSdiDist=500), TMAP_PHONE, SEC + 1, WIFI) == "dropped"
  assert not nav.app.connected(SEC + 1) and nav.choice.dropped["tmap"] == 1
  idle.send("speed", {"road_limit_kph": 30, "sdi": {"type": 1, "distance_m": 500, "speed_limit_kph": 30}}, SEC + 2)
  assert nav.v2.dropped == 1
  with pytest.raises(LookupError):
    App(nav)  # a new v2 control connection: receiver_busy (1013, kova_navi_v2_server)
  events = nav.step(SEC + 3)
  state = nav.navigation(SEC + 3)
  assert present(events) == [("present", 300, 60)] and state["source"] == "kovaNmirror" and state["selectedRoadLimitKph"] == 80


def test_tmap_first_drops_3843():
  for first in ("7706", "v2"):
    nav = NavCamera(None, session="s")
    if first == "7706":
      assert nav.receive(legacy(nSdiType=1, nSdiSpeedLimit=60, nSdiDist=400), TMAP_PHONE, SEC, WIFI) == "accepted"
    else:
      App(nav).send("speed", {"road_limit_kph": 50, "sdi": {"type": 1, "distance_m": 400, "speed_limit_kph": 60}}, SEC)
      nav.step(SEC)
    assert nav.choice.caught == "tmap"
    nav.receive_nmirror([(road(road_limit_speed=100, cam_type=1, cam_limit_speed=30, cam_limit_speed_left_dist=200), PHONE)],
                        SEC + 1, (WIFI,))
    assert nav.choice.dropped["nmirror"] == 1 and nav.nmirror.peer is None
    assert present(nav.step(SEC + 2)) == [("present", 400, 60)]
    assert nav.navigation(SEC + 2)["source"] == ("kovaNaviLegacy" if first == "7706" else "kovaNaviV2")


def test_the_other_app_takes_over_once_the_first_is_lost():
  nav = NavCamera(None, session="s")
  assert nav.receive(legacy(), TMAP_PHONE, SEC, WIFI) == "accepted"
  nav.step(5 * SEC + SEC // 10)  # 4 s quiet: TMAP lost as before
  assert nav.choice.caught is None
  nav.receive_nmirror([(CAMERA, PHONE)], 5 * SEC + SEC // 5, (WIFI,))
  assert nav.choice.caught == "nmirror"
  nav.step(10 * SEC)  # 4 s without a road_limit: nMirror2 lost, v2 open again
  assert nav.choice.caught is None and not nav.v2.blocked
  app = App(nav)
  app.send("speed", {"road_limit_kph": 50}, 10 * SEC)
  nav.step(10 * SEC + SEC // 10)
  assert nav.choice.caught == "tmap" and nav.navigation(10 * SEC + SEC // 10)["source"] == "kovaNaviV2"


def test_7706_and_3843_in_the_same_loop_7706_is_read_first():
  nav = NavCamera(None, session="s")
  assert nav.receive(legacy(), TMAP_PHONE, SEC, WIFI) == "accepted"
  nav.receive_nmirror([(CAMERA, PHONE)], SEC, (WIFI,))
  assert nav.choice.caught == "tmap" and nav.choice.dropped["nmirror"] == 1


def test_3843_before_v2_of_the_same_loop_nmirror_is_followed():
  nav = NavCamera(None, session="s")
  App(nav).send("speed", {"road_limit_kph": 50}, SEC)  # recorded by the server thread, read at the step
  nav.receive_nmirror([(CAMERA, PHONE)], SEC, (WIFI,))
  nav.step(SEC)
  assert nav.choice.caught == "nmirror" and not nav.v2_live and nav.navigation(SEC)["source"] == "kovaNmirror"


# ---- navcamd main on a scripted clock: what each way sends
class _Stop(Exception):
  pass


class FakeUdp:
  """A non-blocking UDP socket: scripted datagrams (ns, data, address) in, what is sent (ns, data, address) out."""

  def __init__(self, clock, inbox=()):
    self.clock, self.inbox, self.sent = clock, sorted(inbox, key=lambda row: row[0]), []

  def recvfrom(self, size):
    if self.inbox and self.inbox[0][0] <= self.clock["now"]:
      return self.inbox.pop(0)[1:]
    raise BlockingIOError

  def sendto(self, data, address):
    self.sent.append((self.clock["now"], data, address))

  def close(self):
    pass


def run_main(monkeypatch, folder, end_s, *, nmirror=(), udp7706=(), v2=None):
  """navcamd.main for end_s s: Wi-Fi wlan0 192.168.43.100/24 (gateway .1, neighbour .20), fake 7705 / 7706 / 3843 sockets and
  v2(receiver, now_ns) called after each loop as the server thread. Returns the sockets, the NavCamera and the messages sent."""
  folder.mkdir(exist_ok=True)
  clock = {"now": 0}
  car_params_path = folder / "CarParams"
  _car_params(car_params_path, brand="hyundai", openpilotLongitudinalControl=False)
  link_sock, sender, receiver = FakeUdp(clock, nmirror), FakeUdp(clock), FakeUdp(clock, udp7706)
  network = navcamd.Network()
  network.interface, network.receiver, network.sender = INTERFACE, receiver, sender
  network.refresh = lambda now: None
  made = {}

  class Params:
    def get(self, key, block=False):
      return {"CarParams": car_params_path.read_bytes(), "Version": b"test"}.get(key)

    def get_bool(self, key):
      return key == "IsMetric"

    def get_param_path(self, key=""):
      return str(folder / key)

  def nav_camera(*args, **kwargs):
    made["nav"] = NavCamera(*args, **kwargs)
    return made["nav"]

  def sleep(seconds):
    if v2 is not None:
      v2(made["nav"].v2, clock["now"])
    clock["now"] += int(seconds * 1e9)
    if clock["now"] > end_s * SEC:
      raise _Stop

  pm = _Pm(clock)
  monkeypatch.setattr(navcamd, "set_core_affinity", lambda cores: None)
  monkeypatch.setattr(navcamd, "Params", Params)
  monkeypatch.setattr(navcamd, "vehicle_navi_signal", lambda CP: None)
  monkeypatch.setattr(navcamd, "V2Server", lambda *args, **kwargs: SimpleNamespace(start=lambda: None))
  monkeypatch.setattr(navcamd, "Network", lambda: network)
  monkeypatch.setattr(navcamd, "NavCamera", nav_camera)
  monkeypatch.setattr(navcamd.messaging, "SubMaster", lambda services: _Sm(clock))
  monkeypatch.setattr(navcamd.messaging, "PubMaster", lambda services: pm)
  monkeypatch.setattr(navcamd.time, "monotonic_ns", lambda: clock["now"])
  monkeypatch.setattr(navcamd.time, "sleep", sleep)
  monkeypatch.setattr(nm, "_socket", lambda: link_sock)
  monkeypatch.setattr(nm, "interfaces", lambda: [("wlan0", INTERFACE)])
  monkeypatch.setattr(nm, "gateways", lambda: {"wlan0": "192.168.43.1"})
  monkeypatch.setattr(nm, "neighbours", lambda: {"wlan0": ["192.168.43.20"]})
  with pytest.raises(_Stop):
    navcamd.main()
  sources = [(now, state["source"]) for now, service, state in pm.sent if service == NAVIGATION_SERVICE]
  return SimpleNamespace(link=link_sock, adv=sender, nav=made["nav"], sources=sources)


def _sdp(run, start_s, end_s):
  return [(now, address[0]) for now, data, address in run.link.sent if start_s * SEC <= now < end_s * SEC and data == nm.SDP_MESSAGE]


def test_main_nothing_caught_probes_each_second_sweeps_after_10_s_then_once_a_minute(monkeypatch, tmp_path):
  run = run_main(monkeypatch, tmp_path / "none", 75.0)
  first = _sdp(run, 0, 10)
  assert len(first) == 30 and {ip for _, ip in first} == PROBES  # 3 a second, no sweep yet
  sweep = [(now, ip) for now, ip in _sdp(run, 10, 75) if ip not in PROBES]
  assert len(sweep) == 2 * 251 and min(now for now, _ in sweep) == 10 * SEC  # 253 hosts, .1 / .20 already probed
  assert [now for now, _ in sweep if now >= 20 * SEC][0] == 70 * SEC and max(now for now, _ in sweep if now < 20 * SEC) <= 13 * SEC
  assert all(port == nm.APP_PORT for _, _, (_, port) in run.link.sent)
  assert 74 <= len(run.adv.sent) <= 76  # the 7705 broadcast each second as before
  assert {address for _, _, address in run.adv.sent} == {("192.168.43.255", navcamd.DISCOVERY_PORT)}
  assert {source for _, source in run.sources} == {"none"}


def test_main_nmirror_first_then_lost_then_tmap(monkeypatch, tmp_path):
  nmirror = [(int(t * SEC), CAMERA, PHONE) for t in (1.0, 2.0, 3.0, 4.0, 5.0)]
  udp7706 = [(int(3.5 * SEC), legacy(nSdiType=1, nSdiSpeedLimit=30, nSdiDist=500), TMAP_PHONE),
             (int(10.0 * SEC), legacy(), TMAP_PHONE), (int(11.0 * SEC), legacy(), TMAP_PHONE)]
  refused = []

  def v2(receiver, now):
    if now == 2 * SEC:
      with pytest.raises(LookupError):
        receiver.negotiate("phone", requirements(), "11.2.3.3740", "192.168.43.40")
      refused.append(now)

  # nMirror2 caught at 1 s, quiet after 5 s: lost at 9.1 s; the TMAP app at 10 s
  run = run_main(monkeypatch, tmp_path / "first", 12.0, nmirror=nmirror, udp7706=udp7706, v2=v2)
  assert refused == [2 * SEC] and run.nav.choice.dropped["tmap"] == 1  # the 7706 packet at 3.5 s
  assert not [now for now, _, _ in run.adv.sent if SEC < now <= 9 * SEC]  # no 7705 while nMirror2 is followed
  caught = _sdp(run, 1, 9)
  assert caught and {ip for _, ip in caught} == {PHONE[0]} and len(caught) == 8  # SDP each second to the phone only
  assert [now for now, _, _ in run.adv.sent if 9 * SEC < now < 10 * SEC]  # lost: 7705 again
  assert {ip for _, ip in _sdp(run, 9.05, 10)} == PROBES  # and nMirror2 looked for again
  assert not _sdp(run, 10.05, 12)  # the TMAP app caught at 10 s: no nMirror2 SDP
  sources = dict(run.sources)
  assert {sources[now] for now in sources if 1.1 * SEC <= now <= 9 * SEC} == {"kovaNmirror"}
  assert {sources[now] for now in sources if 10.1 * SEC <= now <= 12 * SEC} == {"kovaNaviLegacy"}


def test_main_tmap_first_reads_no_3843(monkeypatch, tmp_path):
  udp7706 = [(int(t * SEC), legacy(), TMAP_PHONE) for t in (0.5, 1.5, 2.5, 3.5)]
  nmirror = [(int(t * SEC), CAMERA, PHONE) for t in (1.0, 2.0, 3.0)]
  run = run_main(monkeypatch, tmp_path / "tmap", 4.0, nmirror=nmirror, udp7706=udp7706)
  assert run.nav.choice.dropped["nmirror"] == 3 and run.nav.nmirror.peer is None
  assert not _sdp(run, 0.55, 4)  # nothing looked for nor kept alive
  assert {source for now, source in run.sources if now >= 0.6 * SEC} == {"kovaNaviLegacy"}
