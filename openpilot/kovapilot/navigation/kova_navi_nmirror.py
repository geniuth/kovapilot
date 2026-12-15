# protocol reference: geniuth/openpilot_id4 feature/nmirror-bridge 5497d4dd97e0 (MIT)
"""nMirror2 input: the TMAP road speed limit, cameras, section zones and speed bumps nMirror2 sends from the phone over UDP.

The comma looks for the app with SDP_MESSAGE to UDP 2899 and the app sends one JSON object per datagram (up to 4096 bytes) to
UDP 3843: road_limit {road_limit_speed, is_highway, cam_type (TMAP SDI code), cam_limit_speed, cam_limit_speed_left_dist,
section_limit_speed, section_left_dist; v2 rear cameras: cam_rear_hold_dist, cam_distance_id, cam_distance_age},
traffic_signal {distance, ...}, echo, request_gps, cmd / echo_cmd. No turn guidance, remaining route or lanes come.

A private peer on a wlan*/br* subnet (kova_navi_udp.lan_peer) is caught by a road_limit that is a non-empty object, and lost
after APP_TIMEOUT_NS without one (an empty {} alone does not keep it) or on a socket error. Only the caught phone is read, sent
SDP every second and answered its echo; cmd / echo_cmd and request_gps are ignored (no GPS is sent). One socket on
0.0.0.0:3843 receives and sends, inside the navcamd loop (no thread). Values out of range are dropped field by field.

KOVA kova_nmirrorimpl_1215 (janpoo 12/15 13:13:31 '외부 앱은 먼저 잡히는 걸로', 13:39:22 '데이터가 있다면 쓰고 없으면 못쓰는',
13:47:56 '최소의 탐색으로 바로 … 설정 없이 항상', 13:52:12 '같은 네트워크에 존재'): nMirror2 받기 — 설정 없이 늘 켬. 아무 앱도 안
잡혔을 때만 찾음: 1초마다 방송·게이트웨이·이웃 표, 같은 망에서 10초 못 찾으면 /24 한 번(고리마다 몇 곳씩), 그 뒤 1분에 한 번만.
"""
from dataclasses import dataclass, field, replace
import ipaddress
import json
import math
import socket
import struct

from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.navigation.kova_navi_udp import (APP_TIMEOUT_NS, BUMP_TYPE, CAMERA_TYPES, MAX_DISTANCE_M, MAX_LIMIT_KPH,
                                                         MIN_LIMIT_KPH, REAR_CAMERA_TYPES, SDI_DEFAULTS, SECTION_REPORT_MAX_M,
                                                         SECTION_TYPE, AppSection, EventTracker, app_section, lan_peer,
                                                         select_items)

NMIRROR_PORT = 3843  # app -> comma: JSON; the comma sends from it too
APP_PORT = 2899  # comma -> app: SDP and echo
SDP_MESSAGE = b"EON:ROAD_LIMIT_SERVICE:v2"
MAX_PACKET_BYTES = 4096
MAX_DATAGRAMS_PER_LOOP = 32
INTERFACE_PREFIXES = ("wlan", "br")
PROBE_NS = 1_000_000_000  # broadcast, gateway and neighbours, each second while nothing is caught
KEEPALIVE_NS = 1_000_000_000  # SDP to the caught phone
SWEEP_AFTER_NS = 10_000_000_000  # one /24 sweep after 10 s without a catch on the same network
SWEEP_AGAIN_NS = 60_000_000_000  # then at most once a minute
SWEEP_PER_LOOP = 5  # 253 hosts over about 2.5 s of 0.05 s navcamd loops
MAX_NEIGHBOURS = 16  # completed /proc/net/arp entries per interface
REFRESH_NS = 5_000_000_000  # interfaces while an app is caught (navcamd.NETWORK_REFRESH_NS)
# The rear cameras nMirror2 reports besides TMAP's 75 / 76 (geniuth mini_hud_model.js); only from nMirror2. TMAP's stay as they are.
NMIRROR_REAR_TYPES = frozenset((86, 87, 88, 89))
REAR_TYPE = 75  # how select_items takes them: a rear camera
SDI_TYPES = CAMERA_TYPES | REAR_CAMERA_TYPES | NMIRROR_REAR_TYPES | {SECTION_TYPE, BUMP_TYPE}
MAX_HOLD_M = 300.0
NOT_MOTORWAY = 8  # roadcate carrot keeps without a motorway report (kova_navi_v2.DEFAULT_ROAD_CATEGORY): bumps count
SECTION_BLOCK = 2  # carrot_serv: inside a section zone
ATF_COM = 0x2  # /proc/net/arp completed entry
RTF_GATEWAY = 0x2


def _number(value) -> float | None:
  """A finite JSON number; None for text, a boolean, NaN or inf."""
  if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
    return None
  return float(value)


def _within(value, low: float, high: float) -> int:
  """The integer part of a number low..high, else 0 (none)."""
  number = _number(value)
  return int(number) if number is not None and low <= number <= high else 0


def _sdi_type(value) -> int:
  number = _number(value)
  return int(number) if number is not None and number.is_integer() and int(number) in SDI_TYPES else -1


def _document(data) -> dict | None:
  if not isinstance(data, (bytes, bytearray)) or not 0 < len(data) <= MAX_PACKET_BYTES:
    return None
  try:
    document = json.loads(bytes(data).decode("utf-8"))
  except (UnicodeDecodeError, ValueError, RecursionError):
    return None
  return document if isinstance(document, dict) else None


@dataclass
class NmirrorApp:
  """The nMirror2 phone navcamd follows: its address, freshness and last values."""
  peer: str | None = None
  last_packet_ns: int | None = None  # the last road_limit that is a non-empty object from peer
  road_limit_kph: int = 0  # 0: none or unknown
  section: AppSection | None = None  # inside a section zone (kova_navi_udp.app_section), for the zone average
  road_category: int = NOT_MOTORWAY
  signal: tuple[int, int, float] | None = None  # traffic_signal.distance m, its reception ns and odo m (recorded only)
  sample: tuple | None = None  # the v2 rear camera sample: (key, start odo m, last odo m)
  outbox: list[bytes] = field(default_factory=list)  # echo answers to peer
  dropped: int = 0  # datagrams from another address while one is caught

  def caught(self, now_ns: int) -> bool:
    return self.peer is not None and self.last_packet_ns is not None and 0 <= now_ns - self.last_packet_ns <= APP_TIMEOUT_NS

  def lose(self) -> None:
    self.peer = self.last_packet_ns = self.section = self.signal = self.sample = None
    self.road_limit_kph, self.road_category = 0, NOT_MOTORWAY
    self.outbox.clear()

  def receive(self, data: bytes, address: tuple[str, int], now_ns: int, odo_m: float, v_ego: float, networks,
              tracker: EventTracker) -> str:
    """One 3843 datagram; "caught" when it carries a non-empty road_limit from the followed (or a new) phone."""
    if not any(lan_peer(address[0], network) for network in networks):
      return "rejected_address"
    if self.peer is not None and address[0] != self.peer:
      self.dropped += 1  # geniuth would follow the newest sender; the first one stays
      return "other_peer"
    document = _document(data)
    if document is None:
      return "rejected_packet"
    road = document.get("road_limit")
    result = "empty"
    if isinstance(road, dict) and road:
      self.peer, self.last_packet_ns, result = address[0], now_ns, "caught"
      tracker.observe(self._items(road, odo_m, v_ego), now_ns, odo_m)
      signal = document.get("traffic_signal")
      metres = _within(signal.get("distance"), 0, MAX_DISTANCE_M) if isinstance(signal, dict) else 0
      self.signal = (metres, now_ns, odo_m) if metres else None
    if self.peer == address[0] and "echo" in document:
      answer = json.dumps(document["echo"]).encode()
      if len(answer) <= MAX_PACKET_BYTES:
        self.outbox.append(answer)
    return result

  def _items(self, road: dict, odo_m: float, v_ego: float) -> list:
    """road_limit as carrot SDI fields (geniuth carrot_serv.update_nmirror) through select_items, the TMAP rules."""
    self.road_limit_kph = _within(road.get("road_limit_speed"), MIN_LIMIT_KPH, MAX_LIMIT_KPH)
    highway = road.get("is_highway")
    if isinstance(highway, (bool, int)) and highway in (0, 1):
      self.road_category = 0 if highway else NOT_MOTORWAY  # roadcate 0: a motorway, bumps are ignored there
    sdi_type = _sdi_type(road.get("cam_type"))
    hold = None
    if sdi_type in REAR_CAMERA_TYPES | NMIRROR_REAR_TYPES and road.get("cam_rear_hold_dist") is not None:
      distance, hold = self._rear_distance(road, sdi_type, odo_m, v_ego)
    else:
      self.sample = None
      distance = _within(road.get("cam_limit_speed_left_dist"), 0, MAX_DISTANCE_M)
    code = REAR_TYPE if sdi_type in NMIRROR_REAR_TYPES else sdi_type
    section_kph = _within(road.get("section_limit_speed"), MIN_LIMIT_KPH, MAX_LIMIT_KPH)
    section_m = _within(road.get("section_left_dist"), 0, SECTION_REPORT_MAX_M)
    values = dict(SDI_DEFAULTS, roadcate=self.road_category)
    camera = code >= 0 and distance > 0
    if section_kph and section_m:
      values.update(nSdiType=SECTION_TYPE, nSdiSpeedLimit=section_kph, nSdiDist=section_m, nSdiBlockType=SECTION_BLOCK,
                    nSdiBlockDist=section_m)
      if camera:
        values.update(nSdiPlusType=code, nSdiPlusDist=distance)
    elif camera:
      values.update(nSdiType=code, nSdiSpeedLimit=_within(road.get("cam_limit_speed"), MIN_LIMIT_KPH, MAX_LIMIT_KPH),
                    nSdiDist=distance)
    self.section = app_section(values)
    return [replace(item, hold_m=hold) if item.kind == "rear_camera" and hold is not None else item
            for item in select_items(values)]

  def _rear_distance(self, road: dict, sdi_type: int, odo_m: float, v_ego: float) -> tuple[int, float | None]:
    """A v2 rear camera (geniuth _nmirror_rear_camera_distance, npilot d11d78cb): (m to it now, 0 when passed or invalid; its hold
    m up to MAX_HOLD_M). A sample repeated as a heartbeat (same id, type, distance and hold) keeps its start and is counted by
    wheel distance; a new one starts its age x the speed back. NaN, inf, text, hold <= 0 or a negative age drop the camera."""
    distance, hold = _number(road.get("cam_limit_speed_left_dist")), _number(road.get("cam_rear_hold_dist"))
    age = _number(road.get("cam_distance_age") or 0)
    if distance is None or hold is None or age is None or hold <= 0 or age < 0:
      self.sample = None
      return 0, None
    hold = min(hold, MAX_HOLD_M)
    sample_id = road.get("cam_distance_id")
    sample_id = sample_id if isinstance(sample_id, (int, str)) and not isinstance(sample_id, bool) else None
    key = (sample_id, sdi_type, distance, hold)
    if self.sample is None or sample_id is None or self.sample[0] != key or odo_m < self.sample[2]:
      self.sample = (key, odo_m - age * max(v_ego, 0.0), odo_m)
    else:
      self.sample = (key, self.sample[1], odo_m)
    current = distance - max(odo_m - self.sample[1], 0.0)
    return (math.ceil(current) if 0 < current <= MAX_DISTANCE_M else 0), hold


def interfaces(prefixes=INTERFACE_PREFIXES) -> list[tuple[str, ipaddress.IPv4Interface]]:
  """(name, address) of each wlan* / br* interface that is up with a private IPv4 address (gateway.wifi.wifi_address)."""
  from openpilot.kovapilot.gateway.wifi import wifi_address
  try:
    names = [name for _, name in socket.if_nameindex() if name.startswith(prefixes)]
  except OSError:
    return []
  return [(name, interface) for name in names if (interface := wifi_address(name)) is not None]


def _table(path: str) -> list[list[str]]:
  try:
    with open(path) as table:
      return [line.split() for line in table.readlines()[1:]]
  except OSError:
    return []


def gateways(path: str = "/proc/net/route") -> dict[str, str]:
  """The default gateway of each interface (a phone hotspot: the phone)."""
  found = {}
  for row in _table(path):
    try:
      if len(row) >= 4 and row[1] == "00000000" and int(row[3], 16) & RTF_GATEWAY:
        found.setdefault(row[0], socket.inet_ntoa(struct.pack("<L", int(row[2], 16))))
    except (ValueError, struct.error):
      continue
  return found


def neighbours(path: str = "/proc/net/arp") -> dict[str, list[str]]:
  """Completed neighbour entries of each interface, at most MAX_NEIGHBOURS."""
  found: dict[str, list[str]] = {}
  for row in _table(path):
    try:
      if len(row) >= 6 and int(row[2], 16) & ATF_COM and len(found.setdefault(row[5], [])) < MAX_NEIGHBOURS:
        found[row[5]].append(row[0])
    except ValueError:
      continue
  return found


def probe_targets(found, gateway_of: dict[str, str], neighbour_of: dict[str, list[str]]) -> list[str]:
  """Each second: the subnet broadcast, the default gateway and the completed neighbours of each interface, once each."""
  targets = []
  for name, interface in found:
    network = interface.network
    if network.prefixlen <= 30:
      targets.append(str(network.broadcast_address))
    for ip in (gateway_of.get(name), *neighbour_of.get(name, ())):
      if ip and ip != str(interface.ip) and lan_peer(ip, network):
        targets.append(ip)
  return list(dict.fromkeys(targets))


def sweep_targets(found) -> list[str]:
  """Every host of each interface's /24 (its own subnet when that is smaller) but itself: 253 on a /24 (geniuth discovery_targets)."""
  targets = []
  for _, interface in found:
    network = interface.network if interface.network.prefixlen >= 24 else ipaddress.ip_network(f"{interface.ip}/24", strict=False)
    targets += [str(host) for host in network.hosts() if host != interface.ip and lan_peer(str(host), interface.network)]
  return list(dict.fromkeys(targets))


@dataclass
class Finder:
  """Where SDP goes while no app is caught: probe_targets each second; after SWEEP_AFTER_NS on the same network (interface
  addresses and gateways) one sweep, SWEEP_PER_LOOP hosts a loop, then at most one each SWEEP_AGAIN_NS."""
  network: tuple = ()
  start_ns: int | None = None
  probe_ns: int | None = None
  sweep_ns: int | None = None
  queue: list[str] = field(default_factory=list)

  def reset(self) -> None:
    self.start_ns = self.probe_ns = self.sweep_ns = None
    self.queue = []

  def targets(self, now_ns: int, found, gateway_of: dict[str, str], neighbour_of) -> list[str]:
    network = tuple((name, str(interface), gateway_of.get(name)) for name, interface in found)
    if network != self.network or self.start_ns is None:
      self.reset()
      self.network, self.start_ns = network, now_ns
    targets = []
    if self.probe_ns is None or now_ns - self.probe_ns >= PROBE_NS:
      self.probe_ns = now_ns
      targets = probe_targets(found, gateway_of, neighbour_of())
    wait_from, wait = (self.start_ns, SWEEP_AFTER_NS) if self.sweep_ns is None else (self.sweep_ns, SWEEP_AGAIN_NS)
    if not self.queue and now_ns - wait_from >= wait:
      self.sweep_ns, self.queue = now_ns, sweep_targets(found)
    targets += self.queue[:SWEEP_PER_LOOP]
    del self.queue[:SWEEP_PER_LOOP]
    return list(dict.fromkeys(targets))


def _socket() -> socket.socket:
  sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  try:
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)  # the subnet broadcast probe
    sock.bind(("0.0.0.0", NMIRROR_PORT))
    sock.setblocking(False)
    return sock
  except OSError:
    sock.close()
    raise


class NmirrorLink:
  """UDP 3843 of navcamd: open while a wlan* / br* interface has a private address, closed on a socket error (opened again at the
  next refresh). sent counts the datagrams sent."""

  def __init__(self):
    self.sock: socket.socket | None = None
    self.found: list[tuple[str, ipaddress.IPv4Interface]] = []
    self.gateway_of: dict[str, str] = {}
    self.refreshed_ns: int | None = None
    self.finder = Finder()
    self.keepalive_ns: int | None = None
    self.logged = False
    self.sent = 0

  def networks(self) -> tuple[ipaddress.IPv4Network, ...]:
    return tuple(interface.network for _, interface in self.found)

  def refresh(self, now_ns: int, searching: bool) -> None:
    if self.refreshed_ns is not None and 0 <= now_ns - self.refreshed_ns < (PROBE_NS if searching else REFRESH_NS):
      return
    self.refreshed_ns = now_ns
    self.found, self.gateway_of = interfaces(), gateways()
    if self.found and self.sock is None:
      try:
        self.sock = _socket()
      except OSError:
        if not self.logged:
          cloudlog.exception("navcamd: cannot open nMirror2 UDP 3843")
          self.logged = True

  def close(self) -> None:
    if self.sock is not None:
      self.sock.close()
    self.sock = None

  def receive(self) -> list[tuple[bytes, tuple[str, int]]] | None:
    """This loop's datagrams; None on a socket error (the socket is closed)."""
    datagrams = []
    if self.sock is None:
      return datagrams
    for _ in range(MAX_DATAGRAMS_PER_LOOP):
      try:
        data, address = self.sock.recvfrom(MAX_PACKET_BYTES + 1)
      except BlockingIOError:
        break
      except OSError:
        self.close()
        return None
      if len(data) <= MAX_PACKET_BYTES:
        datagrams.append((data, address))
    return datagrams

  def send(self, data: bytes, ip: str) -> None:
    if self.sock is None:
      return
    try:
      self.sock.sendto(data, (ip, APP_PORT))
      self.sent += 1
    except OSError:
      pass

  def tick(self, now_ns: int, app: NmirrorApp, searching: bool) -> None:
    """The caught phone: its echo answers and SDP each second. Else, while no app is caught (searching), the finder's targets."""
    if app.peer is not None:
      self.finder.reset()
      for answer in app.outbox:
        self.send(answer, app.peer)
      if self.keepalive_ns is None or now_ns - self.keepalive_ns >= KEEPALIVE_NS:
        self.keepalive_ns = now_ns
        self.send(SDP_MESSAGE, app.peer)
    else:
      self.keepalive_ns = None
      if searching and self.sock is not None:
        for ip in self.finder.targets(now_ns, self.found, self.gateway_of, neighbours):
          self.send(SDP_MESSAGE, ip)
      else:
        self.finder.reset()
    app.outbox.clear()
