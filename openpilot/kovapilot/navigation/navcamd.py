#!/usr/bin/env python3
"""Local navigation input: carrot-compatible app on Wi-Fi + stock navigation CAN.

The app (carrot modified TMAP) speaks WebSocket v2 on TCP 7714 (kova_navi_v2) or the legacy
UDP 7706 JSON (kova_navi_udp); both find the comma from the UDP 7705 advertisement and are
accepted only from the Wi-Fi subnet. When both report, v2 is followed. nMirror2 (UDP 3843,
kova_navi_nmirror) is the other external app: the first one caught is followed alone (AppChoice).

Publishes kovaCameraEvents for plannerd when plannerd consumes them this drive (openpilot
longitudinal and a speed camera, speed bump or road speed limit profile), and kovaNavigation
(turn-by-turn, road speed limit, remaining route, whether the car navigation reports road info)
on every drive.
"""
from dataclasses import dataclass
from functools import partial
import ipaddress
import secrets
import socket
import time

from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.bridges.camera_runtime import (CAMERA_BATCH_LIMIT, CAMERA_EVENT_SERVICE, CAMERA_KIND, ROAD_LIMIT_KIND,
                                                      LiveProfiles, ProvidedProfiles, read_profiles)
from openpilot.kovapilot.config.kova_params_cache import param_stamp
from openpilot.kovapilot.longitudinal.stock_plan import decel_targets  # KOVA kova_tesladecelimpl_1211: 감속 목표는 콤마 종방향 차 전부(테슬라 포함)
from openpilot.kovapilot.navigation.kova_navi_udp import (APP_TIMEOUT_NS, DISCOVERY_PORT, NAVI_PORT, MAX_PACKET_BYTES,
                                                         SDI_TIMEOUT_NS, KovaNaviApp, EventTracker, advertisement, lan_peer)
from openpilot.kovapilot.navigation.kova_navi_v2 import Snapshot, V2Receiver, received_within
from openpilot.kovapilot.navigation.kova_navi_v2_server import V2Server
# KOVA kova_nmirrorimpl_1215 (janpoo 12/15 13:13:31 '외부 앱은 먼저 잡히는 걸로하자'): nMirror2, always on (13:47:56 '설정 없이 항상').
from openpilot.kovapilot.navigation.kova_navi_nmirror import NmirrorApp, NmirrorLink
from openpilot.kovapilot.navigation.road_limit import RoadLimitTracker, valid_limit
from openpilot.kovapilot.navigation.vehicle_navi import HDA_INFO_4A3_ADDR, NAVI_HU_ADDR, SIGNAL_TIMEOUT_NS, VEHICLE_SOURCE, \
  VehicleCameraTracker, decode_hda_info_4a3, decode_navi_hu
# The stock navigation section zone (kova_stocksectfix_1208).
# KOVA kova_stocksectfix_1208 (janpoo 12/08 07:06:59·07:19:42): 순정 구간단속.
from openpilot.kovapilot.navigation.vehicle_navi import (ALT_NAVI_ADDRS, NAVI_POSITION_4B4_ADDR, NAVI_SEGMENT_4B9_ADDR,
                                                         SECTION_SOURCE, VehicleSectionTracker, decode_navi_position_4b4)
# The stock navigation events ahead for the NAV icon (kova_navfix_1210).
# KOVA kova_navfix_1210 (janpoo 12/10 13:11 '신호가 들어올 때마다 타이머 갱신', 13:25 A 120초, 13:30 '앱은 따로'): 순정 앞길 사건(NAV 표시만).
from openpilot.kovapilot.navigation.vehicle_navi import NAVI_PROFILE_ADDRS, STOCK_PROFILE_HOLD_NS, decode_navi_profile, navi_profile_event
# KOVA kova_sectionavgimpl_1213 (janpoo 12/13 10:05:12 '1. A 2.B 3. B 4.A 5.A 6.A 7.B'): the section zone average, stage 1 shown only.
from openpilot.kovapilot.navigation.section_average import SectionAverage


LOOP_S = 0.05
STEP_NS = 100_000_000
BROADCAST_INTERVAL_NS = 1_000_000_000  # carrot_man BROADCAST_INTERVAL
BROADCAST_REMOTE_INTERVAL_NS = 200_000_000  # carrot_man BROADCAST_REMOTE_INTERVAL
NETWORK_REFRESH_NS = 5_000_000_000
MAX_SPEED_GAP_NS = 250_000_000
MAX_DATAGRAMS_PER_LOOP = 32
NAVIGATION_SERVICE = "kovaNavigation"
NAVIGATION_INTERVAL_NS = 200_000_000
# KOVA kova_cpufix_1203 (배치 C, janpoo 12/03 08:13): core 7 at normal priority, under modeld (FIFO 54) there;
# the threads it starts (the v2 server) follow
NAVCAMD_CORE = 7
# A CAN-FD car's stock section zone frames on the camera warning's bus, and the app's section event ids (EventTracker kind-number).
# KOVA kova_stocksectfix_1208 (janpoo 12/08 07:06:59·07:19:42): CAN-FD 차는 같은 버스에서 구간 프레임도 읽음, 앱 구간 이벤트 id 는 section-번호.
SECTION_FRAME_ADDRS = frozenset((NAVI_POSITION_4B4_ADDR, NAVI_SEGMENT_4B9_ADDR, *ALT_NAVI_ADDRS))
APP_SECTION_PREFIX = "section-"
# KOVA kova_nmirrorimpl_1215: the external navigation apps AppChoice picks from (the carrot modified TMAP over v2 7714 or UDP 7706,
# nMirror2 over UDP 3843); another app joins this table. KOVA: 외부 앱 표 — 다음 앱(네이버 등)은 여기에 더함.
EXTERNAL_APPS = ("tmap", "nmirror")


class AppChoice:
  """KOVA kova_nmirrorimpl_1215 (janpoo 12/15 13:13:31): the first external app caught is followed alone. Until it is lost the others
  are not looked for, kept alive or read: their datagrams and v2 items are dropped unread, counted in dropped. Read in a loop: UDP
  7706, then UDP 3843, then v2 at the step. KOVA: 먼저 잡힌 외부 앱 하나, 나머지는 찾기·유지·읽기 0(버린 수만)."""

  def __init__(self, names=EXTERNAL_APPS):
    self.caught: str | None = None
    self.dropped = dict.fromkeys(names, 0)

  def claim(self, name: str) -> None:
    if self.caught is None:
      self.caught = name
      cloudlog.info("navcamd: external navigation app %s caught", name)

  def blocked(self, name: str) -> bool:
    return self.caught is not None and self.caught != name

  def release(self, name: str) -> None:
    if self.caught == name:
      self.caught = None
      cloudlog.info("navcamd: external navigation app %s lost, dropped %s", name, self.dropped)


@dataclass
class GatedV2Receiver(V2Receiver):
  """KOVA kova_nmirrorimpl_1215: while nMirror2 is followed (blocked), a new v2 control connection gets receiver_busy (1013) and the
  items are dropped unread (counted). KOVA: nMirror 를 따르는 동안 v2 새 연결은 1013, 받은 칸은 바로 버림."""
  blocked: bool = False
  dropped: int = 0

  def negotiate(self, owner, requirements: dict, app_version: str, peer: str) -> dict:
    if self.blocked:
      raise LookupError("another navigation app is followed")
    return super().negotiate(owner, requirements, app_version, peer)

  def item(self, socket, session_id: str, name: str, envelope, now_ns: int) -> None:
    if self.blocked:
      self.dropped += 1
      return
    super().item(socket, session_id, name, envelope, now_ns)


def vehicle_navi_signal(CP) -> tuple[int, int] | None:
  """(bus, address) carrot reads the stock navigation camera warning from."""
  if CP.brand != "hyundai":
    return None
  from opendbc.car.hyundai.values import HyundaiFlags
  if CP.flags & HyundaiFlags.CANFD:
    from opendbc.car.hyundai.hyundaicanfd import CanBus
    return CanBus(CP).ECAN, HDA_INFO_4A3_ADDR
  from opendbc.car import CanBusBase
  return CanBusBase(CP, None).offset, NAVI_HU_ADDR


def road_limit_choice(v2_live: bool, app_limit_kph: int, connected: bool, warning) -> float | None:
  """The road speed limit followed: the v2 app while it reports, else the stock navigation while no app is connected
  (carrot). The legacy UDP app carries no limit navcamd reads, so the stock one stays suppressed while it is connected."""
  if v2_live:
    return app_limit_kph or None
  if connected:
    return None
  return warning.limit_kph if warning is not None and warning.limit_kph > 0 else None


class NavCamera:
  def __init__(self, signal: tuple[int, int] | None, *, is_metric: bool = True, session: str | None = None,
               v2: V2Receiver | None = None, road_limit: bool = False, vehicle_cameras: bool = True):
    session = session or secrets.token_hex(6)
    # UDP 7706 and WebSocket v2 describe the same app; they share one tracker so a camera
    # keeps its event id when the app switches protocol.
    self.app = KovaNaviApp(EventTracker("kova_navi_app", session))
    self.v2 = v2 if v2 is not None else GatedV2Receiver()
    self.v2_live = False
    # KOVA kova_nmirrorimpl_1215: nMirror2 reports the same TMAP items into the same tracker; AppChoice picks one app.
    self.nmirror = NmirrorApp()
    self.nmirror_live = False
    self.choice = AppChoice()
    self.v2_speed_ns: int | None = None  # reception time of the last speed item observed
    self.v2_sdi_ns: int | None = None
    self.snapshot = Snapshot()
    self.guide_anchor: tuple[int, float] | None = None  # (reception ns, odo m) of the current guide point
    # (reception ns, odo m) of the traffic_signal and crossroad distances (kovaNavigation, recorded only)
    self.point_anchors: dict[str, tuple[int, float]] = {}
    self.vehicle = VehicleCameraTracker(VEHICLE_SOURCE, session)
    # The stock navigation section zone (CAN-FD 0x4B4 + 0x4A3) while the app reports no section (section_step).
    # KOVA kova_stocksectfix_1208 (janpoo 12/08 07:06:59·07:19:42): 앱이 구간을 안 보낼 때 순정 구간단속을 구간으로.
    self.section = VehicleSectionTracker(SECTION_SOURCE, session)
    self.navi_position: tuple[int, int] | None = None  # (mono ns, 0x4B4 POS_RANGE_AVG_SPEED) of the last 0x4B4
    self.segment_4b9_seen = False
    self.alt_navi_seen = False  # an 8-byte 0x4B5 / 0x4DE: GV80-style stock navigation, 0x4B4 is no zone average there
    # logMonoTime of the last stock navigation event ahead (0x4BE/0x4B8 on the camera warning's bus), for the NAV icon only.
    # KOVA kova_navfix_1210 (janpoo 12/10 13:11 '신호가 들어올 때마다 타이머 갱신', 13:25 A 120초, 13:30 '앱은 따로'): 마지막 순정 앞길 사건 시각
    self.profile_event_ns: int | None = None
    # Road limit events only while plannerd follows them (the road speed limit sync on; kova_limitlower_1208: off / on, the
    # old 2 moved to on; kova_paramstree_1208: the road speed limit profile setting is retired, the profile follows the
    # driving personality in plannerd).
    # KOVA: 도로 제한 사건은 동기화 켬일 때만(kova_limitlower_1208, 옛 2 → 켬; 프로필은 plannerd 가 주행 성향 칸으로).
    self.road_limit = RoadLimitTracker(session) if road_limit else None
    self.signal = signal
    # The stock warning becomes camera events only while plannerd follows them; it is read anyway for
    # kovaNavigation.vehicleNaviValid (the cluster NAV icon).
    self.vehicle_cameras = vehicle_cameras
    self.vehicle_valid = False
    self.is_metric = is_metric
    self.warning = None  # (mono ns, Warning)
    self.odo_m = 0.0
    self.last_speed: tuple[int, float] | None = None
    # KOVA kova_limitsync_1203: the road limit of the last step (road_limit_choice), on every drive: the road speed limit
    # profile below and the road speed limit sync in card (kovaNavigation.selectedRoadLimitKph) follow the same value
    self.road_limit_kph: float | None = None
    # KOVA kova_sectionavgimpl_1213: the section zone average on every drive, recorded in kovaNavigation only (no event, no control);
    # the set speed (carState.vCruiseCluster) bounds its target. KOVA: 구간 평균 — 주행마다 셈·기록만(이벤트·제어 0).
    self.section_average = SectionAverage()
    self.set_speed_kph: float | None = None

  def update_speed(self, now_ns: int, v_ego: float) -> None:
    if not 0.0 <= v_ego < 100.0:
      self.last_speed = None
      return
    if self.last_speed is not None:
      gap_ns = now_ns - self.last_speed[0]
      if gap_ns <= 0:
        return
      if gap_ns <= MAX_SPEED_GAP_NS:
        self.odo_m += (self.last_speed[1] + v_ego) * 0.5 * gap_ns / 1e9
    self.last_speed = now_ns, v_ego

  def handle_can(self, event) -> None:
    if self.signal is None:
      return
    bus, address = self.signal
    for frame in event.can:
      if frame.address == address and frame.src == bus:
        dat = bytes(frame.dat)
        warning = decode_navi_hu(dat) if address == NAVI_HU_ADDR else decode_hda_info_4a3(dat, self.is_metric)
        if warning is not None:
          self.warning = event.logMonoTime, warning
      # CAN-FD: the section zone frames on the same bus.
      # KOVA kova_stocksectfix_1208 (janpoo 12/08 07:06:59·07:19:42): CAN-FD 는 같은 버스 0x4B4·0x4B9·0x4B5·0x4DE 도 읽음.
      elif address == HDA_INFO_4A3_ADDR and frame.address in SECTION_FRAME_ADDRS and frame.src == bus:
        self._section_frame(frame.address, bytes(frame.dat), event.logMonoTime)
      # CAN-FD: the stock navigation events ahead on the same bus (8 bytes), each one restarting the NAV icon's 120 s.
      # KOVA kova_navfix_1210 (janpoo 12/10 13:11 '신호가 들어올 때마다 타이머 갱신', 13:25 A 120초, 13:30 '앱은 따로'): 0x4BE/0x4B8 사건마다 다시 셈
      elif address == HDA_INFO_4A3_ADDR and frame.address in NAVI_PROFILE_ADDRS and frame.src == bus:
        if navi_profile_event(decode_navi_profile(bytes(frame.dat))):
          self.profile_event_ns = event.logMonoTime

  def _section_frame(self, address: int, dat: bytes, mono_ns: int) -> None:
    if address == NAVI_POSITION_4B4_ADDR:
      average = decode_navi_position_4b4(dat)
      if average is not None:
        self.navi_position = mono_ns, average
    elif address == NAVI_SEGMENT_4B9_ADDR:
      self.segment_4b9_seen = True
    elif len(dat) == 8:
      self.alt_navi_seen = True

  def receive(self, data: bytes, address, now_ns: int, network) -> str:
    # KOVA kova_nmirrorimpl_1215: dropped unread while nMirror2 is followed (the app does not become connected).
    if self.choice.blocked("tmap"):
      self.choice.dropped["tmap"] += 1
      return "dropped"
    # While the v2 app reports, UDP 7706 cameras are not followed twice.
    result = self.app.receive(data, address, now_ns, self.odo_m, network, observe=not self.v2_live)
    if result == "accepted":
      self.choice.claim("tmap")
    return result

  def receive_nmirror(self, datagrams, now_ns: int, networks) -> None:
    """KOVA kova_nmirrorimpl_1215: this loop's UDP 3843 datagrams (NmirrorLink.receive; None: a socket error, lost at once)."""
    if datagrams is None:
      self._lose_nmirror()
      return
    v_ego = self.last_speed[1] if self.last_speed is not None else 0.0
    for data, address in datagrams:
      if self.choice.blocked("nmirror"):
        self.choice.dropped["nmirror"] += 1
      elif self.nmirror.receive(data, address, now_ns, self.odo_m, v_ego, networks, self.app.tracker) == "caught":
        if self.choice.caught is None:
          self.choice.claim("nmirror")
          self._block_v2(True)

  def _lose_nmirror(self) -> None:
    if self.choice.caught == "nmirror":
      self.choice.release("nmirror")
      self._block_v2(False)
    self.nmirror.lose()

  def _block_v2(self, blocked: bool) -> None:
    if isinstance(self.v2, GatedV2Receiver):
      with self.v2.lock:
        self.v2.blocked = blocked

  def step(self, now_ns: int) -> list[dict]:
    snapshot = self.snapshot = self.v2.snapshot(now_ns)
    received = snapshot.last_received_ns
    self.v2_live = snapshot.connected and received is not None and received_within(now_ns, received, APP_TIMEOUT_NS)
    # KOVA kova_nmirrorimpl_1215: v2 is read at the step, after UDP 3843; not followed while nMirror2 is.
    self.v2_live = self.v2_live and not self.choice.blocked("tmap")
    if self.v2_live:
      self.choice.claim("tmap")
    if self.v2_live and snapshot.speed_received_ns is not None and snapshot.speed_received_ns != self.v2_speed_ns:
      self.v2_speed_ns, self.v2_sdi_ns = snapshot.speed_received_ns, now_ns
      self.app.tracker.observe(snapshot.speed_items, now_ns, self.odo_m)
    if snapshot.current_received_ns is None:
      self.guide_anchor = None
    elif self.guide_anchor is None or self.guide_anchor[0] != snapshot.current_received_ns:
      self.guide_anchor = snapshot.current_received_ns, self.odo_m
    for name, received in (("signal", snapshot.signal_received_ns), ("crossroad", snapshot.crossroad_received_ns)):
      if received is None:
        self.point_anchors.pop(name, None)
      elif name not in self.point_anchors or self.point_anchors[name][0] != received:
        self.point_anchors[name] = received, self.odo_m

    legacy = self.app.connected(now_ns)
    # KOVA kova_nmirrorimpl_1215: a lost app is released at once (TMAP closed or 4 s quiet as before, nMirror2 4 s without a road_limit).
    if self.choice.caught == "tmap" and not (legacy or self.v2_live):
      self.choice.release("tmap")
    self.nmirror_live = self.nmirror.caught(now_ns)
    if not self.nmirror_live and self.nmirror.peer is not None:
      self._lose_nmirror()
    connected = legacy or self.v2_live or self.nmirror_live
    sdi_times = [t for t in (self.app.last_sdi_ns, self.v2_sdi_ns, self.nmirror.last_packet_ns) if t is not None]
    if not connected or not sdi_times or now_ns - max(sdi_times) > SDI_TIMEOUT_NS:
      self.app.tracker.lose_all()
    if not legacy:
      self.app.remote = None
    events = self.app.tracker.step(now_ns, self.odo_m)

    warning = self.warning[1] if self.warning is not None and 0 <= now_ns - self.warning[0] <= SIGNAL_TIMEOUT_NS else None
    # The car navigation reports road info: a road speed limit or a camera warning, within SIGNAL_TIMEOUT_NS.
    self.vehicle_valid = warning is not None and (warning.limit_kph > 0 or warning.camera)
    # Or a stock navigation event ahead within STOCK_PROFILE_HOLD_NS: the NAV icon only (the app's 4 s, 0x4A3's 1 s as they are).
    # KOVA kova_navfix_1210 (janpoo 12/10 13:11 '신호가 들어올 때마다 타이머 갱신', 13:25 A 120초, 13:30 '앱은 따로'): 순정 앞길 사건 120초 안이면 참
    self.vehicle_valid = self.vehicle_valid or (self.profile_event_ns is not None and
                                                0 <= now_ns - self.profile_event_ns <= STOCK_PROFILE_HOLD_NS)
    self.road_limit_kph = road_limit_choice(*self._app_limit(snapshot), connected, warning)
    section_limit = warning.limit_kph if warning is not None else None  # KOVA kova_sectionavgimpl_1213: 0x4A3, any profile
    if not self.vehicle_cameras:
      warning = None
    # carrot uses the stock warning only while no navigation app is connected.
    self.vehicle.update(warning, now_ns, self.odo_m, suppressed=connected)
    events += self.vehicle.step(now_ns, self.odo_m)
    # The stock section zone while the app reports no section; cameras, bumps and road limits stay as they are.
    # KOVA kova_stocksectfix_1208 (janpoo 12/08 07:06:59·07:19:42): 앱 구간이 없을 때만 순정 구간, 카메라·방지턱·도로 제한은 그대로.
    events += self.section_step(now_ns, events, warning)
    # KOVA kova_sectionavgimpl_1213: counted after the events, which it does not change. KOVA: 이벤트 뒤에 셈만(이벤트 손 0).
    self.section_average.update(now_ns, self.odo_m, self.zone_average(now_ns), section_limit, self.app_section(now_ns),
                                self.set_speed_kph)
    if self.road_limit is not None:
      road_limit = road_limit_choice(*self._app_limit(snapshot), connected, warning)
      ego_mps = self.last_speed[1] if self.last_speed is not None else 0.0
      self.road_limit.update(road_limit, now_ns, self.odo_m, ego_mps)
      # Appended last: when a batch is full, cameras keep their place.
      events += self.road_limit.step(now_ns, self.odo_m)
    return events[:CAMERA_BATCH_LIMIT]

  def _app_limit(self, snapshot) -> tuple[bool, int]:
    """KOVA kova_nmirrorimpl_1215: (an app reporting a road limit, its limit) for road_limit_choice — v2 or nMirror2, the same."""
    if self.nmirror_live:
      return True, self.nmirror.road_limit_kph
    return self.v2_live, snapshot.road_limit_kph

  def section_step(self, now_ns: int, events: list[dict], warning) -> list[dict]:
    """The stock section zone events of this step (kova_stocksectfix_1208). events: this step's app and stock camera events, an
    app section present there ends the stock zone; warning: this step's 0x4A3 (None: missing, stale or the stock source off)."""
    # KOVA kova_stocksectfix_1208 (janpoo 12/08 07:06:59·07:19:42): 그 걸음에 앱 구간(다가감)이 있으면 순정 구간 끝, 0x4B4 끊김·GV80 꼴은 안 씀.
    average = self.zone_average(now_ns)
    source = self.app.tracker.source
    app_section = any(event["source"] == source and event["state"] == "present" and event["eventId"].startswith(APP_SECTION_PREFIX)
                      for event in events)
    self.section.update(average, warning, now_ns, app_section=app_section, is_metric=self.is_metric)
    return self.section.step(now_ns)

  def zone_average(self, now_ns: int) -> int | None:
    """0x4B4 POS_RANGE_AVG_SPEED within SIGNAL_TIMEOUT_NS on a car where it is the zone average (not GV80-style), else None."""
    position = self.navi_position
    zone_average = self.segment_4b9_seen or not self.alt_navi_seen
    return position[1] if position is not None and zone_average and 0 <= now_ns - position[0] <= SIGNAL_TIMEOUT_NS else None

  def app_section(self, now_ns: int):
    """KOVA kova_sectionavgimpl_1213: (the app's section inside it or None, its report ns) while the app reports speed items (v2,
    else the legacy SDI within SDI_TIMEOUT_NS), else None. KOVA: 앱이 알려 주는 동안만 (구간 또는 없음, 받은 시각)."""
    if self.v2_live:
      received = self.snapshot.speed_received_ns
      return (self.snapshot.section, received) if received is not None else None
    if self.nmirror_live:  # KOVA kova_nmirrorimpl_1215: nMirror2's section of its last road_limit
      return self.nmirror.section, self.nmirror.last_packet_ns
    if self.app.connected(now_ns) and self.app.last_sdi_ns is not None and now_ns - self.app.last_sdi_ns <= SDI_TIMEOUT_NS:
      return self.app.section, self.app.last_sdi_ns
    return None

  def remote(self):
    """Where the 7705 advertisement goes: the app that is sending, else broadcast."""
    if self.app.remote is not None:
      return self.app.remote
    return (self.snapshot.peer, DISCOVERY_PORT) if self.v2_live and self.snapshot.peer else None

  def navigation(self, now_ns: int) -> dict:
    """kovaNavigation from the last step: the turn-by-turn guidance and route of the app."""
    snapshot = self.snapshot
    legacy = self.app.connected(now_ns)
    received = [t for t in (snapshot.last_received_ns, self.app.last_packet_ns, self.nmirror.last_packet_ns) if t is not None]
    nmirror = "kovaNmirror" if self.nmirror_live else "none"  # KOVA kova_nmirrorimpl_1215
    state = {"source": "kovaNaviV2" if self.v2_live else ("kovaNaviLegacy" if legacy else nmirror),
             "lastReceivedMonoTime": max(received) if received else 0}
    if self.vehicle_valid:
      state["vehicleNaviValid"] = True  # schema default false
    limit = valid_limit(self.road_limit_kph)
    if limit is not None:
      state["selectedRoadLimitKph"] = round(limit)  # schema default 0: none; a valid limit is 10-200 (road_limit.valid_limit)
    # KOVA kova_sectionavgimpl_1213: the section zone average while in a zone (schema default: not active). KOVA: 구간 안일 때만.
    section = self.section_average.record(now_ns, self.odo_m)
    if section is not None:
      state["sectionAverage"] = section
    # KOVA kova_limitexactimpl_1214 (janpoo 12/14 00:49:36 '3. 더함'): the speed the app reports now, recorded only (schema default -1: none)
    speed_kph = snapshot.app_speed_kph if self.v2_live else (self.app.speed_kph if legacy else None)
    if speed_kph is not None:
      state["appSpeedKph"] = speed_kph
    if self.nmirror_live:
      # KOVA kova_nmirrorimpl_1215: nMirror2 gives the road limit and the next traffic signal (counted down, recorded only), no guidance.
      state["roadLimitKph"] = self.nmirror.road_limit_kph
      signal = self.nmirror.signal
      if signal is not None and 0 <= now_ns - signal[1] <= APP_TIMEOUT_NS:
        state["trafficSignalDistanceM"] = max(0.0, signal[0] - (self.odo_m - signal[2]))
      return state
    if not self.v2_live:
      return state
    travelled = self.odo_m - self.guide_anchor[1] if self.guide_anchor is not None else 0.0
    current, following = snapshot.current, snapshot.next
    state.update(
      appVersion=snapshot.app_version, guidanceActive=snapshot.guidance_active, offRoute=snapshot.off_route,
      roadLimitKph=snapshot.road_limit_kph, routeValid=snapshot.route_valid,
      remainingDistanceM=snapshot.remaining_distance_m, remainingTimeS=snapshot.remaining_time_s,
      current=_guide(current, max(0.0, current.distance_m - travelled)),
      next=_guide(following, float(following.distance_m)),
    )
    if snapshot.lane_count:
      # lane_current within 2 s (kova_navi_v2.LANE_TIMEOUT_NS), 1 the leftmost lane
      state.update(laneValid=True, laneCount=snapshot.lane_count, currentLane=snapshot.current_lane)
      guide = snapshot.lane_guide
      if guide is not None:
        # the lane picture of the same value, laneCount values each, left to right (kova_navlanefix_1203); schema defaults
        # (empty lists, -1, false) when the app sent none or a picture that does not fit laneCount
        state.update(laneAvailable=list(guide.available), laneTurnInfo=list(guide.turn_info),
                     laneEtcInfo=list(guide.etc_info), laneDistanceM=guide.distance_m, laneVisible=guide.visible)
    # the next traffic signal and junction while the app shows them, counted down like the guide point; schema default -1
    for name, key, distance in (("signal", "trafficSignalDistanceM", snapshot.signal_distance_m),
                                ("crossroad", "crossroadDistanceM", snapshot.crossroad_distance_m)):
      anchor = self.point_anchors.get(name)
      if distance is not None and anchor is not None:
        state[key] = max(0.0, distance - (self.odo_m - anchor[1]))
    return state


def _guide(guide, distance_m: float) -> dict:
  if not guide.valid:
    return {"valid": False, "turnType": -1}
  return {"valid": True, "turnType": guide.turn_type, "distanceM": distance_m, "timeS": float(guide.time_s),
          "mainText": guide.main_text, "roadName": guide.road_name, "nearDirection": guide.near_direction,
          "farDirection": guide.far_direction}


def camera_message(events: list[dict]):
  message = messaging.new_message(CAMERA_EVENT_SERVICE, len(events), valid=True)
  for index, event in enumerate(events):
    message.kovaCameraEvents[index] = event
  return message


def navigation_message(state: dict):
  message = messaging.new_message(NAVIGATION_SERVICE, valid=True)
  message.kovaNavigation = state
  return message


def _udp_socket(address: str, port: int, *, broadcast: bool = False) -> socket.socket:
  from openpilot.kovapilot.gateway.wifi import WIFI_INTERFACE
  sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  try:
    if broadcast:
      sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    try:
      sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, WIFI_INTERFACE.encode() + b"\0")
    except (PermissionError, OSError):
      pass  # the peer filter still accepts only the Wi-Fi subnet
    sock.bind((address, port))
    sock.setblocking(False)
    return sock
  except OSError:
    sock.close()
    raise


class Network:
  """UDP 7706 receive and carrot-style advertisement on the Wi-Fi network only."""

  def __init__(self):
    self.interface: ipaddress.IPv4Interface | None = None
    self.receiver: socket.socket | None = None
    self.sender: socket.socket | None = None
    self.refreshed_ns = None
    self.advertised_ns = 0

  def close(self) -> None:
    for sock in (self.receiver, self.sender):
      if sock is not None:
        sock.close()
    self.receiver = self.sender = None

  def refresh(self, now_ns: int) -> None:
    if self.refreshed_ns is not None and now_ns - self.refreshed_ns < NETWORK_REFRESH_NS:
      return
    from openpilot.kovapilot.gateway.wifi import wifi_address
    self.refreshed_ns = now_ns
    interface = wifi_address()
    if interface != self.interface:
      self.close()
      self.interface = interface
    if self.interface is None or self.receiver is not None:
      return
    try:
      # carrot binds 0.0.0.0; the app may unicast or broadcast. lan_peer() accepts only Wi-Fi subnet peers.
      self.receiver = _udp_socket("0.0.0.0", NAVI_PORT)
      self.sender = _udp_socket(str(self.interface.ip), 0, broadcast=True)
    except OSError:
      cloudlog.exception("navcamd: cannot open UDP sockets")
      self.close()

  def receive(self) -> list[tuple[bytes, tuple[str, int]]]:
    datagrams = []
    if self.receiver is None:
      return datagrams
    for _ in range(MAX_DATAGRAMS_PER_LOOP):
      try:
        datagrams.append(self.receiver.recvfrom(MAX_PACKET_BYTES + 1))
      except BlockingIOError:
        break
      except OSError:
        self.close()
        break
    return datagrams

  def advertise(self, now_ns: int, remote, payload) -> None:
    if self.sender is None or self.interface is None:
      return
    interval = BROADCAST_REMOTE_INTERVAL_NS if remote is not None else BROADCAST_INTERVAL_NS
    if now_ns - self.advertised_ns < interval:
      return
    self.advertised_ns = now_ns
    target = remote[0] if remote is not None else str(self.interface.network.broadcast_address)
    try:
      self.sender.sendto(payload(str(self.interface.ip)), (target, DISCOVERY_PORT))
    except OSError:
      pass


def _advertisement(version: str, sm, nav: NavCamera, ip: str) -> bytes:
  state = sm["carState"]
  return advertisement(version=version, onroad=True, ip=ip, v_ego_kph=int(state.vEgoCluster * 3.6 + 0.5),
                       v_cruise_kph=float(state.vCruiseCluster), cruise_speed_kph=float(state.cruiseState.speed * 3.6),
                       active=bool(sm["selfdriveState"].active), sdi_dist=nav.app.tracker.nearest_distance(nav.odo_m))


def provide_inputs(nav: NavCamera, provided: dict[str, int]) -> int:
  """KOVA kova_settingsapply2_1203 (마): the inputs of the profiles navcamd provides, as a start with them makes them (the
  stock camera warnings with a speed camera or road speed limit profile, the road limit with its profile). Returns the
  profile that decides whether kovaCameraEvents is sent. kovaNavigation does not depend on them."""
  nav.vehicle_cameras = bool(provided.get(CAMERA_KIND) or provided.get(ROAD_LIMIT_KIND))
  if not provided.get(ROAD_LIMIT_KIND):
    nav.road_limit = None
  elif nav.road_limit is None:
    # a session of its own: plannerd takes it as a new source session (camera_input.CameraInputs); 1c757c5cd made it
    # with None, which no kovaCameraEvents message takes (capnp KjException at the first road limit event)
    nav.road_limit = RoadLimitTracker(secrets.token_hex(6))
  return max(provided.values(), default=0)


def main():
  set_core_affinity([NAVCAMD_CORE])
  from openpilot.kovapilot.gateway.wifi import WIFI_INTERFACE

  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  # this start: plannerd names the same CarParams file stamp with the profiles it runs (kova_settingsapply2_1203 (마))
  start = param_stamp(params, "CarParams")
  # plannerd reads camera events only with openpilot longitudinal and a speed camera or speed bump profile or the road speed
  # limit sync on (kova_limitlower_1208, the old 2; read_profiles gives the road limit kind not 0 then); the guidance
  # (kovaNavigation) is
  # published on every drive.
  # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B'): none on a car whose openpilot longitudinal runs the stock planner only (Tesla, stock_plan.py)
  # KOVA kova_teslalongimpl_1210: 테슬라 콤마 종방향은 프로필 0(우리 덧붙임 안 붙임)
  # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 08:15:59 '5. 현대 기아에서 현재 적용되는 모든 감속 목표를 적용해 주세요',
  # 08:28:36, 09:13:08 '2.A'): the deceleration target profiles on every car with openpilot longitudinal, Tesla too
  # (stock_plan.decel_targets).
  # KOVA: 감속 목표 프로필은 콤마 종방향 차 전부(테슬라도 앱의 카메라·구간·방지턱 사건을 보냄).
  profiles = read_profiles(params) if decel_targets(CP) else {}
  profile = max(profiles.values(), default=0)
  # KOVA kova_settingsapply_1203 B: a profile turned on while driving gets its inputs from then on. kova_settingsapply2_1203
  # (마) (janpoo 2026-12-03 23:53): one turned off keeps them until plannerd runs that kind no more (its point and the way
  # back up are finished, camera_runtime.profile_switches), then they stop
  live_profiles = LiveProfiles(params, profiles) if decel_targets(CP) else None
  provided = ProvidedProfiles(profiles, start) if live_profiles is not None else None

  # The stock navigation CAN gives camera warnings and the road limit, no speed bumps. It is read on every drive
  # for kovaNavigation.vehicleNaviValid and selectedRoadLimitKph; its camera events only with a speed camera or road speed
  # limit profile.
  vehicle_cameras = bool(profiles.get(CAMERA_KIND) or profiles.get(ROAD_LIMIT_KIND))
  nav = NavCamera(vehicle_navi_signal(CP), is_metric=params.get_bool("IsMetric"), road_limit=bool(profiles.get(ROAD_LIMIT_KIND)),
                  vehicle_cameras=vehicle_cameras)
  version = params.get("Version") or ""
  version = version.decode("utf-8", "replace") if isinstance(version, bytes) else str(version)
  sm = messaging.SubMaster(["carState", "selfdriveState"])
  can_sock = messaging.sub_sock("can") if nav.signal is not None else None
  pm = messaging.PubMaster([CAMERA_EVENT_SERVICE, NAVIGATION_SERVICE])
  network = Network()

  def accept_peer(address: str) -> bool:
    interface = network.interface
    return lan_peer(address, interface.network if interface is not None else None)

  server = V2Server(nav.v2, accept_peer, interface=WIFI_INTERFACE)
  server.start()
  link = NmirrorLink()  # KOVA kova_nmirrorimpl_1215: UDP 3843, read in this loop (no thread)
  next_step_ns = next_navigation_ns = 0
  cloudlog.info("navcamd: profiles %s, vehicle signal %s, vehicle cameras %s", profiles, nav.signal, vehicle_cameras)

  while True:
    sm.update(0)
    if sm.updated["carState"]:
      nav.update_speed(sm.logMonoTime["carState"], sm["carState"].vEgo)
      nav.set_speed_kph = float(sm["carState"].vCruiseCluster)  # KOVA kova_sectionavgimpl_1213: 구간 목표 위 묶음
    if can_sock is not None:
      for event in messaging.drain_sock(can_sock):
        nav.handle_can(event)
    now_ns = time.monotonic_ns()
    if live_profiles is not None and (changed := live_profiles.poll(now_ns)) is not None:
      profile = provide_inputs(nav, provided.saved_changed(changed))
      cloudlog.info("navcamd: profiles %s while driving", changed)
    network.refresh(now_ns)
    for data, address in network.receive():
      nav.receive(data, address, now_ns, network.interface.network if network.interface is not None else None)
    # KOVA kova_nmirrorimpl_1215: UDP 3843 after 7706 and before the step (v2); looked for only while no app is caught.
    link.refresh(now_ns, searching=nav.choice.caught is None)
    nav.receive_nmirror(link.receive(), now_ns, link.networks())
    if now_ns >= next_step_ns:
      next_step_ns = now_ns + STEP_NS
      if provided is not None and (running := provided.poll(now_ns)) is not None:
        profile = provide_inputs(nav, running)
        cloudlog.info("navcamd: inputs %s, plannerd runs a profile turned off no more", running)
      events = nav.step(now_ns)
      if events and profile:
        pm.send(CAMERA_EVENT_SERVICE, camera_message(events))
      if now_ns >= next_navigation_ns:
        next_navigation_ns = now_ns + NAVIGATION_INTERVAL_NS
        pm.send(NAVIGATION_SERVICE, navigation_message(nav.navigation(now_ns)))
    if not nav.choice.blocked("tmap"):  # KOVA kova_nmirrorimpl_1215: no 7705 while nMirror2 is followed
      network.advertise(now_ns, nav.remote(), partial(_advertisement, version, sm, nav))
    link.tick(now_ns, nav.nmirror, searching=nav.choice.caught is None)
    time.sleep(LOOP_S)


if __name__ == "__main__":
  main()
