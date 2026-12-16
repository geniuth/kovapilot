from collections import deque
from contextlib import suppress
import json
from math import isfinite
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from openpilot.kovapilot.bridges.camera_shadow import CameraShadow
from openpilot.kovapilot.config.kova_params import (KovaParamsError, KovaParamsStore, ParamsKovaParamsBackend, ROAD_LIMIT_SYNC_KEY,
                                                   SPEED_BUMP_PROFILE_KEY)
from openpilot.kovapilot.config.kova_params_cache import file_stamp, saved_stamp
from openpilot.kovapilot.config.personality_weights import road_limit_profile
from openpilot.kovapilot.longitudinal.road_limit_sync import ON as ROAD_LIMIT_SYNC_ON
from openpilot.kovapilot.navigation.camera_input import CameraInput, MAX_CAMERA_AGE_NS
from openpilot.kovapilot.navigation.camera_profile import CAMERA_PROFILE_KEY, PROFILE_ACCEL_MPS2, PROFILE_JERK_MPS3


CAMERA_EVENT_SERVICE = "kovaCameraEvents"
CAMERA_BATCH_LIMIT = 16
MAX_TRACKED_CAMERAS = 256
MAX_MOTION_SAMPLE_GAP_NS = 250_000_000
# kovaCameraEvents carries speed cameras, speed bumps and the road speed limit; each kind has its own
# profile and its own CameraRuntime in plannerd.
CAMERA_KIND, BUMP_KIND, ROAD_LIMIT_KIND = "camera", "bump", "road_limit"
# KOVA kova_paramstree_1208 (janpoo 12/08 13:01:07, 13:33:17 3-2 A, 3-3 A): the setting each kind follows. The road limit kind has
# no profile setting any more (navigation.road_speed_limit_profile retired): it is on while the road speed limit sync is on
# (kova_limitlower_1208: off / on = lower only, the old 2 moved to on) and runs the profile of the driving personality
# (personality_weights.ROAD_LIMIT_PROFILE).
# KOVA: 도로 제한은 프로필 설정 없이 동기화 켬일 때 켜지고(kova_limitlower_1208, 옛 2 → 켬), 프로필은 주행 성향 칸을 따름.
PROFILE_KEYS = {CAMERA_KIND: CAMERA_PROFILE_KEY, BUMP_KIND: SPEED_BUMP_PROFILE_KEY, ROAD_LIMIT_KIND: ROAD_LIMIT_SYNC_KEY}
ROAD_LIMIT_SOURCE = "road_limit"  # navigation/road_limit.py
# KOVA kova_camdecelfix_1207 (janpoo 12/07 23:49:35 '1. A'): plannerd's speed cameras reach their limit at least this far before the
# camera whatever the profile (CameraRuntime min_finish_m; road limits and speed bumps keep 0).
# KOVA: 과속 카메라는 프로필과 상관없이 늦어도 카메라 100 m 앞에서 제한 속도(도로 제한·방지턱은 0 그대로).
CAMERA_MIN_FINISH_M = 100.0
# KOVA camera ramp (geniu 2026-12-16, after the 12/16 drive: the profile's early finish cut the speed in a short stretch):
# plannerd's speed cameras start slowing down this far before the camera whatever the profile and spread it evenly down to
# CAMERA_MIN_FINISH_M (camera_shadow.Approach.start_max_m); the profile still sets the way back up. Estimated distances (stock
# navigation), sections, road limits and speed bumps as before.
# KOVA: 과속 카메라는 프로필 상관없이 600 m 부터 100 m 앞까지 고르게 천천히 줄임(통과 뒤 복귀는 프로필대로).
CAMERA_APPROACH_START_M = 600.0
BUMP_EVENT_PREFIX = "bump-"  # kova_navi_udp.EventTracker ids are kind-number
# KOVA kova_limitexactimpl_1214 (janpoo 12/14 00:42:45 '휠 속도 말고 계기판 속도에 맞추면 되겠어', 00:49:36 '2. 같이 바꿔'): plannerd gives the speed
# camera (section) and bump runtimes the set speed's wheel / cluster ratio (cluster_ratio, cluster_speed.set_speed_ratio; None: as
# before). An event's target is its limit x the ratio of its first report with one (a ratio moving every frame would start its
# approach again); once the car is within REMEASURE_MPS of that target the ratio is taken again, once, and that event's cap is
# trimmed by new / first when that is lower - never raised, its approach goes on.
# KOVA: 목표 = 제한 × 설정 속도 비율(이벤트마다 처음 받을 때 얼림) · 목표 2 km/h 안에 들면 한 번 다시 재 낮을 때만 그 상한을 줄임(올림 0·다시 시작 0).
REMEASURE_MPS = 2.0 / 3.6


def read_profile(params, key: str) -> int:
  try:
    value = KovaParamsStore(ParamsKovaParamsBackend(params)).values().get(key, 0)
  except (KovaParamsError, RuntimeError, OSError):
    return 0
  return value if type(value) is int and 0 <= value <= 3 else 0


def read_camera_profile(params) -> int:
  return read_profile(params, CAMERA_PROFILE_KEY)


def read_profiles(params, personality=None) -> dict[str, int]:
  """Profile of every kovaCameraEvents kind, 0 when off or unreadable. KOVA kova_paramstree_1208: the road limit kind runs the
  profile of the driving personality (None or unknown: standard) while the road speed limit sync is on (kova_limitlower_1208:
  the old 2), else 0.
  KOVA: 도로 제한 = 동기화 켬일 때 주행 성향 칸의 프로필, 아니면 0."""
  profiles = {kind: read_profile(params, key) for kind, key in PROFILE_KEYS.items() if kind != ROAD_LIMIT_KIND}
  on = read_profile(params, PROFILE_KEYS[ROAD_LIMIT_KIND]) == ROAD_LIMIT_SYNC_ON
  profiles[ROAD_LIMIT_KIND] = road_limit_profile(personality) if on else 0
  return profiles


def road_limit_switch(pending: dict[str, int], running: dict[str, int], saved: dict[str, int], personality) -> dict[str, int]:
  """KOVA kova_paramstree_1208 (janpoo 12/08 13:01:07, 13:33:17): plannerd's pending profile changes with the road limit kind
  of this frame: the driving personality's profile while the saved settings turn the road limit on (saved[ROAD_LIMIT_KIND]
  not 0: the sync on), else 0. A new level while driving waits as a new saved profile does (profile_switches: until the road
  limit point slowing the car now and its way back up are finished). The personality comes from selfdriveState, no Params.
  KOVA: 주행 중 칸을 바꾸면 저장 프로필 바꿈과 같은 길(지금 줄이던 구간이 끝난 뒤) — 매 프레임 Params 읽기 0."""
  wanted = road_limit_profile(personality) if saved.get(ROAD_LIMIT_KIND) else 0
  pending = {kind: value for kind, value in pending.items() if kind != ROAD_LIMIT_KIND}
  if wanted != running.get(ROAD_LIMIT_KIND, 0):
    pending[ROAD_LIMIT_KIND] = wanted
  return pending


# KOVA kova_settingsapply_1203 B (janpoo 2026-12-03 21:50 "주행 중에 바로 바꿔도 되는 건 그렇게 해"): the profiles are read again
# while driving, until then once at the plannerd / navcamd start
PROFILE_POLL_NS = 1_000_000_000


class LiveProfiles:
  """The profiles read again while driving: every PROFILE_POLL_NS one stat of the saved KovaParams file, and read_profiles
  only when it changed."""

  def __init__(self, params, profiles: dict[str, int], poll_ns: int = PROFILE_POLL_NS):
    self.params = params
    self.profiles = dict(profiles)
    self.poll_ns = poll_ns
    self.next_ns = 0
    self.stamp = saved_stamp(params)
    self.reads = 0

  def poll(self, now_ns: int) -> dict[str, int] | None:
    """The profiles when they changed since the last ones returned (or read at the start), None otherwise."""
    if now_ns < self.next_ns:
      return None
    self.next_ns = now_ns + self.poll_ns
    stamp = saved_stamp(self.params)
    if stamp is not None and stamp == self.stamp:
      return None
    self.stamp = stamp
    self.reads += 1
    profiles = read_profiles(self.params)
    if profiles == self.profiles:
      return None
    self.profiles = profiles
    return dict(profiles)


def profile_switches(pending: dict[str, int], caps: dict[str, float | None]) -> dict[str, int]:
  """The pending profile changes to apply now: the kinds whose runtime does not limit the speed this frame. A camera, bump
  or road limit point slowing the car now (and its way back up) keeps the old profile until it is finished."""
  return {kind: profile for kind, profile in pending.items() if caps.get(kind) is None}


# KOVA kova_settingsapply2_1203 (마) (janpoo 2026-12-03 23:53 "그렇게해"): navcamd stops the inputs of a profile turned off while
# driving once plannerd runs that kind no more. plannerd writes the profiles it runs (at its start and after each switch)
# with the stamp of this start's CarParams file, so navcamd never follows the file a plannerd of the last start left.
PLANNERD_PROFILES_POLL_NS = 100_000_000  # navcamd's step, only while a profile turned off waits for plannerd


def plannerd_profiles_path() -> Path:
  from openpilot.common.hardware.hw import Paths
  return Path(Paths.shm_path()) / f"kova-plannerd-profiles{os.getenv('OPENPILOT_PREFIX', '')}.json"


def publish_plannerd_profiles(profiles: dict[str, int], start: tuple[int, int, int], path: Path | None = None) -> None:
  """plannerd: the profiles its speed runtimes run now. When they cannot be written the last file goes too, so navcamd
  keeps its inputs rather than follow an old one."""
  path = plannerd_profiles_path() if path is None else path
  try:
    with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as stream:
      temporary = Path(stream.name)
      try:
        json.dump({"start": list(start), "profiles": dict(profiles)}, stream)
        stream.flush()
        temporary.replace(path)
      finally:
        temporary.unlink(missing_ok=True)
  except OSError:
    with suppress(OSError):
      path.unlink(missing_ok=True)
    raise


def read_plannerd_profiles(start: tuple[int, int, int] | None, path: Path | None = None) -> dict[str, int] | None:
  """The profiles this start's plannerd runs, None when unknown (no file, unreadable, or written at another start)."""
  if start is None:
    return None
  path = plannerd_profiles_path() if path is None else path
  try:
    data = json.loads(path.read_text(encoding="utf-8"))
  except (OSError, ValueError):
    return None
  if not isinstance(data, dict) or data.get("start") != list(start) or not isinstance(data.get("profiles"), dict):
    return None
  return {kind: value for kind, value in data["profiles"].items() if kind in PROFILE_KEYS and type(value) is int}


class ProvidedProfiles:
  """navcamd: the profiles it gives inputs for while driving (kova_settingsapply2_1203 (마)). A profile turned on gets them at
  once (plannerd takes it once that kind does not limit the speed, 1c757c5cd). One turned off keeps them while plannerd still
  runs it: a point slowing the car now, and its way back up (profile_switches), keeps its inputs until it is finished, then
  they stop. While one waits: one stat of plannerd's file every poll_ns, a read only when it changed. Without the file of
  this start's plannerd the inputs stay until the next start, as before."""

  def __init__(self, profiles: dict[str, int], start: tuple[int, int, int] | None, poll_ns: int = PLANNERD_PROFILES_POLL_NS,
               path: Path | None = None):
    self.saved = dict(profiles)
    self.provided = dict(profiles)
    self.start = start
    self.poll_ns = poll_ns
    self.path = path
    self.next_ns = 0
    self.stamp: tuple[int, int, int] | None = None
    self.reads = 0

  def waiting(self) -> list[str]:
    """The kinds turned off whose inputs wait for plannerd."""
    return [kind for kind, value in self.provided.items() if value and not self.saved.get(kind, 0)]

  def saved_changed(self, saved: dict[str, int]) -> dict[str, int]:
    """New saved profiles (LiveProfiles.poll): the profiles to give inputs for now."""
    self.saved = dict(saved)
    for kind, value in saved.items():
      if value:
        self.provided[kind] = value
    self.stamp = None  # plannerd's file is read at the next poll, also when it did not change
    return dict(self.provided)

  def poll(self, now_ns: int) -> dict[str, int] | None:
    """The profiles to give inputs for when plannerd runs a waiting one no more, None otherwise."""
    if now_ns < self.next_ns:
      return None
    waiting = self.waiting()
    if not waiting:
      return None
    self.next_ns = now_ns + self.poll_ns
    path = plannerd_profiles_path() if self.path is None else self.path
    stamp = file_stamp(path)
    if stamp is None or stamp == self.stamp:
      return None
    self.stamp = stamp
    self.reads += 1
    running = read_plannerd_profiles(self.start, path)
    if running is None:
      return None
    stopped = [kind for kind in waiting if running.get(kind) == 0]
    if not stopped:
      return None
    for kind in stopped:
      self.provided[kind] = 0
    return dict(self.provided)


def camera_event_kind(source: str, event_id: str) -> str:
  if source == ROAD_LIMIT_SOURCE:
    return ROAD_LIMIT_KIND
  return BUMP_KIND if event_id.startswith(BUMP_EVENT_PREFIX) else CAMERA_KIND


def camera_cruise_speed(sm, cruise_max_kph: float, cruise_unset_kph: float, kph_to_mps: float) -> float | None:
  if not sm.all_checks(["carState", "carControl", "controlsState", "modelV2", "selfdriveState"]):
    return None
  state = sm["carState"]
  control = sm["carControl"]
  cancel = any(button.pressed and button.type == "cancel" for button in state.buttonEvents)
  set_speed = state.vCruise
  controls = sm["controlsState"]
  if (not state.canValid or not control.longActive or not sm["selfdriveState"].enabled or control.cruiseControl.override
      or state.gasPressed or state.brakePressed or cancel or controls.forceDecel or controls.longControlState == "off"
      or not isfinite(set_speed) or not 0 < set_speed < cruise_unset_kph):
    return None
  return min(set_speed, cruise_max_kph) * kph_to_mps


class CameraRuntime:
  def __init__(self, profile: int, *, decel_limit_mps2: float = PROFILE_ACCEL_MPS2, jerk_limit_mps3: float = PROFILE_JERK_MPS3,
               response_time_s: float = 0.0, estimated_distance_sources: dict[str, float] | None = None, kind: str | None = None,
               min_finish_m: float = 0.0, max_decel_mps2: float | None = None, approach_start_m: float | None = None):
    self.profile = profile
    # None follows every event (offline tools); plannerd gives each kind its own runtime.
    self.kind = kind
    # KOVA kova_camdecelfix_1207: min_finish_m / max_decel_mps2 go to every approach (CameraShadow, 0 / None: as before).
    self.policy = CameraShadow(profile, decel_limit_mps2=decel_limit_mps2, jerk_limit_mps3=jerk_limit_mps3,
                               response_time_s=response_time_s, estimated_distance_sources=estimated_distance_sources,
                               min_finish_m=min_finish_m, max_decel_mps2=max_decel_mps2, approach_start_m=approach_start_m)
    self.saturated = False
    self.motion: deque[tuple[int, float, float]] = deque()
    # Deceleration the selected approach was planned with (None: no approach cap).
    self.cap_decel_mps2: float | None = None
    # KOVA kova_limitsync2_1203: the selected cap is a recovery ramp back to the set speed (camera_shadow.Recovery)
    self.cap_recovery = False
    # KOVA kova_limitshow_1215: the final target of the selected approach or hold cap (wheel m/s with the cap's trim; None: none or a
    # recovery ramp) - the comma screen number only, the cap as before. KOVA: 고른 상한의 최종 목표(콤마 화면 숫자만, 상한 그대로).
    self.cap_target_mps: float | None = None
    # KOVA kova_limitexactimpl_1214: the set speed's ratio of this frame and, per event id, [first ratio, trim (None: not taken
    # again yet), session]
    self.cluster_ratio: float | None = None
    self.event_ratios: dict[str, list] = {}

  def invalidate(self) -> None:
    self.policy = CameraShadow(self.profile, decel_limit_mps2=self.policy.decel_limit_mps2, jerk_limit_mps3=self.policy.jerk_limit_mps3,
                               response_time_s=self.policy.response_time_s,
                               estimated_distance_sources=self.policy.estimated_distance_sources,
                               min_finish_m=self.policy.min_finish_m, max_decel_mps2=self.policy.max_decel_mps2,
                               approach_start_m=self.policy.approach_start_m)
    self.motion.clear()
    self.cap_decel_mps2 = None
    self.cap_recovery = False
    self.event_ratios.clear()

  def _record_motion(self, now_ns: int, ego_mps: float) -> None:
    distance_m = 0.0
    if self.motion:
      last_ns, last_distance_m, last_speed = self.motion[-1]
      gap_ns = now_ns - last_ns
      if 0 < gap_ns <= MAX_MOTION_SAMPLE_GAP_NS:
        distance_m = last_distance_m + (last_speed + ego_mps) * 0.5 * gap_ns / 1e9
      elif gap_ns == 0:
        return
      else:
        self.motion.clear()
    self.motion.append((now_ns, distance_m, ego_mps))
    while len(self.motion) > 1 and self.motion[1][0] <= now_ns - MAX_CAMERA_AGE_NS:
      self.motion.popleft()

  def _traveled_since(self, observed_ns: int) -> float:
    # With incomplete history keep the upstream distance; an estimate never confirms passage.
    if observed_ns < self.motion[0][0] or observed_ns >= self.motion[-1][0]:
      return 0.0
    after_ns, after_m, _ = self.motion[-1]
    for before_ns, before_m, _ in reversed(self.motion):
      if before_ns <= observed_ns:
        fraction = (observed_ns - before_ns) / (after_ns - before_ns)
        return self.motion[-1][1] - (before_m + fraction * (after_m - before_m))
      after_ns, after_m = before_ns, before_m
    return 0.0

  def update(self, event) -> None:
    if self.saturated:
      return
    if not event.valid or event.which() != CAMERA_EVENT_SERVICE:
      self.invalidate()
      return
    batch = event.kovaCameraEvents.events  # KOVA kova_up10_1215 5부 B: the list in the reserved struct
    if len(batch) > CAMERA_BATCH_LIMIT:
      self.invalidate()
      return

    for item in batch:
      if self.kind is not None and camera_event_kind(str(item.source), str(item.eventId)) != self.kind:
        continue
      try:
        # KOVA kova_limitexactimpl_1214: the target x the ratio of the event's first report with one (1.0 until then: as before)
        target_mps = item.targetMps * self._first_ratio(str(item.eventId), str(item.session), str(item.state))
        sample = CameraInput(item.source, item.session, item.eventId, item.sequence, item.observedMonoTime,
                             event.logMonoTime, str(item.state), bool(item.roadMatch and item.verifiedSinglePoint),
                             item.distanceM, target_mps)
      except (ValueError, TypeError, OverflowError):
        self.invalidate()
        return
      self.policy.update(sample)
      if max(len(self.policy.inputs.events), len(self.policy.initial_distances), len(self.policy.passed),
             len(self.policy.inputs.retired_sessions)) > MAX_TRACKED_CAMERAS:
        self.invalidate()
        self.saturated = True
        return

  def _first_ratio(self, event_id: str, session: str, state: str) -> float:
    """KOVA kova_limitexactimpl_1214: the ratio a present event's target takes - the one of its first report with a ratio, 1.0
    until then; a cleared or passed event's goes."""
    if state != "present":
      self.event_ratios.pop(event_id, None)
      return 1.0
    entry = self.event_ratios.get(event_id)
    if entry is None or entry[2] != session:
      self.event_ratios.pop(event_id, None)
      if self.cluster_ratio is None:
        return 1.0
      entry = self.event_ratios[event_id] = [self.cluster_ratio, None, session]
    return entry[0]

  def _take_ratio_again(self, ego_mps: float) -> None:
    """KOVA kova_limitexactimpl_1214: once per event, the car within REMEASURE_MPS of its target: the trim new / first ratio,
    at most 1."""
    if self.cluster_ratio is None:
      return
    for event_id, plan in self.policy.approaches.items():
      entry = self.event_ratios.get(event_id)
      if entry is not None and entry[1] is None and abs(ego_mps - plan.target_mps) <= REMEASURE_MPS:
        entry[1] = min(1.0, self.cluster_ratio / entry[0])

  def _trim(self, cap_mps: float) -> float:
    """KOVA kova_limitexactimpl_1214: the trim of the event giving this approach or hold cap (the lowest when several give it)."""
    trims = [self.event_ratios[event_id][1] for event_id, plan in self.policy.approaches.items()
             if plan.last_cap_mps == cap_mps and self.event_ratios.get(event_id, (None, None))[1] is not None]
    return min(trims, default=1.0)

  def _cap_target(self, cap_mps: float) -> float | None:
    """KOVA kova_limitshow_1215: the target of the approach or hold giving this cap (the lowest when several give it) with the cap's
    trim (_trim): the speed that cap comes down to and holds, as the cap of the hold."""
    targets = [plan.target_mps for plan in self.policy.approaches.values() if plan.last_cap_mps == cap_mps]
    return min(targets) * self._trim(cap_mps) if targets else None

  def speed_cap(self, now_ns: int, ego_mps: float, cruise_mps: float | None) -> float | None:
    self.cap_decel_mps2 = None
    self.cap_recovery = False
    self.cap_target_mps = None  # KOVA kova_limitshow_1215
    if self.saturated or cruise_mps is None or not isfinite(ego_mps) or ego_mps < 0:
      self.motion.clear()
      self.policy.approaches.clear()
      self.policy.recoveries.clear()
      return None
    self._record_motion(now_ns, ego_mps)
    report = self.policy.observe(now_ns, ego_mps, cruise_mps, None, traveled_since=self._traveled_since)
    self._take_ratio_again(ego_mps)
    selected = report["selected_candidate"]
    if selected is None:
      return None
    candidate, _, source = selected["source"].partition(":")
    if candidate == "camera":
      # KOVA kova_camdecelfix_1207: the deceleration that approach was planned with (a hurried one plans more than its source's)
      self.cap_decel_mps2 = self.policy.approach_decel(source, selected["speed_mps"])
      self.cap_target_mps = self._cap_target(selected["speed_mps"])  # KOVA kova_limitshow_1215: 콤마 화면 숫자만
    self.cap_recovery = candidate == "camera_recovery"
    # KOVA kova_limitexactimpl_1214: an approach or hold cap with its event's trim (recovery ramps as they are)
    return selected["speed_mps"] * (self._trim(selected["speed_mps"]) if candidate == "camera" else 1.0)
