"""KOVA kova_tesladecelimpl_1211 (janpoo 12/11 08:15:59 '5. 현대 기아에서 현재 적용되는 모든 감속 목표를 적용해 주세요', 08:28:36 '제어에
대한 연산은 같은 로직과 기준을 쓰고 차량으로 보내는 방식만 달리하면 ... 콤마를 사용하는 모든 차량이 동일하게', 08:39:52 '진행해줘',
09:13:08 '1. B 2.A 3. A 4.응'): the slowing down side is one calculation on every car with openpilot longitudinal.
- stock_plan.decel_targets is longitudinal_addons on every fingerprint but Tesla; Tesla: openpilot longitudinal and not dashcam only.
- The planner: Tesla follows the speed camera, section, speed bump, curve and navigation turn caps as Hyundai (the same caps and cruise
  candidates from the same inputs) within the Tesla accel limits; the personality slowing down limit per level, the stopped lead brake
  and the early approach as Hyundai; the acceleration side (personality acceleration limit, free road raise) stays stock on Tesla;
  every other car is frame by frame as before (decel_targets patched back to the old False); the settings off on Tesla = as before.
- plannerd: the same inputs give the Tesla and the Hyundai planner the same caps (camera, bump, curve, turn runtimes made alike, the
  curve and turn slowdown reported supported); the launch, lane change speed and the road limit follow keep the old judgement.
KOVA: 감속 쪽 모든 콤마 차 한 계산 — 새 판단 = 옛 판단(테슬라 아닌 모든 fingerprint) · 같은 입력이면 테슬라 = 현대(상한·크루즈 후보·
성향 감속 한도·E1·먼 앞차), 테슬라 가속 한도 안, 가속 쪽 테슬라 순정 · 그 밖 차 = 바탕과 장마다 같음 · 칸 끔 = 바탕 · plannerd 테슬라도
카메라·방지턱·커브·회전 런타임, 출발·차로 변경·도로 제한 따름 옛 판단 그대로."""
from copy import deepcopy
import inspect
from itertools import product
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest
from opendbc.car.car_helpers import interfaces
from opendbc.car.interfaces import ACCEL_MIN
from opendbc.car.structs import car
from opendbc.car.tesla.values import CarControllerParams as TeslaCCP
from opendbc.car.values import BRANDS, PLATFORMS
from openpilot.cereal import log
from openpilot.kovapilot.addon import longitudinal_planner as kova_lp  # kova_up10_1215 3부: the planner's KOVA blocks moved there
from openpilot.kovapilot.addon import plannerd as kova_plannerd  # kova_up10_1215 3부: plannerd's KOVA body moved there
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges import camera_runtime
from openpilot.kovapilot.bridges.camera_runtime import BUMP_KIND, CAMERA_KIND, PROFILE_KEYS, ROAD_LIMIT_KIND
from openpilot.kovapilot.config.kova_params import CURVE_SLOWDOWN_KEY, KOVA_PARAMS_KEY, NAV_TURN_SLOWDOWN_KEY
from openpilot.kovapilot.config.personality_weights import cruise_accel_limits
from openpilot.kovapilot.longitudinal import stock_plan
from openpilot.kovapilot.longitudinal.stock_plan import decel_targets, longitudinal_addons
from openpilot.kovapilot.longitudinal.stopped_scc_lead import SCC_TRACK_ID
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import set_model
from openpilot.selfdrive.controls import plannerd
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.kovapilot.config import upstream_v10  # geniu 2026-12-17: the master-jh free road switches below


@pytest.fixture(autouse=True)
def _master_jh_free_road(monkeypatch):
  # geniu 2026-12-17: these check our free road raise (and the old aggressive +0.1), which upstream_v10 now turns off for comma
  # 1.0's AccelBoost; here with the master-jh switches. KOVA: 빈 길 올림 시험은 옛 스위치(AccelBoost 끔·올림 켬)로.
  monkeypatch.setattr(upstream_v10, "ACCEL_BOOST", False)
  monkeypatch.setattr(upstream_v10, "NO_FREE_ROAD_RAISE", False)

P = log.LongitudinalPersonality
FRAME_NS = 50_000_000  # DT_MDL
LEVELS = {P.aggressive: -0.8, P.standard: -0.5, P.relaxed: -0.4, P.moreRelaxed: -0.3}  # personality_weights CRUISE_ACCEL_LIMITS a_min
CAPS = {"camera_speed_cap": 15.0, "camera_eligible": True, "camera_decel_mps2": 1.2, "curve_speed_cap": 14.0, "curve_eligible": True,
        "bump_speed_cap": 8.0, "bump_eligible": True, "nav_turn_speed_cap": 12.0, "nav_turn_eligible": True}
ONE_CAP = [{"camera_speed_cap": 15.0, "camera_eligible": True, "camera_decel_mps2": 1.2}, {"bump_speed_cap": 8.0, "bump_eligible": True},
           {"curve_speed_cap": 14.0, "curve_eligible": True}, {"nav_turn_speed_cap": 12.0, "nav_turn_eligible": True}]
STOPPED_SCC = log.RadarState.LeadData(dRel=60.0, vLead=0.0, vLeadK=0.0, aLeadK=0.0, present=True, radar=True, radarTrackId=SCC_TRACK_ID,
                                      modelProb=1.0)
STOPPED_CAMERA = log.RadarState.LeadData(dRel=60.0, vLead=0.0, vLeadK=0.0, aLeadK=0.0, present=True, radar=False, radarTrackId=-1,
                                         modelProb=1.0)
SLOWER = log.RadarState.LeadData(dRel=150.0, vLead=15.0, vLeadK=15.0, aLeadK=0.0, present=True, radar=True, modelProb=1.0)
AT_GAP = log.RadarState.LeadData(dRel=42.0, vLead=25.0, vLeadK=25.0, aLeadK=0.0, present=True, radar=False, radarTrackId=-1, modelProb=1.0)


def cp_of(brand: str, **fields):
  return car.CarParams.new_message(brand=brand, **({"openpilotLongitudinalControl": True, "pcmCruise": True,
                                                    "longitudinalActuatorDelay": 0.15} | fields))


TESLA, HYUNDAI = cp_of("tesla"), cp_of("hyundai")


def plan(CP, frames=60, *, base=False, personality=P.standard, v_ego=25.0, v_cruise_kph=120.0, lead=None, force_decel=False, **update):
  """Planner rows (output, cap, cap source, cruise candidate, approach, E1, free raise reasons, plan source) for constant inputs.
  base: decel_targets patched back to the old False (kova_stock_decel = kova_stock_plan, the code before this change)."""
  if base:
    with patch.object(kova_lp, "decel_targets", lambda CP: False):
      planner = LongitudinalPlanner(CP, init_v=v_ego)
  else:
    planner = LongitudinalPlanner(CP, init_v=v_ego)
  sm = planner_inputs(vEgo=v_ego, vCruise=v_cruise_kph)
  sm["selfdriveState"].personality = personality
  sm["controlsState"].forceDecel = force_decel
  set_model(sm, v_ego, 0.0)
  if lead is not None:
    sm["radarState"].leadOne = lead
  rows = []
  for i in range(frames):
    planner.update(sm, now_ns=i * FRAME_NS, **update)
    rows.append(SimpleNamespace(a=float(planner.output_a_target), cap=planner.a_speed_cap, source=planner.speed_cap_source,
                                cruise=float(planner.a_cruise), approach=planner.a_approach, e1=bool(planner.stopped_lead_braking),
                                raise_=tuple(planner.free_raise.reasons), plan_source=str(planner.mpc.source)))
  return rows


def as_tuples(rows):
  return [tuple(vars(row).values()) for row in rows]


# ---- the one judgement ------------------------------------------------------------------------------------------------------
def test_decel_targets_is_the_old_judgement_on_every_other_fingerprint():
  seen = {"tesla": 0, "other": 0}
  for name, platform in PLATFORMS.items():
    if platform not in interfaces:
      continue
    CP = interfaces[platform].get_non_essential_params(platform)
    for long, dashcam in product((False, True), repeat=2):
      CP.openpilotLongitudinalControl, CP.dashcamOnly = long, dashcam
      if CP.brand == "tesla":
        assert decel_targets(CP) == (long and not dashcam) and not longitudinal_addons(CP), name
        seen["tesla"] += 1
      else:
        assert decel_targets(CP) == longitudinal_addons(CP), name
        seen["other"] += 1
  assert seen["tesla"] >= 4 and seen["other"] >= 4 * 100


# ---- every other car: frame by frame as before --------------------------------------------------------------------------------
SCENES = [dict(CAPS), {"personality": P.aggressive, "v_cruise_kph": 36.0}, {"personality": P.moreRelaxed, "v_cruise_kph": 36.0},
          {"personality": P.relaxed, "v_ego": 15.0}, {"lead": STOPPED_SCC}, {"lead": SLOWER}, {"force_decel": True, **CAPS}]


OTHER_BRANDS = ["hyundai", "kia", "genesis", "toyota", "honda", "gm", "ford", "chrysler", "nissan", "mazda", "subaru", "volkswagen",
                "rivian", "psa", "body"]


@pytest.mark.parametrize("brand", OTHER_BRANDS)
def test_other_cars_planner_as_before(brand):
  for long, scene in product((True, False), SCENES):
    CP = cp_of(brand, openpilotLongitudinalControl=long, pcmCruise=False)
    assert as_tuples(plan(CP, frames=30, **scene)) == as_tuples(plan(CP, frames=30, base=True, **scene)), (brand, long, scene)


def test_real_hyundai_kia_and_other_car_params_as_before():
  for brand in BRANDS:
    platform = next(iter(brand))
    if platform not in interfaces:
      continue
    CP = interfaces[platform].get_non_essential_params(platform)
    if CP.brand == "tesla":
      continue
    CP.openpilotLongitudinalControl = True
    for scene in (dict(CAPS), {"personality": P.aggressive, "v_cruise_kph": 36.0}, {"lead": SLOWER}):
      assert as_tuples(plan(CP, frames=20, **scene)) == as_tuples(plan(CP, frames=20, base=True, **scene)), (platform, scene)


# ---- Tesla: the same calculation as Hyundai --------------------------------------------------------------------------------
@pytest.mark.parametrize("caps", [CAPS, *ONE_CAP])
def test_tesla_follows_the_caps_as_hyundai(caps):
  tesla, hyundai, plain = plan(TESLA, **caps), plan(HYUNDAI, **caps), plan(TESLA, base=True, **caps)
  assert any(row.source is not None for row in tesla)
  assert [row.source for row in tesla] == [row.source for row in hyundai]
  assert [row.cap for row in tesla] == pytest.approx([row.cap for row in hyundai], abs=1e-9)
  assert [row.cruise for row in tesla] == pytest.approx([row.cruise for row in hyundai], abs=1e-9)
  assert all(row.cap is None and row.source is None for row in plain)  # before: no caps on Tesla


def test_tesla_accel_within_its_limits():
  rows = plan(TESLA, frames=200, **CAPS) + plan(TESLA, frames=200, **ONE_CAP[0]) + plan(TESLA, personality=P.aggressive, v_cruise_kph=36.0)
  rows += plan(TESLA, lead=SLOWER, frames=100)
  accels = [row.a for row in rows]
  assert TeslaCCP.ACCEL_MIN <= min(accels) and max(accels) <= TeslaCCP.ACCEL_MAX
  assert min(accels) >= lp.A_SPEED_CAP_MIN - 0.31  # the strongest of ours: 1.2 (camera), 1.5 (early approach)
  for run in (plan(TESLA, frames=200, **CAPS), plan(TESLA, frames=200, **ONE_CAP[0])):
    jerks = np.diff([row.a for row in run[1:]]) / DT_MDL
    assert np.max(np.abs(jerks)) <= TeslaCCP.JERK_LIMIT_MAX
  # E1 asks ACCEL_MIN (-3.5) as on Hyundai; the Tesla carcontroller clips it to its -3.48
  e1 = plan(TESLA, frames=10, lead=STOPPED_SCC)
  assert min(row.a for row in e1) == ACCEL_MIN and float(np.clip(ACCEL_MIN, TeslaCCP.ACCEL_MIN, TeslaCCP.ACCEL_MAX)) == -3.48


@pytest.mark.parametrize("personality", list(LEVELS))
def test_tesla_slows_to_a_lower_set_speed_at_the_personality_limit(personality):
  tesla, hyundai = plan(TESLA, personality=personality, v_cruise_kph=36.0), plan(HYUNDAI, personality=personality, v_cruise_kph=36.0)
  assert min(row.cruise for row in tesla) == pytest.approx(LEVELS[personality], abs=1e-6)
  assert [row.cruise for row in tesla] == pytest.approx([row.cruise for row in hyundai], abs=1e-9)
  base = plan(TESLA, base=True, personality=personality, v_cruise_kph=36.0)
  assert min(row.cruise for row in base) == pytest.approx(lp.A_CRUISE_MIN, abs=1e-6)  # before: the stock 0.5 on every level


def test_tesla_stopped_lead_brake_and_early_approach_as_hyundai():
  for lead in (STOPPED_SCC, SLOWER):
    tesla, hyundai = plan(TESLA, frames=40, lead=lead), plan(HYUNDAI, frames=40, lead=lead)
    assert [row.e1 for row in tesla] == [row.e1 for row in hyundai]
    assert [row.approach is None for row in tesla] == [row.approach is None for row in hyundai]
  assert any(row.e1 for row in plan(TESLA, frames=10, lead=STOPPED_SCC))
  assert any(row.approach is not None for row in plan(TESLA, lead=SLOWER))
  # a camera only lead (no SCC track - Tesla has no radar): E1 on neither car
  assert not any(row.e1 for row in plan(TESLA, frames=10, lead=STOPPED_CAMERA))
  assert not any(row.e1 for row in plan(HYUNDAI, frames=10, lead=STOPPED_CAMERA))


def test_tesla_acceleration_side_stays_stock():
  tesla, hyundai = plan(TESLA, frames=100, personality=P.relaxed, v_ego=15.0), plan(HYUNDAI, frames=100, personality=P.relaxed, v_ego=15.0)
  cap = cruise_accel_limits(P.relaxed, 15.0)[1]
  assert max(row.cruise for row in tesla) > cap + 0.2  # the stock ACCEL_MAX
  assert max(row.cruise for row in hyundai) <= cap + 1e-6
  assert {row.raise_ for row in plan(TESLA)} == {("off",)}  # no free road raise on Tesla
  assert {row.raise_ for row in plan(HYUNDAI)} != {("off",)}


def test_tesla_settings_off_is_as_before():
  # with the settings off plannerd gives no cap; at the standard level, no lead or a lead at the gap: frame by frame as before
  for scene in ({}, {"lead": AT_GAP}, {"v_cruise_kph": 36.0}, {"lead": STOPPED_CAMERA, "frames": 20}):
    assert as_tuples(plan(TESLA, **scene)) == as_tuples(plan(TESLA, base=True, **scene)), scene
  # not openpilot longitudinal or dashcam only: as before, whatever the inputs
  for fields in ({"openpilotLongitudinalControl": False}, {"dashcamOnly": True}):
    cp = cp_of("tesla", **fields)
    for scene in (dict(CAPS), {"personality": P.aggressive, "v_cruise_kph": 36.0}, {"lead": SLOWER}):
      assert as_tuples(plan(cp, frames=30, **scene)) == as_tuples(plan(cp, frames=30, base=True, **scene)), (fields, scene)


# ---- plannerd: the same inputs, the same planner inputs on Tesla and Hyundai -------------------------------------------------
def run_plannerd(monkeypatch, folder, CP, values, *, frames=6, base=False):
  """plannerd.main for `frames` model frames with these saved KovaParams values (as test_paramstree_1208.run_plannerd): returns
  the planner update keywords of every frame, the speed runtimes made (kind, profile, keywords), the cruise speed each kind got,
  the curve and turn slowdown reports and the launch / lane change runtimes made. base: decel_targets as longitudinal_addons."""
  folder.mkdir(parents=True, exist_ok=True)
  (folder / "CarParams").write_bytes(CP.to_bytes())
  monkeypatch.setattr(camera_runtime, "plannerd_profiles_path", lambda: folder / "plannerd.json", raising=False)
  saved = {KOVA_PARAMS_KEY: {"schemaVersion": 1, "revision": 0, "values": dict(values)}}

  class Params:
    def get(self, key, block=False):
      return (folder / "CarParams").read_bytes() if key == "CarParams" else deepcopy(saved.get(key))

    def get_bool(self, key):
      return False

    def get_param_path(self, key=""):
      return str(folder / key)

  out = SimpleNamespace(calls=[], made=[], cruise=[], reports=[], launch=0, lane_change=0)
  cap_of = {CAMERA_KIND: 15.0, BUMP_KIND: 8.0, ROAD_LIMIT_KIND: 16.0}

  class Runtime:
    def __init__(self, profile, **kwargs):
      self.kind = kwargs.get("kind")
      self.cap_decel_mps2, self.cap_recovery = (1.2 if self.kind == CAMERA_KIND else None), False
      out.made.append((self.kind, profile, sorted(kwargs.items(), key=lambda kv: kv[0])))

    def update(self, event):
      pass

    def invalidate(self):
      pass

    def speed_cap(self, now_ns, ego_mps, cruise_mps):
      out.cruise.append((self.kind, cruise_mps))
      return cap_of[self.kind] if cruise_mps is not None else None

  class Slow:  # CurveRuntime / NavTurnRuntime
    def __init__(self, cap):
      self.cap = cap

    def eligible(self, sm, now_ns, cruise):
      return True

    def speed_cap(self, *args):
      return self.cap

    def invalidate(self):
      pass

    def receive(self, *args):
      pass

  class Preference:  # the saved curve / turn setting: read once at the start
    def __init__(self, params, key=CURVE_SLOWDOWN_KEY):
      self.left = [bool(values.get(key))]

    def poll(self, sm, now_ns, busy=False):
      return self.left.pop() if self.left else None

  class Done(Exception):
    pass

  inputs = planner_inputs()
  inputs.frame = 0
  inputs.updated = {"modelV2": True}
  inputs.logMonoTime = {"modelV2": 0}

  def update():
    inputs.frame += 1
    if inputs.frame > frames:
      raise Done
    inputs.logMonoTime["modelV2"] = inputs.frame * FRAME_NS

  def launch():
    out.launch += 1
    return SimpleNamespace(select=Mock())

  def lane_change(CP, params):
    out.lane_change += 1
    return SimpleNamespace(receive_radar=Mock())

  inputs.update = update
  monkeypatch.setattr(plannerd, "Params", Params)
  monkeypatch.setattr(plannerd, "config_realtime_process", Mock())
  monkeypatch.setattr(kova_plannerd, "LiveProfiles", lambda params, profiles: SimpleNamespace(poll=lambda now_ns: None))
  monkeypatch.setattr(kova_plannerd, "CameraRuntime", Runtime)
  monkeypatch.setattr(kova_plannerd, "CurveRuntime", lambda limits: Slow(14.0))
  monkeypatch.setattr(kova_plannerd, "NavTurnRuntime", lambda limits: Slow(12.0))
  monkeypatch.setattr(kova_plannerd, "CurveSlowdownPreference", Preference)
  monkeypatch.setattr(kova_plannerd, "publish_applied_curve_slowdown", lambda enabled, supported, key: out.reports.append((key, enabled, supported)))
  monkeypatch.setattr(kova_plannerd, "LaunchRuntime", launch)
  monkeypatch.setattr(kova_plannerd, "LaneChangeSpeed", lane_change)
  monkeypatch.setattr(plannerd, "LaneDepartureWarning", lambda: SimpleNamespace(update=Mock(), left=False, right=False))
  monkeypatch.setattr(plannerd, "LongitudinalPlanner", lambda CP: SimpleNamespace(update=lambda sm, **kw: out.calls.append(kw),
                                                                                  publish=Mock()))
  monkeypatch.setattr(plannerd.messaging, "SubMaster", lambda *args, **kwargs: inputs)
  monkeypatch.setattr(plannerd.messaging, "PubMaster", lambda *args, **kwargs: SimpleNamespace(send=Mock()))
  monkeypatch.setattr(plannerd.messaging, "sub_sock", lambda *args, **kwargs: object())
  monkeypatch.setattr(plannerd.messaging, "recv_one_or_none", lambda sock: None)
  monkeypatch.setattr(kova_plannerd.time, "monotonic_ns", lambda: inputs.frame * FRAME_NS)
  if base:
    monkeypatch.setattr(kova_plannerd, "decel_targets", stock_plan.longitudinal_addons)
  with pytest.raises(Done):
    plannerd.main()
  if base:
    monkeypatch.setattr(kova_plannerd, "decel_targets", stock_plan.decel_targets)
  return out


ALL_ON = {PROFILE_KEYS[CAMERA_KIND]: 2, PROFILE_KEYS[BUMP_KIND]: 1, PROFILE_KEYS[ROAD_LIMIT_KIND]: 1, CURVE_SLOWDOWN_KEY: 1,
          NAV_TURN_SLOWDOWN_KEY: 1}


def test_plannerd_gives_tesla_the_caps_of_hyundai(monkeypatch, tmp_path):
  tesla = run_plannerd(monkeypatch, tmp_path / "t", cp_of("tesla", radarUnavailable=True), ALL_ON)
  hyundai = run_plannerd(monkeypatch, tmp_path / "h", cp_of("hyundai", radarUnavailable=True), ALL_ON)
  assert tesla.calls == hyundai.calls and tesla.made == hyundai.made and tesla.reports == hyundai.reports
  kinds = {kind for kind, _, _ in tesla.made}
  assert {CAMERA_KIND, BUMP_KIND} <= kinds
  last = tesla.calls[-1]
  assert (last["camera_speed_cap"], last["bump_speed_cap"], last["curve_speed_cap"], last["nav_turn_speed_cap"]) == (15.0, 8.0, 14.0, 12.0)
  assert last["camera_eligible"] and last["bump_eligible"] and last["curve_eligible"] and last["nav_turn_eligible"]
  assert last["camera_decel_mps2"] == 1.2
  assert {(key, supported) for key, _, supported in tesla.reports} == {(CURVE_SLOWDOWN_KEY, True), (NAV_TURN_SLOWDOWN_KEY, True)}
  # the road limit cap: none on either car (stock_plan.road_limit_cap_allowed, kova_teslanavlimitimpl_1211 as it is)
  assert all(cruise is None for kind, cruise in tesla.cruise if kind == ROAD_LIMIT_KIND)
  assert all(call["road_limit_speed_cap"] is None for call in tesla.calls)
  # before: none of it on Tesla
  before = run_plannerd(monkeypatch, tmp_path / "b", cp_of("tesla", radarUnavailable=True), ALL_ON, base=True)
  assert before.made == [] and not any(call["camera_eligible"] or call["curve_eligible"] for call in before.calls)
  assert {(key, supported) for key, _, supported in before.reports} == {(CURVE_SLOWDOWN_KEY, False), (NAV_TURN_SLOWDOWN_KEY, False)}


def test_plannerd_settings_off_on_tesla_is_as_before(monkeypatch, tmp_path):
  new = run_plannerd(monkeypatch, tmp_path / "n", cp_of("tesla", radarUnavailable=True), {})
  base = run_plannerd(monkeypatch, tmp_path / "b", cp_of("tesla", radarUnavailable=True), {}, base=True)
  assert new.calls == base.calls and new.made == base.made == []


def test_plannerd_launch_lane_change_and_road_limit_follow_keep_the_old_judgement(monkeypatch, tmp_path):
  fields = {"radarUnavailable": False, "pcmCruise": False}
  tesla = run_plannerd(monkeypatch, tmp_path / "t", cp_of("tesla", **fields), ALL_ON)
  hyundai = run_plannerd(monkeypatch, tmp_path / "h", cp_of("hyundai", **fields), ALL_ON)
  assert (hyundai.launch, hyundai.lane_change) == (1, 1)
  assert (tesla.launch, tesla.lane_change) == (0, 0)  # no launch or lane change speed (D7) on Tesla
  assert {kind for kind, _, _ in tesla.made} >= {CAMERA_KIND, BUMP_KIND}
  source = inspect.getsource(plannerd.main) + inspect.getsource(kova_plannerd)
  assert "launch_supported = longitudinal_supported and not CP.pcmCruise and not CP.notCar" in source
  assert "LaneChangeSpeed(CP, params) if longitudinal_supported and not CP.radarUnavailable else None" in source
  door = "road_limit_follow = (RoadLimitFollow() if longitudinal_supported and road_limit_sync_supported(CP) and road_limit_cap_allowed(CP)"
  assert door in source
