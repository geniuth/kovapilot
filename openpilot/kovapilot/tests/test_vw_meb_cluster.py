"""KOVA VW MEB cluster (carrotpilot port, kovapilot/hud/vw_meb_cluster.py): the hudControl fields opendbc draws in ACC_19.

KOVA: VW MEB 계기판 표시 입력(단속·구간 제한, 커브·교차로·출구·로터리·도로 제한, 앞차 거리)."""
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from opendbc.car.volkswagen.values import CAR
from opendbc.car.volkswagen.interface import CarInterface
from openpilot.cereal import log
from openpilot.kovapilot.hud import vw_meb_cluster as vc
from openpilot.kovapilot.longitudinal.limit_display import BUMP, CAMERA, CURVE, NAV_TURN, NONE, ROAD_LIMIT, SECTION

NOW = 10_000_000_000
Source = log.LongitudinalPlan.LongitudinalPlanSource
# the pinned opendbc may not have the HUDControl cluster fields yet (kovapilot-opendbc VW MEB PR); these tests need them
needs_cluster_schema = pytest.mark.skipif(not vc.cluster_schema_present(), reason="opendbc HUDControl has no VW MEB cluster fields")


def plan(reason=NONE, target=0, source=Source.cruise, has_lead=False):
  p = log.LongitudinalPlan.new_message()
  p.kovaLimitReason, p.kovaLimitTargetKph, p.longitudinalPlanSource, p.hasLead = reason, target, source, has_lead
  return p


def radar(d_rel=0., status=False):
  r = log.RadarState.new_message()
  r.leadOne.dRel, r.leadOne.present = d_rel, status
  return r


def navigation(turn_type=-1, distance=1000., road_limit=0, source="kovaNaviV2"):
  n = log.KovaNavigation.new_message()
  n.source, n.guidanceActive, n.selectedRoadLimitKph = source, True, road_limit
  n.current.valid, n.current.turnType, n.current.distanceM = True, turn_type, distance
  return n


def model(yaw=0.):
  m = log.ModelDataV2.new_message()
  m.orientationRate.t = [0., 1., 3., 6., 10.]
  m.orientationRate.z = [yaw] * 5
  return m


def fields(p, r=None, n=None, nav_ns=NOW, m=None):
  return vc.cluster_fields(p, r or radar(), n, nav_ns, NOW, m or model())


@needs_cluster_schema
def test_enabled_only_on_meb():
  cp = CarInterface.get_non_essential_params(CAR.VOLKSWAGEN_ID4_MK1)
  assert vc.vw_meb_cluster_enabled(cp)
  assert not vc.vw_meb_cluster_enabled(CarInterface.get_non_essential_params(CAR.VOLKSWAGEN_GOLF_MK7))
  assert not vc.vw_meb_cluster_enabled(SimpleNamespace(brand="hyundai", flags=0, openpilotLongitudinalControl=True))


@needs_cluster_schema
def test_disabled_without_cluster_schema(monkeypatch):
  # an opendbc pin without the HUDControl cluster fields keeps the cluster off instead of failing controlsd
  cp = CarInterface.get_non_essential_params(CAR.VOLKSWAGEN_ID4_MK1)
  assert vc.cluster_schema_present()
  monkeypatch.setattr(vc, "CLUSTER_FIELDS", vc.CLUSTER_FIELDS + ("notAField",))
  assert not vc.cluster_schema_present()
  assert not vc.vw_meb_cluster_enabled(cp)


def test_lead():
  assert fields(plan(), radar(37.5, True))[0] == 37.5
  assert fields(plan(), radar(37.5, False))[0] == 0.
  assert fields(plan(source=Source.lead0, has_lead=True))[4]
  assert not fields(plan(source=Source.e2e, has_lead=True))[4]
  assert not fields(plan(source=Source.lead0, has_lead=False))[4]


def test_speed_camera_and_section():
  assert fields(plan(CAMERA, 60))[1:4] == (60, vc.EVENT_NONE, 0)
  assert fields(plan(SECTION, 80))[1:4] == (80, vc.EVENT_NONE, 0)
  assert fields(plan(BUMP, 30))[1:4] == (0, vc.EVENT_NONE, 0)


def test_curve_direction():
  assert fields(plan(CURVE, 45), m=model(-0.1))[2:4] == (vc.EVENT_CURVE, 45)  # yaw to the right
  assert fields(plan(CURVE, 45), m=model(0.1))[2:4] == (vc.EVENT_CURVE, -45)  # to the left
  assert fields(plan(CURVE, 45), m=model(0.))[2:4] == (vc.EVENT_NONE, 0)


def test_navigation_turns():
  assert fields(plan(NAV_TURN, 20), n=navigation(12, 80.))[2:4] == (vc.EVENT_TURN, 20)
  assert fields(plan(NAV_TURN, 20), n=navigation(133, 80.))[2:4] == (vc.EVENT_ROUNDABOUT, 20)
  # a roundabout ahead without the turn slowdown yet, only within 500 m
  assert fields(plan(), n=navigation(133, 400.))[2] == vc.EVENT_ROUNDABOUT
  assert fields(plan(), n=navigation(133, 600.))[2] == vc.EVENT_NONE
  # an exit within 300 m with a road speed limit
  assert fields(plan(), n=navigation(101, 250., road_limit=80))[2:4] == (vc.EVENT_FORK, 80)
  assert fields(plan(), n=navigation(101, 250., road_limit=0))[2] == vc.EVENT_NONE
  # stale navigation or another source: nothing
  assert fields(plan(), n=navigation(101, 250., road_limit=80), nav_ns=NOW - 2_000_000_000)[2] == vc.EVENT_NONE
  assert fields(plan(), n=navigation(101, 250., road_limit=80, source="kovaNaviLegacy"))[2] == vc.EVENT_NONE


def test_road_limit_last():
  assert fields(plan(ROAD_LIMIT, 50))[2:4] == (vc.EVENT_ROAD_LIMIT, 50)
  # a navigation event goes first
  assert fields(plan(ROAD_LIMIT, 50), n=navigation(101, 200., road_limit=50))[2] == vc.EVENT_FORK


@needs_cluster_schema
def test_hud_fields_fit():
  hud = car.CarControl.HUDControl.new_message()
  (hud.leadDistance, hud.naviSpeedLimit, hud.naviEventType, hud.naviEventSpeed,
   hud.leadLimiting) = fields(plan(CURVE, 45, Source.lead1, True), radar(12., True), m=model(0.1))
  assert (hud.leadDistance, hud.naviEventType, hud.naviEventSpeed, hud.leadLimiting) == (12., vc.EVENT_CURVE, -45, True)


def test_never_raises():
  assert vc.cluster_fields(None, None, None, 0, NOW, None) == vc.NO_FIELDS


def bad_fields(monkeypatch, value):
  monkeypatch.setattr(vc, "cluster_fields", lambda *args: (value, value, value, value, value))
  hud = car.CarControl.HUDControl.new_message()
  hud.leadDistance, hud.naviSpeedLimit, hud.naviEventType, hud.naviEventSpeed, hud.leadLimiting = 9., 9, 9, 9, True
  vc.apply_cluster_fields(hud, plan(), radar(), None, NOW, NOW, model())
  return hud.leadDistance, hud.naviSpeedLimit, hud.naviEventType, hud.naviEventSpeed, hud.leadLimiting


@needs_cluster_schema
def test_apply_out_of_range_never_raises(monkeypatch):
  # Int16 fields clip to 32767 instead of a capnp KjException stopping controlsd every cycle
  assert bad_fields(monkeypatch, 40000) == (40000., 32767, 32767, 32767, True)
  assert bad_fields(monkeypatch, -40000) == (-40000., -32768, -32768, -32768, True)


@needs_cluster_schema
def test_apply_fraction_never_raises(monkeypatch):
  assert bad_fields(monkeypatch, 60.7) == (pytest.approx(60.7), 60, 60, 60, True)


@needs_cluster_schema
def test_apply_none_writes_no_fields(monkeypatch):
  assert bad_fields(monkeypatch, None) == vc.NO_FIELDS


@needs_cluster_schema
def test_apply_normal():
  hud = car.CarControl.HUDControl.new_message()
  vc.apply_cluster_fields(hud, plan(CURVE, 45, Source.lead1, True), radar(12., True), None, NOW, NOW, model(0.1))
  assert (hud.leadDistance, hud.naviEventType, hud.naviEventSpeed, hud.leadLimiting) == (12., vc.EVENT_CURVE, -45, True)
