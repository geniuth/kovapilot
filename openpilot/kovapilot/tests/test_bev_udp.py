"""KOVA VW MEB: ID.4 BEV app / Navdy HUD feed (kovapilot/hud/bev_udp.py), ported from geniuth/id4-bev comma/bev_udp.py
with its tests. Raw CAN bits are checked against the pinned vw_meb DBC; kovapilot services replace carrot's
(radarTracks, deviceMotion, kovaNavigation, kovaCameraEvents). KOVA: ID.4 BEV 앱·나브디 HUD 송신 시험."""
import json
import zlib

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.hud import bev_udp

DBC = "vw_meb_generated"


def _pack(name, values, bus):
  from opendbc.can import CANPacker
  addr, dat, src = CANPacker(DBC).make_can_msg(name, bus, values)
  return addr, bytes(dat), src


def _has_dbc():
  try:
    _pack("MEB_Camera_01", {}, 2)
    return True
  except Exception:
    return False


needs_dbc = pytest.mark.skipif(not _has_dbc(), reason="vw_meb DBC is not generated")


def _lane_frame(left, right):
  # MEB_Camera_01 Lane_Left_Type 376|8, Lane_Right_Type 504|8 (carrot vw_meb.dbc; the pinned DBC does not name them)
  dat = bytearray(64)
  dat[376 // 8] = left
  dat[504 // 8] = right
  return bytes(dat)


def test_lane_kind_bits():
  assert bev_udp.lane_types(_lane_frame(8, 2)) == [8, 2]
  assert bev_udp.lane_types(bytes(8)) is None


@needs_dbc
def test_lead_bits_match_dbc():
  addr, dat, _ = _pack("ACC_19", {"Lead_Type_Detected": 1, "Lead_Type": 3, "Lead_Distance": 25.4}, 0)
  assert addr == bev_udp.ACC_ADDR
  assert bev_udp.acc_lead(dat) == [3, 25.4]

  _, dat, _ = _pack("ACC_19", {"Lead_Type_Detected": 0, "Lead_Type": 3, "Lead_Distance": 25.4}, 0)
  assert bev_udp.acc_lead(dat) is None


@needs_dbc
def test_stock_can_picks_acc_bus_and_expires():
  lane = _lane_frame(1, 2)
  _, acc, _ = _pack("ACC_19", {"Lead_Type_Detected": 1, "Lead_Type": 2, "Lead_Distance": 10.0}, 0)
  side = bytes([255] * 16 + [0, 0x80, 5, 150, 0x10, 0xA2, 0x01, 130] + [255] * 40)

  stock = bev_udp.StockCan(acc_bus=0)
  stock.feed([(0, [(bev_udp.LANE_CAM_ADDR, lane, 2), (bev_udp.ACC_ADDR, acc, 2), (bev_udp.SIDE_ADDR, side, 2)])], 10.0)
  assert stock.stock_now(10.1) == {"laneT": [1, 2]}  # ACC on the wrong bus is ignored
  assert stock.side_now(10.1) == [["L", 5, 2, 150, 0x1A2]]

  stock.feed([(0, [(bev_udp.ACC_ADDR, acc, 0)])], 10.2)
  assert stock.stock_now(10.3) == {"laneT": [1, 2], "leadK": [2, 10.0]}
  assert stock.stock_now(11.5) == {}
  assert stock.side_now(11.5) == []


def _msgs():
  cs = messaging.new_message("carState").carState
  cs.vEgo = 12.345
  cs.vCruiseCluster = 80.0
  cs.gearShifter = "drive"
  cs.leftBlinker = True
  cs.rightBlindspot = True

  ss = messaging.new_message("selfdriveState").selfdriveState
  ss.enabled = False
  ss.active = False

  cc = messaging.new_message("carControl").carControl
  cc.latActive = True

  md = messaging.new_message("modelV2").modelV2
  md.init("laneLines", 4)
  for line in md.laneLines:
    line.x = [float(i) for i in range(33)]
    line.y = [0.5] * 33
  md.laneLineProbs = [0.1, 0.9, 0.8, 0.2]
  md.position.x = [float(i) for i in range(33)]
  md.position.y = [0.0] * 33

  rs = messaging.new_message("radarState").radarState
  rs.leadOne.present = True
  rs.leadOne.dRel = 30.0
  rs.leadOne.yRel = 1.5   # left +, the frame is right +
  rs.leadOne.vRel = -2.0
  rs.leadOne.radar = True

  rt = messaging.new_message("radarTracks").radarTracks
  rt.init("points", 2)
  rt.points[0].trackId = 7
  rt.points[0].dRel = 20.0
  rt.points[0].yRel = -3.0
  rt.points[0].vRel = 1.0
  rt.points[1].trackId = 8
  rt.points[1].dRel = 55.0
  rt.points[1].yRel = 1.0
  return {"carState": cs, "selfdriveState": ss, "carControl": cc, "modelV2": md, "radarState": rs, "radarTracks": rt}


def test_build_frame_maps_kova_services():
  frame = bev_udp.build_frame(_msgs(), 1.5, [], {"laneT": [1, 8], "leadK": [3, 25.4]}, {"lim": 60, "hw": 0})
  ego = frame["ego"]
  assert ego["spd"] == 12.35 and ego["set"] == 80 and ego["gear"] == "D"
  assert ego["bl"] == 1 and ego["bsdR"] == 1
  # 상시 조향: 크루즈 꺼짐 + latActive -> lat/aol 켜짐, 롱컨 꺼짐
  assert ego["eng"] == 0 and ego["lon"] == 0 and ego["lat"] == 1 and ego["aol"] == 1
  assert len(frame["lanes"]) == 4 and frame["lanes"][1]["c"] == 0.9
  assert frame["lanes"][0]["p"][:2] == [[0.0, 0.5], [2.0, 0.5]]
  assert frame["leads"] == [{"d": 30.0, "y": -1.5, "v": -2.0, "a": 0.0, "r": 1}]
  assert frame["tracks"] == [[7, 20.0, 3.0, 1.0], [8, 55.0, -1.0, 0.0]]  # this RadarPoint has no measured flag
  assert frame["laneT"] == [1, 8] and frame["leadK"] == [3, 25.4]
  assert frame["nav"] == {"lim": 60, "hw": 0}


def test_build_frame_without_stock_or_nav():
  frame = bev_udp.build_frame(_msgs(), 0.0, [], {}, None)
  assert "laneT" not in frame and "leadK" not in frame and "nav" not in frame


def test_model_fields_show_the_planned_stop():
  msgs = _msgs()
  md = msgs["modelV2"]
  md.velocity.x = [max(0.0, 10.0 - i) for i in range(33)]  # planned speed down to 0 at the 10th point
  md.action.desiredAcceleration = -1.25
  md.action.shouldStop = False
  md.confidence = "yellow"
  md.big = True
  md.modelExecutionTime = 0.0423
  md.init("leadsV3", 3)
  for i, lead in enumerate(md.leadsV3):
    lead.prob = [0.9, 0.6, 0.2][i]
    lead.x = [20.0, 22.0, 24.0, 26.0, 28.0, 30.0]
    lead.y = [1.0] * 6   # left +, the frame is right +
    lead.v = [5.0] * 6
  md.meta.laneChangeState = "laneChangeStarting"
  md.meta.laneChangeDirection = "right"
  md.meta.disengagePredictions.brake3MetersPerSecondSquaredProbs = [0.31, 0.2]
  lp = messaging.new_message("longitudinalPlan").longitudinalPlan
  lp.longitudinalPlanSource = "e2e"
  msgs["longitudinalPlan"] = lp
  m = bev_udp.build_frame(msgs, 0.0, [], {}, None)["mdl"]
  assert len(m["pv"]) == len(bev_udp.build_frame(msgs, 0.0, [], {}, None)["path"]) == 17
  assert m["pv"][:3] == [10.0, 8.0, 6.0] and m["pv"][5] == 0.0
  assert m["a"] == -1.25 and m["ss"] == 0 and m["src"] == 4 and m["conf"] == 1
  assert m["lp"] == [0.9, 0.6, 0.2] and m["lt"][0] == [20.0, -1.0, 5.0] and len(m["lt"]) == 6
  assert m["lc"] == 2 and m["ld"] == 1 and m["bp"] == 0.31 and m["big"] == 1 and m["et"] == 42.3


def test_model_fields_without_plan_or_leads():
  m = bev_udp.build_frame(_msgs(), 0.0, [], {}, None)["mdl"]
  assert "src" not in m and "lt" not in m and m["lc"] == 0 and m["ld"] == 0


def _camera_event(event_id, state, distance_m, kph):
  return {"source": "kovaNaviV2", "session": "s", "eventId": event_id, "sequence": 1, "observedMonoTime": 0, "state": state,
          "roadMatch": True, "verifiedSinglePoint": True, "distanceM": distance_m, "targetMps": kph / 3.6}


def _camera_events(*events):
  message = messaging.new_message("kovaCameraEvents")
  batch = message.kovaCameraEvents.init("events", len(events))  # as navcamd builds it
  for i, event in enumerate(events):
    batch[i] = event
  return message.kovaCameraEvents


def test_nav_fields_from_kova_navigation():
  assert bev_udp.nav_fields(None, bev_udp.CameraTracker()) is None
  nav = messaging.new_message("kovaNavigation").kovaNavigation
  assert bev_udp.nav_fields(nav, bev_udp.CameraTracker()) is None  # nothing to show

  nav.roadLimitKph = 80
  nav.selectedRoadLimitKph = 70  # what navcamd follows wins
  cams = bev_udp.CameraTracker()
  cams.feed(_camera_events(_camera_event("camera-1", "present", 400.0, 60), _camera_event("bump-2", "present", 120.0, 30),
                           _camera_event("road_limit-3", "present", 0.0, 50)), 0.0)
  assert bev_udp.nav_fields(nav, cams) == {"lim": 70, "hw": 0, "cam": [1, 60, 400], "bump": 120}

  # counted down with vEgo between reports; passed removes it
  cams.step(20.0, 5.0, 5.0)
  assert bev_udp.nav_fields(nav, cams)["cam"] == [1, 60, 300]
  cams.feed(_camera_events(_camera_event("camera-1", "passed", 0.0, 60)), 6.0)
  assert "cam" not in bev_udp.nav_fields(nav, cams)

  # a section zone shows its limit, remaining distance and average instead of a camera
  cams.feed(_camera_events(_camera_event("camera-4", "present", 900.0, 80)), 7.0)
  nav.sectionAverage.active = True
  nav.sectionAverage.limitKph = 80
  nav.sectionAverage.remainingM = 2500.0
  nav.sectionAverage.averageKph = 77.6
  fields = bev_udp.nav_fields(nav, cams)
  assert fields["sec"] == [80, 2500, 78, 0] and "cam" not in fields


def test_camera_tracker_drops_stale_items():
  cams = bev_udp.CameraTracker()
  cams.feed(_camera_events(_camera_event("camera-1", "present", 500.0, 50)), 0.0)
  cams.step(0.0, 1.0, bev_udp.CAMERA_STALE_S + 1.0)
  assert cams.nearest(bev_udp.CAMERA_KINDS) is None


def test_encode_is_app_protocol_v1():
  payload = bev_udp.encode({"t": 1.0, "nav": {"road": "테스트로"}})
  assert payload[:2] == b"B1"
  assert json.loads(zlib.decompress(payload[2:])) == {"t": 1.0, "nav": {"road": "테스트로"}}


@needs_dbc
def test_energy_bits_match_dbc():
  addr, dat, _ = _pack("MEB_HVEM_01", {"Engine_Power": -35.5}, 1)
  assert addr == bev_udp.POWER_ADDR and bev_udp.drive_power_kw(dat) == -35.5
  addr, dat, _ = _pack("Motor_51", {"Accel_Pedal_Pressure": 36.4}, 0)
  assert addr == bev_udp.PEDAL_ADDR and bev_udp.pedal_pct(dat) == 36.4
  addr, dat, _ = _pack("HVEM_02", {"HVEM_IstLeistungNA": 1250}, 1)
  assert addr == bev_udp.AUX_ADDR and bev_udp.aux_power_w(dat) == 1250
  addr, dat, _ = _pack("Motor_16", {"MO_Energieinhalt_BMS": 52275}, 0)
  assert addr == bev_udp.SOC_ADDR and bev_udp.soc_pct(dat) == 67.9
  _, dat, _ = _pack("Motor_16", {"MO_Energieinhalt_BMS": 4095 * 25}, 0)
  assert bev_udp.soc_pct(dat) is None  # fault


@needs_dbc
def test_energy_goes_into_ego_and_expires():
  _, pwr, _ = _pack("MEB_HVEM_01", {"Engine_Power": 42.0}, 1)
  _, pdl, _ = _pack("Motor_51", {"Accel_Pedal_Pressure": 20.0}, 0)
  _, soc, _ = _pack("Motor_16", {"MO_Energieinhalt_BMS": 52275}, 0)
  stock = bev_udp.StockCan(acc_bus=0)
  stock.feed([(0, [(bev_udp.POWER_ADDR, pwr, 1), (bev_udp.PEDAL_ADDR, pdl, 0), (bev_udp.POWER_ADDR, pwr, 2),
                   (bev_udp.SOC_ADDR, soc, 0)])], 5.0)
  assert stock.stock_now(5.5) == {"pwr": 42.0, "pdl": 20.0, "soc": 67.9}
  ego = bev_udp.build_frame(_msgs(), 0.0, [], stock.stock_now(5.5), None)["ego"]
  assert ego["pwr"] == 42.0 and ego["pdl"] == 20.0 and ego["soc"] == 67.9 and "aux" not in ego
  assert stock.stock_now(8.0) == {}


def test_yaw_and_gps_go_into_frame():
  msgs = _msgs()
  dm = messaging.new_message("deviceMotion").deviceMotion
  dm.angularVelocityDevice.z = 0.12345   # 오른쪽으로 도는 중
  dm.angularVelocityDevice.valid = True
  msgs["deviceMotion"] = dm
  g = messaging.new_message("gpsLocation").gpsLocation
  g.hasFix = True
  g.latitude, g.longitude, g.bearingDeg, g.speed, g.horizontalAccuracy = 36.3504119, 127.3845475, 91.5, 13.9, 3.2
  msgs["gpsLocation"] = g
  gps = bev_udp.gps_fields(msgs, 2_500_000_000, {"gpsLocation": 2_000_000_000})
  assert gps == [36.3504119, 127.3845475, 91.5, 13.9, 3.2, 0.5]
  frame = bev_udp.build_frame(msgs, 0.0, [], {}, None, gps)
  assert frame["ego"]["yaw"] == 0.1235 and frame["gps"] == gps


def test_gps_needs_fresh_fix():
  msgs = _msgs()
  g = messaging.new_message("gpsLocation").gpsLocation
  g.hasFix = False
  msgs["gpsLocation"] = g
  assert bev_udp.gps_fields(msgs, 0, {"gpsLocation": 0}) is None
  g2 = messaging.new_message("gpsLocationExternal").gpsLocationExternal
  g2.hasFix = True
  msgs["gpsLocationExternal"] = g2
  assert bev_udp.gps_fields(msgs, 5_000_000_000, {"gpsLocationExternal": 1_000_000_000}) is None   # 4 s old


def test_process_runs_only_on_a_volkswagen_onroad():
  from opendbc.car.structs import car
  try:
    from openpilot.system.manager.process_config import managed_processes
  except OSError as e:  # libparams not built
    pytest.skip(str(e))
  proc = managed_processes["bev_udp"]
  CP = car.CarParams.new_message()
  CP.brand = "volkswagen"
  assert proc.should_run(True, None, CP) and not proc.should_run(False, None, CP)
  CP.brand = "hyundai"
  assert not proc.should_run(True, None, CP)
