#!/usr/bin/env python3
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log
from opendbc.car.structs import car

from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler
from openpilot.kovapilot.bridges.cruise_accelerator_sync import CruiseAcceleratorSyncBridge
from openpilot.kovapilot.bridges.road_limit_sync import RoadLimitSyncBridge, read_road_limit_sync
from openpilot.kovapilot.longitudinal.stock_plan import ROAD_LIMIT_NONE, road_limit_path  # KOVA kova_teslanavlimitimpl_1211
from openpilot.kovapilot.longitudinal.resume_set_speed import ResumeSetSpeed
from openpilot.kovapilot.config.cruise_sync_settings import publish_applied_cruise_sync, read_cruise_sync_settings
from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend
from openpilot.kovapilot.config.kova_params_cache import CachedKovaValues, OnceValues
from openpilot.kovapilot.vehicle.always_lateral import apply_always_on_lateral, read_always_on_steering
from openpilot.kovapilot.vehicle.can_main_steer import apply_can_main_steer  # KOVA kova_canmain_1209
from openpilot.kovapilot.lateral.lane_departure_haptic import apply_lane_departure_haptic, read_lane_departure_haptic
from openpilot.kovapilot.vehicle.steer_stock_info import apply_steer_stock_info  # KOVA kova_stockinfo_1209
from openpilot.kovapilot.vehicle.pedal_resume import apply_pedal_resume
# KOVA kova_paramstree2_1208: no stock MAIN/LFA sync or HDA road class setting to read (always on).
# KOVA kova_paramstree2_1208: 맞추기·일반도로 HDA 설정 읽기 없음(늘 켬).
from openpilot.kovapilot.vehicle.stock_hda_sync import apply_stock_hda_sync
from openpilot.kovapilot.vehicle.stock_hda_road import apply_stock_hands_off_clear, apply_stock_hda_road, read_stock_hands_off_clear
# KOVA kova_lfagreen3_1208: stock LFA green flag; kova_paramstree2_1208 (B): always on, no setting to read.
# KOVA kova_paramstree2_1208: 순정 LFA 켜기 비트 — 설정 없이 늘 켬.
from openpilot.kovapilot.vehicle.stock_lfa_green import apply_stock_lfa_green
from openpilot.kovapilot.config.auto_engage_settings import read_auto_cruise
from openpilot.kovapilot.engagement.park_cancel_hold import DASHCAM_MODE_PARAM
from openpilot.kovapilot.vehicle.stock_auto_cruise import apply_stock_auto_cruise
from openpilot.kovapilot.vehicle.auto_blinker import apply_auto_blinker, read_auto_blinker_mode
from openpilot.kovapilot.vehicle.auto_blinker import apply_adrv_blinker_hold  # KOVA kova_adrvhold2_1209
from openpilot.kovapilot.vehicle.auto_blinker import read_adrv_blinker_hold  # KOVA kova_adrvonly2_1210
from openpilot.kovapilot.vehicle.radar_scc_check import RadarSccCheck, radar_scc_check_supported, read_radar_scc_moved

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.radartracksd import publish_radar_tracks, radar_in_card
from opendbc.can import native as can_native

REPLAY = "REPLAY" in os.environ

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams
  # KOVA kova_cpu50impl_1202: __init__ sets these (radartracksd decodes the radar unless this card does); a Car made without
  # __init__ keeps the earlier behaviour: the radar here, radarTracks on self.pm
  decode_radar: bool = True
  radar_pm: messaging.PubMaster | None = None
  # KOVA kova_limitsync_1203: the road speed limit sync (navigation.road_speed_limit_sync); a Car made without __init__ has none
  road_limit_sync: RoadLimitSyncBridge | None = None
  road_limit_sync_mode: int = 0
  # KOVA kova_cpuopt4_1207: _cruise_inputs_valid of this step (SubMaster.frame, can_rcv_valid), its CS and value
  _inputs_valid_step: tuple | None = None
  _inputs_valid_cs = None
  _inputs_valid = False
  # KOVA kova_sorentolongimpl_1207: the radar rewiring check of this start (radar_scc_check.py); a Car made without __init__
  # has none
  radar_scc_check: RadarSccCheck | None = None

  def __init__(self, CI=None, RI=None, decode_radar: bool | None = None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    # selfdrived sends onroadEvents every second and on every change, so gas press/release changes make its
    # average rate look too high; skip only that average-rate check (alive and valid still gate cruise sync)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents'], ignore_avg_freq=['onroadEvents'])
    # KOVA kova_cpu50impl_1202: radarTracks come from radartracksd (its own process); card adds this publisher itself only
    # when it decodes the radar (see below), one publisher per service
    # KOVA kova_speedfix_1204: kovaRoadLimitSync, the road speed limit sync state for plannerd (sent where the sync runs)
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'kovaRoadLimitSync'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = self.params.get_bool("IsReleaseBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      # KOVA kova_sorentolongimpl_1207 (janpoo 12/07 14:04:50, 15:11:13): the radar rewiring an earlier start's check found
      # (radar_scc_check.py); the Hyundai interface takes it only on the cars it is for (opendbc hyundai/radar_scc_moved.py)
      # KOVA: 앞 시동의 확인값(레이더가 버스 2)을 get_car에 넘김, 그 차가 아니면 인터페이스가 안 씀.
      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params,
                        kova_radar_scc_moved=read_radar_scc_moved(self.params))
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP)
      self.CP = self.CI.CP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      self.CI, self.CP = CI, CI.CP
      self.RI = RI

    self.CP.alternativeExperience = 0
    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    # KOVA kova_cancel5sfix_1204: also the dashcam mode the driver chose with cancel held 5 s in Park (park_cancel_hold.py)
    controller_available = (self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly and
                            not self.params.get_bool(DASHCAM_MODE_PARAM))
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    # KOVA kova_cpu50impl_1202: the radar is decoded by radartracksd from CarParams; card keeps it (RI made above, from the
    # CarParams before the change) only for a passive car, whose radar bus came from the safety configs just replaced
    self.decode_radar = radar_in_card(self.CP) if decode_radar is None else decode_radar
    if self.decode_radar:
      self.radar_pm = messaging.PubMaster(['radarTracks'])
    cloudlog.event("card_radar", in_card=self.decode_radar, can_backend=can_native.BACKEND)

    # always-on lateral (steering.always_on) is chosen once per session, before pandad sets panda safety
    apply_always_on_lateral(self.CP, read_always_on_steering(KovaParamsStore(ParamsKovaParamsBackend(self.params))))
    # KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A): on a Hyundai/Kia
    # CAN car with stock longitudinal the cruise MAIN is the steering switch, always on for the supported cars (no setting), also
    # chosen once per session. KOVA kova_canmain_1209: CAN 차 MAIN 조향 비트(지원 차면 늘 켬, 설정 없음, 시동마다 한 번).
    # KOVA kova_canmain2_1210 (janpoo 12/10 09:29, 09:42 승인 ①A·②A): openpilot longitudinal CAN too, and before the pedal resume
    # flag (vehicle/pedal_resume.py takes those cars with this flag). KOVA kova_canmain2_1210: openpilot 종방향 CAN 도, 페달 비트보다 먼저.
    apply_can_main_steer(self.CP)
    # automatic cruise (engagement.auto_cruise) panda flags, also chosen once per session: pedal resume with openpilot
    # longitudinal, the SET/MAIN press copies with stock longitudinal
    auto_cruise = read_auto_cruise(self.params)
    apply_pedal_resume(self.CP, auto_cruise)
    apply_stock_auto_cruise(self.CP, auto_cruise)
    # KOVA kova_paramstree2_1208 (janpoo 12/08 13:33·15:46): the stock camera MAIN/LFA sync and the stock HDA road class panda
    # flags are always on, no setting - the car and start decide as with both saved on before (supported car, openpilot longitudinal).
    # KOVA kova_paramstree2_1208: 순정 MAIN·LFA 맞추기·일반도로 HDA 늘 켬(설정 없음, 지원 차·종방향 판단은 그대로).
    apply_stock_hda_sync(self.CP, True)
    apply_stock_hda_road(self.CP, True)
    # stock hands-off warning (steering.stock_hands_off_clear), also chosen once per session
    apply_stock_hands_off_clear(self.CP, read_stock_hands_off_clear(KovaParamsStore(ParamsKovaParamsBackend(self.params))))
    # KOVA kova_lfagreen3_1208 (janpoo 12/08 13:21·13:33·13:37·14:27): stock LFA green while openpilot steers, also chosen once
    # per session. KOVA kova_paramstree2_1208 (janpoo 12/08 15:54·16:18 B): always on, no setting - the car decides as with it saved
    # on before (CAN FD angle steering). KOVA kova_paramstree2_1208: 순정 LFA 켜기 설정 없이 늘 켬(지원 차 판단은 그대로).
    apply_stock_lfa_green(self.CP, True)
    # KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): the lane departure haptic flag
    # (engagement.lane_departure_haptic, default off), also chosen once per session: CAN FD angle steering with the camera CCNC_0x162.
    # KOVA kova_ldwvib_1209: 차선 이탈 진동 비트(설정 켬 ∧ 지원 차, 시동마다 한 번 — 다음 시동부터).
    apply_lane_departure_haptic(self.CP, read_lane_departure_haptic(KovaParamsStore(ParamsKovaParamsBackend(self.params))))
    # KOVA kova_stockinfo_1209 (janpoo 12/09 09:17·12:18 'A'·13:29 'master-jh, 실험실 없이 바로'): keep the stock camera info while
    # openpilot steers, always on for the supported cars (no setting, no switch), also chosen once per session: panda keeps the
    # car 0x4B9 from the camera while openpilot steers and the car code restarts the camera cruise when its lane change assist
    # stays off. KOVA kova_stockinfo_1209: 조향 중 순정 정보 비트(지원 차면 늘 켬, 설정 없음, 시동마다 한 번 — 다음 시동부터).
    apply_steer_stock_info(self.CP, True)
    # automatic turn signal (steering.auto_blinker) panda flag, also chosen once per session
    apply_auto_blinker(self.CP, read_auto_blinker_mode(self.params))
    # KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the driver's turn signal hold by the camera ADRV_0x1ea, also
    # chosen once per session and only with the turn signal flag above. KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 3:
    # no switch - asked with the automatic turn signal running 2 on this car (the start fingerprint showed the camera 0x1EA).
    # KOVA kova_adrvonly2_1210: 운전자 깜빡이 0x1EA 유지 비트(자동 방향지시등 실제 값 2 ∧ 위 깜빡이 비트 ∧ 지원 차, 시동마다 한 번 — 다음 시동부터).
    apply_adrv_blinker_hold(self.CP, read_adrv_blinker_hold(self.params, self.CP))
    # KOVA kova_sorentolongimpl_1207: the radar rewiring check of this start, on the cars it is for (decision 1 A)
    self.radar_scc_check = RadarSccCheck(self.CP, self.params) if radar_scc_check_supported(self.CP) else None

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp, block=True)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

    self.v_cruise_helper = VCruiseHelper(self.CP)
    self.cruise_accelerator_sync = CruiseAcceleratorSyncBridge(self.v_cruise_helper)
    self.resume_set_speed = ResumeSetSpeed()
    # KOVA kova_limitsync_1203: the set speed follows the road speed limit (kovaNavigation from navcamd, read without
    # waiting); only where KOVA owns the set speed. The setting is read with the others every 0.1 s, so it applies at once.
    # KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 08:28:36, 09:13:08): also where the car keeps the set speed and openpilot
    # longitudinal runs (Tesla TACC): the comma target only (stock_plan.road_limit_path). KOVA: 테슬라도 — 목표만, TACC 그대로.
    limit_path = road_limit_path(self.CP)
    self.road_limit_sync = (RoadLimitSyncBridge(self.v_cruise_helper, path=limit_path)
                            if limit_path != ROAD_LIMIT_NONE else None)
    # read every 0.1 s by params_thread: the catalog and the saved values again only when their files changed (kova_cpu50_1202)
    self.kova_params = CachedKovaValues(self.params)
    self._read_cruise_sync_settings(starting=True)
    self._read_road_limit_sync()
    if not REPLAY:
      try:
        publish_applied_cruise_sync(self.cruise_sync_settings[0])
      except OSError:
        cloudlog.warning("Unable to report the applied cruise sync setting")

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def state_update(self) -> tuple[car.CarState, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)

    # KOVA kova_clusflash_1201: frames that must follow a stock frame at once (Hyundai CAN-FD camera MDPS mirror, panda passes
    # it only while it matches the newest or the one before stock frame) go out now, before the rest of this step. Same
    # conditions as controls_update below, from the last step.
    # KOVA: 바로 보내야 하는 프레임(현대 CAN-FD 카메라 쪽 MDPS 사본)은 받자마자 보냄(걸음 끝에 보내면 늦어 판다가 거절).
    fast_sends_fn = getattr(self.CI, 'fast_sends', None)
    if fast_sends_fn is not None and not self.CP.passive and self.initialized_prev and self.sm.all_alive(['carControl']):
      fast_sends = fast_sends_fn(can_list)
      if fast_sends:
        self.pm.send('sendcan', can_list_to_can_capnp(fast_sends, msgtype='sendcan', valid=self.CS_prev.canValid))

    # Update carState from CAN
    CS = self.CI.update(can_list)

    # Update radar tracks from CAN (KOVA: in radartracksd unless card decodes the radar, kova_cpu50impl_1202)
    RD: structs.RadarDataT | None = self.RI.update(can_list) if self.decode_radar else None

    self.sm.update(0)

    # KOVA kova_sorentolongimpl_1207: the radar rewiring check counts this step's frames until it decided or its 10 s after
    # panda took the car safety mode are over; then card drops it. KOVA: 레이더 개조 확인(시동마다 처음 10초만).
    if self.radar_scc_check is not None and self.radar_scc_check.update(can_list, self.sm['pandaStates']):
      self.radar_scc_check = None

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    CC = self.sm['carControl']
    is_metric = self.is_metric
    self.v_cruise_helper.update_v_cruise(CS, CC.enabled, is_metric)
    if CC.enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      # KOVA: the set speed before this step (kept while disengaged) for resume_set_speed
      kept_kph = self.v_cruise_helper.v_cruise_kph_last
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)
      # KOVA: brake release, accelerator and RES set the speed like carrot (janpoo 11/30 19:09)
      self.resume_set_speed.initialize(self.CS_prev, self.v_cruise_helper, kept_kph=kept_kph,
                                       accelerator_alone=self.cruise_accelerator_sync.accelerator_alone(self.CS_prev),
                                       is_metric=is_metric)
    self.resume_set_speed.update(CS)

    self._update_cruise_accelerator_sync(CS, CC, can_rcv_valid, is_metric)
    self._update_road_limit_sync(CS, CC, can_rcv_valid, is_metric)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.planner_v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)
    # KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 08:28:36, 09:13:08 '1. B'): where the car keeps the set speed (Tesla TACC),
    # the road limit target only in the planner's cruise speed and the comma screen. KOVA: 테슬라 = 계획기·콤마 화면만 목표.
    if self.road_limit_sync is not None:
      self.road_limit_sync.apply_target(CS)

    return CS, RD

  def _cruise_inputs_valid(self, CS, can_rcv_valid: bool) -> bool:
    """CAN, card and selfdrived as the set speed syncs need them: fresh, valid and no disable event."""
    # KOVA kova_cpuopt4_1207 (janpoo 12/07 10:17:31): both syncs ask in the same step with the same CS; worked out once per
    # step (SubMaster.frame counts the steps), the same value. A stand-in SubMaster without frame asks every time.
    # KOVA: 두 동기화가 한 걸음에 같은 것을 물어 한 번만 셈(값 그대로).
    frame = getattr(self.sm, 'frame', None)
    if frame is not None and self._inputs_valid_step == (frame, can_rcv_valid) and self._inputs_valid_cs is CS:
      return self._inputs_valid
    valid = (can_rcv_valid and CS.canValid and not self.CP.passive and self.initialized_prev and
             self.sm.all_checks(['carControl', 'onroadEvents']) and
             not any(e.userDisable or e.softDisable or e.immediateDisable for e in self.sm['onroadEvents']))
    if frame is not None:
      self._inputs_valid_step, self._inputs_valid_cs, self._inputs_valid = (frame, can_rcv_valid), CS, valid
    return valid

  def _update_cruise_accelerator_sync(self, CS, CC, can_rcv_valid: bool, is_metric: bool):
    enabled, stock_shadow, disengage_on_accelerator = self.cruise_sync_settings
    inputs_valid = (enabled or stock_shadow) and self._cruise_inputs_valid(CS, can_rcv_valid)
    stock_target_kph = self.cruise_accelerator_sync.update(
      CS, CC, inputs_valid=inputs_valid, cruise_engaged=CC.enabled and self.CC_prev.enabled,
      enabled=enabled, stock_shadow=stock_shadow, disengage_on_accelerator=disengage_on_accelerator, is_metric=is_metric,
    )
    if stock_target_kph is not None:
      cloudlog.event('cruise_accelerator_sync_stock_shadow', target_kph=stock_target_kph,
                     stock_set_kph=self.v_cruise_helper.v_cruise_kph,
                     stock_cluster_set_kph=self.v_cruise_helper.v_cruise_cluster_kph)

  def _update_road_limit_sync(self, CS, CC, can_rcv_valid: bool, is_metric: bool):
    if self.road_limit_sync is None:
      return
    mode = self.road_limit_sync_mode
    now_ns = getattr(self, 'can_log_mono_time', 0) if REPLAY else time.monotonic_ns()
    self.road_limit_sync.update(CS, CC, mode=mode, now_ns=now_ns,
                                inputs_valid=bool(mode) and self._cruise_inputs_valid(CS, can_rcv_valid),
                                engaging=CC.enabled and not self.CC_prev.enabled, start=self.resume_set_speed.last_start,
                                held_buttons=self.cruise_accelerator_sync.held_buttons, is_metric=is_metric)

  def state_publish(self, CS: car.CarState, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    if self.road_limit_sync is not None:
      # KOVA kova_speedfix_1204 (janpoo 12/04 09:04): the sync state of this step; plannerd lets the road speed limit profile
      # slow the car only while it says sync 2 follows the limit (bridges/road_limit_sync.py RoadLimitFollow)
      self.pm.send('kovaRoadLimitSync', self.road_limit_sync.message(self.road_limit_sync_mode))

    if RD is not None:
      publish_radar_tracks(self.radar_pm if self.radar_pm is not None else self.pm, RD)

  def controls_update(self, CS: car.CarState, CC: car.CarControl):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    if self.sm.all_alive(['carControl']):
      # send car controls over can
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      self._update_auto_cruise_entry()  # KOVA kova_teslaautocruiseimpl_1211
      self.last_actuators_output, can_sends = self.CI.apply(CC, now_nanos)
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))

      self.CC_prev = CC

  def step(self):
    CS, RD = self.state_update()

    self.state_publish(CS, RD)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'])

    self.initialized_prev = initialized
    self.CS_prev = CS

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)
      sync_before = self.cruise_sync_settings[0]
      # KOVA kova_cpuopt4_1207 (janpoo 12/07 10:17:31): the saved settings read once for the three readers of this pass
      # (each read the KovaParams file again), the same values or the same error. KOVA: 한 바퀴에 설정 파일 한 번.
      store = OnceValues(self.kova_params)
      self._read_cruise_sync_settings(store=store)
      if self.cruise_sync_settings[0] != sync_before and not REPLAY:
        # the value card uses now, for the gateway (KovaLink applied / applying), only when it changes
        try:
          publish_applied_cruise_sync(self.cruise_sync_settings[0])
        except OSError:
          cloudlog.warning("Unable to report the applied cruise sync setting")
      self._read_road_limit_sync(store)
      self._update_stock_auto_cruise(store)
      time.sleep(0.1)

  def _update_auto_cruise_entry(self):
    # KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A', 22:02:10, plan 22:05:50): the Tesla HW4.5 automatic cruise presses the
    # wheel only while openpilot could engage (no noEntry, softDisable or immediateDisable event now), else controlsd would cancel the
    # TACC it turned on at once (press and cancel again and again). Cars without it are not touched.
    # KOVA kova_teslaautocruiseimpl_1211: 테슬라 자동 크루즈 = 콤마가 켜질 수 있을 때만 누름(진입 막힘이 있으면 켜자마자 콤마가 취소), 다른 차 손 0
    controller = getattr(self.CI, "CC", None)
    if controller is not None and hasattr(controller, "auto_cruise_entry_blocked"):
      controller.auto_cruise_entry_blocked = any(e.noEntry or e.softDisable or e.immediateDisable for e in self.sm['onroadEvents'])

  def _update_stock_auto_cruise(self, store=None):
    # automatic cruise with stock longitudinal: turning the setting off (or DisengageOnAccelerator on) stops the presses
    # at once, the panda flag stays until the next start
    controller = getattr(self.CI, "CC", None)
    if controller is not None and hasattr(controller, "stock_auto_cruise_allowed"):
      controller.stock_auto_cruise_allowed = read_auto_cruise(self.params, store) and not self.cruise_sync_settings[2]

  def _read_cruise_sync_settings(self, *, starting: bool = False, store=None):
    enabled, stock_shadow = read_cruise_sync_settings(self.kova_params if store is None else store)
    if not starting and enabled != self.cruise_sync_settings[0] and self._accelerator_pressed():
      # KOVA kova_settingsapply_1203 (janpoo 12/03 21:50): cruise.accelerator_sync applies while driving (until then it
      # was taken at the card start, 7f0389c55, with no panda flag or other reason found), but not in the middle of an
      # accelerator press the sync may be following: the new value from the release on
      enabled = self.cruise_sync_settings[0]
    self.cruise_sync_settings = enabled, stock_shadow, self.params.get_bool("DisengageOnAccelerator")

  def _read_road_limit_sync(self, store=None):
    self.road_limit_sync_mode = (read_road_limit_sync(self.kova_params if store is None else store)
                                 if self.road_limit_sync is not None else 0)

  def _accelerator_pressed(self) -> bool:
    CS = getattr(self, "CS_prev", None)
    return bool(CS is not None and CS.gasPressed)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
