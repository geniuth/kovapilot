#!/usr/bin/env python3
from capnp import KjException
from math import isfinite
import time
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.bridges.camera_runtime import (BUMP_KIND, CAMERA_BATCH_LIMIT, CAMERA_EVENT_SERVICE, CAMERA_KIND, CAMERA_MIN_FINISH_M,
                                                      ROAD_LIMIT_KIND, ROAD_LIMIT_SOURCE, CameraRuntime, LiveProfiles,
                                                      camera_cruise_speed, profile_switches, publish_plannerd_profiles,
                                                      read_profiles, road_limit_switch)
from openpilot.kovapilot.bridges.curve_runtime import CurveRuntime
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.bridges.nav_turn_runtime import NavTurnRuntime
from openpilot.kovapilot.bridges.road_limit_sync import RoadLimitFollow, road_limit_sync_supported
from openpilot.kovapilot.config.curve_slowdown_settings import CurveSlowdownPreference, publish_applied_curve_slowdown
from openpilot.kovapilot.config.kova_params import CURVE_SLOWDOWN_KEY, NAV_TURN_SLOWDOWN_KEY
from openpilot.kovapilot.config.kova_params_cache import param_stamp
# KOVA kova_paramstree_1208: the driving personality of the frame for the road limit profile. KOVA: 도로 제한 프로필 = 주행 성향 칸.
from openpilot.kovapilot.config.personality_weights import received_personality
from openpilot.kovapilot.longitudinal.curve_slowdown import CurveLimits, MIN_MOVING_SPEED_MPS
# KOVA kova_limitexactimpl_1214: the set speed's wheel / cluster ratio for the camera and bump caps. KOVA: 카메라·방지턱 상한 = 계기판 기준.
from openpilot.kovapilot.longitudinal.cluster_speed import set_speed_ratio
from openpilot.kovapilot.longitudinal.free_accel import TurnAhead
from openpilot.kovapilot.longitudinal.lane_change_speed import LaneChangeSpeed
from openpilot.kovapilot.longitudinal.stock_plan import longitudinal_addons  # KOVA kova_teslalongimpl_1210: 테슬라는 우리 종방향 덧붙임 0
from openpilot.kovapilot.longitudinal.stock_plan import road_limit_cap_allowed  # KOVA kova_teslanavlimitimpl_1211: 도로 제한 상한 모든 차 0
from openpilot.kovapilot.longitudinal.stock_plan import decel_targets  # KOVA kova_tesladecelimpl_1211: 감속 목표는 콤마 종방향 차 전부
from openpilot.kovapilot.longitudinal.nav_turn import NAVIGATION_SERVICE
from openpilot.kovapilot.navigation.camera_profile import STOCK_NAVI_DECEL_MPS2
from openpilot.kovapilot.navigation.vehicle_navi import VEHICLE_SOURCE
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, A_SPEED_CAP_MIN, CRUISE_ACCEL_RESPONSE_TIME, J_CRUISE_VALS, LongitudinalPlanner
import openpilot.cereal.messaging as messaging


def _report_curve_setting(enabled: bool, supported: bool, key: str = CURVE_SLOWDOWN_KEY) -> None:
  try:
    publish_applied_curve_slowdown(enabled, supported=supported, key=key)
  except OSError:
    cloudlog.exception("failed to publish applied curve slowdown setting")


def _report_profiles(profiles: dict[str, int], start: tuple[int, int, int] | None) -> None:
  # KOVA kova_settingsapply2_1203 (마): the profiles the speed runtimes run, for navcamd (it stops the inputs of one turned off
  # once this says 0); without this start's CarParams stamp navcamd could not tell it from the last start's, so none
  if start is None:
    return
  try:
    publish_plannerd_profiles(profiles, start)
  except OSError:
    cloudlog.exception("failed to publish the plannerd profiles")


def main():
  config_realtime_process(6, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  start = param_stamp(params, "CarParams")
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  ldw = LaneDepartureWarning()
  longitudinal_planner = LongitudinalPlanner(CP)
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance'])
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'vehicleParameters'],
                           poll='modelV2')
  delay = CP.longitudinalActuatorDelay
  # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B'): not on a car whose openpilot longitudinal runs the stock planner only (Tesla, stock_plan.py):
  # no profiles, speed caps, curve or turn slowdown, launch or lane change speed there
  # KOVA kova_teslalongimpl_1210: 테슬라 콤마 종방향은 우리 덧붙임 0(프로필·상한·커브·회전 감속·출발·차로 변경 속도)
  longitudinal_supported = longitudinal_addons(CP)
  # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 08:15:59 '5. 현대 기아에서 현재 적용되는 모든 감속 목표를 적용해 주세요',
  # 08:28:36, 09:13:08 '2.A'): the deceleration targets - the speed camera, section and speed bump profiles and caps, the curve
  # and the navigation turn slowdown - on every car with openpilot longitudinal (stock_plan.decel_targets, Tesla too); the
  # launch, the lane change speed and the road limit follow keep longitudinal_supported.
  # KOVA: 감속 목표(카메라·구간·방지턱·커브·회전)는 콤마 종방향 차 전부(테슬라 포함), 출발·차로 변경 속도·도로 제한 따름은 옛 판단 그대로.
  decel_supported = decel_targets(CP)
  profiles = read_profiles(params) if decel_supported else {}
  # KOVA kova_paramstree_1208 (janpoo 12/08 13:01:07, 13:33:17 3-2 A, 3-3 A): what the saved settings say (the road limit kind on
  # while the road speed limit sync is 2); the road limit runtime runs the profile of the driving personality, worked out every
  # frame from selfdriveState (camera_runtime.road_limit_switch, no Params read) and taken as a new saved profile is.
  # KOVA: 저장값이 말하는 것(동기화 2 면 도로 제한 켬) — 도로 제한 프로필은 매 프레임 주행 성향 칸, 바뀌면 지금 프로필 바꿈 길로.
  saved_profiles = dict(profiles)

  def speed_runtime(kind: str, estimated_distance_sources: dict[str, float] | None) -> CameraRuntime | None:
    # Cameras, speed bumps and road limits share kovaCameraEvents; each kind follows its own profile.
    profile = profiles.get(kind, 0)
    # KOVA kova_camdecelfix_1207 (janpoo 12/07 23:49:35 '1. A 2. A'): speed cameras only reach the limit by CAMERA_MIN_FINISH_M
    # before the camera, at up to -A_SPEED_CAP_MIN where -A_CRUISE_MIN is short; road limits and speed bumps as before.
    # KOVA: 카메라 종류만 늦어도 카메라 100 m 앞에 제한 속도 — 0.5 로 모자라면 그 다가가기만 1.2 m/s² 까지(도로 제한·방지턱은 그대로).
    camera_kind = kind == CAMERA_KIND
    return CameraRuntime(profile, decel_limit_mps2=-A_CRUISE_MIN, jerk_limit_mps3=min(J_CRUISE_VALS),
                         response_time_s=CRUISE_ACCEL_RESPONSE_TIME + delay, estimated_distance_sources=estimated_distance_sources,
                         kind=kind, min_finish_m=CAMERA_MIN_FINISH_M if camera_kind else 0.0,
                         max_decel_mps2=-A_SPEED_CAP_MIN if camera_kind else None) if profile and isfinite(delay) and delay >= 0.0 else None

  camera = speed_runtime(CAMERA_KIND, {VEHICLE_SOURCE: STOCK_NAVI_DECEL_MPS2})
  road_limit = speed_runtime(ROAD_LIMIT_KIND, {ROAD_LIMIT_SOURCE: STOCK_NAVI_DECEL_MPS2})
  bump = speed_runtime(BUMP_KIND, None)
  # KOVA kova_speedfix_1204 (janpoo 12/04 09:04 "도로 제한 속도 동기화 옵션을 켰을 때만 들어오는 제한 속도에 맞춰 옵션의 기능을 반영"):
  # the road speed limit profile slows the car only while card's road speed limit sync 2 follows the limit (kovaRoadLimitSync);
  # with the sync off or raise only, after the driver changed the set speed under that limit, or on a car without the sync,
  # its runtime gets no cruise speed. It stays eligible, so a cap it was giving is released at the cruise jerk limit.
  # KOVA: 도로 제한 상한은 동기화 2가 그 제한을 따를 때만 쓴다(0·1·운전자가 바꾼 제한·동기화 없는 차는 안 씀).
  # KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 08:28:36 '도로제한에서는 3초 뒤 부드럽게 ... 모든 차량을 통일하자'): on no car
  # (stock_plan.road_limit_cap_allowed) - a car slows to the limit through its cruise target 3 s after the limit held (card).
  # KOVA: 도로 제한 1.2 m/s² 상한은 모든 차 0 — 3초 잡은 뒤 크루즈 목표로 천천히.
  road_limit_follow = (RoadLimitFollow() if longitudinal_supported and road_limit_sync_supported(CP) and road_limit_cap_allowed(CP)
                       else None)
  speed_runtimes = [runtime for runtime in (camera, road_limit, bump) if runtime is not None]
  # KOVA kova_settingsapply_1203 B: the profiles also change while driving (LiveProfiles: a stat a second, a read only
  # when the saved settings changed); a kind takes its new profile once it does not limit the speed (profile_switches)
  live_profiles = LiveProfiles(params, profiles) if decel_supported else None
  if live_profiles is not None:
    _report_profiles(profiles, start)
  pending_profiles: dict[str, int] = {}
  camera_events = messaging.sub_sock(CAMERA_EVENT_SERVICE) if decel_supported else None
  curve_supported = decel_supported and isfinite(delay) and delay >= 0.0
  curve_preference = CurveSlowdownPreference(params) if curve_supported else None
  curve = None
  _report_curve_setting(False, curve_supported)
  nav_turn_preference = CurveSlowdownPreference(params, NAV_TURN_SLOWDOWN_KEY) if curve_supported else None
  nav_turn = None
  navigation_sock = messaging.sub_sock(NAVIGATION_SERVICE, conflate=True) if curve_supported else None
  # The next navigation turn within 12 s keeps the free road raise off (longitudinal_planner, free_accel.py).
  turn_ahead = TurnAhead() if curve_supported else None
  _report_curve_setting(False, curve_supported, NAV_TURN_SLOWDOWN_KEY)
  curve_limits = CurveLimits(decel_mps2=-A_CRUISE_MIN, jerk_mps3=min(J_CRUISE_VALS), response_s=CRUISE_ACCEL_RESPONSE_TIME + delay,
                             min_turn_speed_mps=MIN_MOVING_SPEED_MPS)
  launch_supported = longitudinal_supported and not CP.pcmCruise and not CP.notCar
  # The launch from a standstill (with or without a lead) follows the driving personality (kovapilot/config/personality_weights.py).
  launch_runtime = LaunchRuntime() if launch_supported else None
  # Lane change speed (cruise.lane_change_speed): the side radar tracks while the turn signal waits for a lane change.
  lane_change_speed = LaneChangeSpeed(CP, params) if longitudinal_supported and not CP.radarUnavailable else None
  radar_tracks_sock = messaging.sub_sock('radarTracks', conflate=True) if lane_change_speed is not None else None

  # the curve and turn speed caps of the last model frame: a change of those settings waits while one limits the speed
  curve_cap = nav_turn_cap = None
  while True:
    sm.update()
    if sm.updated['modelV2']:
      now_ns = time.monotonic_ns()
      if launch_runtime is not None:
        launch_runtime.select(sm["selfdriveState"].personality)
      if curve_preference is not None and (enabled := curve_preference.poll(sm, now_ns, busy=curve_cap is not None)) is not None:
        curve = CurveRuntime(curve_limits) if enabled else None
        _report_curve_setting(enabled, True)
      if nav_turn_preference is not None and (enabled := nav_turn_preference.poll(sm, now_ns, busy=nav_turn_cap is not None)) is not None:
        nav_turn = NavTurnRuntime(curve_limits) if enabled else None
        _report_curve_setting(enabled, True, NAV_TURN_SLOWDOWN_KEY)
      if navigation_sock is not None:
        try:
          navigation = messaging.recv_one_or_none(navigation_sock)
          if navigation is not None and nav_turn is not None:
            nav_turn.receive(navigation.kovaNavigation, navigation.logMonoTime)
          if navigation is not None and turn_ahead is not None:
            turn_ahead.receive(navigation.kovaNavigation, navigation.logMonoTime)
        except KjException:
          if nav_turn is not None:
            nav_turn.invalidate()
          if turn_ahead is not None:
            turn_ahead.invalidate()
      if radar_tracks_sock is not None:
        try:
          tracks = messaging.recv_one_or_none(radar_tracks_sock)
          if tracks is not None:
            lane_change_speed.receive_radar(tracks.radarTracks, tracks.logMonoTime)
        except KjException:
          lane_change_speed.receive_radar(None, 0)
      if speed_runtimes:
        # KOVA kova_limitexactimpl_1214 (janpoo 12/14 00:42:45, 00:49:36 '2. 같이 바꿔'): the speed camera (section) and bump caps on the
        # set speed's cluster basis (camera_runtime REMEASURE_MPS); the road limit cap as before. KOVA: 카메라·구간·방지턱만 설정 속도 비율.
        ratio = set_speed_ratio(sm['carState'])
        for runtime in (camera, bump):
          if runtime is not None:
            runtime.cluster_ratio = ratio
        for _ in range(CAMERA_BATCH_LIMIT):
          try:
            event = messaging.recv_one_or_none(camera_events)
            if event is not None:
              for runtime in speed_runtimes:
                runtime.update(event)
          except KjException:
            for runtime in speed_runtimes:
              runtime.invalidate()
            break
          if event is None:
            break
      cruise_speed = (camera_cruise_speed(sm, V_CRUISE_MAX, V_CRUISE_UNSET, CV.KPH_TO_MS)
                      if speed_runtimes or curve is not None or nav_turn is not None else None)
      camera_cap = camera.speed_cap(sm.logMonoTime['modelV2'], sm['carState'].vEgo, cruise_speed) if camera is not None else None
      if road_limit_follow is not None:
        road_limit_follow.poll()
      road_limit_cruise = road_limit_follow.cruise(cruise_speed, now_ns) if road_limit_follow is not None else None
      road_limit_cap = (road_limit.speed_cap(sm.logMonoTime['modelV2'], sm['carState'].vEgo, road_limit_cruise)
                        if road_limit is not None else None)
      bump_cap = bump.speed_cap(sm.logMonoTime['modelV2'], sm['carState'].vEgo, cruise_speed) if bump is not None else None
      nav_turn_cap = None
      nav_turn_eligible = False
      if nav_turn is not None:
        if cruise_speed is not None and nav_turn.eligible(sm, now_ns, cruise_speed):
          nav_turn_eligible = True
          nav_turn_cap = nav_turn.speed_cap(now_ns, sm['carState'].vEgo, sm['carState'].aEgo, cruise_speed)
        else:
          nav_turn.invalidate()
      curve_cap = None
      curve_eligible = False
      if curve is not None:
        if cruise_speed is not None and curve.eligible(sm, now_ns, cruise_speed):
          curve_eligible = True
          curve_cap = curve.speed_cap(sm, cruise_speed)
        else:
          curve.invalidate()
      turn_ahead_m = turn_ahead.distance(now_ns, sm['carState'].vEgo) if turn_ahead is not None else None
      # navigation guidance within 1 s (free_accel.guidance_known); the raise is the same without it since 12/07 (decision 5 = A)
      nav_known = turn_ahead.known(now_ns) if turn_ahead is not None else False
      longitudinal_planner.update(sm, camera_speed_cap=camera_cap, camera_eligible=camera is not None and cruise_speed is not None,
                                  curve_speed_cap=curve_cap, curve_eligible=curve_eligible, launch=launch_runtime, now_ns=now_ns,
                                  camera_decel_mps2=camera.cap_decel_mps2 if camera is not None else None,
                                  road_limit_speed_cap=road_limit_cap,
                                  road_limit_eligible=road_limit is not None and cruise_speed is not None,
                                  road_limit_decel_mps2=road_limit.cap_decel_mps2 if road_limit is not None else None,
                                  bump_speed_cap=bump_cap, bump_eligible=bump is not None and cruise_speed is not None,
                                  nav_turn_speed_cap=nav_turn_cap, nav_turn_eligible=nav_turn_eligible,
                                  lane_change_speed=lane_change_speed, turn_ahead_m=turn_ahead_m, nav_known=nav_known,
                                  # KOVA kova_limitsync2_1203: a recovery ramp back to the set speed (free road raise not held)
                                  camera_recovery=camera is not None and camera.cap_recovery,
                                  road_limit_recovery=road_limit is not None and road_limit.cap_recovery,
                                  bump_recovery=bump is not None and bump.cap_recovery)
      longitudinal_planner.publish(sm, pm)
      if live_profiles is not None:
        if (changed := live_profiles.poll(now_ns)) is not None:
          saved_profiles = changed  # KOVA kova_paramstree_1208
          pending_profiles = {kind: value for kind, value in changed.items() if value != profiles.get(kind, 0)}
        # KOVA kova_paramstree_1208: the road limit kind follows the driving personality of this frame while the sync is 2, else 0.
        # KOVA: 도로 제한은 이 프레임의 주행 성향 칸(동기화 2 일 때), 아니면 0.
        pending_profiles = road_limit_switch(pending_profiles, profiles, saved_profiles, received_personality(sm))
        ready = profile_switches(pending_profiles, {CAMERA_KIND: camera_cap, ROAD_LIMIT_KIND: road_limit_cap, BUMP_KIND: bump_cap})
        if ready:
          for kind, value in ready.items():
            profiles[kind] = value
            del pending_profiles[kind]
          if CAMERA_KIND in ready:
            camera = speed_runtime(CAMERA_KIND, {VEHICLE_SOURCE: STOCK_NAVI_DECEL_MPS2})
          if ROAD_LIMIT_KIND in ready:
            road_limit = speed_runtime(ROAD_LIMIT_KIND, {ROAD_LIMIT_SOURCE: STOCK_NAVI_DECEL_MPS2})
          if BUMP_KIND in ready:
            bump = speed_runtime(BUMP_KIND, None)
          speed_runtimes = [runtime for runtime in (camera, road_limit, bump) if runtime is not None]
          cloudlog.event("plannerd_profiles", profiles=dict(profiles))
          _report_profiles(profiles, start)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks()
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
