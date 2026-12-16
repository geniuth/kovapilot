#!/usr/bin/env python3
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient


from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper, DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.common.gps import get_gps_location_service
from openpilot.kovapilot.bridges.always_lateral_runtime import AlwaysLateralRuntime
from openpilot.kovapilot.bridges.auto_engage_runtime import AutoEngageRuntime, without_brake_sounds, without_engage_sound
from openpilot.kovapilot.bridges.driver_monitoring import monitoring_is_disabled
from openpilot.kovapilot.lateral.auto_lane_change import lane_change_blocked_alert
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoState, lead_go_event  # KOVA kova_leadgo_1207: 앞차 떠남 알림
from openpilot.kovapilot.bridges.steer_yield import steer_yield_alert, steer_yield_frames, without_empty_overrides  # KOVA kova_teslasoftovimpl_1211
from openpilot.kovapilot.config.longitudinal_personality import CruiseGapLevels, clamp_personality, get_longitudinal_personality
from openpilot.kovapilot.config.parked_setting import stopped_in_park
from openpilot.kovapilot.engagement.park_cancel_hold import (DASHCAM_MODE_PARAM, ParkCancelHold, ParkCancelHoldInputs,
                                                             dashcam_mode_after_hold)
from openpilot.kovapilot.myid4 import PROCESS_NAMES as MYID4_PROCESSES

from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.controls.lib.latcontrol_angle import angle_held_at_limit, get_angle_hold_limit, steer_saturated_alert
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose
from openpilot.selfdrive.selfdrived.events import Events, ET
from openpilot.selfdrive.selfdrived.helpers import ExcessiveActuationCheck
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager, set_offroad_alert

from openpilot.common.version import get_build_metadata
from openpilot.common.hardware import HARDWARE

REPLAY = "REPLAY" in os.environ
SIMULATION = "SIMULATION" in os.environ
TESTING_CLOSET = "TESTING_CLOSET" in os.environ

LONGITUDINAL_PERSONALITY_MAP = {v: k for k, v in log.LongitudinalPersonality.schema.enumerants.items()}

ThermalStatus = log.DeviceState.ThermalStatus
State = log.SelfdriveState.OpenpilotState
PandaType = log.PandaState.PandaType
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
SafetyModel = car.CarParams.SafetyModel
AlertLevel = log.DriverMonitoringState.AlertLevel
MonitoringPolicy = log.DriverMonitoringState.MonitoringPolicy

IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)

# KOVA kova_lcfix_1203 (cruise fault B, janpoo 12/03 09:27): with openpilot longitudinal engaged, a fresh pandaStates (sent
# after the carState of the engagement) without controlsAllowed for this many steps ends cruise at once (cruiseDisabled,
# cruise only: always-on steering keeps steering), instead of controlsMismatch after 200 steps (2 s). Drive 000007cf
# segment 78: panda blocked our SCC_CONTROL from 4729.639 s (pandaStates 0 at 4729.657 s) and the car set TCS ACCEnable 3
# (accFaulted, 'Cruise Fault: Restart the Car') at 4730.137 s, 0.48 s later, while we still thought we were engaged.
# The steps leave the normal end first: at the brake press of 4722.06 s the pandaStates 0 came 0.002 s before the
# carState with brakePressed (pedalPressed ends it quietly in that step).
# KOVA: 켜져 있는데 판다가 허락 0이면(켠 뒤에 온 판다 상태로 5번 잇따라) 2초 기다리지 않고 바로 가감속을 끔. 조향은 그대로.
PANDA_DISALLOWED_STEPS = 5


def car_cruise_without_openpilot(CS, enabled: bool) -> bool:
  """KOVA kova_cpufix_1203 (B, janpoo 12/03 08:13, like carrot): the car's cruise is on while openpilot is off.
  The stock check also counted every step of openpilot longitudinal (pcmCruise False) while engaged, where the car's
  cruise state is our own request coming back (Hyundai TCS ACC_REQ), so cruiseMismatch was logged on every drive after
  6 s. The 6 s, the event and its (absent) alert stay as they are.
  KOVA: 차 크루즈는 켜져 있는데 우리는 꺼져 있을 때만 셈(6초·이벤트 이름 그대로)."""
  return bool(CS.cruiseState.enabled and not enabled)


class SelfdriveD:
  # KOVA kova_cpufix_1203 (A1, janpoo 12/03 08:13): what update_events reads from managerState (2 a second), radarState
  # (20 a second) and pandaStates (10 a second) is looked at again only when SubMaster has a new message (a new reader
  # object); in between it is the same message, so the same values. The parameters (Params) are still read every time.
  # KOVA: 프로세스 목록·레이더 오류·판다 비교는 새 메시지가 왔을 때만 다시 봄(값은 전과 같음).
  _manager_state_msg = None
  _not_running_names: set[str] | frozenset[str] = frozenset()
  _radar_state_msg = None
  _radar_fault = False
  _panda_states_msg = None
  _panda_checks: tuple = ()
  # KOVA kova_lcfix_1203 (PANDA_DISALLOWED_STEPS); also set in __init__
  panda_disallowed_steps = 0
  car_state_mono = 0
  engaged_mono = 0
  # KOVA kova_cancel5sfix_1204 (update_dashcam_hold); also set in __init__
  dashcam_hold: ParkCancelHold | None = None
  dashcam_mode = False
  dashcam_mode_saved = False
  # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): longitudinalPlan.kovaLeadGo of the step before (update_events)
  # KOVA: 앞차 떠남 칸의 앞 걸음 값
  lead_go_prev = LeadGoState.none
  # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '3.A'): carState steps in a row of the steering pause with comma steering (update_events)
  # KOVA: 쉼·콤마 조향이 이어진 걸음 수
  steer_yield_frames = 0
  def __init__(self, CP=None):
    self.params = Params()

    # Ensure the current branch is cached, otherwise the first cycle lags
    build_metadata = get_build_metadata()

    if CP is None:
      cloudlog.info("selfdrived is waiting for CarParams")
      self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
      cloudlog.info("selfdrived got CarParams")
    else:
      self.CP = CP

    self.car_events = CarEvents(self.CP)

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None
    self.excessive_actuation_check = ExcessiveActuationCheck()
    self.excessive_actuation = self.params.get("Offroad_ExcessiveActuation") is not None
    self.big_model_loading = False
    self.big_model_active = False
    self.big_model_failed = False
    self.big_model_ready_t = 0.

    # Setup sockets
    self.pm = messaging.PubMaster(['selfdriveState', 'onroadEvents'])

    self.gps_location_service = get_gps_location_service(self.params)
    self.gps_packets = [self.gps_location_service]
    self.sensor_packets = ["accelerometer", "gyroscope"]
    self.camera_packets = ["narrowRoadCameraState", "cabinCameraState", "wideRoadCameraState"]

    # TODO: de-couple selfdrived with card/conflate on carState without introducing controls mismatches
    self.car_state_sock = messaging.sub_sock('carState', timeout=20)

    ignore = self.sensor_packets + self.gps_packets + ['alertDebug', 'lateralManeuverPlan']
    if SIMULATION:
      ignore += ['cabinCameraState', 'managerState']
    if REPLAY:
      # no vipc in replay will make them ignored anyways
      ignore += ['narrowRoadCameraState', 'wideRoadCameraState']
    self.sm = messaging.SubMaster(['deviceState', 'pandaStates', 'peripheralState', 'modelV2', 'extrinsicsCalibration',
                                   'carOutput', 'driverMonitoringState', 'longitudinalPlan', 'deviceMotion', 'lateralDelay',
                                   'managerState', 'vehicleParameters', 'radarState', 'lateralTorqueParameters',
                                   'controlsState', 'carControl', 'driverAssistance', 'alertDebug', 'userBookmark',
                                   'lateralManeuverPlan'] + \
                                   self.camera_packets + self.sensor_packets + self.gps_packets,
                                  ignore_alive=ignore, ignore_avg_freq=ignore,
                                  ignore_valid=ignore, frequency=int(1/DT_CTRL))

    # read params
    self.is_metric = self.params.get_bool("IsMetric")
    self.is_ldw_enabled = self.params.get_bool("IsLdwEnabled")
    self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")
    self.chestnut_loading = self.params.get_bool("ChestnutLoading")
    self.chestnut_active = self.params.get("ChestnutActive")
    openpilot_enabled = self.params.get_bool("OpenpilotEnabledToggle")

    car_recognized = self.CP.brand != 'mock'

    # cleanup old params
    if not self.CP.alphaLongitudinalAvailable:
      self.params.remove("AlphaLongitudinalEnabled")

    self.CS_prev = car.CarState.new_message()
    self.AM = AlertManager()
    self.events = Events()

    self.initialized = False
    self.enabled = False
    self.active = False
    self.mismatch_counter = 0
    self.panda_disallowed_steps = 0  # PANDA_DISALLOWED_STEPS
    self.car_state_mono = 0  # logMonoTime of the carState of this step
    self.engaged_mono = 0  # logMonoTime of the carState of the step that engaged
    self.cruise_mismatch_counter = 0
    self.last_steering_pressed_frame = 0
    self.angle_hold_limit = get_angle_hold_limit(self.CP)
    self.distance_traveled = 0
    self.last_functional_fan_frame = 0
    self.events_prev = []
    self.logged_comm_issue = None
    self.not_running_prev = None
    self.gap_levels = CruiseGapLevels(self.params, self.CP.carFingerprint)
    self.personality = clamp_personality(get_longitudinal_personality(self.params), self.gap_levels.levels)
    self.recalibrating_seen = False
    self.startup_cruise_checked = False
    self.dm_lockout_set = False
    self.dm_uncertain_alerted = False
    self.dm_disabled_prev = False
    self.state_machine = StateMachine()
    self.auto_engage = None if REPLAY or SIMULATION else AutoEngageRuntime(self.CP, self.params)
    self.always_lateral = None if self.CP.passive else AlwaysLateralRuntime(self.CP)
    # KOVA kova_cancel5sfix_1204: the dashcam mode this session started with (card read the same value) and its hold
    self.dashcam_mode = self.params.get_bool(DASHCAM_MODE_PARAM)
    self.dashcam_mode_saved = False
    self.dashcam_hold = None if REPLAY or SIMULATION else ParkCancelHold()
    self.rk = Ratekeeper(100, print_delay_threshold=None)

    # Determine startup event
    self.startup_event = EventName.startup if build_metadata.openpilot.comma_remote and build_metadata.tested_channel else EventName.startupMaster
    if HARDWARE.get_device_type() == 'mici':
      self.startup_event = None
    if not car_recognized:
      self.startup_event = EventName.startupNoCar
    elif car_recognized and self.CP.passive:
      self.startup_event = EventName.startupNoControl
    elif self.CP.secOcRequired and not self.CP.secOcKeyAvailable:
      self.startup_event = EventName.startupNoSecOcKey

    set_offroad_alert("Offroad_CarUnrecognized", not car_recognized)
    if not car_recognized and openpilot_enabled:
      self.events.add(EventName.carUnrecognized, static=True)
    elif self.CP.passive:
      self.events.add(EventName.dashcamMode, static=True)

  def update_events(self, CS):
    """Compute onroadEvents from carState"""

    self.events.clear()

    if self.sm['controlsState'].lateralControlState.which() == 'debugState':
      self.events.add(EventName.joystickDebug)
      self.startup_event = None

    loading = self.chestnut_loading
    if self.big_model_loading and not loading:
      self.big_model_ready_t = time.monotonic()
    self.big_model_loading = loading
    if self.big_model_loading:
      self.events.add(EventName.bigModelLoading)

    big_active = self.chestnut_active
    chestnut_present = self.sm['deviceState'].chestnutPresent
    model_unavailable = big_active is True and self.sm.seen['modelV2'] and not self.sm.alive['modelV2']
    big_failed = big_active is False or model_unavailable or (self.big_model_active and not chestnut_present)
    if big_failed and not self.big_model_failed:
      self.events.add(EventName.bigModelFailed)
      self.big_model_ready_t = time.monotonic()
    self.big_model_failed = big_failed

    # soft disable if the big model fails
    if big_active:
      self.big_model_active = True
    if not self.enabled and not model_unavailable:
      self.big_model_active = False

    if self.sm.recv_frame['lateralManeuverPlan'] > 0:
      self.events.add(EventName.lateralManeuver)
      self.startup_event = None
    elif self.sm.recv_frame['alertDebug'] > 0:
      self.events.add(EventName.longitudinalManeuver)
      self.startup_event = None

    # Add startup event
    if self.startup_event is not None:
      self.events.add(self.startup_event)
      self.startup_event = None

    # Don't add any more events if not initialized
    if not self.initialized:
      self.events.add(EventName.selfdriveInitializing)
      return

    # Check for user bookmark press
    if self.sm.updated['userBookmark']:
      prime_type = self.params.get("PrimeType")
      paired = prime_type is not None and int(prime_type) >= 0
      self.events.add(EventName.userBookmark if paired else EventName.userBookmarkNotPaired)

    # KOVA kova_cancel5sfix_1204: before the dashcam mode return below, so the same hold also turns it off
    self.update_dashcam_hold(CS)

    # Don't add any more events while in dashcam mode
    if self.CP.passive:
      return

    # Block resume if cruise never previously enabled
    resume_pressed = any(be.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for be in CS.buttonEvents)
    if not self.CP.pcmCruise and CS.vCruise > 250 and resume_pressed:
      self.events.add(EventName.resumeBlocked)

    # Handle DM
    dm_disabled = monitoring_is_disabled(self.sm)
    if dm_disabled and not self.dm_disabled_prev:
      set_offroad_alert("Offroad_DriverMonitoringUncertain", False)
      self.dm_uncertain_alerted = False
    self.dm_disabled_prev = dm_disabled
    if not self.CP.notCar and not dm_disabled:
      # Block engaging until lockout times out or ignition reset
      if self.sm['driverMonitoringState'].lockout and not self.dm_lockout_set:
        self.params.put_bool("DriverTooDistracted", True)
        self.dm_lockout_set = True
      elif not self.sm['driverMonitoringState'].lockout and self.dm_lockout_set:
        self.params.remove("DriverTooDistracted")
        self.dm_lockout_set = False
      # No entry conditions
      if self.sm['driverMonitoringState'].lockout or self.sm['driverMonitoringState'].alwaysOnLockout:
        self.events.add(EventName.tooDistracted)
      # Alerts
      vision_dm = self.sm['driverMonitoringState'].activePolicy == MonitoringPolicy.vision
      if self.sm['driverMonitoringState'].alertLevel == AlertLevel.one:
        self.events.add(EventName.driverDistracted1 if vision_dm else EventName.driverUnresponsive1)
      elif self.sm['driverMonitoringState'].alertLevel == AlertLevel.two:
        self.events.add(EventName.driverDistracted2 if vision_dm else EventName.driverUnresponsive2)
      elif self.sm['driverMonitoringState'].alertLevel == AlertLevel.three:
        self.events.add(EventName.driverDistracted3 if vision_dm else EventName.driverUnresponsive3)
      # Warn consistent DM uncertainty
      if self.sm['driverMonitoringState'].visionPolicyState.uncertainOffroadAlertPercent >= 100 and not self.dm_uncertain_alerted:
        set_offroad_alert("Offroad_DriverMonitoringUncertain", True)
        self.dm_uncertain_alerted = True

    # Add car events, ignore if CAN isn't valid
    if CS.canValid:
      # KOVA: the belt and door events depend on openpilot steering, cruise engaged or always-on lateral on (janpoo 11/30)
      steering_engaged = self.enabled or (self.always_lateral is not None and self.always_lateral.engaged)
      car_events = self.car_events.update(CS, self.CS_prev, self.sm['carControl'], steering_engaged, self.enabled).to_msg()
      self.events.add_from_msg(car_events)

      if self.CP.notCar:
        # wait for everything to init first
        if self.sm.frame > int(2. / DT_CTRL) and self.initialized:
          # body always wants to enable
          self.events.add(EventName.pcmEnable)

      # Disable on rising edge of accelerator or brake. Also disable on brake when speed > 0
      if (CS.gasPressed and not self.CS_prev.gasPressed and self.disengage_on_accelerator) or \
        (CS.brakePressed and (not self.CS_prev.brakePressed or not CS.standstill)) or \
        (CS.regenBraking and (not self.CS_prev.regenBraking or not CS.standstill)):
        self.events.add(EventName.pedalPressed)

      # Audible alert when stock cruise was already on at startup, since openpilot will cancel it
      if not self.startup_cruise_checked:
        self.startup_cruise_checked = True
        if CS.cruiseState.enabled and not self.events.contains(ET.ENABLE) and not REPLAY:
          self.events.add(EventName.startupCruiseCanceled)

    # Create events for temperature, disk space, and memory
    if self.sm['deviceState'].thermalStatus >= ThermalStatus.overheated:
      self.events.add(EventName.overheat)
    if self.sm['deviceState'].freeSpacePercent < 7 and not SIMULATION:
      self.events.add(EventName.outOfSpace)
    if self.sm['deviceState'].memoryUsagePercent > 90 and not SIMULATION:
      self.events.add(EventName.lowMemory)

    # Alert if fan isn't spinning for 5 seconds
    if self.sm['peripheralState'].pandaType != log.PandaState.PandaType.unknown:
      if self.sm['peripheralState'].fanSpeedRpm < 500 and self.sm['deviceState'].fanSpeedPercentDesired > 50:
        # allow enough time for the fan controller in the panda to recover from stalls
        if (self.sm.frame - self.last_functional_fan_frame) * DT_CTRL > 15.0:
          self.events.add(EventName.fanMalfunction)
      else:
        self.last_functional_fan_frame = self.sm.frame

    # Handle calibration status
    cal_status = self.sm['extrinsicsCalibration'].calStatus
    if cal_status != log.ExtrinsicsCalibration.Status.calibrated:
      if cal_status == log.ExtrinsicsCalibration.Status.uncalibrated:
        self.events.add(EventName.calibrationIncomplete)
      elif cal_status == log.ExtrinsicsCalibration.Status.recalibrating:
        if not self.recalibrating_seen:
          set_offroad_alert("Offroad_Recalibration", True)
        self.recalibrating_seen = True
        self.events.add(EventName.calibrationRecalibrating)
      else:
        self.events.add(EventName.calibrationInvalid)

    # Lane departure warning
    if self.is_ldw_enabled and self.sm.valid['driverAssistance']:
      if self.sm['driverAssistance'].leftLaneDeparture or self.sm['driverAssistance'].rightLaneDeparture:
        self.events.add(EventName.ldw)

    # ******************************************************************************************
    #  NOTE: To fork maintainers.
    #  Disabling or nerfing safety features will get you and your users banned from our servers.
    #  We recommend that you do not change these numbers from the defaults.
    if self.sm.updated['extrinsicsCalibration']:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated['deviceMotion']:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

    if self.calibrated_pose is not None and not self.CP.notCar:
      excessive_actuation = self.excessive_actuation_check.update(self.sm, CS, self.calibrated_pose)
      if not self.excessive_actuation and excessive_actuation is not None:
        set_offroad_alert("Offroad_ExcessiveActuation", True, extra_text=str(excessive_actuation))
        self.excessive_actuation = True

    if self.excessive_actuation:
      self.events.add(EventName.excessiveActuation)
    # ******************************************************************************************

    # Handle lane change
    auto_lane_change = self.sm['modelV2'].meta.kovaAutoLaneChange
    if auto_lane_change == log.KovaAutoLaneChange.returning:
      self.events.add(EventName.autoLaneChange)
    elif self.sm['modelV2'].meta.laneChangeState == LaneChangeState.preLaneChange:
      direction = self.sm['modelV2'].meta.laneChangeDirection
      if lane_change_blocked_alert(CS, self.sm['modelV2'].meta):
        self.events.add(EventName.laneChangeBlocked)
      elif auto_lane_change != log.KovaAutoLaneChange.none:
        self.events.add(EventName.autoLaneChange)
      else:
        if direction == LaneChangeDirection.left:
          self.events.add(EventName.preLaneChangeLeft)
        else:
          self.events.add(EventName.preLaneChangeRight)
    elif self.sm['modelV2'].meta.laneChangeState in (LaneChangeState.laneChangeStarting,
                                                    LaneChangeState.laneChangeFinishing):
      self.events.add(EventName.laneChange)

    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '3.A'): openpilot steering paused for the driver (carState.kovaSteerPause, Tesla HW4.5) more than
    # 3 s with comma steering on (carControl.latActive): the small silent "Yielding Steering" under every other alert
    # (kovapilot/bridges/steer_yield.py); false on every other car, carControl not read then
    # KOVA: 쉼이 콤마 조향 중 3초 넘으면 '핸들 양보 중'(다른 차는 늘 거짓)
    paused = bool(getattr(CS, "kovaSteerPause", False))
    lat_active = paused and bool(getattr(self.sm['carControl'], "latActive", False))
    self.steer_yield_frames = steer_yield_frames(self.steer_yield_frames, paused, lat_active)
    if steer_yield_alert(self.steer_yield_frames):
      self.events.add(EventName.kovaSteerYield)

    for safety_mismatch, rx_checks_invalid, relay_malfunction in self.panda_checks():
      # safety mismatch allows some time for pandad to set the safety mode and publish it back from panda
      if (safety_mismatch and self.sm.frame*DT_CTRL > 10.) or rx_checks_invalid or self.mismatch_counter >= 200:
        self.events.add(EventName.controlsMismatch)

      if relay_malfunction:
        self.events.add(EventName.relayMalfunction)

    # KOVA kova_lcfix_1203: panda took longitudinal control away while we are engaged (PANDA_DISALLOWED_STEPS)
    if self.panda_disallowed_steps >= PANDA_DISALLOWED_STEPS:
      self.events.add(EventName.cruiseDisabled)

    # Handle HW and system malfunctions
    # Order is very intentional here. Be careful when modifying this.
    # All events here should at least have NO_ENTRY and SOFT_DISABLE.
    num_events = len(self.events)

    if self.big_model_active and big_failed:
      self.events.add(EventName.bigModelFailed)

    not_running = self.not_running()
    if self.sm.recv_frame['managerState'] and len(not_running):
      if not_running != self.not_running_prev:
        cloudlog.event("process_not_running", not_running=not_running, error=True)
      self.not_running_prev = not_running
    if self.sm.recv_frame['managerState'] and not_running:
      self.events.add(EventName.processNotRunning)
    else:
      if not SIMULATION and not self.rk.lagging:
        if not self.sm.all_alive(self.camera_packets):
          self.events.add(EventName.cameraMalfunction)
        elif not self.sm.all_freq_ok(self.camera_packets):
          self.events.add(EventName.cameraFrameRate)
    if not REPLAY and self.rk.lagging:
      self.events.add(EventName.selfdrivedLagging)
    if self.CP.openpilotLongitudinalControl:
      if self.sm['radarState'].radarErrors.canError:
        self.events.add(EventName.canError)
      elif self.sm['radarState'].radarErrors.radarUnavailableTemporary:
        self.events.add(EventName.radarTempUnavailable)
      elif self.radar_fault():
        self.events.add(EventName.radarFault)
    if CS.canTimeout:
      self.events.add(EventName.canBusMissing)
    elif not CS.canValid:
      self.events.add(EventName.canError)

    # generic catch-all. ideally, a more specific event should be added above instead
    has_disable_events = self.events.contains(ET.NO_ENTRY) and (self.events.contains(ET.SOFT_DISABLE) or self.events.contains(ET.IMMEDIATE_DISABLE))
    no_system_errors = (not has_disable_events) or (len(self.events) == num_events)
    warmup_sec = 5.
    big_model_settling = self.big_model_loading or time.monotonic() < self.big_model_ready_t + warmup_sec
    if not self.sm.all_checks() and no_system_errors and not big_model_settling:  # the load holds modelV2 and friends back on purpose
      if not self.sm.all_alive():
        self.events.add(EventName.commIssue)
      elif not self.sm.all_freq_ok():
        self.events.add(EventName.commIssueAvgFreq)
      else:
        self.events.add(EventName.commIssue)

      logs = {
        'invalid': [s for s, valid in self.sm.valid.items() if not valid],
        'not_alive': [s for s, alive in self.sm.alive.items() if not alive],
        'not_freq_ok': [s for s, freq_ok in self.sm.freq_ok.items() if not freq_ok],
      }
      if logs != self.logged_comm_issue:
        cloudlog.event("commIssue", error=True, **logs)
        self.logged_comm_issue = logs
    else:
      self.logged_comm_issue = None

    if not self.CP.notCar and not big_model_settling:  # localization has nothing to work with during the load
      # the defaults of a message that was never received are not a localizer failure
      if self.sm.seen['deviceMotion'] and not self.sm['deviceMotion'].posenetOK:
        self.events.add(EventName.posenetInvalid)
      if self.sm.seen['deviceMotion'] and not self.sm['deviceMotion'].inputsOK:
        self.events.add(EventName.locationdTemporaryError)
      if (self.sm.seen['vehicleParameters'] and not self.sm['vehicleParameters'].valid and cal_status == log.ExtrinsicsCalibration.Status.calibrated and
          not TESTING_CLOSET and (not SIMULATION or REPLAY)):
        self.events.add(EventName.paramsdTemporaryError)

    # conservative HW alert. if the data or frequency are off, locationd will throw an error
    if any((self.sm.frame - self.sm.recv_frame[s])*DT_CTRL > 10. for s in self.sensor_packets):
      self.events.add(EventName.sensorDataInvalid)

    if not REPLAY:
      # Check for mismatch between openpilot and car's PCM
      cruise_mismatch = car_cruise_without_openpilot(CS, self.enabled)
      self.cruise_mismatch_counter = self.cruise_mismatch_counter + 1 if cruise_mismatch else 0
      if self.cruise_mismatch_counter > int(6. / DT_CTRL):
        self.events.add(EventName.cruiseMismatch)

    # Send a "steering required alert" if saturation count has reached the limit
    if CS.steeringPressed:
      self.last_steering_pressed_frame = self.sm.frame
    recent_steer_pressed = (self.sm.frame - self.last_steering_pressed_frame)*DT_CTRL < 2.0
    controlstate = self.sm['controlsState']
    lac = getattr(controlstate.lateralControlState, controlstate.lateralControlState.which())
    if lac.active and not recent_steer_pressed and not self.CP.notCar:
      clipped_speed = max(CS.vEgo, 0.3)
      actual_lateral_accel = controlstate.curvature * (clipped_speed**2)
      desired_lateral_accel = self.sm['modelV2'].action.desiredCurvature * (clipped_speed**2)
      undershooting = abs(desired_lateral_accel) / abs(1e-3 + actual_lateral_accel) > 1.2
      turning = abs(desired_lateral_accel) > 1.0
      # held at the angle limit (Hyundai CAN-FD angle): any speed, no lateral accel condition
      held_at_limit = (controlstate.lateralControlState.which() == 'angleState' and
                       angle_held_at_limit(self.angle_hold_limit, lac.steeringAngleDesiredDeg))
      # TODO: lac.saturated includes speed and other checks, should be pulled out
      if steer_saturated_alert(lac.saturated, undershooting, turning, held_at_limit):
        self.events.add(EventName.steerSaturated)

    # Check for FCW
    stock_long_is_braking = self.enabled and not self.CP.openpilotLongitudinalControl and CS.aEgo < -1.25
    model_fcw = self.sm['modelV2'].meta.hardBrakePredicted and not CS.brakePressed and not stock_long_is_braking
    planner_fcw = self.sm['longitudinalPlan'].fcw and self.enabled
    if (planner_fcw or model_fcw) and not self.CP.notCar:
      self.events.add(EventName.fcw)

    # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): the planner's state for a lead that left while the model said
    # stop (kovapilot/longitudinal/launch_profile.py) alerts once as it changes to 1 (the alert only) or to 2 (following it off);
    # the planner gives each at most once per stop. KOVA: 앞차 떠남 칸이 1·2로 바뀌는 순간에만 알림 한 번.
    lead_go = self.sm['longitudinalPlan'].kovaLeadGo
    if (lead_go_alert := lead_go_event(self.lead_go_prev, lead_go)) is not None:
      self.events.add(lead_go_alert)
    self.lead_go_prev = lead_go

    # GPS checks
    gps_ok = self.sm.recv_frame[self.gps_location_service] > 0 and (self.sm.frame - self.sm.recv_frame[self.gps_location_service]) * DT_CTRL < 2.0
    if not gps_ok and self.sm['deviceMotion'].inputsOK and (self.distance_traveled > 1500):
      self.events.add(EventName.noGps)
    if gps_ok:
      self.distance_traveled = 0
    self.distance_traveled += abs(CS.vEgo) * DT_CTRL

    # TODO: fix simulator
    if not SIMULATION or REPLAY:
      if self.sm['modelV2'].frameDropPerc > 1 and not big_model_settling:
        self.events.add(EventName.modeldLagging)

    self.update_personality(CS)

  def update_dashcam_hold(self, CS) -> None:
    """KOVA kova_cancel5sfix_1204 (janpoo 2026-12-04 15:41): cancel held 5 s in Park saves the other dashcam mode
    (DASHCAM_MODE_PARAM, kept until the same hold turns it off) and requests the onroad cycle, card applies it at the new
    start (engagement/park_cancel_hold.py). Both writes are non-blocking like DriverTooDistracted above (the 100 Hz loop
    goes on), and the one Params write thread puts them on disk in this order, so the new start reads the new value.
    KOVA: P에서 취소 5초 → 대시캠 저장값을 바꾸고 다시 띄움(약 1초). 이번 시동에 한 번만."""
    if self.dashcam_hold is None:
      return
    if self.sm.updated['carControl'] and self.sm['carControl'].cruiseControl.cancel:
      self.dashcam_hold.record_cancel_request(self.sm.logMonoTime['carControl'] / 1e9)
    held = self.dashcam_hold.update(ParkCancelHoldInputs(
      now=time.monotonic(), event_time=self.car_state_mono / 1e9, can_valid=CS.canValid,
      parked=stopped_in_park(CS) and not self.enabled, cruise_engaged=CS.cruiseState.enabled, brand=self.CP.brand,
      buttons=tuple((str(be.type), be.pressed) for be in CS.buttonEvents),
    ))
    if not held or self.dashcam_mode_saved:
      return
    value = dashcam_mode_after_hold(self.dashcam_mode, self.CP.passive)
    cloudlog.event("kova_dashcam_hold", dashcam_mode=self.dashcam_mode, passive=self.CP.passive, saved=value)
    if value is None:
      return
    self.params.put_bool(DASHCAM_MODE_PARAM, value)
    self.params.put_bool("OnroadCycleRequested", True)
    self.dashcam_mode_saved = True

  def not_running(self) -> set[str] | frozenset[str]:
    """The processes that should run and do not, from the current managerState (looked at once per message)."""
    msg = self.sm['managerState']
    if msg is not self._manager_state_msg:
      self._not_running_names = {p.name for p in msg.processes if not p.running and p.shouldBeRunning
                                 and p.name not in MYID4_PROCESSES}  # phone monitoring only, never a driving fault
      self._manager_state_msg = msg
    return self._not_running_names

  def radar_fault(self) -> bool:
    """Any radar error of the current radarState (looked at once per message)."""
    msg = self.sm['radarState']
    if msg is not self._radar_state_msg:
      self._radar_fault = any(msg.radarErrors.to_dict().values())
      self._radar_state_msg = msg
    return self._radar_fault

  def panda_checks(self) -> tuple:
    """(safety mismatch, rx checks invalid, relay malfunction) of each panda of the current pandaStates (once per message)."""
    pandas = self.sm['pandaStates']
    if pandas is not self._panda_states_msg:
      checks = []
      for i, pandaState in enumerate(pandas):
        # All pandas must match the list of safetyConfigs, and if outside this list, must be silent or noOutput
        if i < len(self.CP.safetyConfigs):
          safety_mismatch = pandaState.safetyModel != self.CP.safetyConfigs[i].safetyModel or \
                            pandaState.safetyParam != self.CP.safetyConfigs[i].safetyParam or \
                            pandaState.alternativeExperience != self.CP.alternativeExperience
        else:
          safety_mismatch = pandaState.safetyModel not in IGNORED_SAFETY_MODES
        checks.append((safety_mismatch, pandaState.safetyRxChecksInvalid,
                       log.PandaState.FaultType.relayMalfunction in pandaState.faults))
      self._panda_checks = tuple(checks)
      self._panda_states_msg = pandas
    return self._panda_checks

  def update_personality(self, CS):
    # Decrement personality on distance button press. A car that reported its own gap level 4 has four levels and
    # follows the car's own level one to one; every other car keeps the three stock levels.
    if self.CP.openpilotLongitudinalControl:
      car_personality = self.gap_levels.update(CS.pcmCruiseGap)
      if any(not be.pressed and be.type == ButtonType.gapAdjustCruise for be in CS.buttonEvents):
        self.set_personality(self.gap_levels.next_personality(self.personality))
      elif car_personality is not None and car_personality != self.personality:
        self.set_personality(car_personality)

  def set_personality(self, personality):
    self.personality = personality
    self.params.put('LongitudinalPersonality', self.personality)
    self.events.add(EventName.personalityChanged)

  def data_sample(self):
    _car_state = messaging.recv_one(self.car_state_sock)
    CS = _car_state.carState if _car_state else self.CS_prev
    if _car_state:
      self.car_state_mono = _car_state.logMonoTime

    self.sm.update(0)

    if not self.initialized:
      all_valid = CS.canValid and self.sm.all_checks()
      timed_out = self.sm.frame * DT_CTRL > 6.
      if all_valid or timed_out or (SIMULATION and not REPLAY):
        available_streams = VisionIpcClient.available_streams("camerad", block=False)
        if VisionStreamType.VISION_STREAM_NARROW_ROAD not in available_streams:
          self.sm.ignore_alive.append('narrowRoadCameraState')
          self.sm.ignore_valid.append('narrowRoadCameraState')
        if VisionStreamType.VISION_STREAM_WIDE_ROAD not in available_streams:
          self.sm.ignore_alive.append('wideRoadCameraState')
          self.sm.ignore_valid.append('wideRoadCameraState')

        if REPLAY and any(ps.controlsAllowed for ps in self.sm['pandaStates']):
          self.state_machine.state = State.enabled

        self.initialized = True
        cloudlog.event(
          "selfdrived.initialized",
          dt=self.sm.frame*DT_CTRL,
          timeout=timed_out,
          canValid=CS.canValid,
          invalid=[s for s, valid in self.sm.valid.items() if not valid],
          not_alive=[s for s, alive in self.sm.alive.items() if not alive],
          not_freq_ok=[s for s, freq_ok in self.sm.freq_ok.items() if not freq_ok],
          error=True,
        )

    # When the panda and selfdrived do not agree on controls_allowed
    # we want to disengage openpilot. However the status from the panda goes through
    # another socket other than the CAN messages and one can arrive earlier than the other.
    # Therefore we allow a mismatch for two samples, then we trigger the disengagement.
    if not self.enabled:
      self.mismatch_counter = 0

    # All pandas not in silent mode must have controlsAllowed when openpilot is enabled
    disallowed = self.enabled and any(not ps.controlsAllowed for ps in self.sm['pandaStates']
                                      if ps.safetyModel not in IGNORED_SAFETY_MODES)
    if disallowed:
      self.mismatch_counter += 1

    # KOVA kova_lcfix_1203 (PANDA_DISALLOWED_STEPS): only with our longitudinal active (not preEnabled) and a pandaStates
    # sent after the carState of the engagement (one sampled before it may still show the panda before the engagement)
    fresh = self.sm.logMonoTime['pandaStates'] > self.engaged_mono
    if disallowed and self.active and fresh and self.CP.openpilotLongitudinalControl:
      self.panda_disallowed_steps += 1
    else:
      self.panda_disallowed_steps = 0

    return CS

  def update_alerts(self, CS, quiet_brake: bool = False, quiet_engage: bool = False):
    clear_event_types = set()
    if ET.WARNING not in self.state_machine.current_alert_types:
      clear_event_types.add(ET.WARNING)
    if self.enabled:
      clear_event_types.add(ET.NO_ENTRY)

    pers = LONGITUDINAL_PERSONALITY_MAP[self.personality]
    alerts = self.events.create_alerts(self.state_machine.current_alert_types, [self.CP, CS, self.sm, self.is_metric,
                                                                                self.state_machine.soft_disable_timer, pers])
    if quiet_brake:
      alerts = without_brake_sounds(alerts)
    if quiet_engage:
      alerts = without_engage_sound(alerts)
    # KOVA kova_teslasoftovimpl_1211: while "Yielding Steering" is in the list the empty override placeholders do not compete with it
    # KOVA: '핸들 양보 중' 동안 빈 덮어쓰기 자리(글·소리 0)는 목록에서만 뺌(steer_yield.py)
    alerts = without_empty_overrides(alerts)
    self.AM.add_many(self.sm.frame, alerts)
    self.AM.process_alerts(self.sm.frame, clear_event_types)

  def publish_selfdriveState(self, CS):
    # selfdriveState
    ss_msg = messaging.new_message('selfdriveState')
    ss_msg.valid = True
    ss = ss_msg.selfdriveState
    ss.enabled = self.enabled
    ss.active = self.active
    ss.state = self.state_machine.state
    ss.engageable = not self.events.contains(ET.NO_ENTRY)
    ss.personality = self.personality
    ss.personalityLevels = self.gap_levels.levels
    if self.always_lateral is not None:
      ss.alwaysOnLateralEngaged = self.always_lateral.engaged
      ss.alwaysOnLateralActive = self.always_lateral.active
      ss.alwaysOnLateralDriverOff = self.always_lateral.driver_off
    ss.kovaPreparing = self.auto_engage is not None and self.auto_engage.preparing

    ss.alertText1 = self.AM.current_alert.alert_text_1
    ss.alertText2 = self.AM.current_alert.alert_text_2
    ss.alertSize = self.AM.current_alert.alert_size
    ss.alertStatus = self.AM.current_alert.alert_status
    ss.alertType = self.AM.current_alert.alert_type
    ss.alertSound = self.AM.current_alert.audible_alert
    ss.alertHudVisual = self.AM.current_alert.visual_alert

    self.pm.send('selfdriveState', ss_msg)

    # onroadEvents - logged every second or on change
    if (self.sm.frame % int(1. / DT_CTRL) == 0) or (self.events.names != self.events_prev):
      ce_send = messaging.new_message('onroadEvents', len(self.events))
      ce_send.valid = True
      ce_send.onroadEvents = self.events.to_msg()
      self.pm.send('onroadEvents', ce_send)
    self.events_prev = self.events.names.copy()

  def step(self):
    CS = self.data_sample()
    self.update_events(CS)
    if self.auto_engage is not None:
      # set by params_thread; pedal resume does not start on an accelerator press when it disengages
      self.auto_engage.disengage_on_accelerator = getattr(self, "disengage_on_accelerator", False)
    # the car events' own enable (the driver SET/RES release, pcmEnable), before the automatic request is added
    driver_enable = self.events.contains(ET.ENABLE)
    if self.auto_engage is not None and self.auto_engage.update(
      CS, self.sm, self.events, initialized=self.initialized, enabled=self.enabled, now_ns=time.monotonic_ns(),
      lateral_engaged=self.always_lateral is not None and self.always_lateral.engaged,
    ):
      self.events.add(EventName.buttonEnable)
    # KOVA: comma is getting ready after ignition until it can engage (janpoo 11/30 08:45)
    if self.auto_engage is not None and self.auto_engage.preparing:
      self.events.add(EventName.commaPreparing)
    was_enabled = self.enabled
    if not self.CP.passive and self.initialized:
      self.enabled, self.active = self.state_machine.update(self.events)
    if self.enabled and not was_enabled:
      self.engaged_mono = self.car_state_mono  # PANDA_DISALLOWED_STEPS: pandaStates after this one count
    if self.always_lateral is not None:
      self.always_lateral.update(CS, self.sm, self.events, self.enabled)
    # KOVA: with the automatic engagement on, the brake ending cruise plays no sound
    quiet_brake = self.auto_engage is not None and self.auto_engage.quiet_brake_disengage(
      CS, self.events, was_enabled=was_enabled, enabled=self.enabled)
    # KOVA: comma engaging by itself (brake release, accelerator, first start) plays no engage sound (janpoo 12/02 15:36)
    quiet_engage = self.auto_engage is not None and self.auto_engage.quiet_automatic_engage(
      driver_enable=driver_enable, was_enabled=was_enabled, enabled=self.enabled)
    self.update_alerts(CS, quiet_brake, quiet_engage)

    self.publish_selfdriveState(CS)

    self.CS_prev = CS

  # file reads can block for 100+ ms when the disk is busy, so keep them off the 100 Hz loop
  def params_thread(self, evt):
    while not evt.is_set():
      self.chestnut_loading = self.params.get_bool("ChestnutLoading")
      self.chestnut_active = self.params.get("ChestnutActive")
      self.is_metric = self.params.get_bool("IsMetric")
      self.is_ldw_enabled = self.params.get_bool("IsLdwEnabled")
      self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")
      self.personality = clamp_personality(get_longitudinal_personality(self.params), self.gap_levels.levels)
      time.sleep(0.1)

  def run(self):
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
  config_realtime_process(5, Priority.CTRL_HIGH)  # KOVA kova_cpufix_1203 (배치 C): core 5 with controlsd; the UI moved to core 6
  s = SelfdriveD()
  s.run()

if __name__ == "__main__":
  main()
