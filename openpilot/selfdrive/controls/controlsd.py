#!/usr/bin/env python3
import math
from numbers import Number

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.bridges.driver_monitoring import monitoring_is_disabled
from openpilot.kovapilot.bridges.always_lateral_runtime import steering_requested
from openpilot.kovapilot.hud.navigation import navigation_active
from openpilot.kovapilot.hud.lane_change_display import lane_change_display
from openpilot.kovapilot.hud.lane_display import LaneLineDisplay, lka_icon_lines_seen
from openpilot.kovapilot.hud.vw_meb_cluster import cluster_fields, vw_meb_cluster_enabled
from openpilot.kovapilot.lateral.lane_centering import CenteringIcon
from openpilot.kovapilot.lateral.lane_departure_haptic import LaneDepartureHaptic
from openpilot.kovapilot.longitudinal.standstill_hold import StandstillHold, cut_in_speed, hold_available, hold_inputs

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, angle_steer_limited, get_angle_command_filter
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance', 'kovaNavigation', 'radarState'],
                                  poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])
    self.lane_lines = LaneLineDisplay()
    self.lane_centering_icon = CenteringIcon()
    # KOVA kova_ldwvib_1209: the lane departure haptic judgement, only with its flag in this start's CarParams. KOVA: 차선 이탈 진동
    self.lane_departure_haptic = LaneDepartureHaptic(self.CP)
    # KOVA VW MEB cluster (carrotpilot port): the speed sign, navigation events and lead distance on the ID.4 cluster
    self.vw_meb_cluster = vw_meb_cluster_enabled(self.CP)

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP)
    self.VM = VehicleModel(self.CP)
    # KOVA kova_hillhold_fix_1201: comma holds the standing car on a slope (kovapilot/longitudinal/standstill_hold.py)
    self.standstill_hold = StandstillHold() if hold_available(self.CP) else None
    self.LaC: LatControl
    # KOVA: the angle request after the carcontroller's own low speed smoothing (None: the car does not smooth it)
    self.angle_command_filter = get_angle_command_filter(self.CP, DT_CTRL)
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if self.CP.lateralTuning.which() == 'torque':
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    ss = self.sm['selfdriveState']
    # KOVA always-on lateral steers without openpilot engaged, never at standstill. Steering turned off with the LFA button
    # (alwaysOnLateralDriverOff) stays off while cruise is engaged: cruise drives without steering (janpoo 11/29 22:06)
    CC.latActive = steering_requested(ss) and \
                   not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or (self.CP.steerAtStandstill and ss.active))
    # KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): always-on lateral is engaged (also paused) - the car controller
    # of an LFA-only car (CarParams.kovaFlags ALWAYS_ON_LATERAL_LFA_ONLY) treats the panda flag as always-on lateral only while this is set.
    # KOVA kova_lfabtn_1208: 항시 조향 켜짐(쉼 포함)을 차 쪽에 알림 — LFA 로만 켜는 차는 이 칸일 때만 항시 조향으로 봄.
    CC.kovaAlwaysOnLateralEngaged = bool(getattr(ss, "alwaysOnLateralEngaged", False))
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and self.CP.openpilotLongitudinalControl
    # KOVA kova_stopaeb2_1206 E1: the planner brakes for a standing lead it may hit; with longitudinal active (no accelerator, no
    # brake, engaged) the car controller sends that request down at jerk 10 (opendbc hyundaicanfd.py STOPPED_LEAD_JERK)
    CC.kovaStoppedLeadBrake = CC.longActive and bool(getattr(long_plan, "kovaStoppedLeadBrake", False))

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right
    # KOVA steering.auto_blinker: the turn signal openpilot lights (kovapilot/navigation/nav_blinker.py), only from a live modeld
    if self.sm.alive['modelV2']:
      # KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): leftHold / rightHold light that side too and mark it the
      # driver's (kovaTurnSignalHold: the car holds it by ADRV_0x1ea). KOVA kova_adrvhold2_1209: 유지 값도 그 쪽·운전자 것 표시.
      kova_turn_signal = model_v2.meta.kovaTurnSignal
      CC.kovaLeftTurnSignal = kova_turn_signal in (log.KovaTurnSignal.left, log.KovaTurnSignal.leftHold)
      CC.kovaRightTurnSignal = kova_turn_signal in (log.KovaTurnSignal.right, log.KovaTurnSignal.rightHold)
      CC.kovaTurnSignalHold = kova_turn_signal in (log.KovaTurnSignal.leftHold, log.KovaTurnSignal.rightHold)
      # KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A'): the hold after a lane change the driver ended during the
      # Tesla steering pause (modelV2.meta.kovaSteerHold), with comma steering only; the Tesla car controller keeps its pause,
      # every other car ignores it
      # KOVA kova_teslasoftovimpl_1211 4차: 붙듦 — 살아 있는 modeld·콤마 조향 중일 때만, 테슬라 쉼 비트 차만 씀
      CC.kovaSteerHold = CC.latActive and bool(getattr(model_v2.meta, "kovaSteerHold", False))

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    if self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
    else:
      new_desired_curvature = model_v2.action.desiredCurvature if CC.latActive else self.curvature
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll)
    lat_delay = self.sm["lateralDelay"].lateralDelay + LAT_SMOOTH_SECONDS

    actuators.curvature = self.desired_curvature
    steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                     self.steer_limited_by_safety, self.desired_curvature,
                                                     curvature_limited, lat_delay)
    actuators.torque = float(steer)
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()
    if self.standstill_hold is not None:
      CC.kovaStandstillHold = self.standstill_hold.update(hold_inputs(
        self.sm.logMonoTime['carState'], CS, CC,
        stopping=self.LoC.long_control_state == car.CarControl.Actuators.LongControlState.stopping,
        has_lead=self.sm['longitudinalPlan'].hasLead,
        # KOVA kova_lead2_1202: the cut-in car (radarState leadTwo) for the standstill hold's start (decision 2 B)
        cut_in_v=cut_in_speed(self.sm, self.sm.logMonoTime['carState']),
      ))

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    # KOVA: the cluster LFA icon is hidden while the driver keeps the steering off with the LFA button
    hudControl.lateralOff = self.sm['selfdriveState'].alwaysOnLateralDriverOff
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual
    # KOVA: cluster NAV icon (green with openpilot longitudinal engaged, see kovapilot/hud/navigation.py)
    hudControl.navigationActive = navigation_active(self.sm['kovaNavigation'], self.sm.logMonoTime['kovaNavigation'],
                                                    self.sm.logMonoTime['carState'])

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    # KOVA: cluster lane lines and lane change icons (kovapilot/hud/lane_display.py)
    model = self.sm['modelV2']
    hudControl.leftLaneLineSeen, hudControl.rightLaneLineSeen = self.lane_lines.update(model.laneLineProbs)
    hudControl.leftLaneChangeAvailable = model.meta.kovaLaneChangeAvailableLeft
    # KOVA kova_lkaicona_1203 (janpoo 12/03 10:35, plan A): the cluster LKA icon green while openpilot steers with both
    # lane lines seen (more than 1 s), gray otherwise, with steering.lane_centering on or off (kovapilot/hud/lane_display.py)
    hudControl.laneCentering = self.lane_centering_icon.update(
      CC.latActive, self.sm.alive['modelV2'] and lka_icon_lines_seen(model.laneLineProbs))
    hudControl.rightLaneChangeAvailable = model.meta.kovaLaneChangeAvailableRight
    # KOVA kova_lcdisplay_1205 (janpoo 12/05 15:52 '1. B', 16:13): the cluster lane change arrows and target lane while openpilot
    # steers, from the same lane change state as CC.left/rightBlinker above (kovapilot/hud/lane_change_display.py); the KovaLink
    # gateway sends these fields as they are (telemetry clusterLaneChange)
    (hudControl.leftLaneChangeArrow, hudControl.rightLaneChangeArrow,
     hudControl.leftLaneChangeTarget, hudControl.rightLaneChangeTarget) = lane_change_display(
      CC.latActive, CS.leftBlinker, CS.rightBlinker, model.meta.laneChangeState, model.meta.laneChangeDirection)
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture
    # KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): with the lane departure haptic flag
    # (this start, card) the lane departure fields come from the kova judgement (kovapilot/lateral/lane_departure_haptic.py: 30 km/h,
    # no turn signal for 5 s, no lane change, openpilot not steering or the driver turning the wheel; 1 s per side then 3 s rest) in
    # place of the stock values above, for the car's wheel vibration. Flag off: nothing here (as before).
    # KOVA kova_ldwvib_1209: 차선 이탈 진동 비트 켬이면 위 순정 값 대신 kova 판단 값(쪽마다 1초 울림·3초 쉼), 끔이면 아무것도 안 함.
    # (getattr: some tests build Controls without __init__. KOVA: __init__ 없이 만든 Controls 도 그대로)
    lane_departure_haptic = getattr(self, "lane_departure_haptic", None)
    if lane_departure_haptic is not None and lane_departure_haptic.enabled:
      hudControl.leftLaneDepart, hudControl.rightLaneDepart = lane_departure_haptic.update(CS, CC, model)

    # KOVA VW MEB cluster (carrotpilot port, kovapilot/hud/vw_meb_cluster.py): read only, opendbc draws it in ACC_19
    if getattr(self, "vw_meb_cluster", False):
      (hudControl.leadDistance, hudControl.naviSpeedLimit, hudControl.naviEventType, hudControl.naviEventSpeed,
       hudControl.leadLimiting) = cluster_fields(self.sm['longitudinalPlan'], self.sm['radarState'], self.sm['kovaNavigation'],
                                                 self.sm.logMonoTime['kovaNavigation'], self.sm.logMonoTime['carState'], model)

    # KOVA kova_takectlfix_1201: the Hyundai angle carcontroller smooths the request at low speed before its limits, so
    # the sent angle is compared with the smoothed request; the smoothing delay alone is not limited by safety (7bf
    # segment 4, 'take control' turning at 36 km/h). Lateral accel, rate and 175 degree limits still count.
    angle_command = CC.actuators.steeringAngleDeg
    if self.angle_command_filter is not None:
      angle_command = self.angle_command_filter.update(CC.latActive, CS.vEgo, CS.steeringAngleDeg, angle_command)

    if self.sm['selfdriveState'].active or self.sm['selfdriveState'].alwaysOnLateralActive:
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = angle_steer_limited(angle_command, CO.actuatorsOutput.steeringAngleDeg)
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool((not monitoring_is_disabled(self.sm) and self.sm['driverMonitoringState'].noResponseForceDecel) or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  config_realtime_process(5, Priority.CTRL_HIGH)  # KOVA kova_cpufix_1203 (배치 C): core 5 with selfdrived; core 6 has the UI, plannerd, radard, camerad
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
