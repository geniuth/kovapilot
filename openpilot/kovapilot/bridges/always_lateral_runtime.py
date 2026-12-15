"""Always-on lateral (steering.always_on): steering assist that outlives cruise.

Panda safety (ALT_EXP_ALWAYS_ON_LATERAL) allows lateral commands without cruise after a
driver engagement while the car moves and the RX checks are valid, also while the driver brakes.
This runtime owns the openpilot side, which must stay within that permission:

- arm: a cruise engagement (openpilot enabled rising edge), or the LFA button where the
  safety mode reads it (Hyundai/Kia/Genesis CAN FD). Refused while an entry block is present.
- LFA button while steering (always-on lateral or engaged cruise): steering off, also while cruise is engaged (cruise then
  drives without steering, driver_off, selfdriveState.alwaysOnLateralDriverOff; the cluster hides the LFA icon), until
  the next LFA press turns it on again (janpoo 11/29 22:06 "lfa를 눌렀을 때 없어지면 돼 ... 꺼진 상태에서 켜면 다시 녹색으로";
  sunnypilot MADS: LFA with cruise engaged is manualSteeringRequired, lateral off and cruise on). A new cruise engagement
  turns it on again, like any steering that is off (vault 10-Rules/FEATURE_DEFINITIONS.md: "크루즈가 켜질 때 조향이 꺼져
  있으면 같이 켠다"). Before, with cruise engaged the press only disarmed always-on lateral and cruise kept steering.
- disarm (needs a new request): LFA button again, a system or steering fault (as
  openpilot would soft or immediately disable), terminal driver monitoring alert or lockout,
  or panda safety blocking our steering frames in two pandaStates intervals in a row (copies of stock frames that panda
  drops by design, counted in carState.copyTxRejected, are not our steering: in the 11/29 drive they alone turned it off
  8 times; in 000007b0 the uncounted camera MDPS mirror copies 0xEA twice, opendbc now counts them).
- alert: turned off by the driver (LFA button) it shows the small "Always-on Steering Off" with the short disengage
  sound; any other cause, also a real fault at the same moment as a gear change, warns with "TAKE CONTROL" (janpoo 11/28).
- a gear change to N, P or R alone pauses it silently and it resumes back in Drive, whatever the automatic cruise
  setting (janpoo 11/29, vault 10-Rules/FEATURE_DEFINITIONS.md; before only with the automatic engagement on). sunnypilot
  MADS pauses in wrongGear/reverseGear and resumes (mads.py:128-133, state.py paused); carrot steers whenever the gear is
  a driving gear (controlsd.py lateral_control_allowed). panda keeps its lateral engagement over the gear change and
  still needs the car moving.
- the driver's belt or door is a driver condition, not a fault (janpoo 11/30, engagement/driver_condition.py): stopped
  (P, R, N or standing still) it pauses silently like the gear change and resumes with the belt latched, the door closed
  and Drive; driving it keeps steering, the car events only warn. Before (7391d8f1e, 11/28) any SOFT_DISABLE was a
  fault, so unlatching the belt in Park turned it off with "TAKE CONTROL" (000007b5 4516.05 s, 000007b1, 000007b2).
- pause (resumes by itself): regen braking, and in controlsd standstill and steering faults that openpilot only warns
  about. The brake pedal ends cruise (longitudinal) only; steering continues while the driver brakes.
- the driver's steering never pauses it, the same single path as with cruise engaged (kova_handover_1201, janpoo 12/01
  21:31 "핸들을 잡을 때 운전자와 콤마와의 힘싸움 ... 자연스럽게 인계되고 자연스럽게 조향에 개입", 21:33 plan approved; vault
  10-Rules/FEATURE_DEFINITIONS.md): steering stays on and the Hyundai angle carcontroller hands the wheel over along one
  smooth curve of the driver torque (lower torque ceiling, command closer to the wheel) and takes it back slowly after the
  release. Before, steeringPressed paused it: in 000007c2 and 000007c3 the steering stopped within 0.01 s of
  steeringPressed 45 times (the MDPS torque ceiling from about 0.54 to 0 in one frame, the cluster LFA icon green to
  white), came back 0.85 to 3.6 s after the release and then moved the command at 100 deg/s (90th percentile 424 deg/s).
  The nudge toward a lane change (000007c3 16:48:50.43, the reason for the cd892f852 exception) is covered by this too;
  steering against an automatic lane change still ends it (AutoLaneChange opposite_steer), as with cruise engaged.
  KOVA: 상시 조향만 켜진 때도 핸들을 잡으면 조향을 멈추지 않는다(크루즈 켜진 때와 같은 한 길). 힘만 매끄럽게 줄이고 놓으면 천천히 돌려받는다.
- KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): the LFA button turns comma steering on and off whatever the
  setting on the cars whose panda reads it (CarParams.kovaFlags ALWAYS_ON_LATERAL_LFA_ONLY with the setting off, the panda flag set as
  with it on). There a cruise engagement does not arm always-on lateral: cruise steers and its steering ends with cruise, as
  without the flag. The LFA button arms it by the same rules as with the setting on (no entry block) and it then outlives
  cruise; the LFA button while cruise steers turns the steering off (driver_off, cruise drives on) and the next press arms
  always-on lateral. A new cruise engagement turns the steering off by the LFA button on again, also with the setting off
  (vault 10-Rules/FEATURE_DEFINITIONS.md "크루즈가 켜질 때 조향이 꺼져 있으면 같이 켠다"). Pause, disarm and alerts are unchanged.
  KOVA kova_lfabtn_1208: 설정 끔 CAN FD 차 — 크루즈 켜짐은 항시 조향을 켜지 않고(크루즈 조향은 크루즈와 같이 꺼짐), LFA 버튼은 켬과
  같은 규칙으로 항시 조향을 켬(크루즈가 꺼져도 이어 감). 크루즈 조향 중 LFA = 조향만 꺼짐, 다음 LFA = 항시 조향 켬. 새 크루즈 켜짐은
  LFA 로 끈 조향을 다시 켬(끔에서도). 쉼·꺼짐·알림은 그대로.
- KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A):
  on a Hyundai/Kia CAN car with stock longitudinal (CarParams flag HYUNDAI_CAN_MAIN_STEER, vehicle/can_main_steer.py) the
  cruise MAIN is the steering switch, also with the setting off: the MAIN turning on asks for always-on lateral like the LFA
  button - at once after a driver MAIN press (also waiting in P or R or for an entry block to go), after our MAIN press (always-on
  steering or the automatic cruise on) at the first accelerator press or release 20 s into Drive (decision 1 B, the CAN FD
  automatic cruise first start, DriveStartWait), earlier with SET or the MAIN turned off and on by the driver - and the MAIN
  turning off turns it off like the LFA button, with its small alert (decision 2 A). A cruise engagement arms it as before, so
  the steering outlives the cruise ended by the brake or CANCEL; the gear, belt and door pauses are unchanged. The LFA (LDW)
  button of a car that has it (HAS_LDA_BUTTON) works as on CAN FD, except the cars waiting for their signal in a log.
  KOVA kova_canmain_1209: CAN 차 MAIN = 조향 스위치(설정 끔에도). 운전자 MAIN 켜짐 = 곧바로(P·R·진입 막힘이면 풀릴 때까지), 콤마 MAIN =
  D 20초 뒤 첫 가속 페달 밟음/뗌(①B, 그 전 SET·MAIN 다시 = 곧바로), MAIN 꺼짐 = LFA 처럼 끔·작은 알림(②A). 크루즈로 켠 조향은 브레이크·
  CANCEL 뒤에도 이어 감, 기어·벨트·문 쉼 그대로. LFA(LDW) 버튼 있는 차는 CAN FD 처럼(신호 확인 전 차 빼고).
- KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A):
  the same on a Hyundai/Kia CAN car with openpilot longitudinal (the openpilot MAIN of opendbc car/hyundai/can_oplong_main.py is
  carState.cruiseState.available); its MAIN on at the first step is ours (started on by the settings) and asks like our MAIN
  (decision 1 B). KOVA kova_canmain2_1210: openpilot 종방향 CAN 도 같음, 첫 걸음에 켜진 MAIN = 설정으로 켠 콤마 MAIN(①B).
- KOVA kova_teslaaolimpl_1210 (janpoo 12/10 17:44 'bfayers hw45 기준', 17:57 '브레이크 때 조향 유지 = kova 상시조향', 18:13 '상시조향
  켬이 유지, 끔이 끔'): the Tesla Model Y HW4.5 (Gen2) with the setting on, the meaning of the bfayers hw45 'remain active' in our
  code. A cruise engagement arms it as above; the brake or the stalk ending cruise keeps the steering (comma does not cancel the
  TACC). It ends (a new cruise engagement arms it again) on the driver's hard steering (steerDisengage: hands-on level 3, the EAC
  high angle rate error, 5 Nm torsion bar torque, as panda tesla.h), on the two-pedal gesture (one pedal held, the other pressed and
  released) and on the car's Autosteer setting (invalidLkasSetting: the stock Autosteer takes over, B of 12/10 11:22), each with the
  small "Always-on Steering Off"; driving with the door or the belt open, and N or P at 2.5 m/s (9 km/h) or more, end it with
  "TAKE CONTROL" at once (bfayers warns 3 s first; this runtime has no warning-then-off path). Faults and panda blocking our frames
  end it as above. The pauses are the ones above (N, P, R, the door or belt while stopped); the car has no brake hold or parking
  brake field. While the Autosteer setting is on nothing arms it, and panda tesla.h drops its arming at the stock Autosteer.
  KOVA kova_teslaaolimpl_1210: 테슬라 HW4.5(Gen2) 켬 = bfayers 유지 뜻(우리 코드). 크루즈 켜짐 = 켬, 브레이크·휠 TACC 끔 = 조향 계속(취소 0).
  끝(TACC 다시 켤 때까지): 핸들 세게·두 페달 몸짓·메뉴 오토스티어 켬 = 작은 'Always-on Steering Off', 달리며 문·벨트·시속 9 km 넘어 N·P =
  곧바로 'TAKE CONTROL'(bfayers 3초 경고 길 없음). 쉼 그대로(N·P·R·정차 중 문·벨트), 브레이크 홀드·주차 브레이크 칸 없음.
"""
from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.kovapilot.bridges.driver_monitoring import monitoring_is_disabled
from openpilot.kovapilot.engagement.always_lateral import LateralInputs, LateralState, next_lateral_state
from openpilot.kovapilot.engagement.driver_condition import DRIVER_CONDITION_EVENTS, STOPPED_GEARS, stopped
from openpilot.kovapilot.engagement.pedal_resume import DriveStartWait  # KOVA kova_canmain_1209
from openpilot.kovapilot.vehicle.always_lateral import always_on_lateral_enabled, always_on_lateral_lfa_only, lfa_button_engages
from openpilot.kovapilot.vehicle.can_main_steer import can_lfa_button_engages, can_main_steer_enabled  # KOVA kova_canmain_1209
from openpilot.kovapilot.vehicle.can_main_steer import can_oplong_main_enabled  # KOVA kova_canmain2_1210
from openpilot.kovapilot.vehicle.always_lateral import tesla_always_on_lateral  # KOVA kova_teslaaolimpl_1210
from openpilot.selfdrive.selfdrived.events import ET, EVENTS

EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
GearShifter = car.CarState.GearShifter
AlertLevel = log.DriverMonitoringState.AlertLevel

# Events about cruise and longitudinal control only, or handled as a pause.
NOT_LATERAL_EVENTS = frozenset((
  EventName.accFaulted, EventName.radarFault, EventName.radarTempUnavailable, EventName.cruiseDisabled,
  EventName.speedTooLow, EventName.belowEngageSpeed, EventName.wrongCarMode, EventName.wrongCruiseMode,
  EventName.resumeBlocked, EventName.buttonCancel, EventName.pedalPressed,
  # the cruise MAIN off (carState.cruiseState.available, the driver MAIN off with openpilot longitudinal on CAN-FD
  # camera SCC cars): cruise only, the LFA button still turns always-on lateral on
  EventName.wrongCarMode,
))
# Gears the driver selects to leave Drive: their own SOFT_DISABLE (wrongGear) is the gear change, not a fault.
GEAR_CHANGE_GEARS = STOPPED_GEARS
GEAR_CHANGE_EVENTS = frozenset((EventName.wrongGear,))
# Pauses, not faults: the gear change and the driver's belt or door (disable types only while stopped)
PAUSE_EVENTS = GEAR_CHANGE_EVENTS | DRIVER_CONDITION_EVENTS
# Panda safety blocking this many frames between two pandaStates while we steer means it
# does not allow our lateral control (a single frame can race a brake press). Rejected stock-frame
# copies (carState.copyTxRejected) are left out, like sunnypilot MADS looks at panda's lateral
# permission (controlsAllowedLateral) and not at frames panda drops for other reasons.
TX_BLOCKED_LIMIT = 5
# ... in this many pandaStates intervals in a row. pandaStates.safetyTxBlocked and the rejected copies (returned in the CAN
# stream) are not read at the same moment, so a few copies fall into the neighboring interval: in the 11/29 drive 000007b0
# (rlog pandaStates against the returned rejected copies) blocked minus copies per interval while always-on lateral steered
# alone ran from -6 to +6 (1,547 of 1,615 intervals 0, both +5 and +6 right after a -5 and -6), never 5 or more in two
# intervals in a row. Panda refusing our steering frames (100 Hz) blocks about 10 in every interval.
# KOVA: 000007b0에서 '막힘-사본'은 읽는 때가 어긋나 한 칸에 -6~+6으로 흔들렸다(+5·+6 옆엔 항상 -5·-6). 두 칸 잇따라 5 이상일 때만 본다.
TX_BLOCKED_INTERVALS = 2
# KOVA kova_canmain_1209: selfdrived steps this runtime once per carState (100 Hz); the CAN MAIN clock counts those steps
STEP_NS = 10_000_000
# KOVA kova_canmain_1209: a driver MAIN press (carState mainCruise) this soon before the cruise MAIN turned on turned it on
# (the 12/08 Sorento drive 00000015: the MAIN followed the press in 0.03 to 0.06 s). KOVA: 운전자 MAIN 누름 뒤 1초 안 켜짐 = 운전자.
MAIN_PRESS_WINDOW_NS = 1_000_000_000
# KOVA kova_teslaaolimpl_1210 (janpoo 12/10 17:44 'bfayers hw45 기준'): Tesla HW4.5 ends while driving — the door or belt events
# with openpilot steering (engagement/driver_condition.py), and N or P at this speed or more (R pauses at any speed)
# KOVA kova_teslaaolimpl_1210: 테슬라 HW4.5 끝 — 달리며 문·벨트 이벤트, 2.5 m/s(시속 9 km) 이상에서 N·P(R 은 늘 쉼)
TESLA_DRIVING_END_EVENTS = frozenset((EventName.doorOpenDriving, EventName.seatbeltUnlatchedDriving))
TESLA_GEAR_END_GEARS = (GearShifter.neutral, GearShifter.park)
TESLA_GEAR_END_SPEED = 2.5  # m/s


def steering_requested(ss) -> bool:
  """controlsd: openpilot steers when engaged unless the driver turned the steering off with the LFA button
  (selfdriveState.alwaysOnLateralDriverOff, cruise then drives without steering), or always-on lateral is active."""
  return bool((ss.active and not ss.alwaysOnLateralDriverOff) or ss.alwaysOnLateralActive)


def has_event_type(events, event_type: str, ignored=frozenset()) -> bool:
  return any(event_type in EVENTS.get(name, {}) for name in events.names if name not in NOT_LATERAL_EVENTS and name not in ignored)


class PedalGesture:
  """KOVA kova_teslaaolimpl_1210: one pedal held while the other is pressed and released (the bfayers hw45 'both pedals' meaning,
  our code): found at the release of the tapped pedal; releasing the held pedal first cancels it, and moving from one pedal to the
  other (launch, hill start) is not it. KOVA: 한 페달을 밟은 채 다른 페달을 밟았다 뗌(뗄 때 셈, 밟던 페달을 먼저 떼면 0)."""

  def __init__(self):
    self.gas_prev = False
    self.brake_prev = False
    self.gas_tapping = False  # the gas went down while the brake was held
    self.brake_tapping = False  # the brake went down while the gas was held

  @staticmethod
  def _tap(held: bool, now: bool, prev: bool, tapping: bool) -> tuple[bool, bool]:
    if not held:
      return False, False
    if now and not prev:
      return False, True
    if tapping and prev and not now:
      return True, False
    return False, tapping

  def update(self, gas: bool, brake: bool) -> bool:
    gas_tap, self.gas_tapping = self._tap(brake, gas, self.gas_prev, self.gas_tapping)
    brake_tap, self.brake_tapping = self._tap(gas, brake, self.brake_prev, self.brake_tapping)
    self.gas_prev, self.brake_prev = gas, brake
    return gas_tap or brake_tap


class AlwaysLateralRuntime:
  def __init__(self, CP):
    # KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A): a Hyundai/Kia CAN car with
    # stock longitudinal (HYUNDAI_CAN_MAIN_STEER): the cruise MAIN is the steering switch, also with the setting off; the LFA (LDW)
    # button where the car has it. KOVA kova_canmain_1209: CAN 차 MAIN = 조향 스위치(설정 끔에도), LFA(LDW) 버튼 있는 차는 LFA 도.
    self.can_main = can_main_steer_enabled(CP)
    # KOVA kova_canmain2_1210: openpilot longitudinal CAN: the MAIN starts with the settings (the first step below)
    # KOVA kova_canmain2_1210: openpilot 종방향 CAN — MAIN 시작 = 설정(아래 첫 걸음)
    self.can_main_oplong = self.can_main and can_oplong_main_enabled(CP)
    self.available = always_on_lateral_enabled(CP) or self.can_main
    self.lfa_button = self.available and (lfa_button_engages(CP) or can_lfa_button_engages(CP))
    # KOVA kova_lfabtn_1208: a cruise engagement arms always-on lateral only with the setting on (not the LFA-only car)
    # KOVA kova_lfabtn_1208: 크루즈 켜짐이 항시 조향을 켜는지 = 설정 켬(LFA 로만 켜는 차는 아님)
    self.cruise_arms = self.available and not always_on_lateral_lfa_only(CP)
    self.state = LateralState.DISABLED
    self.enabled_prev = False
    self.owner_prev = False  # always-on lateral was the only lateral owner
    self.tx_blocked_prev: int | None = None
    self.tx_blocked_over = 0  # pandaStates intervals in a row with TX_BLOCKED_LIMIT or more of our frames blocked
    self.copy_rejected_prev = 0
    self.output_prev = False
    self.active = False
    self.paused = False  # a gear change out of Drive, or the driver's belt or door while stopped
    self.driver_off = False  # the driver turned the steering off with the LFA button
    # KOVA kova_canmain_1209: the cruise MAIN (carState.cruiseState.available) of the CAN MAIN switch. KOVA: CAN MAIN 상태
    self.now_ns = 0  # steps * STEP_NS
    self.main_prev: bool | None = None  # the MAIN in the last step (None before the first)
    self.driver_main_ns: int | None = None  # the last driver MAIN press
    self.main_pending: str | None = None  # "driver" or "comma": the MAIN turned on and asks for always-on lateral
    self.drive_wait = DriveStartWait()
    self.gas_prev = False
    # KOVA kova_teslaaolimpl_1210: the Tesla HW4.5 ends (_tesla_step). KOVA: 테슬라 HW4.5 끝
    self.tesla = self.available and tesla_always_on_lateral(CP)
    self.pedal_gesture = PedalGesture()

  @property
  def engaged(self) -> bool:
    return self.state is not LateralState.DISABLED

  def _safety_rejected(self, sm, CS, steering_alone: bool) -> bool:
    if not sm.updated['pandaStates']:
      return False
    if CS.copyTxRejected < self.copy_rejected_prev:
      self.tx_blocked_prev = None  # a new card process counts from 0 again: start over
      self.tx_blocked_over = 0
    self.copy_rejected_prev = CS.copyTxRejected
    # copyTxRejected also counts the late turn signal frames (SPAS1/SPAS2, steering.auto_blinker) panda drops by design
    blocked = sum(ps.safetyTxBlocked for ps in sm['pandaStates']) - CS.copyTxRejected
    over = (self.tx_blocked_prev is not None and steering_alone and self.output_prev and
            blocked - self.tx_blocked_prev >= TX_BLOCKED_LIMIT)
    self.tx_blocked_over = self.tx_blocked_over + 1 if over else 0
    rejected = self.tx_blocked_over >= TX_BLOCKED_INTERVALS
    self.tx_blocked_prev = blocked
    self.output_prev = steering_alone
    return rejected

  def _can_main_step(self, CS) -> tuple[bool, bool]:
    """KOVA kova_canmain_1209: (the MAIN asks for always-on lateral now, the MAIN turned off) in this step on a CAN car whose
    cruise MAIN is the steering switch. A driver MAIN press within MAIN_PRESS_WINDOW_NS before the MAIN turns on asks at once and
    until it is engaged; a MAIN that turns on without it (our MAIN press) asks at the first accelerator press or release after
    the first 20 s in Drive (DriveStartWait, the CAN FD automatic cruise first start). A MAIN already on at the first step asks
    nothing (SET, the LFA button or the MAIN turned off and on then). KOVA: 운전자 MAIN 은 곧바로, 콤마 MAIN 은 D 20초 뒤 첫 가속 페달."""
    self.now_ns += STEP_NS
    main_on = bool(CS.cruiseState.available)
    if any(be.type == ButtonType.mainCruise and be.pressed for be in CS.buttonEvents):
      self.driver_main_ns = self.now_ns
    drive_wait = self.drive_wait.update(in_drive=CS.gearShifter == GearShifter.drive, now_ns=self.now_ns)
    gas = bool(CS.gasPressed)
    gas_moment = gas != self.gas_prev
    self.gas_prev = gas
    main_prev, self.main_prev = self.main_prev, main_on
    if main_prev is None:
      # KOVA kova_canmain2_1210: openpilot longitudinal CAN: a MAIN on at the first step is ours (started on by the settings) and
      # asks like our MAIN (decision 1 B). KOVA kova_canmain2_1210: openpilot 종방향 CAN 첫 걸음에 켜진 MAIN = 콤마 MAIN(①B).
      if self.can_main_oplong and main_on:
        self.main_pending = "comma"
      return False, False
    if not main_on:
      self.main_pending = None
      return False, main_prev
    if not main_prev:
      driver = self.driver_main_ns is not None and self.now_ns - self.driver_main_ns <= MAIN_PRESS_WINDOW_NS
      self.main_pending = "driver" if driver else "comma"
    if self.main_pending == "driver":
      return True, False
    return self.main_pending == "comma" and not drive_wait and gas_moment, False

  def _tesla_step(self, CS, events) -> tuple[bool, bool]:
    """KOVA kova_teslaaolimpl_1210: (the driver turns always-on lateral off, it ends with "TAKE CONTROL") in this step on the Tesla
    HW4.5. Off: hard steering (steerDisengage), the two-pedal gesture, the car's Autosteer setting on (also keeps it from arming).
    End: the door or belt while driving, N or P at TESLA_GEAR_END_SPEED or more. KOVA: (운전자 끔, 'TAKE CONTROL' 끝)"""
    gesture = self.pedal_gesture.update(bool(CS.gasPressed), bool(CS.brakePressed))
    driver_off = gesture or EventName.steerDisengage in events.names or bool(CS.invalidLkasSetting)
    end = any(name in TESLA_DRIVING_END_EVENTS for name in events.names) or \
      (CS.gearShifter in TESLA_GEAR_END_GEARS and CS.vEgo >= TESLA_GEAR_END_SPEED)
    return driver_off, end

  def update(self, CS, sm, events, enabled: bool) -> None:
    """Call once per selfdrived step after the state machine; adds the alert events."""
    if not self.available:
      return

    lfa_pressed = self.lfa_button and any(be.type == ButtonType.lkas and be.pressed for be in CS.buttonEvents)
    cruise_engaged = enabled and not self.enabled_prev
    was_enabled = self.enabled_prev  # KOVA kova_teslaautocruiseimpl_1211: openpilot engaged in the last step
    self.enabled_prev = enabled
    # KOVA kova_canmain_1209: the CAN MAIN switch, every step (also while paused). KOVA: CAN MAIN 스위치
    main_request, main_off = self._can_main_step(CS) if self.can_main else (False, False)
    # KOVA kova_teslaaolimpl_1210: the Tesla HW4.5 ends, every step (the gesture follows the pedals). KOVA: 테슬라 끝, 걸음마다
    tesla_off, tesla_end = self._tesla_step(CS, events) if self.tesla else (False, False)
    # KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 22:02:10 '크루즈와 조향이 모두 켜져있는 상태에서 핸들 버튼을 눌렀다면 크루즈와
    # 조향이 같이 해제'): the driver ended TACC with the right wheel (carState.kovaWheelCancel, Tesla HW4.5) - the steering ends with it,
    # as a Tesla driver off. The brake or anything else ending TACC keeps it as before. KOVA: 휠로 TACC 끔 = 조향도 같이 끔(브레이크 등은 유지)
    wheel_off = self.tesla and bool(CS.kovaWheelCancel)
    tesla_off = tesla_off or wheel_off

    dm = sm['driverMonitoringState']
    dm_terminal = not monitoring_is_disabled(sm) and (dm.lockout or dm.alertLevel == AlertLevel.three)
    park_or_reverse = CS.gearShifter in (GearShifter.park, GearShifter.reverse)
    rejected = self._safety_rejected(sm, CS, self.active and not enabled)
    system_fault = (has_event_type(events, ET.IMMEDIATE_DISABLE, DRIVER_CONDITION_EVENTS) or
                    has_event_type(events, ET.SOFT_DISABLE, DRIVER_CONDITION_EVENTS))
    # one pause for the gear change out of Drive (janpoo 11/28) and the driver's belt or door while stopped (janpoo 11/30),
    # with nothing else wrong at that moment
    other_fault = (dm_terminal or rejected or has_event_type(events, ET.IMMEDIATE_DISABLE, PAUSE_EVENTS) or
                   has_event_type(events, ET.SOFT_DISABLE, PAUSE_EVENTS))
    driver_condition = any(name in DRIVER_CONDITION_EVENTS for name in events.names)
    pause_only = not other_fault and (CS.gearShifter in GEAR_CHANGE_GEARS or (driver_condition and stopped(CS)))
    # paused: steering waits, resumes by itself
    # KOVA kova_canmain_1209: the CAN MAIN off ends a pause too. KOVA: 쉬는 중에도 MAIN 꺼짐 = 끔
    # KOVA kova_teslaaolimpl_1210: a Tesla end is not a pause. KOVA: 테슬라 끝은 쉼이 아님
    if self.engaged and pause_only and not lfa_pressed and not main_off and not tesla_off and not tesla_end:
      self.paused = True
      self.active = False
      self.owner_prev = self.engaged and not enabled
      return
    self.paused = False

    # steering now: always-on lateral, or engaged cruise unless the driver turned the steering off
    steering = self.engaged or (enabled and not self.driver_off)
    toggle_off = lfa_pressed and steering
    # KOVA kova_lfabtn_1208: the cruise engagement arms it only with cruise_arms (the LFA button always)
    request = (cruise_engaged and self.cruise_arms) or (lfa_pressed and not steering and not has_event_type(events, ET.NO_ENTRY))
    # KOVA kova_canmain_1209: the CAN MAIN on asks like the LFA button; the MAIN off turns it off like the LFA button (not driver_off)
    # KOVA kova_canmain_1209: CAN MAIN 켜짐 = LFA 처럼 켬 요청, MAIN 꺼짐 = LFA 처럼 끔(driver_off 아님)
    request = request or (main_request and not steering and not has_event_type(events, ET.NO_ENTRY))

    was_engaged = self.engaged
    self.state = next_lateral_state(self.state, LateralInputs(
      mode_enabled=not (toggle_off or main_off or tesla_off or tesla_end),  # KOVA kova_canmain_1209: the CAN MAIN off; kova_teslaaolimpl_1210
      engage_requested=request,
      lateral_permitted=not (park_or_reverse or dm_terminal),
      safety_disable=system_fault or rejected,
      # the driver's steering is not a pause (kova_handover_1201): the carcontroller hands the wheel over instead
      driver_steering=False,
    ))
    self.active = self.state is LateralState.ACTIVE and not CS.regenBraking
    if toggle_off:
      self.driver_off = True
    elif self.engaged or (cruise_engaged and not self.cruise_arms):
      # on again: the LFA button or a new cruise engagement (KOVA kova_lfabtn_1208: with the LFA-only car too, which cruise does
      # not arm; KOVA kova_lfabtn_1208: LFA 로만 켜는 차도 새 크루즈 켜짐이면 LFA 로 끈 조향을 다시 켬)
      self.driver_off = False
    if self.engaged or lfa_pressed:
      self.main_pending = None  # KOVA kova_canmain_1209: the MAIN asks once per MAIN on. KOVA: MAIN 켜짐마다 한 번

    # alerts only matter while openpilot is not engaged, otherwise its own alerts apply
    owner = self.engaged and not enabled
    if owner and not self.owner_prev:
      events.add(EventName.alwaysLateralEngaged)
    elif was_engaged and not self.engaged and not enabled and not (wheel_off and was_enabled):
      # KOVA kova_canmain_1209: the CAN MAIN off is the driver turning it off (decision 2 A: the small 'Always-on Steering Off')
      # KOVA kova_teslaaolimpl_1210: the Tesla driver off (hard steering, the pedal gesture, the Autosteer setting) too
      # KOVA kova_teslaautocruiseimpl_1211: the wheel cancel of an engaged openpilot has the normal disengage of the TACC end (pcmDisable) and no alert of
      # its own; of the steering alone it is the driver off. KOVA: 켜진 콤마의 휠로 끔 = TACC 끝의 보통 해제만(새 글 0)
      events.add(EventName.alwaysLateralDisengaged if (toggle_off or main_off or tesla_off) else EventName.alwaysLateralUnavailable)
    elif enabled and toggle_off:
      events.add(EventName.alwaysLateralDisengaged)  # cruise keeps driving without steering
    elif enabled and lfa_pressed and self.engaged and not was_engaged:
      events.add(EventName.alwaysLateralEngaged)  # steering on again with cruise engaged
    self.owner_prev = owner
