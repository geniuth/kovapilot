"""KOVA kova_ldwvib_1209 (janpoo 12/09 07:29:28 '주행보조의 사용자 설정 기능으로 차선 이탈시 핸들 진동을 추가', 08:08:01 '1. A 2. 30kmh
부터 가능하면 저속에도 울림 3. A 4. carrot에서 됬으니까 수정하면 바로 적용하고 테스트할께'): engagement.lane_departure_haptic (default
off) - the steering wheel vibrates for 1 s when the car is about to cross a lane line without a turn signal.

- The panda flag ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC is chosen once per vehicle session (card, apply_lane_departure_haptic:
  the setting on and a Hyundai/Kia CAN FD angle steering car whose camera sends CCNC_0x162, opendbc
  hyundaicanfd.lane_departure_haptic_supported), so a changed setting applies from the next start. The car side (opendbc
  carcontroller, one CCNC_0x162 copy with VIBRATE 1 per camera frame) and panda (only that bit) follow the flag alone.
- With the flag controlsd puts this judgement into hudControl.left/rightLaneDepart in place of the stock driverAssistance values
  (selfdrive/controls/controlsd.py KOVA block); without it nothing changes there.
- Per side it is the stock lane departure warning (selfdrive/controls/lib/ldw.py, not changed): the model sees that lane line
  (probability above 0.5) within 1.08 m (with the camera offset) and its lane change desire above LANE_DEPARTURE_THRESHOLD. The kova
  conditions in place of the stock ones (31 mph, openpilot not steering): at least 30 km/h (decision 2), no turn signal of the driver
  or openpilot for 5 s, no lane change in progress (model laneChangeState, the openpilot automatic lane change too), and openpilot
  not steering or the driver turning the wheel while it steers (decision 1 A: openpilot steering with the hands off never vibrates).
- A side vibrates a whole 1.0 s once it starts, even if the departure ends (a turn signal on that side or below 30 km/h ends it at
  once), then rests 3.0 s; after the rest it vibrates again while the departure lasts. Counted in controlsd frames (DT_CTRL).
KOVA kova_ldwvib_1209: 차선 이탈 진동 — 시속 30 이상·깜빡이(운전자·콤마) 끈 뒤 5초·차로 변경 중 아님·(콤마 조향 안 함 ∨ 조향 중 운전자
핸들 돌림)일 때 순정 ldw 계산으로 쪽마다 1초 울림 뒤 3초 쉼. 설정은 다음 시동부터(판다 비트), 비트 끔이면 아무것도 안 바뀜.
- KOVA kova_teslasettingsimpl_1212 (janpoo 12/12 12:28:02 '1.A', 14:17:39 승인 1581178197377159190): the Tesla Model Y HW4.5 (the Gen2
  layout, opendbc teslacan.lane_departure_haptic_supported) takes the same flag and judgement: the opendbc tesla carcontroller puts the
  vibration into DAS_steeringHapticRequest of the steering frame (0x488) comma always sends; panda unchanged.
KOVA kova_teslasettingsimpl_1212: 테슬라 모델 Y HW4.5(Gen2)도 같은 비트·판단 — 콤마가 늘 보내는 0x488 의 진동 칸(판다 그대로), 현대 줄 그대로.
"""
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.ldw import CAMERA_OFFSET, LANE_DEPARTURE_THRESHOLD

LANE_DEPARTURE_HAPTIC_KEY = "engagement.lane_departure_haptic"
FLAG = ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC
MIN_SPEED = 30 * CV.KPH_TO_MS  # decision 2 (janpoo 12/09 08:08 '2.30kmh 부터')
LANE_LINE_PROB = 0.5  # ldw.py: laneLineProbs > 0.5
LANE_CLOSE_M = 1.08  # ldw.py: laneLines y[0] within 1.08 m (+/- CAMERA_OFFSET)
BLINKER_COOLDOWN_FRAMES = round(5.0 / DT_CTRL)  # ldw.py 5 s blinker cooldown
VIBRATE_FRAMES = round(1.0 / DT_CTRL)
REST_FRAMES = round(3.0 / DT_CTRL)
LEFT, RIGHT = 0, 1
LaneChangeState = log.LaneChangeState


def lane_departure_haptic_available(CP) -> bool:
  """This car and start take the flag (card apply_lane_departure_haptic; condition laneDepartureHaptic, gateway/apply_states.py)."""
  from opendbc.car.hyundai.hyundaicanfd import lane_departure_haptic_supported
  from opendbc.car.tesla.teslacan import lane_departure_haptic_supported as tesla_supported  # KOVA kova_teslasettingsimpl_1212
  from openpilot.kovapilot.vehicle.stock_hda_road import _session_supported
  # KOVA kova_teslasettingsimpl_1212: the Hyundai line as before, or the Tesla Model Y HW4.5 (Gen2). KOVA: 현대 그대로 ∨ 테슬라 HW4.5
  return (_session_supported(CP) and lane_departure_haptic_supported(CP)) or tesla_supported(CP)


def read_lane_departure_haptic(store) -> bool:
  from openpilot.kovapilot.vehicle.stock_hda_road import _read
  return _read(store, LANE_DEPARTURE_HAPTIC_KEY)


def apply_lane_departure_haptic(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  from openpilot.kovapilot.vehicle.stock_hda_road import _apply
  return _apply(CP, requested and lane_departure_haptic_available(CP), FLAG)


def lane_departure_haptic_enabled(CP) -> bool:
  """The flag in this start's CarParams on a car that takes it."""
  return bool(int(CP.alternativeExperience) & FLAG) and lane_departure_haptic_available(CP)


def lane_departures(CS, CC, model, frames_since_blinker: int) -> tuple[bool, bool]:
  """The stock ldw.py lane departure per side with the kova conditions (see the module text)."""
  allowed = (CS.vEgo >= MIN_SPEED and frames_since_blinker >= BLINKER_COOLDOWN_FRAMES and
             model.meta.laneChangeState == LaneChangeState.off and (not CC.latActive or CS.steeringPressed))
  desire = model.meta.desirePrediction
  probs = model.laneLineProbs
  lines = model.laneLines
  if not allowed or not len(desire) or len(probs) < 3 or len(lines) < 3 or not len(lines[1].y) or not len(lines[2].y):
    return False, False
  left_close = probs[1] > LANE_LINE_PROB and lines[1].y[0] > -(LANE_CLOSE_M + CAMERA_OFFSET)
  right_close = probs[2] > LANE_LINE_PROB and lines[2].y[0] < (LANE_CLOSE_M - CAMERA_OFFSET)
  left = bool(desire[log.Desire.laneChangeLeft] > LANE_DEPARTURE_THRESHOLD and left_close)
  right = bool(desire[log.Desire.laneChangeRight] > LANE_DEPARTURE_THRESHOLD and right_close)
  return left, right


class LaneDepartureHaptic:
  """controlsd: hudControl.left/rightLaneDepart for the wheel vibration, only with the flag (enabled)."""

  def __init__(self, CP):
    self.enabled = lane_departure_haptic_enabled(CP)
    self.frame = 0
    self.last_blinker_frame = 0  # like ldw.py: none in the first 5 s
    self.on = [0, 0]  # frames of vibration left per side
    self.rest = [0, 0]  # frames of rest left per side

  def update(self, CS, CC, model) -> tuple[bool, bool]:
    if not self.enabled:
      return False, False
    self.frame += 1
    blinkers = (bool(CS.leftBlinker or CC.leftBlinker), bool(CS.rightBlinker or CC.rightBlinker))
    if blinkers[LEFT] or blinkers[RIGHT]:
      self.last_blinker_frame = self.frame
    fast = CS.vEgo >= MIN_SPEED
    departs = lane_departures(CS, CC, model, self.frame - self.last_blinker_frame)
    out = [False, False]
    for side in (LEFT, RIGHT):
      if self.on[side] > 0:
        if blinkers[side] or not fast:  # the turn signal on that side or below 30 km/h: ends at once
          self.on[side] = 0
          self.rest[side] = REST_FRAMES
        else:  # the whole second, even if the departure ended
          out[side] = True
          self.on[side] -= 1
          if self.on[side] == 0:
            self.rest[side] = REST_FRAMES
      elif self.rest[side] > 0:
        self.rest[side] -= 1
      elif departs[side]:
        out[side] = True
        self.on[side] = VIBRATE_FRAMES - 1
        if self.on[side] == 0:
          self.rest[side] = REST_FRAMES
    return out[LEFT], out[RIGHT]
