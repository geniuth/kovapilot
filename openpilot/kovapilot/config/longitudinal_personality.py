from openpilot.cereal import log


PARAM = "LongitudinalPersonality"
DEFAULT_PERSONALITY = int(log.LongitudinalPersonality.standard)
VALID_PERSONALITIES = frozenset(int(value) for value in log.LongitudinalPersonality.schema.enumerants.values())


def normalize_longitudinal_personality(value) -> int:
  return int(value) if isinstance(value, int) and int(value) in VALID_PERSONALITIES else DEFAULT_PERSONALITY


def get_longitudinal_personality(params) -> int:
  return normalize_longitudinal_personality(params.get(PARAM, return_default=True))


def migrate_longitudinal_personality(params) -> bool:
  value = params.get(PARAM, return_default=True)
  normalized = normalize_longitudinal_personality(value)
  if value == normalized:
    return False

  params.put(PARAM, normalized, block=True)
  return True


# Distance button levels. Stock openpilot has three. A car whose own cruise gap has four levels
# (CarState.pcmCruiseGap reported 4 at least once) gets a fourth, farthest level (moreRelaxed).
GAP_LEVELS = 3
FOUR_GAP_LEVELS = 4
# Internal, not a setting: fingerprint of the car that reported gap level 4, so it starts with four levels next drive.
FOUR_LEVEL_CAR_PARAM = "KovaGapFourLevelCar"
# KOVA kova_teslagapimpl_1211 (janpoo 12/11 21:56:37 'A', 글 1580931313647484973): a Tesla reports the follow distance setting of
# its steering wheel button in CarState.pcmCruiseGap (steps 1-7, 0 unknown; opendbc tesla carstate, 0x3F8). The seven steps map
# onto the three stock levels: 1-2 aggressive (1.25 s), 3-4 standard (1.45 s), 5-7 relaxed (1.75 s); a Tesla never gets four levels.
# KOVA kova_teslagapimpl_1211: 테슬라 핸들 버튼 차간 거리 단(pcmCruiseGap 1~7, 0 모름) → 세 성향: 1·2단 aggressive(1.25초)·
# KOVA kova_teslagapimpl_1211: 3·4단 standard(1.45초)·5~7단 relaxed(1.75초). 테슬라는 4단 차 기억(KovaGapFourLevelCar)을 안 켬.
TESLA_GAP_PERSONALITY = {
  1: int(log.LongitudinalPersonality.aggressive), 2: int(log.LongitudinalPersonality.aggressive),
  3: int(log.LongitudinalPersonality.standard), 4: int(log.LongitudinalPersonality.standard),
  5: int(log.LongitudinalPersonality.relaxed), 6: int(log.LongitudinalPersonality.relaxed), 7: int(log.LongitudinalPersonality.relaxed),
}


def is_tesla(car_fingerprint: str) -> bool:
  """KOVA kova_teslagapimpl_1211: CarParams.carFingerprint is one of the opendbc Tesla platforms (imported here: only selfdrived
  builds CruiseGapLevels). KOVA kova_teslagapimpl_1211: 차 지문이 opendbc 테슬라 플랫폼(CAR) 중 하나."""
  from opendbc.car.tesla.values import CAR as TESLA_CAR
  return str(car_fingerprint or "") in {str(platform) for platform in TESLA_CAR}


def clamp_personality(personality: int, levels: int) -> int:
  # a level this car does not have (moreRelaxed on a three level car) falls back to the default, as before it existed
  return int(personality) if 0 <= int(personality) < levels else DEFAULT_PERSONALITY


class CruiseGapLevels:
  def __init__(self, params, car_fingerprint: str):
    self._params = params
    self._car = str(car_fingerprint or "")
    remembered = bool(self._car) and params.get(FOUR_LEVEL_CAR_PARAM) == self._car
    self.levels = FOUR_GAP_LEVELS if remembered else GAP_LEVELS
    self._car_gap_prev = 0
    # KOVA kova_teslagapimpl_1211: a Tesla follows its steering wheel steps over the three levels (TESLA_GAP_PERSONALITY), never four
    # KOVA kova_teslagapimpl_1211: 테슬라는 핸들 버튼 단 → 세 성향만(4단 없음), 마지막으로 돌려준 성향
    self.tesla = is_tesla(self._car)
    if self.tesla:
      self.levels = GAP_LEVELS
    self._tesla_personality_prev: int | None = None

  def update(self, car_gap) -> int | None:
    """Feed the gap level the car reports (0 unknown). On a four level car, return the personality matching a new car
    level one to one (level n -> personality n - 1), else None. Three level cars always return None, a Tesla excepted
    (update_tesla)."""
    car_gap = int(car_gap)
    if self.tesla:  # KOVA kova_teslagapimpl_1211: 테슬라는 update_tesla 만(4단 기억·한 칸씩 따라감 안 씀)
      return self.update_tesla(car_gap)
    if car_gap == FOUR_GAP_LEVELS and self.levels != FOUR_GAP_LEVELS:
      self.levels = FOUR_GAP_LEVELS
      if self._car:
        self._params.put(FOUR_LEVEL_CAR_PARAM, self._car)
    follow = None
    if self.levels == FOUR_GAP_LEVELS and 1 <= car_gap <= FOUR_GAP_LEVELS and car_gap != self._car_gap_prev:
      follow = car_gap - 1
    self._car_gap_prev = car_gap
    return follow

  def update_tesla(self, car_gap: int) -> int | None:
    """KOVA kova_teslagapimpl_1211 (janpoo 12/11 21:56:37 'A'): the personality of the Tesla step (TESLA_GAP_PERSONALITY) when it
    moves into another of the three, the first step read after the start included; a step change inside one personality
    (3 -> 4) and 0 (unknown) return None and keep the last one, so a personality picked in the settings stays until then.
    KOVA kova_teslagapimpl_1211: 다른 성향으로 넘어간 단(시동 뒤 처음 읽은 단 포함)만 그 성향, 같은 성향 안 단 바뀜(3→4)·0 은 None."""
    personality = TESLA_GAP_PERSONALITY.get(int(car_gap))
    if personality is None or personality == self._tesla_personality_prev:
      return None
    self._tesla_personality_prev = personality
    return personality

  def next_personality(self, personality: int) -> int:
    # distance button: one level closer, wrapping from the closest to the farthest
    return (int(personality) - 1) % self.levels
