"""Set speed by the cluster speed (janpoo 11/28 10:39: the cruise set speed follows the speed the instrument cluster shows).

carState.vEgoCluster is the speed the cluster shows (opendbc: CAN Hyundai CLU15, CAN-FD CRUISE_BUTTONS_ALT CLUSTER_SPEED;
the wheel speed when a car reports none). The set speed the driver sees and changes (vCruiseCluster, cruise buttons,
accelerator sync, the first start at the current speed) is compared with that speed. The planner gets the set speed in
wheel speed units (vCruise) through the measured ratio wheel / cluster speed, so the car holds the speed at which the
cluster shows the set speed. IONIQ 9 rlog 0000079f segment 20 (2026-11-28): set 86, wheel 86, cluster 89-90.
Since kova_limitexactimpl_1214 the speed camera, section and speed bump caps take the same ratio (set_speed_ratio): a limit holds
the car where the cluster shows it. The road limit cap and the curve and navigation turn caps stay wheel speed caps, as before.
"""
import math

from openpilot.common.realtime import DT_CTRL

RATIO_MIN_SPEED = 3.0  # m/s, both speeds; slower, the integer cluster speed is too coarse and the ratio is held
RATIO_TIME_CONSTANT = 2.0  # s, smooths the integer cluster steps (1 km/h is 1.2 % at 86 km/h)
# wheel / cluster speed outside this window is not the cluster speed of this car: the ratio is held
RATIO_MIN = 0.8
RATIO_MAX = 1.05
SET_SPEED_VALID_MAX_KPH = 250.0  # V_CRUISE_UNSET (255) and -1 are passed through
# KOVA kova_limitexactimpl_1214 (janpoo 12/14 00:42:45 '휠 속도 말고 계기판 속도에 맞추면 되겠어', 00:49:36 '2. 같이 바꿔'): the caps take the
# set speed's ratio inside this window - IONIQ 9 rlog 00000815 (12/14): 0.94 at 30 km/h to 0.97 at 110; over 1 a cap would be over
# the limit on the wheel. KOVA: 카메라·구간·방지턱 상한은 설정 속도와 같은 비율(0.90~1.00 밖이면 안 씀 = 바퀴 그대로).
CAP_RATIO_MIN, CAP_RATIO_MAX = 0.9, 1.0


def cluster_speed(CS) -> float:
  """The speed the cluster shows, m/s; the wheel speed when the car reports no cluster speed."""
  return CS.vEgoCluster if CS.vEgoCluster > 0.0 else CS.vEgo


def set_speed_ratio(CS) -> float | None:
  """KOVA kova_limitexactimpl_1214: the wheel / cluster ratio of the planner's set speed this frame, carState.vCruise /
  vCruiseCluster (exactly 1 where the planner's set speed is the cluster number: no cluster speed, Tesla); None without a valid
  set speed or outside [CAP_RATIO_MIN, CAP_RATIO_MAX] (the caps stay on the wheel speed, as before)."""
  planner, cluster = float(CS.vCruise), float(CS.vCruiseCluster)
  if not (math.isfinite(planner) and math.isfinite(cluster) and 0.0 < cluster < SET_SPEED_VALID_MAX_KPH and planner > 0.0):
    return None
  ratio = planner / cluster
  return ratio if CAP_RATIO_MIN <= ratio <= CAP_RATIO_MAX else None


class ClusterSpeedRatio:
  def __init__(self, dt: float = DT_CTRL):
    self.alpha = dt / (RATIO_TIME_CONSTANT + dt)
    self.ratio = 1.0

  def update(self, v_ego: float, v_ego_cluster: float) -> float:
    if (math.isfinite(v_ego) and math.isfinite(v_ego_cluster) and v_ego > RATIO_MIN_SPEED and
        v_ego_cluster > RATIO_MIN_SPEED):
      sample = v_ego / v_ego_cluster
      if RATIO_MIN <= sample <= RATIO_MAX:
        self.ratio += self.alpha * (sample - self.ratio)
    return self.ratio

  def planner_kph(self, set_kph: float) -> float:
    """Set speed on the cluster to the planner set speed in wheel speed units."""
    if not (math.isfinite(set_kph) and 0.0 < set_kph < SET_SPEED_VALID_MAX_KPH):
      return set_kph
    return set_kph * self.ratio
