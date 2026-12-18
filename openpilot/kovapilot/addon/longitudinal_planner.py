"""KOVA addon for selfdrive/controls/lib/longitudinal_planner.py: our planner candidates and limits, as a mixin of the stock
LongitudinalPlanner (speed caps of cameras, road limits, bumps, curves, navigation turns and lane changes; the stopped lead brake E1
and its release; the early approach to a slower lead; the free road raise; the lane change raise; the launch by driving personality;
the driving personality MPC weight and cruise limits; the comma 1.0 switches we ask janpoo about).

The stock planner keeps `class LongitudinalPlanner(PlannerAddon)`, its update keywords and the calling lines marked # KOVA, each at the
place its block was; every block below is the same text as when it was inside update (four spaces in, the same local names; the
block's inputs come in as arguments, what later lines need goes back as the return value). J_CRUISE_*, A_CRUISE_MIN and
get_cruise_accel stay the stock planner's (read when a block runs).
KOVA: 계획기 우리 몸통(믹스인) — 순정 longitudinal_planner.py 는 가져오기 + 부르는 줄만.
"""
from math import isfinite

import numpy as np

from openpilot.cereal import log  # KOVA kova_up10_1215: the old aggressive boost (ACCEL_BOOST off)
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.kovapilot.config.personality_weights import (cruise_accel_limits, mpc_jerk_factor, received_personality,
                                                            turn_cruise_accel_limits, turn_mpc_jerk_factor)
from openpilot.kovapilot.longitudinal import lane_change_speed as lcs
from openpilot.kovapilot.longitudinal.free_accel import FreeRoadRaise, hold_reasons
# KOVA kova_drive10_1216 (janpoo 12/16 20:03:52): a little more acceleration at every gap level while a lead pulls away. KOVA: 앞차 멀어질 때 추종 가속
from openpilot.kovapilot.longitudinal.follow_boost import FollowBoost
# KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): the candidates apart for following the lead off (launch.constrain)
# KOVA: 앞차 따라 출발에 모델 후보와 나머지 후보를 따로 넘김
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoInputs
from openpilot.kovapilot.longitudinal.stopped_scc_lead import BrakeRelease, StoppedLeadBrake
from openpilot.kovapilot.longitudinal.stock_plan import stock_plan_only  # KOVA kova_teslalongimpl_1210: 테슬라는 순정 계획기만
from openpilot.kovapilot.longitudinal.stock_plan import decel_targets  # KOVA kova_tesladecelimpl_1211: 감속 쪽은 콤마 종방향 차 전부
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_jerk_factor  # KOVA kova_teslalongimpl_1210: 순정 MPC 무게
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (A_CHANGE_COST, A_EGO_COST, DANGER_ZONE_COST, J_EGO_COST,
                                                                           LIMIT_COST, V_EGO_COST, X_EGO_COST, X_EGO_OBSTACLE_COST)
from openpilot.kovapilot.config import upstream_v10  # KOVA kova_up10_1215: comma 1.0 behaviours we ask janpoo about

AGGRESSIVE_ACCEL_BOOST = 0.1  # m/s^2  # KOVA kova_up10_1215: master-jh aggressive boost while upstream_v10.ACCEL_BOOST is off
# KOVA kova_up10_1215 4부: the response time plannerd plans the camera, road limit and curve decelerations with (CameraRuntime,
# CurveLimits); the 1 s cruise smoothing it came from is gone (comma 1.0 #39589 followed, janpoo 12/16 09:20:35 '6. a'), the plans
# keep it as their margin. KOVA: 카메라·제한·커브 계획의 응답 여유(부드럽힘은 없앰, 계획은 그대로).
CRUISE_ACCEL_RESPONSE_TIME = 1.0
# Hard floor for a speed cap that was planned with a stronger deceleration (stock navigation cameras).
A_SPEED_CAP_MIN = -1.2
# Such a cap ends a stronger deceleration; when the follower dips under it, climb back as
# (cap - v_ego) / this time so the car levels at the cap instead of swinging over it.
SPEED_CAP_SETTLE_TIME = 3.0
# KOVA: these speed caps are released at the cruise jerk limit when their input stops counting (under 3 m/s, stale)
SLOW_RELEASE_SOURCES = ("curve", "nav_turn")
# KOVA kova_limitsync2_1203: the speed caps of kovaCameraEvents (speed camera, road limit, speed bump; camera_runtime). One being
# followed stays while the car is still faster than it once the set speed is at or under it (see update). The curve and
# navigation turn caps end at the set speed in their limiter (curve_slowdown.CurveLimiter); the lane change cap is as before.
CAMERA_EVENT_SOURCES = ("camera", "road_limit", "bump")

# KOVA: closing in on a slower lead from well beyond the following gap starts an early, gentle,
# constant deceleration that removes the speed difference by the time the normal gap is reached.
# It is one more candidate in the min() below, so it can only add braking; the MPC, its danger
# constraint and the following gap at equal speed are unchanged.
APPROACH_DECEL_START = 0.3   # m/s^2, start once removing the speed difference needs this much
APPROACH_DECEL_STOP = 0.15   # m/s^2, stop below this (hysteresis)
APPROACH_DECEL_MAX = 1.5     # m/s^2, a lead first needing more (late detection, cut-in) is left to the MPC
APPROACH_MIN_CLOSING = 1.0   # m/s closing speed to start
APPROACH_HOLD_CLOSING = 0.5  # m/s closing speed to keep going
APPROACH_MIN_EXCESS = 10.0   # m beyond the following gap to start
APPROACH_HOLD_EXCESS = 3.0   # m beyond the following gap to keep going
APPROACH_JERK = 1.0          # m/s^3


def get_approach_decel(lead, v_ego, t_follow, active=False):
  """Constant deceleration that brings v_ego to the lead speed exactly at the following gap, or None."""
  if not lead.present:
    return None
  closing = v_ego - lead.vLead
  excess = lead.dRel - (t_follow * lead.vLead + STOP_DISTANCE)
  min_closing, min_excess = (APPROACH_HOLD_CLOSING, APPROACH_HOLD_EXCESS) if active else (APPROACH_MIN_CLOSING, APPROACH_MIN_EXCESS)
  if closing < min_closing or excess < min_excess:
    return None
  return closing**2 / (2. * excess)



def _stock():
  from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
  return lp


class PlannerAddon:
  def _kova_plan_message(self, sm):
    """KOVA kova_up10_1215 5부 B: our longitudinalPlan fields in kovaLongitudinalPlan, made just before longitudinalPlan (its valid) and sent just
    before it."""
    import openpilot.cereal.messaging as messaging
    msg = messaging.new_message('kovaLongitudinalPlan')
    msg.valid = sm.all_checks()
    plan = msg.kovaLongitudinalPlan
    plan.kovaStoppedLeadBrake = bool(self.stopped_lead_braking)
    plan.kovaLeadGo = int(self.kova_lead_go)  # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): 앞차 떠남 칸
    # KOVA kova_limithudimpl_1211: 제한 동안 콤마 화면 목표·까닭(현대·기아 도로 제한의 kovaRoadLimitSync 는 처음 낼 때부터 받음)
    plan.kovaLimitTargetKph, plan.kovaLimitReason = self.kova_limit_display.publish()
    return msg

  def _kova_init(self, CP, dt):
    self.a_speed_cap = None
    self.speed_cap_source = None
    self.speed_cap_releasing = False  # KOVA: a curve or navigation turn cap released after its input stopped counting
    self.speed_cap_followed = False  # KOVA kova_limitsync2_1203: a cap was selected (followed) on the last frame
    # KOVA kova_limitsync2_1203: the cap followed (or being released) is a recovery ramp back to the set speed
    self.speed_cap_recovery = False
    self.a_approach = None
    self.approach_active = False
    self.a_lane_change_raise = None
    self.lane_change_plan = None
    self.free_raise = FreeRoadRaise(dt)
    self.follow_boost = FollowBoost(dt)  # KOVA kova_drive10_1216
    self.stopped_lead_brake = StoppedLeadBrake(dt)  # KOVA kova_stopaeb2_1206 E1
    self.stopped_lead_braking = False
    self.stopped_lead_release = BrakeRelease(dt)  # KOVA kova_e1side_1206: E1 released over 0.2 s
    # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): longitudinalPlan.kovaLeadGo of the last update
    # KOVA: 앞차 떠남 칸(0 없음·1 앞차 출발 알림만·2 앞차 따라 출발 중)
    self.kova_lead_go = 0
    # KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B'): the stock planner only (Tesla, kovapilot/longitudinal/stock_plan.py): the stock MPC
    # weights and cruise limits, no speed caps, stopped lead brake (E1), free road raise or early approach
    # KOVA kova_teslalongimpl_1210: 순정 계획기만(테슬라) — 순정 MPC 무게·크루즈 한도, 상한·E1·빈 길 가속·먼 앞차 일찍 줄임 0
    self.kova_stock_plan = stock_plan_only(CP)
    # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 08:15:59 '5. 현대 기아에서 현재 적용되는 모든 감속 목표를 적용해 주세요',
    # 08:28:36, 09:13:08 '2.A' 감속 쪽만): the slowing down side - the speed caps, the driving personality slowing down
    # limit, the stopped lead brake (E1), the early approach - runs on every car with openpilot longitudinal
    # (stock_plan.decel_targets, Tesla too); on Tesla the stock MPC weight, the stock acceleration limit and no free road raise
    # stay. Every other car: False, as kova_stock_plan.
    # KOVA: 감속 쪽(상한·성향 감속 한도·E1·먼 앞차)은 콤마 종방향 차 전부 — 테슬라도 MPC 무게·가속 한도 순정·빈 길 가속 0 은 그대로.
    self.kova_stock_decel = self.kova_stock_plan and not decel_targets(CP)

  def _kova_lane_change_plan(self, sm, lane_change_speed, now_ns, v_cruise, personality, reset_state):
    # KOVA: fit the speed to the gap in the target lane while the turn signal waits (kovapilot/longitudinal/lane_change_speed.py)
    lane_change_eligible = (lane_change_speed is not None and self.CP.openpilotLongitudinalControl and not self.CP.dashcamOnly)
    self.lane_change_plan = None
    if lane_change_eligible:
      plan = lane_change_speed.update(sm, now_ns, v_cruise=v_cruise, t_follow=get_T_FOLLOW(personality),
                                      reset_state=reset_state or sm['controlsState'].forceDecel)
      self.lane_change_plan = plan if plan.active else None
    return lane_change_eligible

  def _kova_mpc_weights(self, sm, launch, now_ns, reset_state, prev_accel_constraint, personality):
    # KOVA: the launch state (launch.constrain below) runs with openpilot longitudinal without PCM cruise. In a turn and after it
    # until that state is done (also its first turn frame, kova_launchaccelpush2_1205) the MPC weight and the cruise limits are
    # those of before (janpoo 12/05 17:00 / 18:40 '2.B'). KOVA: 회전 안·회전 뒤 풀릴 때까지(회전 첫 프레임부터)는 MPC 무게·크루즈 상한 지금 값.
    launch_runs = (launch is not None and self.CP.openpilotLongitudinalControl and not self.CP.pcmCruise and not self.CP.dashcamOnly
                   and not self.CP.notCar)
    leaving_turn = launch_runs and launch.leaving_turn_now(sm, now_ns=now_ns, reset_state=reset_state)

    # KOVA kova_launchaccel_1205 (janpoo 12/05 16:14): the weights of LongitudinalMpc.set_weights, with the acceleration change
    # factor of the driving personality table (personality_weights.MPC_JERK_FACTOR, unknown: standard) in place of
    # long_mpc.get_jerk_factor. long_mpc.py is unchanged. KOVA: MPC 가속 변화 무게를 주행 성향 표에서 가져온다(나머지 무게 그대로).
    # In a turn and after it until the launch state is done the factor of before (personality_weights.TURN_MPC_JERK_FACTOR,
    # kova_launchaccelpush2_1205, janpoo 12/05 18:40 '2.B'), as the turn cruise limits below. KOVA: 회전 안·회전 뒤 풀릴 때까지는 지금 무게.
    if leaving_turn:
      jerk_factor = turn_mpc_jerk_factor(personality)
    elif self.kova_stock_plan:  # KOVA kova_teslalongimpl_1210: long_mpc.set_weights 의 순정 값
      jerk_factor = get_jerk_factor(personality)
    else:
      jerk_factor = mpc_jerk_factor(personality)
    a_change_cost = A_CHANGE_COST if prev_accel_constraint else 0
    self.mpc.set_cost_weights([X_EGO_OBSTACLE_COST, X_EGO_COST, V_EGO_COST, A_EGO_COST, jerk_factor * a_change_cost, jerk_factor * J_EGO_COST],
                              [LIMIT_COST, LIMIT_COST, LIMIT_COST, DANGER_ZONE_COST])
    return launch_runs, leaving_turn

  def _kova_stopped_lead_fcw(self, sm, v_ego):
    # KOVA kova_stopaeb2_1206 E1 (janpoo 12/05 23:49:19): the SCC lead (radard leadOne from the stock camera SCC object,
    # kova_sccport_1206 C a, c, d) needing 2.5 m/s^2 or more to stop 2 m before it raises this same forward collision warning
    # (selfdrived: with openpilot engaged) and brakes at ACCEL_MIN below (kovapilot/longitudinal/stopped_scc_lead.py). The MPC
    # warning is unchanged; leadTwo never starts it (janpoo 12/06 13:29:52 2 A).
    # KOVA: SCC 앞차(첫째) 2 m 앞에 서는 데 2.5 m/s² 넘게 필요하면 같은 충돌 경고 + 아래 -3.5 후보.
    # KOVA kova_teslalongimpl_1210: not with the stock planner only (E1 0). KOVA: 순정 계획기만이면 E1 0
    # KOVA kova_tesladecelimpl_1211: with openpilot longitudinal on Tesla too (kova_stock_decel). KOVA: 콤마 종방향이면 테슬라도 E1
    stopped_lead_brake = not self.kova_stock_decel and self.stopped_lead_brake.update(sm['radarState'].leadOne, v_ego, sm['carState'].standstill)
    self.fcw = self.fcw or stopped_lead_brake
    return stopped_lead_brake

  def _kova_aggressive_boost(self, personality, v_ego, output_a_target_e2e):
    # KOVA kova_up10_1215 (asked 1): without comma AccelBoost the master-jh aggressive boost, as before 1.0. KOVA: 끔이면 옛 공격 +0.1.
    if not upstream_v10.ACCEL_BOOST and personality == log.LongitudinalPersonality.aggressive:
      speed_scale = np.interp(v_ego, [5.0, 10.0], [0.0, 1.0])
      accel_scale = np.interp(output_a_target_e2e, [-1.0, -0.5], [0.0, 1.0])
      output_a_target_e2e += AGGRESSIVE_ACCEL_BOOST * speed_scale * accel_scale
    return output_a_target_e2e

  def _kova_cruise_limits(self, sm, v_ego, a_cruise_min, leaving_turn):
    A_CRUISE_MIN = _stock().A_CRUISE_MIN  # the stock planner's (read at the call)
    # KOVA kova_personaccel_1204 (janpoo 12/04 00:48): the cruise candidate towards the set speed is clipped to the limits of the
    # driving personality (personality_weights.CRUISE_ACCEL_LIMITS: slowing down at most 0.8 / 0.5 / 0.4 / 0.3 m/s^2, accelerating
    # at most 2.0 / 2.0 / 1.4 to 0.9 / 1.1 to 0.7 m/s^2 since kova_launchaccel_1205, before 1.2 to 0.8 / 0.9 to 0.6); standard is
    # A_CRUISE_MIN and ACCEL_MAX as before, and so is the time
    # before selfdriveState is received. A forced deceleration (forceDecel: v_cruise 0) keeps A_CRUISE_MIN and ACCEL_MAX.
    # The cruise jerk limits below in get_cruise_accel are unchanged, so a level changed while driving is followed within them.
    # KOVA: 설정 속도에 맞추는 크루즈 후보의 감속·가속 한도가 주행 성향을 따른다(2칸·못 받음·강제 감속은 지금과 같음).
    # KOVA kova_up10_1215: comma 1.0 (#39574) gives the forced deceleration its own floor above (a_cruise_min = A_FORCE_DECEL_MIN);
    # this branch keeps it. KOVA: 강제 감속의 하한은 순정 1.0 꼴(위 a_cruise_min).
    if sm['controlsState'].forceDecel:
      a_cruise_max = ACCEL_MAX
    elif self.kova_stock_decel:  # KOVA kova_teslalongimpl_1210: 순정 계획기만이면 순정 한도
      a_cruise_min, a_cruise_max = A_CRUISE_MIN, ACCEL_MAX
    elif self.kova_stock_plan:
      # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '2.A' 감속 쪽만): the slowing down limit of the driving personality and
      # the stock acceleration limit (Tesla). KOVA: 감속 한도만 주행 성향(1칸 0.8·2칸 0.5·3칸 0.4·4칸 0.3 m/s²), 가속 한도는 순정 ACCEL_MAX.
      a_cruise_min, a_cruise_max = cruise_accel_limits(received_personality(sm), v_ego)[0], ACCEL_MAX
    elif leaving_turn:
      # KOVA kova_launchaccelpush_1205 (janpoo 12/05 17:00 '2.B'): in a turn and after it until the launch state is done (see
      # leaving_turn above), the cruise limits of before (personality_weights.TURN_CRUISE_ACCEL_LIMITS), as the turn limits themselves.
      # KOVA: 회전 안·회전 뒤 풀릴 때까지는 크루즈 후보도 지금 값(3칸 1.2·4칸 0.9 등), 풀리면 위 성향 표.
      a_cruise_min, a_cruise_max = turn_cruise_accel_limits(received_personality(sm), v_ego)
    else:
      a_cruise_min, a_cruise_max = cruise_accel_limits(received_personality(sm), v_ego)
    # KOVA kova_up10_1215 4부: comma 1.0 (#39589) the cruise accel from the predicted speed (v_desired_filter), as comma wrote it
    # (janpoo 12/16 09:20:35 '6. a'). KOVA: 크루즈 가속은 예측 속도 기준(순정 1.0).
    v_cruise_from = self.v_desired_filter.x
    return a_cruise_min, a_cruise_max, v_cruise_from

  def _kova_speed_caps(self, sm, candidates, v_ego, v_cruise, reset_state, a_cruise_prev, lane_change_eligible, *, camera_speed_cap,
                       camera_eligible, curve_speed_cap, curve_eligible, road_limit_speed_cap, road_limit_eligible, bump_speed_cap,
                       bump_eligible, nav_turn_speed_cap, nav_turn_eligible, camera_decel_mps2, road_limit_decel_mps2, camera_recovery,
                       road_limit_recovery, bump_recovery):
    lp = _stock()  # the stock planner's names (read at the call)
    J_CRUISE_BP, J_CRUISE_VALS, A_CRUISE_MIN, get_cruise_accel = lp.J_CRUISE_BP, lp.J_CRUISE_VALS, lp.A_CRUISE_MIN, lp.get_cruise_accel
    # KOVA kova_teslalongimpl_1210: no speed caps and free road raise with the stock planner only. KOVA: 순정 계획기만이면 상한·빈 길 가속 0
    # KOVA kova_tesladecelimpl_1211: the speed caps with openpilot longitudinal on Tesla too (the free road raise below stays off
    # there). KOVA: 상한은 콤마 종방향이면 테슬라도(빈 길 가속은 아래에서 테슬라 0 그대로).
    caps_enabled = (self.CP.openpilotLongitudinalControl and not self.CP.dashcamOnly and not reset_state and
                    not sm['controlsState'].forceDecel and not self.kova_stock_decel)
    # KOVA: a curve or navigation turn cap still being applied stays here after its input stops counting, to be released below
    releasing = self.a_speed_cap is not None and (self.speed_cap_releasing or self.speed_cap_source in SLOW_RELEASE_SOURCES)
    if caps_enabled and (camera_eligible or curve_eligible or road_limit_eligible or bump_eligible or nav_turn_eligible or
                         lane_change_eligible or releasing):
      lane_change_cap = self.lane_change_plan.cap if self.lane_change_plan is not None else None
      caps = {"camera": (camera_speed_cap, camera_eligible), "curve": (curve_speed_cap, curve_eligible),
              "road_limit": (road_limit_speed_cap, road_limit_eligible), "bump": (bump_speed_cap, bump_eligible),
              "nav_turn": (nav_turn_speed_cap, nav_turn_eligible), "lane_change": (lane_change_cap, lane_change_eligible)}
      # KOVA: a curve or navigation turn cap whose input stops counting (under 3 m/s, a stale input) is released at the
      # cruise jerk limit like an expired cap below, not dropped at once (janpoo 2026-11-30); the other sources as before
      dropped = self.speed_cap_source is not None and not caps[self.speed_cap_source][1]
      if dropped:
        if self.speed_cap_source in SLOW_RELEASE_SOURCES:
          self.speed_cap_releasing = True
        else:
          self.a_speed_cap = None
        self.speed_cap_source = None
        self.speed_cap_recovery = False
      # KOVA kova_limitsync2_1203 (janpoo 12/03 21:52, 23:33): a camera event cap followed on the last frame stays while the car
      # is still faster than it, even once the set speed is at or under it (road limit sync 2 lowers the set speed to the limit
      # after 3 s, or the driver lowers it), so its planned deceleration (up to A_SPEED_CAP_MIN) carries on down to the cap.
      # Reached, it is let go as before and the cruise candidate takes the car on to the set speed. Only a cap under the set
      # speed starts to be followed, so a cap let go is not taken up again while it is at or over the set speed (no flicker).
      # KOVA: 설정 속도가 상한 밑으로 내려가도 차가 그 상한보다 빠른 동안은 따라가던 카메라·도로 제한·방지턱 상한을 이어 쓴다.
      following = self.speed_cap_source if self.speed_cap_followed and self.speed_cap_source in CAMERA_EVENT_SOURCES else None
      selected = min(((cap, source) for source, (cap, eligible) in caps.items()
                      if eligible and cap is not None and isfinite(cap) and 0 < cap and
                      (cap < v_cruise or (source == following and v_ego > cap))), default=None)
      self.speed_cap_followed = selected is not None
      if selected is not None:
        if dropped or self.speed_cap_releasing:  # another cap takes over: it starts from the cruise as before
          self.a_speed_cap = None
        self.speed_cap_releasing = False
        cap, self.speed_cap_source = selected
        # KOVA kova_limitsync2_1203: a recovery ramp back to the set speed after a road limit, speed camera or speed bump
        self.speed_cap_recovery = bool({"camera": camera_recovery, "road_limit": road_limit_recovery,
                                        "bump": bump_recovery}.get(self.speed_cap_source, False))
        cap_prev = self.a_speed_cap if self.a_speed_cap is not None else a_cruise_prev
        a_min, a_max = A_CRUISE_MIN, ACCEL_MAX
        # Stock navigation cameras and road limits plan stronger decelerations than the cruise limit.
        cap_decel_mps2 = {"camera": camera_decel_mps2, "road_limit": road_limit_decel_mps2,
                          "lane_change": -lcs.ACCEL_MIN}.get(self.speed_cap_source)
        if cap_decel_mps2 is not None and isfinite(cap_decel_mps2) and cap_decel_mps2 > -A_CRUISE_MIN:
          # The camera approach was planned for this deceleration; follow it, never beyond A_SPEED_CAP_MIN,
          # and settle onto the cap from below without overshooting it (the jerk limits still apply).
          a_min = max(-cap_decel_mps2, A_SPEED_CAP_MIN)
          a_max = min(ACCEL_MAX, max(0.0, (cap - v_ego) / SPEED_CAP_SETTLE_TIME))
        # KOVA kova_up10_1215 4부 (janpoo 12/16 09:20:35 '6. a', comma 1.0 #39589): the cap candidate from the predicted speed like the
        # cruise candidate; the planned deceleration a_min and the settle a_max above keep the current speed. KOVA: 상한도 예측 속도 기준.
        self.a_speed_cap = get_cruise_accel(cap, self.v_desired_filter.x, cap_prev, self.output_a_target, self.dt, a_min, a_max)
      elif self.a_speed_cap is not None:
        # An expired cap is released at the existing positive cruise jerk limit.
        step = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS) * self.dt
        self.a_speed_cap = min(self.a_speed_cap + step, self.a_cruise)
        if self.a_speed_cap >= self.a_cruise:
          self.a_speed_cap = None
          self.speed_cap_source = None
          self.speed_cap_releasing = False
          self.speed_cap_recovery = False
      if self.a_speed_cap is not None:
        candidates.append((self.a_speed_cap, LongitudinalPlanSource.cruise, False))
    else:
      self.a_speed_cap = None
      self.speed_cap_followed = False
      self.speed_cap_source = None
      self.speed_cap_releasing = False
      self.speed_cap_recovery = False
    return caps_enabled

  def _kova_free_raise(self, sm, candidates, caps_enabled, curve_offset, a_e2e_model, output_a_target_e2e, output_should_stop_e2e,
                       turn_ahead_m, v_ego, v_cruise, personality, nav_known):
    # KOVA: free road raise (kovapilot/longitudinal/free_accel.py, janpoo 2026-12-02): with no lead and the model only holding
    # its speed, lift the model candidate towards the set speed after 3 s, the same with or without navigation guidance
    # (kova_accelup_push_1207, janpoo 2026-12-07 decision 5 = A: nav_known is passed on but does not change the raise);
    # any hold reason keeps the model value at once.
    # The cruise candidate stays in the minimum, so the car never goes over the set speed.
    # KOVA kova_limitsync2_1203 (janpoo 12/03 23:45 '1. 넣자'): a recovery ramp back to the set speed (after a road limit,
    # speed camera or speed bump, while it lasts and while it is released) does not hold the raise; the ramp cap stays in the
    # minimum as the upper limit, so the car still climbs no faster than the ramp. Approaching and holding a cap hold it as before.
    # KOVA: 되돌아가기 램프 동안에는 빈 길 가속 올림을 쉬지 않는다(램프 상한은 그대로 위 한계).
    capped = ((self.a_speed_cap is not None and not self.speed_cap_recovery) or curve_offset < 0.0 or
              self.lane_change_plan is not None or self.a_lane_change_raise is not None)
    reasons = hold_reasons(a_e2e=a_e2e_model, should_stop_e2e=output_should_stop_e2e, model=sm['modelV2'],  # KOVA kova_up10_1215
                           radar_state=sm['radarState'], capped=capped, turn_ahead_m=turn_ahead_m, v_ego=v_ego,
                           standstill=sm['carState'].standstill)
    # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '2.A'): the free road raise (the acceleration side) stays off on Tesla.
    # KOVA: 빈 길 가속(가속 쪽)은 테슬라 0 그대로.
    raise_enabled = caps_enabled and not self.kova_stock_plan and not upstream_v10.ACCEL_BOOST
    a_e2e_raised = self.free_raise.update(enabled=raise_enabled, reasons=reasons, a_e2e=output_a_target_e2e, v_ego=v_ego,
                                          v_cruise=v_cruise, personality=personality, nav_known=nav_known)
    if a_e2e_raised != output_a_target_e2e:
      candidates[2] = (a_e2e_raised, LongitudinalPlanSource.e2e, output_should_stop_e2e)
    # KOVA kova_drive10_1216 (janpoo 12/16 20:03:52 '1 2 3 4 단계 모두 좀 추종 가속을 조금 올릴 필요'): while a radar lead pulls away
    # beyond the gap level's distance, the model candidate gets the gap level's bias and share (kovapilot/longitudinal/follow_boost.py);
    # the lead MPC and the cruise candidate stay in the minimum, the same holds as the free road raise (caps, curve, lane change).
    # KOVA: 앞차가 간격 밖에서 멀어질 때만 모델 후보에 칸별 덧붙임(앞차 MPC·크루즈는 최소값에 그대로).
    a_e2e_now = candidates[2][0]
    a_e2e_follow = self.follow_boost.update(enabled=caps_enabled and not self.kova_stock_plan, lead=sm['radarState'].leadOne, v_ego=v_ego,
                                            a_e2e=a_e2e_now, should_stop_e2e=output_should_stop_e2e, held=capped,
                                            personality=personality)
    if a_e2e_follow != a_e2e_now:
      candidates[2] = (a_e2e_follow, LongitudinalPlanSource.e2e, output_should_stop_e2e)

  def _kova_late_candidates(self, sm, candidates, v_ego, personality, reset_state, a_prev, stopped_lead_brake):
    # KOVA kova_teslalongimpl_1210: no early approach with the stock planner only. KOVA: 순정 계획기만이면 먼 앞차 일찍 줄임 0
    # KOVA kova_tesladecelimpl_1211: with openpilot longitudinal on Tesla too (kova_stock_decel). KOVA: 콤마 종방향이면 테슬라도 먼 앞차
    approach_enabled = self.CP.openpilotLongitudinalControl and not reset_state and not sm['controlsState'].forceDecel and not self.kova_stock_decel
    a_approach = self.update_approach(sm['radarState'], v_ego, personality, a_prev, approach_enabled,
                                      min(c[0] for c in candidates))
    if a_approach is not None:
      candidates.append((a_approach, LongitudinalPlanSource.lead0, False))

    # KOVA kova_stopaeb2_1206 E1: straight to the deceleration limit, past the MPC's gentle ramp, with openpilot longitudinal only
    self.stopped_lead_braking = stopped_lead_brake and self.CP.openpilotLongitudinalControl and not reset_state
    if self.stopped_lead_braking:
      candidates.append((ACCEL_MIN, LongitudinalPlanSource.lead0, False))
    # KOVA kova_e1side_1206 (janpoo 12/06 15:06:03 '5. B'): once E1 ends, from its plan to the lowest other candidate over 0.2 s
    # (BrakeRelease: never above that candidate, E1 again at once, also without a lead); the warning and the flag end at once.
    # KOVA: E1 이 풀리면 0.2초에 걸쳐 보통 계획으로(경고·깃발은 그 프레임에 끔).
    a_release = self.stopped_lead_release.update(self.stopped_lead_braking, a_prev, min(c[0] for c in candidates),
                                                 self.CP.openpilotLongitudinalControl and not reset_state)
    if a_release is not None:
      candidates.append((a_release, LongitudinalPlanSource.lead0, False))

  def _kova_launch(self, sm, candidates, launch_runs, launch, now_ns, reset_state, output_a_target, a_prev):
    # KOVA: launch from a standstill and leaving a turn by driving personality (kovapilot/longitudinal/launch_profile.py);
    # only lowers the target and keeps the stop request while it holds, so stops, braking and the lead MPC win as they are.
    # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): with the model candidate (candidates[2]) and the lowest and any stop
    # of the others apart, the launch state follows a lead that left while the model says stop once the model path 10 s ahead goes
    # too, without the model candidate (the others win as they are), and the plan source is theirs then (launch_profile.py).
    # KOVA: 앞차가 떠나고 모델 10초 길도 가면 모델 후보만 빼고 출발(다른 후보의 서라·감속은 그대로), 출처도 그 후보 것.
    if launch_runs:
      others = candidates[:2] + candidates[3:]
      others_low = min(others, key=lambda c: c[0])
      lead_go = LeadGoInputs(candidates[2][0], candidates[2][2], others_low[0], any(c[2] for c in others))
      output_a_target, self.output_should_stop = launch.constrain(
        sm, now_ns=now_ns, reset_state=reset_state, should_stop=self.output_should_stop,
        target_accel=output_a_target, previous_accel=a_prev, dt=self.dt, lead_go=lead_go,
      )
      if launch.lead_go_model_used is not None:
        self.mpc.source = LongitudinalPlanSource.e2e if launch.lead_go_model_used else others_low[1]
      self.kova_lead_go = launch.lead_go_state
    else:
      self.kova_lead_go = 0
    return output_a_target

  def update_lane_change_raise(self, v_ego, a_e2e):
    """KOVA lane change speed, a higher target (LaneChangeSpeedPlan.floor): lift only the model candidate towards it, at
    most lcs.RAISE_ACCEL_MAX with the cruise jerk limits, while the model asks for at least lcs.RAISE_E2E_MIN. The other
    candidates (lead MPC, cruise, speed caps, approach) stay in the minimum. Released at the cruise jerk limit."""
    lp = _stock()  # the stock planner's names (read at the call)
    J_CRUISE_BP, J_CRUISE_VALS, get_cruise_accel = lp.J_CRUISE_BP, lp.J_CRUISE_VALS, lp.get_cruise_accel
    floor = self.lane_change_plan.floor if self.lane_change_plan is not None else None
    if floor is not None:
      prev = self.a_lane_change_raise if self.a_lane_change_raise is not None else self.output_a_target
      # KOVA kova_up10_1215 4부 (janpoo 12/16 09:20:35 '6. a', comma 1.0 #39589): from the predicted speed like the cruise candidate
      self.a_lane_change_raise = get_cruise_accel(floor, self.v_desired_filter.x, prev, self.output_a_target, self.dt, 0.0,
                                                  lcs.RAISE_ACCEL_MAX)
    elif self.a_lane_change_raise is not None:
      self.a_lane_change_raise -= np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS) * self.dt
      if self.a_lane_change_raise <= a_e2e:
        self.a_lane_change_raise = None
    if self.a_lane_change_raise is None or a_e2e < lcs.RAISE_E2E_MIN:
      return a_e2e
    return max(a_e2e, self.a_lane_change_raise)

  def update_approach(self, radarstate, v_ego, personality, a_prev, enabled, a_others):
    if not enabled:
      self.approach_active = False
      self.a_approach = None
      return None
    t_follow = get_T_FOLLOW(personality)
    a_req = None
    for lead in (radarstate.leadOne, radarstate.leadTwo):
      a = get_approach_decel(lead, v_ego, t_follow, self.approach_active)
      if a is not None and (a_req is None or a > a_req):
        a_req = a
    if self.approach_active:
      self.approach_active = a_req is not None and a_req >= APPROACH_DECEL_STOP
    else:
      self.approach_active = a_req is not None and APPROACH_DECEL_START <= a_req <= APPROACH_DECEL_MAX
    step = APPROACH_JERK * self.dt
    if self.approach_active:
      prev = self.a_approach if self.a_approach is not None else a_prev
      self.a_approach = float(np.clip(-min(a_req, APPROACH_DECEL_MAX), prev - step, prev + step))
    elif self.a_approach is not None:
      # release at the same jerk; gone once the other candidates ask for less acceleration
      self.a_approach += step
      if self.a_approach >= a_others:
        self.a_approach = None
    return self.a_approach
