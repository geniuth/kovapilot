"""Model yield (geniu 2026-12-15, id4-meb): accelerate with a lead pulling away or with nothing ahead.

On this branch it runs on every car with openpilot longitudinal except Tesla (the stock planner only), as the free road raise.

The planner takes the smallest of the lead MPC, the cruise, the driving model (e2e) and the speed caps
(longitudinal_planner.py). The model's desiredAcceleration is conservative and does not know the set speed, so:
  1. a lead accelerating away was followed late: the model value (often about 0) stayed the minimum while the MPC
     and the cruise asked for more, and the gap opened far beyond the following distance;
  2. a lead leaving the lane, or an empty road: the free road raise (free_accel.py) waits 3 s with no lead at all and
     then climbs at most 0.45 to 1.0 m/s^2.

Here the model candidate alone is lifted towards the lowest of the other candidates (lead MPC, cruise, speed caps),
so the car follows them as if the model were not in the minimum. Those candidates stay in the minimum unchanged: the
lead MPC (with its danger constraint), the set speed and every speed cap still limit the car, and the early approach
and the stopped lead brake (E1) are added after this as before. Only the acceleration side changes.

It yields once every condition has held for YIELD_CONFIRM_S:
  - the free road raise hold reasons other than "lead" (free_accel.hold_reasons): the model asks for no braking
    beyond -0.3 m/s^2 and no stop, its speed plan does not drop, no speed cap / curve / lane change, no navigation
    turn within 12 s, not slow;
  - every present lead (leadOne and leadTwo) is pulling away at or beyond the following distance (lead_pulling_away).
The lift climbs at the jerk of the driving personality, never above YIELD_ACCEL_MAX of the personality and never above
what is left to the set speed over free_accel.SETTLE_TIME_S, so it fades out on the set speed (the cruise candidate alone,
slowed by its jerk limit, would carry the car over it).
A hold reason other than the lead returns the model value at once (the model's own braking is never delayed);
a lead no longer pulling away lowers the lift at RELEASE_JERK (the lead MPC stays in the minimum meanwhile).
"""
from enum import IntEnum
from math import isfinite

import numpy as np

from openpilot.cereal import log
from openpilot.kovapilot.longitudinal.free_accel import SETTLE_TIME_S

Personality = log.LongitudinalPersonality

YIELD_CONFIRM_S = 0.5  # every condition held this long (a lead dropping out for a frame does not start it)
RELEASE_JERK = 2.0  # m/s^3, a lead no longer pulling away
# m/s^3 by driving personality, levels 1-4; unknown: standard
YIELD_JERK = {Personality.aggressive: 2.0, Personality.standard: 1.5, Personality.relaxed: 1.0, Personality.moreRelaxed: 0.7}
# m/s^2 by driving personality at or under / from YIELD_ACCEL_BP (linear in between); unknown: standard
YIELD_ACCEL_BP = (40.0 / 3.6, 80.0 / 3.6)
YIELD_ACCEL_MAX = {Personality.aggressive: (2.0, 1.5), Personality.standard: (1.6, 1.1), Personality.relaxed: (1.3, 0.9),
                   Personality.moreRelaxed: (1.0, 0.7)}

# A lead pulling away: to start, 0.5 m/s faster than the car or accelerating 0.3 m/s^2 while not slower than
# 0.3 m/s; to keep going, not closing by more than 0.3 m/s and not braking beyond -0.5 m/s^2.
START_V_REL = 0.5
START_A_LEAD = 0.3
KEEP_V_REL = -0.3
KEEP_A_LEAD = -0.5
# The gap beyond the following distance at equal speed (t_follow * v_ego + stop distance): to start, at most 2 m
# short of it; to keep going, at most 5 m short.
START_GAP_M = -2.0
KEEP_GAP_M = -5.0


def _by_personality(table: dict, personality, default):
  # the selfdriveState field reads as a capnp enum: compare, do not hash
  return next((value for level, value in table.items() if personality == level), default)


def yield_accel_max(personality, v_ego: float) -> float:
  low, high = _by_personality(YIELD_ACCEL_MAX, personality, YIELD_ACCEL_MAX[Personality.standard])
  return float(np.interp(v_ego if isfinite(v_ego) else 0.0, YIELD_ACCEL_BP, (low, high)))


def lead_pulling_away(lead, v_ego: float, t_follow: float, stop_distance: float, active: bool) -> bool:
  """True for an absent lead, or a present one pulling away at or beyond the following distance."""
  if not lead.present:
    return True
  values = (lead.dRel, lead.vRel, lead.aLeadK, v_ego, t_follow)
  if not all(isfinite(value) for value in values):
    return False
  gap = lead.dRel - (t_follow * max(v_ego, 0.0) + stop_distance)
  if active:
    return gap >= KEEP_GAP_M and lead.vRel >= KEEP_V_REL and lead.aLeadK >= KEEP_A_LEAD
  return gap >= START_GAP_M and (lead.vRel >= START_V_REL or (lead.aLeadK >= START_A_LEAD and lead.vRel >= KEEP_V_REL))


class YieldState(IntEnum):
  off = 0
  waiting = 1
  yielding = 2
  releasing = 3


class ModelYield:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self.state = YieldState.off
    self.wait_s = 0.0
    self.a_yield: float | None = None
    self.reason = "off"

  def update(self, *, enabled: bool, reasons: tuple[str, ...], radar_state, a_e2e: float, a_others: float, v_ego: float,
             v_cruise: float, personality, t_follow: float, stop_distance: float) -> float:
    """The model candidate: a_e2e, or lifted towards a_others (the lowest of the other candidates)."""
    other_reasons = tuple(reason for reason in reasons if reason != "lead")
    if not enabled or other_reasons or not all(isfinite(value) for value in (a_e2e, a_others, v_ego, v_cruise)):
      self.reset()
      self.reason = ",".join(other_reasons) if enabled and other_reasons else "off"
      return a_e2e

    # the keep thresholds only while yielding; waiting, releasing and off use the start thresholds
    keep = self.state == YieldState.yielding
    if not all(lead_pulling_away(lead, v_ego, t_follow, stop_distance, active=keep)
               for lead in (radar_state.leadOne, radar_state.leadTwo)):
      if self.state in (YieldState.yielding, YieldState.releasing) and self.a_yield is not None:
        # a lead no longer pulling away: lower the lift at RELEASE_JERK, the lead MPC stays in the minimum
        self.state = YieldState.releasing
        self.a_yield -= RELEASE_JERK * self.dt
        if self.a_yield > a_e2e:
          self.reason = "lead"
          return max(a_e2e, self.a_yield)
      self.reset()
      self.reason = "lead"
      return a_e2e

    self.reason = ""
    if self.state == YieldState.off:
      self.state, self.wait_s = YieldState.waiting, 0.0
    elif self.state == YieldState.releasing:
      self.state = YieldState.yielding  # pulling away again while releasing: on from the lift, no new wait
    if self.state == YieldState.waiting:
      self.wait_s += self.dt
      if self.wait_s < YIELD_CONFIRM_S:
        return a_e2e
      self.state = YieldState.yielding

    target = min(a_others, yield_accel_max(personality, v_ego), (v_cruise - v_ego) / SETTLE_TIME_S)
    prev = self.a_yield if self.a_yield is not None else a_e2e
    jerk = _by_personality(YIELD_JERK, personality, YIELD_JERK[Personality.standard])
    self.a_yield = min(target, prev + jerk * self.dt)
    return max(a_e2e, self.a_yield)
