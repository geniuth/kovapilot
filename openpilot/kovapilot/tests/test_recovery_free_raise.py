"""The recovery ramp back to the set speed after a road limit, speed camera or speed bump no longer holds the free road raise
(kova_limitsync2_1203, janpoo 12/03 23:45 '1. 넣자').

After a road limit ends the cap climbs back to the set speed at the profile acceleration (camera_shadow.Recovery, 0.35 / 0.55 /
0.8 m/s^2), but while any speed cap was followed the planner kept the free road raise off (free_accel 'cap' hold reason), so
the car only took the model value (rlog 7d1 19:52:17-20: +0.08 to +0.11 m/s^2) under the climbing cap. Now a recovery ramp
does not hold the raise; the ramp cap stays in the planner minimum as the upper limit, so the car still climbs no faster than
the ramp. Approaching and holding a cap, a lead and the other hold reasons keep the raise off as before.

KOVA: 되돌아가기 램프 동안 빈 길 가속 올림이 쉬지 않는다. 램프 상한은 그대로 위 한계, 다가가기·제한 중·앞차는 바탕과 같다.
"""
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass

import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.camera_runtime import BUMP_KIND, CAMERA_KIND, CameraRuntime
from openpilot.kovapilot.longitudinal import free_accel as fa
from openpilot.kovapilot.navigation.camera_profile import RECOVERY_ACCEL_MPS2, speed_ramp
from openpilot.kovapilot.navigation.navcamd import NavCamera, camera_message
from openpilot.kovapilot.navigation.vehicle_navi import HDA_INFO_4A3_ADDR
from openpilot.kovapilot.tests.test_camera_runtime import camera_event
from openpilot.kovapilot.tests.test_cap_over_set_speed import DELAY_S, DT_NS, KPH, SEC, inputs, road_limit_runtime
from openpilot.kovapilot.tests.test_free_road_raise import set_model
from openpilot.kovapilot.tests.test_nav_speed_limit_group import can_event, hda_info
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.kovapilot.config import upstream_v10  # geniu 2026-12-17: the master-jh free road switches below


@pytest.fixture(autouse=True)
def _master_jh_free_road(monkeypatch):
  # geniu 2026-12-17: these check our free road raise (and the old aggressive +0.1), which upstream_v10 now turns off for comma
  # 1.0's AccelBoost; here with the master-jh switches. KOVA: 빈 길 올림 시험은 옛 스위치(AccelBoost 끔·올림 켬)로.
  monkeypatch.setattr(upstream_v10, "ACCEL_BOOST", False)
  monkeypatch.setattr(upstream_v10, "NO_FREE_ROAD_RAISE", False)

SET_KPH = 80.5  # carState.vCruise of rlog 7d1 19:52 (cluster 84)
LIMIT_END_S = 12.0  # the road limit 60 lasts 12 s, then 100 (over the set speed): the recovery starts


@dataclass
class Row:
  t: float
  v: float
  a: float
  cap: float | None
  recovery: bool
  raise_state: int
  reasons: tuple


@contextmanager
def recovery_held(monkeypatch):
  """As before kova_limitsync2_1203: the runtime reports no recovery ramp, so the planner holds the raise under it."""
  with monkeypatch.context() as m:
    m.setattr(CameraRuntime, "speed_cap", _held(CameraRuntime.speed_cap))
    yield


def _held(speed_cap):
  def wrapped(self, *args, **kwargs):
    cap = speed_cap(self, *args, **kwargs)
    self.cap_recovery = False
    return cap
  return wrapped


def lead():
  radar = log.RadarState.new_message()
  radar.leadOne = {"present": True, "dRel": 60.0, "vLead": 22.0, "vRel": 0.0, "aLeadK": 0.0}
  return radar


def drive(*, seconds=70.0, v0_kph=75.0, set_kph=SET_KPH, limit_kph=None, model_accel=0.08, nav_known=True, with_lead=None,
          monkeypatch=None, open_loop_v=None, personality=log.LongitudinalPersonality.standard):
  """Closed loop at 20 Hz: the stock navigation road limit (60 for LIMIT_END_S, then 100) -> the road limit runtime -> the
  planner, whose output acts on the car after DELAY_S. The model asks for model_accel (rlog 7d1 19:52:17-20: about 0.08).
  with_lead(t) puts a lead in radarState. With monkeypatch the recovery holds the raise as before (recovery_held).
  open_loop_v(t) replaces the car speed."""
  limit_kph = limit_kph or (lambda t: 60 if t < LIMIT_END_S else 100)
  with recovery_held(monkeypatch) if monkeypatch is not None else nullcontext():
    cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=DELAY_S)
    v = v0_kph * KPH
    plan = LongitudinalPlanner(cp, init_v=v)
    sm = inputs(vEgo=v, vCruise=set_kph)
    sm["selfdriveState"].personality = personality
    nav = NavCamera((0, HDA_INFO_4A3_ADDR), session="s", road_limit=True)
    runtime = road_limit_runtime()
    pipe = [0.0] * int(round(DELAY_S / DT_MDL))
    rows = []
    for i in range(int(seconds / DT_MDL)):
      t, now = i * DT_MDL, SEC + i * DT_NS
      if open_loop_v is not None:
        v = open_loop_v(t)
      cs = sm["carState"]
      cs.vEgo, cs.aEgo = v, pipe[-1]
      set_model(sm, v, model_accel)
      sm["radarState"] = lead() if with_lead is not None and with_lead(t) else log.RadarState.new_message()
      if i % 2 == 0:
        nav.handle_can(can_event(hda_info(limit_kph(t), 1), now))
        nav.update_speed(now, v)
        message = camera_message(nav.step(now))
        message.logMonoTime = now
        runtime.update(message.as_reader())
      cap = runtime.speed_cap(now, v, set_kph * KPH)
      plan.update(sm, now_ns=now, road_limit_speed_cap=cap, road_limit_eligible=True, road_limit_decel_mps2=runtime.cap_decel_mps2,
                  road_limit_recovery=runtime.cap_recovery, nav_known=nav_known)
      a = float(plan.output_a_target)
      rows.append(Row(t, v, a, cap, runtime.cap_recovery, int(plan.free_raise.state), tuple(plan.free_raise.reasons)))
      pipe = [a] + pipe[:-1]
      v = max(0.0, v + pipe[-1] * DT_MDL)
  return rows


def ramp_rows(rows):
  return [r for r in rows if r.recovery and r.cap is not None]


def on_the_ramp(new, old):
  """Pairs of frames of two runs while the first is under a recovery ramp (the held run reports none)."""
  return [(n, o) for n, o in zip(new, old, strict=True) if n.recovery and n.cap is not None]


def back(rows):
  """Seconds from the end of the limit to within 1 km/h of the set speed."""
  return next(r.t for r in rows if r.t > LIMIT_END_S and r.v >= (SET_KPH - 1.0) * KPH) - LIMIT_END_S


def over_the_set_speed(rows):
  return max(r.v for r in rows if r.t > LIMIT_END_S) - SET_KPH * KPH


@pytest.mark.parametrize("nav_known", [True, False])
def test_the_recovery_ramp_does_not_hold_the_raise(monkeypatch, nav_known):
  new = drive(nav_known=nav_known)
  old = drive(nav_known=nav_known, monkeypatch=monkeypatch)
  ramp = ramp_rows(new)
  assert ramp and ramp[0].t >= LIMIT_END_S
  # under the ramp the raise waits its 3 s (also without guidance since kova_accelup_push_1207, decision 5 = A; 5 s before)
  # and climbs; as before it was held ('cap') the whole ramp
  wait = fa.WAIT_S
  raising = [r for r in ramp if r.raise_state == fa.RaiseState.raising]
  assert raising and raising[0].t <= ramp[0].t + wait + 0.2
  assert all("cap" not in r.reasons for r in ramp)
  assert all("cap" in o.reasons for _, o in on_the_ramp(new, old))
  # the car gets back to the set speed sooner (before: the model value under the ramp)
  assert back(new) < back(old) - 2.0


@pytest.mark.parametrize("personality", [log.LongitudinalPersonality.relaxed, log.LongitudinalPersonality.standard,
                                         log.LongitudinalPersonality.aggressive])
@pytest.mark.parametrize("nav_known", [True, False])
def test_the_car_stays_under_the_ramp_and_no_more_over_the_set_speed(monkeypatch, personality, nav_known):
  new = drive(personality=personality, nav_known=nav_known)
  old = drive(personality=personality, nav_known=nav_known, monkeypatch=monkeypatch)
  ramp = ramp_rows(new)
  # the ramp cap stays the upper limit: the car never over it in the closed loop
  assert ramp and max(r.v - r.cap for r in ramp) <= 0.0
  # no more over the set speed than before (this loop's 0.5 s delay: about 0.1 m/s, 0.2 aggressive, in both), and back on it
  assert over_the_set_speed(new) <= over_the_set_speed(old) + 0.01
  assert new[-1].v == pytest.approx(SET_KPH * KPH, abs=0.1)


def test_the_accel_target_under_the_ramp_is_not_lower(monkeypatch):
  # open loop on the same car speed (the run as before): under the ramp the new target is never lower than before
  old = drive(monkeypatch=monkeypatch)
  speeds = {round(r.t, 2): r.v for r in old}
  new = drive(open_loop_v=lambda t: speeds[round(t, 2)])
  assert [r.cap for r in new] == [r.cap for r in old]
  ramp = on_the_ramp(new, old)
  assert ramp and all(n.a >= o.a - 1e-9 for n, o in ramp)
  assert max(n.a - o.a for n, o in ramp) > 0.2


@pytest.mark.parametrize("case", ["lead_on_the_ramp", "approach_and_hold", "model_braking"])
def test_unchanged_cases_are_as_before(monkeypatch, case):
  kwargs = {
    # a lead keeps the raise off as before (the 'lead' hold reason), the ramp or not
    "lead_on_the_ramp": {"with_lead": lambda t: t >= 10.0},
    # approaching and holding the limit, before the recovery
    "approach_and_hold": {"seconds": LIMIT_END_S},
    # the model braking (the 'model' hold reason) under the ramp
    "model_braking": {"model_accel": -0.5},
  }[case]
  new = drive(**kwargs)
  old = drive(monkeypatch=monkeypatch, **kwargs)
  assert [(r.v, r.a, r.cap) for r in new] == [(r.v, r.a, r.cap) for r in old]


def test_after_the_ramp_the_planner_is_as_without_a_cap(monkeypatch):
  # the ramp ends on the set speed: then no cap is left and the hold reasons are the same as before
  new, old = drive(), drive(monkeypatch=monkeypatch)
  end_new = max(r.t for r in new if r.cap is not None)
  end_old = max(r.t for r in old if r.cap is not None)
  assert end_new == end_old and end_new > LIMIT_END_S
  assert all("cap" not in r.reasons for r in new if r.t > end_new + 1.0)
  assert all("cap" not in r.reasons for r in old if r.t > end_old + 1.0)
  assert new[-1].v == pytest.approx(SET_KPH * KPH, abs=0.1) and old[-1].v == pytest.approx(SET_KPH * KPH, abs=0.1)


@pytest.mark.parametrize("kind", [CAMERA_KIND, BUMP_KIND])
def test_camera_and_bump_recoveries_are_reported_alike(kind):
  # a 15 m/s camera event approached and passed (the same CameraShadow for every kind): its cap is an approach, then a
  # recovery ramp (profile 2) reported as such until it ends
  runtime = CameraRuntime(2, kind=None)
  flags = []
  for seq, distance, state in ((1, 400.0, "present"), (2, 20.0, "present"), (3, 0.0, "passed")):
    runtime.update(camera_event(seq, distance, state=state))
    cap = runtime.speed_cap(seq * 100_000_000, 15.0, 30.0)
    flags.append((state, cap is not None, runtime.cap_recovery))
  assert flags[1] == ("present", True, False)
  assert flags[2] == ("passed", True, True)
  ramp = speed_ramp(15.0, 30.0, RECOVERY_ACCEL_MPS2[2])
  assert runtime.speed_cap(300_000_000 + int((ramp.duration_s + 0.1) * SEC), 15.0, 30.0) is None
  assert runtime.cap_recovery is False
  # the planner follows the recovery cap without holding the raise, whichever source gives it
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=DELAY_S)
  plan, sm = LongitudinalPlanner(cp, init_v=15.0), inputs(vEgo=15.0, vCruise=108.0)
  source = {CAMERA_KIND: "camera", BUMP_KIND: "bump"}[kind]
  for i in range(40):
    set_model(sm, 15.0, 0.08)
    plan.update(sm, now_ns=SEC + i * DT_NS, nav_known=True, **{f"{source}_speed_cap": 20.0, f"{source}_eligible": True,
                                                               f"{source}_recovery": True})
    assert plan.speed_cap_source == source and plan.speed_cap_recovery
    assert "cap" not in plan.free_raise.reasons
  plan.update(sm, now_ns=SEC + 40 * DT_NS, nav_known=True, **{f"{source}_speed_cap": 20.0, f"{source}_eligible": True})
  assert not plan.speed_cap_recovery and "cap" in plan.free_raise.reasons
