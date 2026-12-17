"""kova_accelup_push_1207 (janpoo 2026-12-07 13:51:01 '잠깐만 왜 내비 안내가 있을 때랑 없을 때랑 나뉜거야 칸별 가속 관련은 굳이
네비랑 상관 없잖아?', 14:01:23 'A로 해줘' = decision 5 A): the free road raise is the same with or without navigation guidance.

- Levels 1-4, the guidance missing, missing for 1 s or longer, gone or back while raising, gone and back again and again:
  every frame of the closed loop (output, raise, state) is the one with guidance; FreeRoadRaise.update does not read
  nav_known any more (plannerd and the planner still pass it).
- plannerd's way (TurnAhead from kovaNavigation every 200 ms, known() and distance() to the planner): no kovaNavigation,
  guidance not started, only the legacy app or off the route is the same as a guidance with no turn ahead.
- The guidance still gives the turn hold reason: a turn within 12 s holds the raise as before; without guidance there is
  no turn to hold for, so the raise is the one without navigation.

KOVA: 빈 길 올림은 내비 안내와 관계없이 같다(12/07 정할 것 5 = A). 안내는 '다음 회전 12초 안' 쉼에만 쓴다.
"""
import random

import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import free_accel as fa
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import DT_NS, drive, first_raise, kph, nav_message, set_model
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.kovapilot.config import upstream_v10  # geniu 2026-12-17: the master-jh free road switches below


@pytest.fixture(autouse=True)
def _master_jh_free_road(monkeypatch):
  # geniu 2026-12-17: these check our free road raise (and the old aggressive +0.1), which upstream_v10 now turns off for comma
  # 1.0's AccelBoost; here with the master-jh switches. KOVA: 빈 길 올림 시험은 옛 스위치(AccelBoost 끔·올림 켬)로.
  monkeypatch.setattr(upstream_v10, "ACCEL_BOOST", False)
  monkeypatch.setattr(upstream_v10, "NO_FREE_ROAD_RAISE", False)

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
# nav_known by time; the raise climbs from about 3 s (60 -> 80 km/h)
GUIDANCE = {
  "none": False,
  "gap_1s": lambda t: not 6.0 <= t < 7.0,  # missing 1 s (the guidance hold of before kept it), then back
  "gap_3s": lambda t: not 6.0 <= t < 9.0,  # missing longer than 1 s, then back
  "gone": lambda t: t < 6.0,  # gone while raising
  "back": lambda t: t >= 6.0,  # back while raising
  "changing": lambda t: int(t / 1.5) % 2 == 0,  # gone and back every 1.5 s
}


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("guidance", list(GUIDANCE))
def test_every_frame_as_with_guidance(level, guidance):
  with_guidance = drive(personality=level, v0=kph(60), set_kph=80.0, seconds=16.0, nav_known=True)
  assert first_raise(with_guidance) is not None
  assert max(a_raise for *_, a_raise, _ in with_guidance if a_raise is not None) == pytest.approx(fa.raise_accel(level))
  assert drive(personality=level, v0=kph(60), set_kph=80.0, seconds=16.0, nav_known=GUIDANCE[guidance]) == with_guidance


@pytest.mark.parametrize("level", LEVELS)
def test_model_acceleration_and_slowing_down_as_with_guidance(level):
  for case in ({"v0": kph(60), "set_kph": 80.0, "model_accel": 1.5}, {"v0": kph(100), "set_kph": 80.0},
               {"v0": kph(40), "set_kph": 60.0, "model_accel": -0.2}):
    assert drive(personality=level, seconds=16.0, nav_known=False, **case) == drive(personality=level, seconds=16.0,
                                                                                       nav_known=True, **case)


def test_update_does_not_read_nav_known():
  # mostly no guidance with short blips of it (the guidance hold of before could not keep it up): every frame as with guidance
  rng = random.Random(1207)
  levels = [*LEVELS, None]
  a, b = fa.FreeRoadRaise(DT_MDL), fa.FreeRoadRaise(DT_MDL)
  for _ in range(20000):
    kw = {"enabled": rng.random() > 0.02, "reasons": () if rng.random() > 0.05 else ("lead",),
          "a_e2e": rng.uniform(-0.3, 0.4), "v_ego": rng.uniform(3.0, 30.0), "v_cruise": rng.uniform(3.0, 31.0),
          "personality": rng.choice(levels)}
    assert a.update(nav_known=rng.random() < 0.1, **kw) == b.update(nav_known=True, **kw)
    assert (a.state, a.wait_s, a.a_raise, a.reasons) == (b.state, b.wait_s, b.a_raise, b.reasons)


def plannerd_run(level, navigation, *, seconds=12.0, v=50 / 3.6):
  """plannerd's way (plannerd.py): a kovaNavigation every 200 ms (none when navigation is None) into TurnAhead, its
  distance() and known() to the planner; open loop at v, the set speed 80 km/h."""
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp, init_v=v)
  sm = planner_inputs(vEgo=v, vCruise=80.0)
  sm["selfdriveState"].personality = level
  ahead, out = fa.TurnAhead(), []
  for i in range(int(seconds / DT_MDL)):
    now = 1_000_000_000 + i * DT_NS
    if navigation is not None and i % 4 == 0:
      ahead.receive(navigation, now)
    set_model(sm, v)
    planner.update(sm, now_ns=now, turn_ahead_m=ahead.distance(now, v), nav_known=ahead.known(now))
    out.append((float(planner.output_a_target), planner.free_raise.a_raise, int(planner.free_raise.state),
                tuple(planner.free_raise.reasons)))
  return out


@pytest.mark.parametrize("level", LEVELS)
def test_no_kova_navigation_is_as_guidance_without_a_turn(level):
  guided = plannerd_run(level, nav_message())  # guiding; the guide point 800 m ahead is no turn (exit right)
  assert any(state == fa.RaiseState.raising for _, _, state, _ in guided)
  assert plannerd_run(level, None) == guided  # no kovaNavigation
  assert plannerd_run(level, nav_message(active=False)) == guided  # the app linked, not guiding
  assert plannerd_run(level, nav_message(source="kovaNaviLegacy")) == guided  # only the legacy app
  assert plannerd_run(level, nav_message(off_route=True)) == guided  # off the route


@pytest.mark.parametrize("level", LEVELS)
def test_turn_within_12s_still_holds_with_guidance(level):
  # a turn (12) 120 m ahead at 50 km/h (about 8.6 s): the raise keeps the model value ('turn'), as before
  turn = plannerd_run(level, nav_message(turn=12, distance=120.0))
  assert all(state == fa.RaiseState.off and a_raise is None and "turn" in reasons for _, a_raise, state, reasons in turn)
  # 200 m ahead (about 14.4 s) is beyond 12 s: no hold, as with no turn ahead
  assert plannerd_run(level, nav_message(turn=12, distance=200.0), seconds=5.0) == plannerd_run(level, nav_message(), seconds=5.0)
  # without guidance there is no turn to hold for: the raise is the one without navigation
  assert plannerd_run(level, nav_message(turn=12, distance=120.0, active=False)) == plannerd_run(level, None)
