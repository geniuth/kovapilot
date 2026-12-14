"""KOVA kova_limitexactimpl_1214 ④ B (janpoo 12/14 05:28:52 'B올려' - the answer to ④ of the 01:57 report: B, the comma screen's
limit number exact once the cap stays): a speed camera (section) or bump cap the planner holds at one number for 0.5 s (its wheel
number within 0.1 km/h, so the set speed ratio wobbling frame by frame keeps the stay) is shown as its cluster number even 1 km/h off
- the mean of the stay, only when more than 0.6 km/h off the shown number (no back and forth around x.5).
- held at cluster 59.96 with 61 shown -> 60 on the 10th frame (0.5 s); 70.36 with 71 -> 70; camera and bump; a cap 31 after 30 -> 31
  on the 10th frame (test_limit_display_1211 '1 km/h off' now 31), back and forth every 0.25 s still kept;
- around x.5 (60.45 +-0.1) or the ratio wobbling +-0.005 every frame for 10 s: the number changes once at most;
- coming down (the cap moving every frame): the numbers and their frames as before B, with or without the ratio wobbling, then the
  hold exact (the part 1 replay: 61 -> 60);
- ratio 1 (Tesla, no cluster speed) and inputs without carState: the same rule on the wheel number;
- curve, navigation turn and road limit caps as before (B is the camera and bump only).
KOVA: 콤마 화면 제한 숫자 — 상한이 한 값에 0.5초 머물면 1 차이도 맞춤(머문 평균, 0.6 넘게 다를 때만) · x.5·비율 흔들림 깜빡임 0 ·
내려오는 동안 숫자·때 그대로 · 비율 1·carState 없음 같은 규칙 · 커브·회전·도로 제한 그대로."""
import random
from unittest.mock import patch

import pytest
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.tests.test_limit_display_1211 import HYUNDAI, TESLA, shown

K = CV.KPH_TO_MS
RATIO = 57.145 / 60.0  # seg 119 camera-32 held at wheel 57.145 = cluster 60.0 (part 1 replay)
SET_KPH = 75.0  # the cluster set speed
HOLD_10_S = int(10.0 / DT_MDL)


def w(cluster_kph):
  """The planner's (wheel) cap the cluster shows as cluster_kph at RATIO."""
  return cluster_kph * RATIO


def frames(wheel_kph, ratios=None, *, source="camera", car_state=True):
  """(kph, reason) after each frame: wheel_kph[i] = the planner's cap of frame i (km/h), ratios[i] = the set speed ratio of frame i
  (carState vCruise / vCruiseCluster; RATIO when None); car_state False: inputs without carState."""
  display, rows = ld.LimitDisplay(HYUNDAI, DT_MDL), []
  for i, cap in enumerate(wheel_kph):
    r = RATIO if ratios is None else ratios[i]
    sm = {"carState": car.CarState.new_message(vCruise=SET_KPH * r, vCruiseCluster=SET_KPH)} if car_state else {}
    display.update(sm, followed=True, source=source, recovery=False, caps={source: cap * K}, v_cruise=SET_KPH * r * K)
    rows.append((display.kph, display.reason))
  return rows


def before_b():
  """The rule before B: the stay never changes the shown number."""
  return patch.object(ld, "EXACT_KPH", float("inf"))


def changes(rows):
  return sum(1 for a, b in zip(rows[:-1], rows[1:], strict=True) if a != b)


@pytest.mark.parametrize("source, reason", [("camera", ld.CAMERA), ("bump", ld.BUMP)])
@pytest.mark.parametrize("held, before, exact", [(59.96, 61, 60), (70.36, 71, 70)])
def test_a_held_cap_shown_exactly_on_the_10th_frame(source, reason, held, before, exact):
  steps = [w(before + 2)] * 20 + [w(before)] * 20 + [w(held)] * 30
  with before_b():
    old = frames(steps, source=source)
  new = frames(steps, source=source)
  assert old[29:] == [(before, reason)] * 41  # before B: 1 km/h off kept
  assert new[:49] == old[:49] and new[49:] == [(exact, reason)] * 21  # B: the 10th frame of the hold (0.5 s), then kept


@pytest.mark.parametrize("CP", [TESLA, HYUNDAI])
def test_1_kph_off_staying_half_a_second_shown_on_the_10th_frame(CP):
  cap = lambda kph: {"camera_speed_cap": kph * K, "camera_eligible": True}  # noqa: E731
  rows = shown(CP, [cap(30)] * 5 + [cap(31)] * 30)
  assert rows[:14] == [(30, ld.CAMERA)] * 14 and rows[14:] == [(31, ld.CAMERA)] * 21
  with before_b():
    assert shown(CP, [cap(30)] * 5 + [cap(31)] * 30)[-1] == (30, ld.CAMERA)  # before B: kept
  assert set(shown(CP, ([cap(30)] * 5 + [cap(31)] * 5) * 6)) == {(30, ld.CAMERA)}  # back and forth every 0.25 s: no stay, kept


@pytest.mark.parametrize("start", [60, 61])
def test_around_x5_and_a_wobbling_ratio_10_s_once_at_most(start):
  rng = random.Random(1214)
  lead = [w(start + 2)] * 20 + [w(start)] * 20  # the number shown when the cap comes to 60.45
  cases = {
    "x.5": ([w(60.45 + rng.uniform(-0.1, 0.1)) for _ in range(HOLD_10_S)], [RATIO] * HOLD_10_S),
    "ratio": ([w(60.45)] * HOLD_10_S, [RATIO + rng.uniform(-0.005, 0.005) for _ in range(HOLD_10_S)]),
    "both": ([w(60.45 + rng.uniform(-0.1, 0.1)) for _ in range(HOLD_10_S)],
             [RATIO + rng.uniform(-0.005, 0.005) for _ in range(HOLD_10_S)]),
    "every other frame": ([w(60.45)] * HOLD_10_S, [RATIO + (0.005 if i % 2 else -0.005) for i in range(HOLD_10_S)]),
  }
  for name, (caps, ratios) in cases.items():
    rows = frames(lead + caps, [RATIO] * len(lead) + ratios)
    assert rows[len(lead) - 1] == (start, ld.CAMERA), name
    hold = rows[len(lead) - 1:]
    assert changes(hold) <= 1 and {kph for kph, _ in hold} <= {60, 61}, name


@pytest.mark.parametrize("wobble", [0.0, 0.005])
def test_coming_down_as_before_then_the_hold_exact(wobble):
  rng = random.Random(119)
  caps, v = [], w(SET_KPH)
  while v > 57.145:  # the set speed down at 0.45 m/s2 to the camera 60 hold (part 1 replay seg 119: wheel 57.145, cluster 60.0)
    caps.append(v)
    v -= 0.45 * CV.MS_TO_KPH * DT_MDL
  start = len(caps)
  caps += [57.145] * HOLD_10_S
  ratios = [RATIO + rng.uniform(-wobble, wobble) for _ in caps]
  with before_b():
    old = frames(caps, ratios)
  new = frames(caps, ratios)
  assert changes(old[:start]) >= 5 and new[:start] == old[:start]  # coming down: the numbers and their frames as before B
  assert new[start + 9:] == [(60, ld.CAMERA)] * (HOLD_10_S - 9) and changes(new[start:]) <= 1  # the hold: 60 within 0.5 s


@pytest.mark.parametrize("CP", [TESLA, HYUNDAI])
def test_ratio_1_and_no_car_state_the_same_rule(CP):
  cap = lambda kph: {"camera_speed_cap": kph * K, "camera_eligible": True}  # noqa: E731
  rows = shown(CP, [cap(63)] * 20 + [cap(61)] * 20 + [cap(59.96)] * 30)  # test_limit_display_1211 inputs: ratio 1
  assert rows[29:49] == [(61, ld.CAMERA)] * 20 and rows[49:] == [(60, ld.CAMERA)] * 21
  rows = frames([63.0] * 20 + [61.0] * 20 + [59.96] * 30, car_state=False)  # no carState: ratio 1, the wheel number
  assert rows[29:49] == [(61, ld.CAMERA)] * 20 and rows[49:] == [(60, ld.CAMERA)] * 21


@pytest.mark.parametrize("source, reason", [("curve", ld.CURVE), ("nav_turn", ld.NAV_TURN), ("road_limit", ld.ROAD_LIMIT)])
def test_curve_turn_and_road_limit_as_before(source, reason):
  steps = [w(63)] * 20 + [w(61)] * 20 + [w(59.96)] * 30  # wheel 60.0, 58.1, 57.1: their own (wheel) numbers
  with before_b():
    old = frames(steps, source=source)
  assert frames(steps, source=source) == old and old[-1] == (58, reason)  # 1 km/h off kept as before
