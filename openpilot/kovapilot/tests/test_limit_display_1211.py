"""KOVA kova_limithudimpl_1211 (janpoo 12/11 08:15:59 '4.제한 기간 동안 화면에 B로 표시되고 화면에 계속 보이길 바랍니다. 현대 기아도
마찬가지입니다.', 08:28:36 every car the same lines, 08:39:52 '진행해줘', 09:13:08 '3. A' the comma screen only): the comma screen
shows the comma target (B, whole km/h) and its reason while a deceleration target or the road limit holds it under the set speed.
- start more than 1 km/h under the set speed, the same cap followed on keeps it, passed / released / at the set speed ends it,
  shown 2 s more; a number more than 1 km/h off for 0.5 s replaces the shown one, a new reason at once; the planner's lowest cap;
- the reasons (camera, bump, curve, navigation turn, the road limit cap source) the same on Tesla and Hyundai from the same inputs;
- the road limit: Tesla = the comma target under the TACC number (wheel 79 / 81), Hyundai = the set speed the sync lowered while
  it follows, until the driver's number is back, the driver changes it or engages at another number;
- nothing without openpilot longitudinal, dashcam, the settings off, for the lane change cap or the lead (A1-A3) alone;
- the plan (accel, speeds, source, caps, should stop) and every other longitudinalPlan field are as before, frame by frame;
- both screens draw it from these fields (and nothing without them).
KOVA: 제한 동안 콤마 화면 목표·까닭 — 시작·이어짐·끝+2초·0.5초 깜빡임 막기·까닭 바뀜 바로·가장 낮은 것 · 까닭마다 테슬라 = 현대 · 도로 제한
테슬라 목표 < TACC(휠 79/81)·현대 내린 뒤 따름 · 끔·대시캠·칸 끔·차로 변경·앞차만 = 0 · 계획 값·옛 칸 장마다 같음 · 두 화면 그림."""
import inspect
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.kovapilot.display import limit_hud
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.longitudinal.road_limit_sync import ON
from openpilot.kovapilot.longitudinal.stopped_scc_lead import SCC_TRACK_ID
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import set_model
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

FRAME_NS = 50_000_000  # DT_MDL
K = CV.KPH_TO_MS


def cp_of(brand: str, **fields):
  return car.CarParams.new_message(brand=brand, **({"openpilotLongitudinalControl": True, "pcmCruise": brand == "tesla",
                                                    "longitudinalActuatorDelay": 0.15} | fields))


TESLA, HYUNDAI = cp_of("tesla"), cp_of("hyundai")
CAMERA = {"camera_speed_cap": 30 * K, "camera_eligible": True, "camera_decel_mps2": 1.2}
BUMP = {"bump_speed_cap": 20 * K, "bump_eligible": True}
CURVE = {"curve_speed_cap": 50 * K, "curve_eligible": True}
TURN = {"nav_turn_speed_cap": 40 * K, "nav_turn_eligible": True}
ROAD_CAP = {"road_limit_speed_cap": 60 * K, "road_limit_eligible": True, "road_limit_decel_mps2": 1.2}
LANE = SimpleNamespace(update=lambda *a, **k: SimpleNamespace(active=True, cap=20 * K, floor=None))
SLOWER = log.RadarState.LeadData(dRel=150.0, vLead=15.0, vLeadK=15.0, aLeadK=0.0, present=True, radar=True, modelProb=1.0)
STOPPED_SCC = log.RadarState.LeadData(dRel=60.0, vLead=0.0, vLeadK=0.0, aLeadK=0.0, present=True, radar=True, radarTrackId=SCC_TRACK_ID,
                                      modelProb=1.0)


def inputs(v_ego=25.0, v_cruise_kph=100.0, *, cluster_kph=None, tacc_kph=0.0, long_active=True, lead=None, force_decel=False):
  sm = planner_inputs(vEgo=v_ego, vCruise=v_cruise_kph)
  sm["carState"].vCruiseCluster = v_cruise_kph if cluster_kph is None else cluster_kph
  sm["carState"].cruiseState.speed = tacc_kph * K
  sm["carControl"].longActive = long_active
  sm["controlsState"].forceDecel = force_decel
  set_model(sm, v_ego, 0.0)
  if lead is not None:
    sm["radarState"].leadOne = lead
  sm.logMonoTime = {"modelV2": 0}
  return sm


def shown(CP, steps, *, sm=None, planner=None):
  """(kph, reason) after each frame; steps: a list of planner.update kwargs (one per frame)."""
  planner = planner or LongitudinalPlanner(CP, init_v=25.0)
  sm = sm or inputs()
  rows = []
  for i, kwargs in enumerate(steps):
    sm.logMonoTime = {"modelV2": i * FRAME_NS}
    planner.update(sm, now_ns=i * FRAME_NS, **kwargs)
    rows.append((planner.kova_limit_display.kph, planner.kova_limit_display.reason))
  return rows


# ---- the fields ---------------------------------------------------------------------------------------------------------------
def test_new_fields_after_the_kova_fields():
  ordinals = {f.name: f.ordinal.explicit for f in log.LongitudinalPlan.schema.node.struct.fields if f.ordinal.which() == "explicit"}
  assert ordinals["kovaStoppedLeadBrake"] == 41 and ordinals["kovaLeadGo"] == 42
  assert ordinals["kovaLimitTargetKph"] == 43 and ordinals["kovaLimitReason"] == 44
  plan = log.LongitudinalPlan.new_message()
  assert plan.kovaLimitTargetKph == 0 and plan.kovaLimitReason == ld.NONE


# ---- the period -----------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("CP", [TESLA, HYUNDAI])
def test_start_more_than_1_kph_under_the_set_speed(CP):
  assert shown(CP, [{"curve_speed_cap": 99.3 * K, "curve_eligible": True}] * 10)[-1] == (0, ld.NONE)
  assert shown(CP, [{"curve_speed_cap": 98.6 * K, "curve_eligible": True}] * 10)[-1] == (99, ld.CURVE)
  assert shown(CP, [{"curve_speed_cap": 97.0 * K, "curve_eligible": True}] * 10)[0] == (97, ld.CURVE)


@pytest.mark.parametrize("CP", [TESLA, HYUNDAI])
def test_kept_while_followed_and_2_s_more(CP):
  rows = shown(CP, [CAMERA] * 40 + [{}] * 45)
  assert rows[:40] == [(30, ld.CAMERA)] * 40
  assert rows[40:79] == [(30, ld.CAMERA)] * 39  # 1.95 s after the end
  assert rows[79:] == [(0, ld.NONE)] * 6  # 2.0 s


@pytest.mark.parametrize("CP", [TESLA, HYUNDAI])
def test_passed_camera_or_bump_ends_it(CP):
  for cap, recovery in ((CAMERA, "camera_recovery"), (BUMP, "bump_recovery")):
    rows = shown(CP, [cap] * 10 + [cap | {recovery: True}] * 41)
    assert rows[9][1] != ld.NONE and rows[10:49] == [rows[9]] * 39 and rows[50] == (0, ld.NONE)


@pytest.mark.parametrize("CP", [TESLA, HYUNDAI])
def test_number_changes_after_half_a_second_reason_at_once(CP):
  cap = lambda kph: {"camera_speed_cap": kph * K, "camera_eligible": True}  # noqa: E731
  rows = shown(CP, [cap(30)] * 5 + [cap(33)] * 12)
  assert rows[5:14] == [(30, ld.CAMERA)] * 9 and rows[14] == (33, ld.CAMERA)  # 10 frames = 0.5 s
  assert shown(CP, [cap(30)] * 5 + [cap(31)] * 30)[-1] == (31, ld.CAMERA)  # 1 km/h off staying 0.5 s: exact (kova_limitexactimpl_1214 ④ B)
  assert set(shown(CP, ([cap(30)] * 5 + [cap(33)] * 5) * 6)) == {(30, ld.CAMERA)}  # back and forth every 0.25 s: no flicker
  rows = shown(CP, [CAMERA] * 5 + [CAMERA | BUMP] * 3)
  assert rows[4] == (30, ld.CAMERA) and rows[5] == (20, ld.BUMP)  # another reason: at once


@pytest.mark.parametrize("CP", [TESLA, HYUNDAI])
def test_the_lowest_the_planner_follows(CP):
  assert shown(CP, [CAMERA | BUMP | CURVE | TURN] * 5)[-1] == (20, ld.BUMP)
  assert shown(CP, [CAMERA | CURVE | TURN] * 5)[-1] == (30, ld.CAMERA)
  assert shown(CP, [CURVE | TURN] * 5)[-1] == (40, ld.NAV_TURN)


def test_each_reason_the_same_on_tesla_and_hyundai():
  for caps, reason in ((CAMERA, ld.CAMERA), (BUMP, ld.BUMP), (CURVE, ld.CURVE), (TURN, ld.NAV_TURN), (ROAD_CAP, ld.ROAD_LIMIT)):
    steps = [caps] * 20 + [{}] * 45
    tesla, hyundai = shown(TESLA, steps), shown(HYUNDAI, steps)
    assert tesla == hyundai and tesla[19][1] == reason and tesla[-1] == (0, ld.NONE), reason
  assert set(limit_hud.REASONS) == {ld.CAMERA, ld.SECTION, ld.BUMP, ld.ROAD_LIMIT, ld.CURVE, ld.NAV_TURN}


# ---- the road limit -------------------------------------------------------------------------------------------------------------
def test_tesla_road_limit_target_under_tacc():
  for target, tacc in ((80.0, 100.0), (79.0, 99.0), (81.0, 101.0)):
    assert shown(TESLA, [{}] * 3, sm=inputs(v_cruise_kph=target, tacc_kph=tacc))[-1] == (round(target), ld.ROAD_LIMIT)
  for sm in (inputs(v_cruise_kph=100.0, tacc_kph=100.0), inputs(v_cruise_kph=80.0, tacc_kph=100.0, long_active=False),
             inputs(v_cruise_kph=80.0, tacc_kph=100.0, force_decel=True)):
    assert shown(TESLA, [{}] * 3, sm=sm)[-1] == (0, ld.NONE)
  # Hyundai is on the set speed path: the TACC comparison never counts there
  assert shown(HYUNDAI, [{}] * 3, sm=inputs(v_cruise_kph=80.0, tacc_kph=100.0))[-1] == (0, ld.NONE)
  # a camera under the road limit wins; passed, the road limit comes back at once
  rows = shown(TESLA, [CAMERA] * 5 + [CAMERA | {"camera_recovery": True}] * 2, sm=inputs(v_cruise_kph=80.0, tacc_kph=100.0))
  assert rows[4] == (30, ld.CAMERA) and rows[5] == (80, ld.ROAD_LIMIT)


def hyundai_drive(frames):
  """frames: (set number, longActive, follows) per frame through the Hyundai road limit path (kovaRoadLimitSync as card sends it)."""
  display = ld.LimitDisplay(HYUNDAI, 0.05)
  display.publish(subscribe=False)
  sm = inputs()
  rows = []
  for i, (set_kph, active, follows) in enumerate(frames):
    sm.logMonoTime = {"modelV2": i * FRAME_NS}
    sm["carState"].vCruise = sm["carState"].vCruiseCluster = set_kph
    sm["carControl"].longActive = active
    display.follow.receive(SimpleNamespace(mode=ON, follows=follows), i * FRAME_NS)
    display.update(sm, followed=False, source=None, recovery=False, caps={}, v_cruise=set_kph * K)
    rows.append((display.kph, display.reason))
  return rows


def test_hyundai_road_limit_after_the_sync_lowered_it():
  rows = hyundai_drive([(100, True, True)] * 10 + [(80, True, True)] * 20 + [(90, True, True)] * 20 + [(100, True, True)] * 45)
  assert rows[:10] == [(0, ld.NONE)] * 10  # following, not lowered yet
  assert rows[10:30] == [(80, ld.ROAD_LIMIT)] * 20
  assert rows[30:39] == [(80, ld.ROAD_LIMIT)] * 9 and rows[39] == (90, ld.ROAD_LIMIT)  # backed up under the driver's 100: 0.5 s
  assert rows[50:89] == [(90, ld.ROAD_LIMIT)] * 39 and rows[89] == (0, ld.NONE)  # back at the driver's number: 2 s more
  # the driver's own number at the limit (never lowered): nothing
  assert set(hyundai_drive([(100, True, True)] * 30)) == {(0, ld.NONE)}
  # the driver changes it (follows ends)
  rows = hyundai_drive([(100, True, True)] * 5 + [(80, True, True)] * 5 + [(79, True, False)] * 45)
  assert rows[9] == (80, ld.ROAD_LIMIT) and rows[-1] == (0, ld.NONE)
  # disengaged and back at the same number (RES): kept; at another number (SET): the driver's
  lowered = [(100, True, True)] * 5 + [(80, True, True)] * 5 + [(80, False, True)] * 5
  assert hyundai_drive(lowered + [(80, True, True)] * 50)[-1] == (80, ld.ROAD_LIMIT)
  assert hyundai_drive(lowered + [(72, True, True)] * 50)[-1] == (0, ld.NONE)


def test_hyundai_road_limit_needs_the_sync_state():
  assert set(shown(HYUNDAI, [{}] * 20, sm=inputs(v_cruise_kph=80.0))) == {(0, ld.NONE)}  # no kovaRoadLimitSync (never published)
  display = ld.LimitDisplay(HYUNDAI, 0.05)
  display.publish(subscribe=False)
  display.update({"carState": inputs()["carState"]}, followed=False, source=None, recovery=False, caps={}, v_cruise=25.0)
  assert (display.kph, display.reason) == (0, ld.NONE)  # inputs without carControl or log times: no road limit, no error


# ---- nothing --------------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("CP", [cp_of("tesla", openpilotLongitudinalControl=False), cp_of("hyundai", openpilotLongitudinalControl=False),
                                cp_of("hyundai", dashcamOnly=True), cp_of("tesla", dashcamOnly=True)])
def test_nothing_without_openpilot_longitudinal_or_dashcam(CP):
  assert set(shown(CP, [CAMERA | BUMP | CURVE | TURN | ROAD_CAP] * 20, sm=inputs(v_cruise_kph=80.0, tacc_kph=100.0))) == {(0, ld.NONE)}


@pytest.mark.parametrize("CP", [TESLA, HYUNDAI])
def test_nothing_for_the_settings_off_the_lane_change_cap_or_leads(CP):
  assert set(shown(CP, [{}] * 20)) == {(0, ld.NONE)}
  assert set(shown(CP, [{"lane_change_speed": LANE}] * 20)) == {(0, ld.NONE)}
  for lead in (SLOWER, STOPPED_SCC):
    assert set(shown(CP, [{}] * 40, sm=inputs(lead=lead))) == {(0, ld.NONE)}
  assert set(shown(CP, [CAMERA] * 20, sm=inputs(force_decel=True))) == {(0, ld.NONE)}


# ---- the plan as before ---------------------------------------------------------------------------------------------------------
class NoDisplay:
  def __init__(self, *args, **kwargs):
    pass

  def update(self, *args, **kwargs):
    pass

  def publish(self, *args, **kwargs):
    return 0, ld.NONE


def plan_rows(CP, steps, sm, *, base):
  with patch.object(lp, "LimitDisplay", NoDisplay) if base else patch.object(lp, "LimitDisplay", ld.LimitDisplay):
    planner = LongitudinalPlanner(CP, init_v=25.0)
  rows, sent = [], []
  pm = SimpleNamespace(send=lambda name, msg: sent.append(msg))
  for i, kwargs in enumerate(steps):
    sm.logMonoTime = dict.fromkeys(("modelV2", "carState", "radarState"), i * FRAME_NS)
    planner.update(sm, now_ns=i * FRAME_NS, **kwargs)
    planner.publish(sm, pm)
    plan = sent[-1].longitudinalPlan.to_dict()
    for name in ("processingDelay", "solverExecutionTime", "kovaLimitTargetKph", "kovaLimitReason"):
      plan.pop(name, None)
    rows.append((float(planner.output_a_target), planner.a_speed_cap, planner.speed_cap_source, float(planner.a_cruise),
                 planner.a_approach, bool(planner.stopped_lead_braking), str(planner.mpc.source), planner.output_should_stop,
                 planner.v_desired_trajectory.tolist(), planner.a_desired_trajectory.tolist(), plan))
  return rows


SCENES = [([CAMERA] * 20 + [{}] * 10, {}), ([CAMERA | BUMP | CURVE | TURN] * 20, {}), ([ROAD_CAP] * 20, {}),
          ([CAMERA] * 10 + [CAMERA | {"camera_recovery": True}] * 10, {}), ([{}] * 20, {"v_cruise_kph": 80.0, "tacc_kph": 100.0}),
          ([{}] * 30, {"lead": SLOWER}), ([{}] * 30, {"lead": STOPPED_SCC}), ([CAMERA] * 20, {"force_decel": True}),
          ([{"lane_change_speed": LANE}] * 20, {})]


@pytest.mark.parametrize("CP", [TESLA, HYUNDAI, cp_of("toyota"), cp_of("hyundai", openpilotLongitudinalControl=False)])
def test_plan_and_other_fields_as_before(CP):
  for steps, scene in SCENES:
    assert plan_rows(CP, steps, inputs(**scene), base=False) == plan_rows(CP, steps, inputs(**scene), base=True), scene


def test_planner_only_calls_it():
  source = inspect.getsource(lp.LongitudinalPlanner)
  assert source.count("self.kova_limit_display") == 3  # made, updated, published
  update = inspect.getsource(lp.LongitudinalPlanner.update)
  assert update.index("self.kova_limit_display.update(") > update.index("self.v_desired_filter.x = self.v_desired_filter.x + self.dt")


# ---- the screens ----------------------------------------------------------------------------------------------------------------
def ui(kph, reason, *, metric=True, started=True, set_kph=100.0):
  plan = log.LongitudinalPlan.new_message(kovaLimitTargetKph=kph, kovaLimitReason=reason)
  return SimpleNamespace(started=started, is_metric=metric, received_since_started=lambda name: True,
                         sm={"longitudinalPlan": plan, "carState": car.CarState.new_message(vCruiseCluster=set_kph)})


def drawn(draw, state):
  texts = []
  record = lambda font, text, *args: texts.append(text)  # noqa: E731
  with patch.object(limit_hud.rl, "draw_text_ex", record), patch.object(limit_hud.rl, "draw_rectangle_rounded", lambda *a: texts.append("box")), \
       patch.object(limit_hud.rl, "draw_rectangle_rounded_lines_ex", lambda *a: None), \
       patch.object(limit_hud, "measure_text_cached", lambda font, text, size: SimpleNamespace(x=len(text) * size / 2)), \
       patch.object(limit_hud.gui_app, "font", lambda weight=None: None):
    getattr(limit_hud.LimitHud(), draw)(limit_hud.rl.Rectangle(0, 0, 464, 240), state)
  return texts


@pytest.mark.parametrize("draw", ["draw_big", "draw_mici"])
def test_both_screens_draw_the_fields(draw):
  assert drawn(draw, ui(30, ld.CAMERA)) == ["box"] * (draw == "draw_big") + ["30", "CAMERA"]  # comma four: no box (janpoo 12/11 12:24:48)
  assert "50" in drawn(draw, ui(80, ld.ROAD_LIMIT, metric=False)) and "LIMIT" in drawn(draw, ui(80, ld.ROAD_LIMIT))
  for state in (ui(0, ld.NONE), ui(30, ld.NONE), ui(0, ld.CAMERA), ui(30, ld.CAMERA, started=False), ui(30, 9)):
    assert drawn(draw, state) == []


def test_reason_words_in_the_ui_fonts():
  # English with the UI fonts (their base letters are ASCII); the UI Korean font lacks letters of 방지턱 and 커브
  assert {ld.CAMERA: "CAMERA", ld.SECTION: "SECTION", ld.BUMP: "BUMP", ld.ROAD_LIMIT: "LIMIT", ld.CURVE: "CURVE",
          ld.NAV_TURN: "TURN"} == limit_hud.REASONS
  assert all(word.isascii() and word.isupper() for word in limit_hud.REASONS.values())


def test_renderers_call_it_next_to_the_set_speed():
  from openpilot.selfdrive.ui.mici.onroad import hud_renderer as mici
  from openpilot.selfdrive.ui.onroad import hud_renderer as big
  big_render, mici_render = inspect.getsource(big.HudRenderer._render), inspect.getsource(mici.HudRenderer._render)
  assert big_render.index("self._draw_set_speed(rect)") < big_render.index("self._kova_limit.draw_big(rect, ui_state)")
  assert "if self._can_draw_top_icons:\n      self._kova_limit.draw_mici(rect, ui_state)" in mici_render
  assert "self._kova_limit = LimitHud()" in inspect.getsource(big.HudRenderer.__init__)
  assert "self._kova_limit = LimitHud()" in inspect.getsource(mici.HudRenderer.__init__)
