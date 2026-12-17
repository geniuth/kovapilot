"""KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 '그래 B로 하고 일단 제어가 되는지 부터 확인한다음에 상세 기능을 연결하자',
22:56:09 '그래 그렇게 구현해봐'): Tesla Model Y HW4.5 openpilot longitudinal during TACC, comma side.
- The setting 'openpilot longitudinal control' shows on the Gen2 car (alphaLongitudinalAvailable, config/setting_conditions.py) and
  applies from the next start; not on a release branch.
- A TACC driven with the car's Autosteer setting on (openpilot longitudinal): comma does not engage ('Invalid LKAS setting', NO_ENTRY)
  and the opendbc carcontroller cancels it (13) - from the opendbc carstate through CarEvents and the state machine.
- Our longitudinal additions do not run on Tesla (kovapilot/longitudinal/stock_plan.py): navcamd and plannerd take no profiles,
  speed caps, curve or turn slowdown (one helper, longitudinal_addons); the planner runs the stock MPC weight and cruise limits, no
  speed caps, stopped lead brake, early approach or free road raise. The same inputs with a Hyundai CarParams run them as before.
  KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '2.A', '4.응'): the slowing down side now runs on Tesla too
  (stock_plan.decel_targets): navcamd and plannerd take the profiles, speed caps, curve and turn slowdown, and the planner the
  personality slowing down limit, the stopped lead brake and the early approach as with Hyundai; the stock MPC weight and no free
  road raise stay.
KOVA kova_teslalongimpl_1210: 테슬라 HW4.5 콤마 종방향 콤마 쪽 — 설정 칸 보임·다음 시동 적용(release 가지 0) · 순정 오토스티어로 달리는 TACC =
콤마 안 켜짐('Invalid LKAS setting')·TACC 끔(13) · 우리 덧붙임(프로필·상한·커브·회전 감속·성향 한도·MPC 무게·E1·먼 앞차·빈 길 가속) 테슬라 0,
같은 입력 현대 CP 는 지금처럼 돎.
KOVA kova_tesladecelimpl_1211: 감속 쪽(프로필·상한·커브·회전 감속·성향 감속 한도·E1·먼 앞차)은 이제 테슬라도 — MPC 무게 순정·빈 길 가속 0 은 그대로."""
import inspect

import pytest
from opendbc.car.structs import car
from opendbc.car.tesla.tests.test_gen2_layout import gen2_fingerprint, get_params
from opendbc.car.tesla.tests.test_tesla_hw45_long_1210 import ACC_CANCEL, ENABLED, STANDBY, Drive
from opendbc.car.tesla.values import CAR
from openpilot.cereal import log
from openpilot.kovapilot.addon import plannerd as kova_plannerd  # kova_up10_1215 3부: plannerd's KOVA body moved there
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.personality_weights import mpc_jerk_factor
from openpilot.kovapilot.longitudinal.stock_plan import longitudinal_addons, stock_plan_only
from openpilot.kovapilot.longitudinal.stopped_scc_lead import SCC_TRACK_ID
from openpilot.kovapilot.navigation import navcamd
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import set_model
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.controls import plannerd
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import J_EGO_COST, get_jerk_factor
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, LongitudinalPlanner
from openpilot.selfdrive.selfdrived.events import ET, EVENTS
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.kovapilot.config import upstream_v10  # geniu 2026-12-17: the master-jh free road switches below


@pytest.fixture(autouse=True)
def _master_jh_free_road(monkeypatch):
  # geniu 2026-12-17: these check our free road raise (and the old aggressive +0.1), which upstream_v10 now turns off for comma
  # 1.0's AccelBoost; here with the master-jh switches. KOVA: 빈 길 올림 시험은 옛 스위치(AccelBoost 끔·올림 켬)로.
  monkeypatch.setattr(upstream_v10, "ACCEL_BOOST", False)
  monkeypatch.setattr(upstream_v10, "NO_FREE_ROAD_RAISE", False)

EventName = log.OnroadEvent.EventName
P = log.LongitudinalPersonality
FRAME_NS = 50_000_000  # DT_MDL


def hw45(alpha_long: bool):
  return get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint(), alpha_long)


def test_setting_shows_and_applies_next_start():
  for alpha_long in (False, True):
    facts = sc.car_facts(hw45(alpha_long))
    supported, applied, pcm_cruise = sc.longitudinal_state(False, facts)
    assert supported and applied == alpha_long and pcm_cruise
    assert sc.longitudinal_state(True, facts)[0] is False  # not on a release branch
    for saved in (False, True):
      states = sc.condition_states(facts, release_branch=False, longitudinal_saved=saved, disengage_on_accelerator=False)
      expected = sc.MET if alpha_long else (sc.PENDING_RESTART if saved else sc.UNMET)
      assert states[sc.LONGITUDINAL] == expected


def test_autosteer_tacc_not_engaged_and_cancelled():
  d = Drive(True)
  rows = d.run(50, STANDBY, 1) + d.run(100, ENABLED, 1)
  CP = d.h.CI.CP
  assert CP.openpilotLongitudinalControl
  CE = CarEvents(CP)
  stm = StateMachine()
  cc = car.CarControl.new_message()
  prev = rows[0][0]
  no_entry = 0
  for cs, _ in rows:
    events = CE.update(cs, prev, cc, False, False)
    enabled, _ = stm.update(events)
    assert not enabled
    if cs.cruiseState.enabled:
      assert EventName.invalidLkasSetting in events.names
    no_entry += ET.NO_ENTRY in stm.current_alert_types and ET.NO_ENTRY in EVENTS[EventName.invalidLkasSetting]
    prev = cs
  assert no_entry >= 1  # the 'Invalid LKAS setting' no entry alert when TACC engages
  states = [state for cs, msgs in rows[50:] for state, _, _ in msgs]
  assert len(states) == 25 and set(states) == {ACC_CANCEL}


def test_additions_off_on_tesla_only():
  tesla = hw45(True)
  assert stock_plan_only(tesla) and not longitudinal_addons(tesla)
  for brand in ("hyundai", "kia", "toyota"):
    assert longitudinal_addons(car.CarParams.new_message(brand=brand, openpilotLongitudinalControl=True))
    assert not longitudinal_addons(car.CarParams.new_message(brand=brand, openpilotLongitudinalControl=True, dashcamOnly=True))
    assert not longitudinal_addons(car.CarParams.new_message(brand=brand))
  # navcamd (profiles {}, no live profiles) and plannerd (every speed runtime, curve and turn slowdown, launch, lane change speed)
  # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '4.응'): navcamd reads the profiles with decel_targets twice. KOVA: navcamd 는 새 판단 2번
  assert inspect.getsource(navcamd.main).count("if decel_targets(CP) else") == 2
  assert "longitudinal_supported = longitudinal_addons(CP)" in inspect.getsource(plannerd.main) + inspect.getsource(kova_plannerd)


def run_planner(brand: str, frames: int = 60, personality=P.standard, v_ego: float = 25.0, v_cruise_kph: float = 120.0, lead=None,
                weights=None, **update):
  CP = car.CarParams.new_message(brand=brand, openpilotLongitudinalControl=True, pcmCruise=True, longitudinalActuatorDelay=0.15)
  planner = LongitudinalPlanner(CP, init_v=v_ego)
  if weights is not None:
    set_cost_weights = planner.mpc.set_cost_weights

    def record(cost, constraint):
      weights.append(list(cost))
      set_cost_weights(cost, constraint)
    planner.mpc.set_cost_weights = record
  sm = planner_inputs(vEgo=v_ego, vCruise=v_cruise_kph)
  sm["selfdriveState"].personality = personality
  set_model(sm, v_ego, 0.0)
  if lead is not None:
    sm["radarState"].leadOne = lead
  rows = []
  for i in range(frames):
    planner.update(sm, now_ns=i * FRAME_NS, **update)
    rows.append({"a": float(planner.output_a_target), "cap": planner.a_speed_cap, "source": planner.speed_cap_source,
                 "approach": planner.a_approach, "e1": bool(planner.stopped_lead_braking), "cruise": planner.a_cruise,
                 "raise": tuple(planner.free_raise.reasons)})
  return rows


CAMERA_CAP = {"camera_speed_cap": 15.0, "camera_eligible": True, "curve_speed_cap": 14.0, "curve_eligible": True,
              "road_limit_speed_cap": 16.0, "road_limit_eligible": True, "bump_speed_cap": 8.0, "bump_eligible": True,
              "nav_turn_speed_cap": 12.0, "nav_turn_eligible": True}


def test_planner_no_speed_caps_on_tesla():
  tesla, tesla_plain = run_planner("tesla", **CAMERA_CAP), run_planner("tesla")
  # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '4.응'): Tesla follows the caps as Hyundai. KOVA: 테슬라도 현대와 같은 상한
  assert [row["source"] for row in tesla] == [row["source"] for row in run_planner("hyundai", **CAMERA_CAP)]
  # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '4.응'): the caps change the Tesla output. KOVA: 상한이 테슬라 출력을 바꿈
  assert [row["a"] for row in tesla] != [row["a"] for row in tesla_plain]
  hyundai = run_planner("hyundai", **CAMERA_CAP)
  assert any(row["source"] is not None for row in hyundai)  # the same inputs: our caps as before


def test_planner_stock_cruise_limits_on_tesla():
  # aggressive: our cruise limit slows down at up to 0.8 m/s^2, the stock A_CRUISE_MIN 0.5
  tesla = run_planner("tesla", personality=P.aggressive, v_cruise_kph=36.0)
  hyundai = run_planner("hyundai", personality=P.aggressive, v_cruise_kph=36.0)
  # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '4.응'): the personality slowing down limit as Hyundai. KOVA: 테슬라도 성향 감속 한도(현대와 같음)
  assert min(row["cruise"] for row in tesla) == pytest.approx(min(row["cruise"] for row in hyundai), abs=1e-6)
  assert min(row["cruise"] for row in hyundai) < A_CRUISE_MIN - 0.2


def test_planner_stock_mpc_weight_on_tesla():
  for personality in (P.aggressive, P.standard, P.relaxed, P.moreRelaxed):
    tesla, hyundai = [], []
    run_planner("tesla", frames=3, personality=personality, weights=tesla)
    run_planner("hyundai", frames=3, personality=personality, weights=hyundai)
    assert [w[5] / J_EGO_COST for w in tesla] == pytest.approx([get_jerk_factor(personality)] * 3), personality
    assert [w[5] / J_EGO_COST for w in hyundai] == pytest.approx([mpc_jerk_factor(personality)] * 3), personality
  assert mpc_jerk_factor(P.standard) != get_jerk_factor(P.standard)  # 0.8 (ours) / 1.0 (stock): the test tells them apart


def test_planner_no_stopped_lead_brake_or_early_approach_on_tesla():
  stopped = log.RadarState.LeadData(dRel=60.0, vLead=0.0, vLeadK=0.0, aLeadK=0.0, present=True, radar=True, radarTrackId=SCC_TRACK_ID,
                                    modelProb=1.0)
  slower = log.RadarState.LeadData(dRel=150.0, vLead=15.0, vLeadK=15.0, aLeadK=0.0, present=True, radar=True, modelProb=1.0)
  # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '4.응'): the same SCC lead input brakes on Tesla too. KOVA: 같은 SCC 앞차 입력이면 테슬라도 E1
  assert any(row["e1"] for row in run_planner("tesla", frames=10, lead=stopped))
  assert any(row["e1"] for row in run_planner("hyundai", frames=10, lead=stopped))
  # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '4.응'): the early approach on Tesla too. KOVA: 테슬라도 먼 앞차 일찍 줄임
  assert any(row["approach"] is not None for row in run_planner("tesla", lead=slower))
  assert any(row["approach"] is not None for row in run_planner("hyundai", lead=slower))


def test_planner_no_free_road_raise_on_tesla():
  assert {row["raise"] for row in run_planner("tesla")} == {("off",)}
  assert {row["raise"] for row in run_planner("hyundai")} != {("off",)}
