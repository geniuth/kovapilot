"""KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '1.A / 2. A / 3.A / 구현하는데 자동 차선 변경과 동작 충돌이 되지 않게 같이
체크하면서해', 글 1580882925530914840): the Tesla Model Y HW4.5 steering pause on the comma side.

The alert: carState.kovaSteerPause with comma steering (carControl.latActive) for more than 3.0 s is the small silent
"Yielding Steering" ("핸들 양보 중"), the lowest priority under the lane change and blind spot alerts and every other alert, gone with
the pause or the steering, cruise engaged and always-on steering alone, nothing on other cars (kovapilot/bridges/steer_yield.py).
The lane change: the opendbc Tesla carstate (the pause) through AutoLaneChange and DesireHelper at the model rate, as modeld:
(1) a pause from steering toward the lane change keeps it going, (2) a pause from steering against it or steering against it during
the pause for more than 0.2 s ends it as the old disengage did (no return, a new one needs the turn signal off and on), (3) no start
while the pause lasts, nudge and automatic, a nudge after it starts one; without the pause every frame is as before (stock nudge,
Hyundai automatic and nudge lane changes pinned to the base ee4486eb2 outputs).
KOVA kova_teslasoftovimpl_1211: 테슬라 HW4.5 핸들 쉼 콤마 쪽 — 글(3초 넘음·소리 0·가장 낮은 순위·쉼/조향 끝 = 사라짐·항시 조향도·다른 차 0) ·
차선 변경 ①같은 쪽 = 이어 감 ②반대쪽 = 끝(되돌아가기 0, 깜빡이 다시) ③쉼 동안 시작 차단 · 쉼 없으면 장마다 바탕과 같음(현대 자동·밀기 핀).
"""
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import CLEAR, HANDS_ON_3, RESUME_UPDATES, Drive as TeslaDrive
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.steer_yield import (STEER_YIELD_ALERT_FRAMES, STEER_YIELD_ALERT_TIME, steer_yield_alert,
                                                     steer_yield_frames, without_empty_overrides)
from openpilot.kovapilot.hud.lane_display import lane_change_available
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, MODE_NUDGE, PAUSE_OPPOSITE_STEER_TIME, AutoLaneChange
from openpilot.kovapilot.tests.test_auto_lane_change import LCD, LCS, Drive, car_params, model, random_world, run_sequence
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.selfdrived import selfdrived as selfdrived_module
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import (EVENT_NAME, EVENTS, ET, Alert, AlertSize, AlertStatus, AudibleAlert, Events, Priority,
                                                  VisualAlert)
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.ui.onroad import alert_renderer
from openpilot.selfdrive.ui.translations.potools import parse_po
from openpilot.system.ui.lib import multilang as multilang_module
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR

EN = log.OnroadEvent.EventName
State = log.SelfdriveState.OpenpilotState
DM = log.DriverMonitoringState
OP = Path(__file__).resolve().parents[2]
TEXT = "Yielding Steering"
KOREAN = "핸들 양보 중"
YIELD = "kovaSteerYield/permanent"
LIGHTING = "ID3F5VCFRONT_lighting"
# EPAS3S_torsionBarTorque is the opposite sign of carState.steeringTorque (left positive): + is the driver steering right
RIGHT_NUDGE = dict(CLEAR, EPAS3S_torsionBarTorque=1.5)
RIGHT_HARD = HANDS_ON_3  # hands-on level 3, carState torque -2.7 (right)
LEFT_HARD = dict(HANDS_ON_3, EPAS3S_torsionBarTorque=-2.7)
LEFT_HOLD = dict(CLEAR, EPAS3S_handsOnLevel=2, EPAS3S_torsionBarTorque=-1.5)  # left 1.5 Nm, the pause holds (above 0.5 Nm)
RIGHT_HOLD = dict(CLEAR, EPAS3S_handsOnLevel=2, EPAS3S_torsionBarTorque=1.5)
OPPOSITE_FRAMES = round(PAUSE_OPPOSITE_STEER_TIME / DT_MDL)  # 4: the 5th model frame ends it
# DesireHelper + AutoLaneChange over test_auto_lane_change.random_world seeds 0-4 on the base ee4486eb2 (kova_teslasoftovimpl_1211
# 3차 s3/golden_lc.py, the same function): sha256 of every frame's (state, direction, desire, timer), first 16 hex digits
BASE_DIGESTS = {
  (0, "hyundai_bsm_auto"): "5cad72a95a19ee3e", (0, "hyundai_bsm_nudge"): "3c32ae52380f91c5", (0, "tesla_nudge"): "1fab4562b1467da8",
  (1, "hyundai_bsm_auto"): "db87147f6749723a", (1, "hyundai_bsm_nudge"): "61e6d30f01a97844", (1, "tesla_nudge"): "5880841eec9ac7ac",
  (2, "hyundai_bsm_auto"): "628f3a9ea7b8a3b7", (2, "hyundai_bsm_nudge"): "628f3a9ea7b8a3b7", (2, "tesla_nudge"): "fae2516bcd17da5d",
  (3, "hyundai_bsm_auto"): "8e9e80c449ffd94b", (3, "hyundai_bsm_nudge"): "8e9e80c449ffd94b", (3, "tesla_nudge"): "cb14bb4e9e06a45c",
  (4, "hyundai_bsm_auto"): "85a3349a7035ae5d", (4, "hyundai_bsm_nudge"): "85a3349a7035ae5d", (4, "tesla_nudge"): "ac8b66623daca4f6",
}


# ***** the alert *****

class AlertRun:
  """selfdrived's alert path: the steer_yield step of update_events, the state machine and SelfdriveD.update_alerts itself."""

  def __init__(self, engaged=True):
    sd = object.__new__(selfdrived_module.SelfdriveD)
    sd.events, sd.state_machine, sd.AM = Events(), StateMachine(), AlertManager()
    sd.CP, sd.is_metric, sd.personality = None, True, log.LongitudinalPersonality.standard
    sd.sm = SimpleNamespace(frame=0)
    sd.state_machine.state = State.enabled if engaged else State.disabled
    sd.enabled = engaged
    self.sd = sd

  def step(self, paused, lat_active=True, pressed=False, extra=()):
    sd = self.sd
    sd.events.clear()
    if pressed:
      sd.events.add(EN.steerOverride)
    for name in extra:
      sd.events.add(name)
    sd.steer_yield_frames = steer_yield_frames(sd.steer_yield_frames, paused, lat_active)
    if steer_yield_alert(sd.steer_yield_frames):
      sd.events.add(EN.kovaSteerYield)
    sd.enabled, _ = sd.state_machine.update(sd.events)
    sd.update_alerts(None)
    sd.sm.frame += 1
    alert = sd.AM.current_alert
    return alert.alert_type, alert.alert_text_1, alert.audible_alert

  def steps(self, n, *args, **kwargs):
    return [self.step(*args, **kwargs) for _ in range(n)]


def test_event_and_alert_definition():
  assert EN.kovaSteerYield == 115
  assert EN.schema.enumerants["kovaLeadGo"] == 114
  assert set(EVENTS[EN.kovaSteerYield]) == {ET.PERMANENT}  # no disable, no entry block, no state change
  alert = EVENTS[EN.kovaSteerYield][ET.PERMANENT]
  assert (alert.alert_text_1, alert.alert_text_2) == (TEXT, "")
  assert alert.alert_size == AlertSize.small and alert.alert_status == AlertStatus.normal
  assert alert.priority == Priority.LOWEST
  assert alert.audible_alert == AudibleAlert.none and alert.visual_alert == VisualAlert.none
  assert alert.creation_delay == 0.0
  assert STEER_YIELD_ALERT_TIME == 3.0 and STEER_YIELD_ALERT_FRAMES == 300


def test_not_at_2_9_s_nor_at_3_0_s_but_over_3_0_s():
  frames = 0
  shown = []
  for _ in range(302):
    frames = steer_yield_frames(frames, True, True)
    shown.append(steer_yield_alert(frames))
  assert not any(shown[:290])  # 2.9 s
  assert not shown[299]  # 3.00 s
  assert shown[300] and shown[301]  # more than 3.0 s


@pytest.mark.parametrize("pressed", [False, True])
def test_shown_after_3_s_engaged_without_sound(pressed):
  run = AlertRun()
  first = run.steps(300, True, pressed=pressed)
  assert all(row[0] != YIELD for row in first)
  rows = run.steps(200, True, pressed=pressed)
  assert all(row == (YIELD, TEXT, AudibleAlert.none) for row in rows)


def test_shown_with_always_on_steering_alone():
  # openpilot not engaged (state disabled: permanent alerts only), comma steering by always-on lateral (carControl.latActive)
  run = AlertRun(engaged=False)
  run.steps(300, True)
  assert run.step(True) == (YIELD, TEXT, AudibleAlert.none)
  assert run.sd.state_machine.state == State.disabled


def test_driver_pressing_again_keeps_it():
  # the empty steerOverride placeholder restarts on each new press; it does not hide the alert (without_empty_overrides)
  run = AlertRun()
  run.steps(301, True, pressed=True)
  for _ in range(5):
    run.steps(3, True, pressed=False)
    rows = run.steps(40, True, pressed=True)
    assert all(row[0] == YIELD for row in rows)


def test_without_the_filter_a_new_press_would_hide_it(monkeypatch):
  monkeypatch.setattr(selfdrived_module, "without_empty_overrides", lambda alerts: alerts)
  run = AlertRun()
  run.steps(301, True, pressed=True)
  run.steps(3, True, pressed=False)
  rows = run.steps(10, True, pressed=True)
  assert rows[-1][0] == "steerOverride/overrideLateral" and rows[-1][1] == ""


def test_filter_leaves_every_other_list_as_it_is():
  alerts = Events()
  alerts.add(EN.steerOverride)
  alerts.add(EN.laneChange)
  created = alerts.create_alerts([ET.OVERRIDE_LATERAL, ET.WARNING])
  assert without_empty_overrides(created) is created
  alerts.add(EN.kovaSteerYield)
  created = alerts.create_alerts([ET.PERMANENT, ET.OVERRIDE_LATERAL, ET.WARNING])
  assert sorted(a.alert_type for a in without_empty_overrides(created)) == ["kovaSteerYield/permanent", "laneChange/warning"]


@pytest.mark.parametrize("end", ["pause", "steering"])
def test_gone_as_the_pause_or_the_steering_ends(end):
  run = AlertRun()
  run.steps(400, True)
  assert run.step(True)[0] == YIELD
  paused, lat = (False, True) if end == "pause" else (True, False)
  after = run.steps(3, paused, lat_active=lat)
  # the alert manager keeps any alert one step (10 ms) after its last frame
  assert after[1][0] != YIELD and after[2][0] != YIELD
  # and it counts 3 s again from the next pause
  rows = run.steps(300, True)
  assert all(row[0] != YIELD for row in rows)
  assert run.step(True)[0] == YIELD


@pytest.mark.parametrize("name,expected", [(EN.laneChange, "laneChange/warning"), (EN.preLaneChangeLeft, "preLaneChangeLeft/warning"),
                                           (EN.preLaneChangeRight, "preLaneChangeRight/warning"),
                                           (EN.laneChangeBlocked, "laneChangeBlocked/warning")])
def test_lane_change_alerts_win(name, expected):
  run = AlertRun()
  run.steps(301, True, pressed=True)
  rows = run.steps(50, True, pressed=True, extra=(name,))
  assert all(row[0] == expected for row in rows[1:])
  assert run.steps(5, True, pressed=True)[-1][0] == YIELD


def test_every_other_alert_stays_on_top():
  # every alert-only event (permanent or warning, with a text or a sound) shown before the pause stays shown over it
  lowest = set()
  for name, types in EVENTS.items():
    if name == EN.kovaSteerYield or not set(types) <= {ET.PERMANENT, ET.WARNING} or \
       not all(isinstance(alert, Alert) for alert in types.values()):
      continue
    for alert in types.values():
      if not (alert.alert_text_1 or alert.alert_text_2 or alert.audible_alert != AudibleAlert.none):
        continue
      if alert.priority == Priority.LOWEST:
        lowest.add(EVENT_NAME[name])
        continue
      run = AlertRun()
      run.steps(50, True, extra=(name,))
      rows = run.steps(300, True, extra=(name,))
      assert all(row[0] != YIELD for row in rows), EVENT_NAME[name]
  # the same lowest priority with a text: none of them comes while comma steers (dashcam, unknown car, getting ready)
  assert lowest == {"dashcamMode", "carUnrecognized", "commaPreparing"}


def test_no_state_change_no_sound():
  states = {}
  for with_pause in (False, True):
    run = AlertRun()
    seq = []
    for i in range(900):
      pressed = (i // 70) % 3 != 2
      _, _, sound = run.step(with_pause and i > 100, pressed=pressed)
      seq.append((run.sd.state_machine.state, run.sd.enabled, tuple(run.sd.state_machine.current_alert_types)))
      if with_pause:
        assert sound == AudibleAlert.none
    states[with_pause] = seq
  assert states[False] == states[True]


def test_other_cars_never():
  frames = 0
  for lat in (True, False):
    for _ in range(1000):
      frames = steer_yield_frames(frames, False, lat)
      assert not steer_yield_alert(frames)
  run = AlertRun()
  assert all(row[0] != YIELD for row in run.steps(600, False, pressed=True))


def test_selfdrived_wiring():
  src = (OP / "selfdrive/selfdrived/selfdrived.py").read_text()
  events_src = src[src.index("  def update_events(self, CS):"):src.index("  def update_dashcam_hold(self, CS)")]
  assert "paused = bool(getattr(CS, \"kovaSteerPause\", False))" in events_src
  assert "lat_active = paused and bool(getattr(self.sm['carControl'], \"latActive\", False))" in events_src
  assert "self.events.add(EventName.kovaSteerYield)" in events_src
  alerts_src = src[src.index("  def update_alerts(self, CS"):src.index("  def publish_selfdriveState(self, CS)")]
  assert alerts_src.index("alerts = without_empty_overrides(alerts)") < alerts_src.index("self.AM.add_many(self.sm.frame, alerts)")


def test_korean_text():
  _, entries = parse_po(Path(str(TRANSLATIONS_DIR)) / "app_ko.po")
  assert {entry.msgid: entry.msgstr for entry in entries}[TEXT] == KOREAN
  _, entries = parse_po(Path(str(TRANSLATIONS_DIR)) / "app.pot")
  assert TEXT in {entry.msgid for entry in entries}
  assert alert_renderer.TRANSLATED_ALERT_EVENTS["kovaSteerYield"] == (TEXT,)


def test_ui_shows_it_in_korean(monkeypatch):
  monkeypatch.setattr(multilang_module.multilang, "_translations", {"": "header", TEXT: KOREAN})
  assert alert_renderer.alert_texts(YIELD, TEXT, "") == (KOREAN, "")


# ***** the lane change *****

class TeslaCar(TeslaDrive):
  """opendbc Tesla HW4.5 Gen2 harness (60 km/h, TACC on, belt latched) with the turn signal lamps of bus 1."""

  def __init__(self, CP=None, kph=60.0):
    self.lamps = (0, 0)
    super().__init__(CP, kph)

  def values(self, epas):
    values = super().values(epas)
    values.setdefault(LIGHTING, {}).update({"VCFRONT_indicatorLeftRequest": self.lamps[0],
                                            "VCFRONT_indicatorRightRequest": self.lamps[1]})
    return values


class TeslaLane:
  """modeld's lane change for that car: every 5th carState (20 Hz) into AutoLaneChange.update and DesireHelper.update."""

  def __init__(self, mode=MODE_NUDGE, alc=True):
    self.car = TeslaCar()
    self.alc = AutoLaneChange(self.car.h.CI.CP, mode=mode) if alc else None
    self.dh = DesireHelper()
    self.cc = SimpleNamespace(enabled=True, latActive=True)
    self.dm = SimpleNamespace(disableReason=DM.DisableReason.none, alertLevel=DM.AlertLevel.none)
    self.lane_change_prob = 0.0
    self.frames(10)

  def blinker(self, side):
    self.car.lamps = (int(side == "left"), int(side == "right"))

  def frames(self, n, epas=CLEAR):
    out = []
    for _ in range(n):
      cs = self.car.run(5, epas, lat_active=self.cc.latActive)[-1][0]
      if self.alc is not None:
        sm = {"carState": cs, "carControl": self.cc, "driverMonitoringState": self.dm}
        self.alc.update(sm, model(), self.dh.lane_change_state, self.lane_change_prob)
      self.dh.update(cs, self.cc.latActive, self.lane_change_prob, self.alc)
      out.append((self.dh.lane_change_state, self.dh.lane_change_direction, self.dh.desire, bool(cs.kovaSteerPause),
                  bool(cs.steeringDisengage)))
    return out

  def seconds(self, t, epas=CLEAR):
    return self.frames(int(round(t / DT_MDL)), epas)

  def start_right(self):
    # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:18:33 'A', 글 1581223724072439919): the start scene only,
    # the nudge once the blind spot has been clear 3 s (BLINDSPOT_CLEAR_TIME; 'On steering input' is judged on this car now), asserts as before
    # KOVA 2부c: 시작 장면만 — 측후방 3초 빈 뒤 밀기('조향 개입 시'도 judged), 쉼·붙듦 규칙 assert 그대로
    self.seconds(3.0)
    self.blinker("right")
    assert self.frames(4)[-1][0] == LCS.preLaneChange
    rows = self.frames(4, RIGHT_NUDGE)
    assert rows[-1][:2] == (LCS.laneChangeStarting, LCD.right) and not any(r[3] for r in rows)
    self.lane_change_prob = 0.9


def test_tesla_lane_change_is_the_nudge_only():
  # KOVA kova_teslasettingsimpl_1212 2부b (janpoo 12/12 16:12:31 '1.A', 글 1581207106931920937): HW4.5 'Automatic' (2) is judged, the signal alone starts it
  # KOVA kova_teslasettingsimpl_1212 2부b (janpoo 12/12 16:12:31 '1.A', 글 1581207106931920937): HW4.5 '자동' = judged·깜빡이만으로 자동 시작(이름은 그대로)
  t = TeslaLane(mode=MODE_AUTO)
  assert not t.alc.supported and t.alc.tesla_bsm and t.alc.judged() and t.alc.enabled
  t.blinker("right")
  rows = t.seconds(3.0)
  start = next(i for i, r in enumerate(rows) if r[0] == LCS.laneChangeStarting)
  assert (start + 1) * DT_MDL == pytest.approx(2.5)  # no nudge: once this stand-in's blind spot has been clear for 3.0 s
  assert all(r[0] == LCS.preLaneChange for r in rows[:start])
  assert rows[start][:3] == (LCS.laneChangeStarting, LCD.right, log.Desire.laneChangeRight) and t.alc.active_auto


def test_same_side_pause_keeps_the_lane_change():
  # (1) the driver nudges right, then holds the wheel harder to the right: the pause keeps the lane change going
  t = TeslaLane()
  t.start_right()
  held = t.seconds(1.0, RIGHT_HARD)
  assert all(r[3] for r in held) and not any(r[4] for r in held)
  assert all(r[:3] == (LCS.laneChangeStarting, LCD.right, log.Desire.laneChangeRight) for r in held)
  released = t.frames(int(RESUME_UPDATES / 5) + 2)
  assert released[0][3] and not released[-1][3]  # the pause ends 1.0 s after the release
  assert all(r[0] == LCS.laneChangeStarting for r in released)
  t.lane_change_prob = 0.0  # the model finishes it once openpilot steers again
  assert t.frames(2)[-1][0] == LCS.off
  assert not t.alc.returning


def test_opposite_pause_ends_it_without_a_return_and_the_same_signal_starts_none():
  # (2) the driver grabs the wheel hard against the lane change: off as the old disengage, no return to the original lane
  t = TeslaLane()
  t.start_right()
  rows = t.frames(1, LEFT_HARD)
  assert rows[0][3] and rows[0][:3] == (LCS.off, LCD.none, log.Desire.none)
  assert not t.alc.returning and t.alc.return_curvature(model(), 16.7) is None
  # with the signal held: no new lane change, also after the pause and a new nudge
  t.seconds(1.0, LEFT_HARD)
  t.frames(int(RESUME_UPDATES / 5) + 2)
  rows = t.frames(10, RIGHT_NUDGE)
  assert all(r[0] == LCS.off for r in rows)
  # the turn signal off and on again: the nudge starts one
  t.blinker(None)
  t.frames(4)
  t.start_right()


def test_opposite_steering_during_the_pause():
  # (2) the pause from the same side, then the driver steers against the lane change: the 5th model frame (more than 0.2 s) ends it
  t = TeslaLane()
  t.start_right()
  t.frames(10, RIGHT_HARD)
  rows = t.frames(OPPOSITE_FRAMES, LEFT_HOLD)
  assert all(r[3] and r[0] == LCS.laneChangeStarting for r in rows)
  rows = t.frames(1, LEFT_HOLD)
  assert rows[0][3] and rows[0][0] == LCS.off and not t.alc.returning


def test_short_opposite_steering_during_the_pause_keeps_it():
  t = TeslaLane()
  t.start_right()
  t.frames(10, RIGHT_HARD)
  for _ in range(3):
    t.frames(OPPOSITE_FRAMES, LEFT_HOLD)
    t.frames(2, RIGHT_HOLD)
  assert t.dh.lane_change_state == LCS.laneChangeStarting


def test_no_start_while_paused_then_the_nudge_starts():
  # (3) the pause before the nudge: the signal waits (preLaneChange), a nudge during the pause starts nothing, one after it does
  t = TeslaLane()
  t.blinker("right")
  t.frames(4)
  rows = t.frames(10, LEFT_HARD) + t.frames(20, RIGHT_HOLD)
  assert all(r[3] and r[0] == LCS.preLaneChange for r in rows)
  assert not lane_change_available(t.alc, t.car.h.CI.CS.out, LCD.right)
  rows = t.frames(int(RESUME_UPDATES / 5) + 2)
  assert not rows[-1][3] and rows[-1][0] == LCS.preLaneChange
  assert lane_change_available(t.alc, t.car.h.CI.CS.out, LCD.right)
  rows = t.frames(4, RIGHT_NUDGE)
  assert rows[-1][:2] == (LCS.laneChangeStarting, LCD.right)


def test_signal_on_during_the_pause_waits():
  t = TeslaLane()
  t.frames(10, LEFT_HARD)
  t.blinker("right")
  rows = t.frames(20, RIGHT_HOLD)
  assert all(r[3] and r[0] == LCS.preLaneChange for r in rows)


def test_no_automatic_start_while_paused():
  # (3) on a car with automatic lane changes (HAS_BSM) a pause would keep the automatic start back too
  for paused in (False, True):
    d = Drive(mode=MODE_AUTO)
    d.lane_change_prob = 0.9  # the model keeps a started lane change going
    d.cs.kovaSteerPause = paused
    d.blinker("left")
    d.seconds(1.5)
    assert (d.dh.lane_change_state == LCS.laneChangeStarting) == (not paused)
    if paused:
      assert d.alc.block_reason(LCD.left) == "steer_pause" and d.dh.lane_change_state == LCS.preLaneChange
    assert lane_change_available(d.alc, d.cs, LCD.left) == (not paused)
    d.cs.kovaSteerPause = False
    d.seconds(1.5)
    assert d.dh.lane_change_state == LCS.laneChangeStarting


def test_without_the_pause_the_tesla_nudge_is_stock():
  rows = random_world(3)
  stock = run_sequence(rows, None)
  for field in (False, True):
    rows_f = [(SimpleNamespace(**vars(cs), kovaSteerPause=False) if field else cs, lat, prob, eng, off)
              for cs, lat, prob, eng, off in rows]
    assert run_sequence(rows_f, AutoLaneChange(car_params(False, "tesla"), mode=MODE_NUDGE)) == stock
  # the Tesla carstate nudge lane change without a pause: every model frame as the stock DesireHelper
  # KOVA kova_teslasettingsimpl_1212 2부c (janpoo 12/12 17:18:33 'A', 글 1581223724072439919): the new behaviour,
  # every model frame as the stock DesireHelper once the blind spot has been clear 3 s (wait 3.0), the nudge before that waits (wait 0.0)
  # KOVA 2부c: 새 동작 — 측후방이 3초 비면 밀기 = 순정과 장마다 같음, 그 전엔 깜빡이 켠 채 기다림(이름 그대로)
  out = {}
  for wait in (0.0, 3.0):
    for alc in (True, False):
      t = TeslaLane(alc=alc)
      t.seconds(wait)
      t.blinker("right")
      seq = t.frames(6) + t.frames(4, RIGHT_NUDGE) + t.seconds(1.0, RIGHT_HOLD)
      t.lane_change_prob = 0.9
      seq += t.seconds(1.0)
      t.lane_change_prob = 0.0
      seq += t.seconds(1.0)
      t.blinker(None)
      seq += t.seconds(0.5)
      out[wait, alc] = seq
  assert out[3.0, True] == out[3.0, False]
  assert {r[0] for r in out[3.0, True]} == {LCS.preLaneChange, LCS.laneChangeStarting, LCS.off}
  assert not any(r[3] for r in out[3.0, True])
  assert {r[0] for r in out[0.0, False]} == {LCS.preLaneChange, LCS.laneChangeStarting, LCS.off}  # stock: the nudge starts it
  assert all(r[0] == LCS.preLaneChange for r in out[0.0, True][:-10]) and {r[0] for r in out[0.0, True][-10:]} == {LCS.off}
  assert not any(r[3] for r in out[0.0, True])  # judged: the blind spot clear 0.8-3.5 s only at the nudge, it waits; no start


def _digest(out):
  return hashlib.sha256(json.dumps([[int(a), int(b), int(c), float(d)] for a, b, c, d in out]).encode()).hexdigest()[:16]


@pytest.mark.parametrize("seed", range(5))
@pytest.mark.parametrize("name,cp,mode", [("hyundai_bsm_auto", lambda: car_params(True), MODE_AUTO),
                                          ("hyundai_bsm_nudge", lambda: car_params(True), MODE_NUDGE),
                                          ("tesla_nudge", lambda: car_params(False, "tesla"), MODE_NUDGE)])
def test_every_frame_as_the_base(seed, name, cp, mode):
  rows = random_world(seed)
  rows_f = [(SimpleNamespace(**vars(cs), kovaSteerPause=False), lat, prob, eng, off) for cs, lat, prob, eng, off in rows]
  for r in (rows, rows_f):
    assert _digest(run_sequence(r, AutoLaneChange(cp(), mode=mode), check=False)) == BASE_DIGESTS[(seed, name)]
