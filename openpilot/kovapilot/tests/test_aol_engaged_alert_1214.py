"""Always-on steering turning on shows no alert (kova_aolalerttext_1214, janpoo 12/14 08:46:40 글 1581819681030017106 '콤마 화면에
always on steering active 문구 표시를 없애줘. 스티어링 아이콘이 이미 표시를 해주기 때문에 문구는 표시하지 않어도 되겠어',
08:52:31 글 1581821152324751361 '1.B 승인' = B: the engage sound goes too).

When always-on steering turns on (the event alwaysLateralEngaged), comma shows no 'Always-on Steering Active' text and plays no
engage sound; the steering wheel icon shows it. The event itself, when it comes, the always-on steering state, the
'Always-on Steering Off' alert (text, disengage sound, 2 s), 'TAKE CONTROL / Always-on Steering Off' and every other alert and
sound stay as in c8ee28cd4.
항시 조향이 켜질 때 'Always-on Steering Active' 글·'띵' 소리 없음(스티어링 아이콘이 보여 줌). 이벤트·켜짐 판단·Off·TAKE CONTROL·그 밖
알림·소리는 c8ee28cd4 그대로.
"""
import pytest

from openpilot.cereal import log
from openpilot.kovapilot.tests.test_auto_engage_brake_sound import Drive
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, Alert, AlertSize, AlertStatus, AudibleAlert, Events, Priority, VisualAlert

EventName = log.OnroadEvent.EventName
ALL_EVENT_TYPES = [value for key, value in vars(ET).items() if key.isupper()]
OLD_TEXT = "Always-on Steering Active"
# The two other always-on steering alerts as defined in c8ee28cd4 (events.py:1075-1089)
C8EE28CD4_ALERTS = {
  EventName.alwaysLateralDisengaged: ("Always-on Steering Off", "", AlertStatus.normal, AlertSize.small,
                                      Priority.LOW, VisualAlert.none, AudibleAlert.disengage, 2.),
  EventName.alwaysLateralUnavailable: ("TAKE CONTROL", "Always-on Steering Off", AlertStatus.userPrompt, AlertSize.mid,
                                       Priority.MID, VisualAlert.steerRequired, AudibleAlert.warningSoft, 2.),
}
ALERT_FIELDS = ("alert_text_1", "alert_text_2", "alert_status", "alert_size", "priority", "visual_alert", "audible_alert",
                "duration", "creation_delay")


def test_engaged_event_has_no_alert_of_any_type():
  assert ALL_EVENT_TYPES and ET.PERMANENT in ALL_EVENT_TYPES
  assert EVENTS[EventName.alwaysLateralEngaged] == {}
  events = Events()
  events.add(EventName.alwaysLateralEngaged)
  for _ in range(300):  # 3 s: any creation delay long past
    assert events.create_alerts(ALL_EVENT_TYPES, [None] * 6) == []
    assert not any(events.contains(event_type) for event_type in ALL_EVENT_TYPES)
    events.clear()
    events.add(EventName.alwaysLateralEngaged)
  # still published in onroadEvents under its own name
  assert [event.name.raw for event in events.to_msg()] == [EventName.alwaysLateralEngaged]


@pytest.mark.parametrize("auto_engage", [True, False])
def test_takeover_at_the_brake_shows_no_text_and_plays_no_engage_sound(monkeypatch, tmp_path, auto_engage):
  # the brake ends cruise and always-on steering takes over (test_auto_engage_brake_sound's drive): before, 0.3 s later
  # 'Always-on Steering Active' with the engage sound (quiet with the automatic engagement, janpoo 11/28 11:09)
  d = Drive(monkeypatch, tmp_path, auto_engage=auto_engage)
  d.cs.brakePressed = True
  seen = []
  for _ in range(25):  # 2.5 s: past the 2 s of the old alert
    assert not d.step(EventName.pedalPressed)
    alert = d.sd.AM.current_alert
    seen.append((list(d.sd.events.names), alert.alert_type, alert.alert_text_1, alert.alert_text_2, alert.audible_alert))
    assert d.sd.always_lateral.engaged
  assert EventName.alwaysLateralEngaged in seen[0][0]  # the event itself as before, at the takeover
  assert not any(alert_type.startswith("alwaysLateralEngaged/") for _, alert_type, _, _, _ in seen)
  assert not any(OLD_TEXT in (text_1, text_2) for _, _, text_1, text_2, _ in seen)
  sounds = [sound for *_, sound in seen]
  assert AudibleAlert.engage not in sounds
  if auto_engage:
    assert sounds[:6] == [AudibleAlert.none] * 6  # Drive.brake window: no sound at all, as before
  else:
    assert sounds[0] == AudibleAlert.disengage  # the brake disengage sound first, as before


@pytest.mark.parametrize("name", list(C8EE28CD4_ALERTS), ids=["off", "take_control"])
def test_off_and_take_control_alerts_as_c8ee28cd4(name):
  assert set(EVENTS[name]) == {ET.PERMANENT}
  alert = EVENTS[name][ET.PERMANENT]
  old = Alert(*C8EE28CD4_ALERTS[name])
  assert isinstance(alert, Alert)
  assert [getattr(alert, field) for field in ALERT_FIELDS] == [getattr(old, field) for field in ALERT_FIELDS]
  events = Events()
  events.add(name)
  shown = events.create_alerts([ET.PERMANENT], [None] * 6)
  assert [(a.alert_text_1, a.alert_text_2, a.audible_alert) for a in shown] == [(old.alert_text_1, old.alert_text_2, old.audible_alert)]
