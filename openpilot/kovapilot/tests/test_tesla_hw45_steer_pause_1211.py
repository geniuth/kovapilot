"""KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 16:02 요청, 17:59:29 승인 ①B ②B ③A ④ ⑤A): Tesla Model Y HW4.5 (Gen2) steering pause,
comma side. A driver override (hands-on level 3, above 5 Nm) gives no steerDisengage event and no other event that disengages or
soft disables (so selfdrived stays engaged and controlsd sends no cruise cancel), also not steerTempUnavailable from the EAC_INHIBITED
EPS during the pause; the fast override (EAC high angle rate error) still gives steerDisengage (USER_DISABLE). With the panda bit off
the override gives steerDisengage as before. From the opendbc carstate through CarEvents.
KOVA kova_teslasoftovimpl_1211: 테슬라 HW4.5(Gen2) 핸들 쉼 콤마 쪽 — 세게 잡음(손 감지 3·5 Nm) = steerDisengage 0·해제/소프트 해제 이벤트 0(켜짐 유지 →
controlsd TACC 끄기 0)·쉼 중 EAC_INHIBITED 로 steerTempUnavailable 0 · 빠른 급조향(EAC 오류 9) = steerDisengage(USER_DISABLE) 그대로 ·
판다 비트 끔이면 지금처럼 steerDisengage. opendbc carstate → CarEvents."""
import copy

from opendbc.car.structs import car
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import CLEAR, FAST, HANDS_ON_3, OVERRIDES, PAUSE, Drive, hw45_CP
from openpilot.cereal import log
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.events import ET, EVENTS

EventName = log.OnroadEvent.EventName
ENDING = (ET.USER_DISABLE, ET.SOFT_DISABLE, ET.IMMEDIATE_DISABLE)
STEER_EVENTS = (EventName.steerDisengage, EventName.steerTempUnavailable, EventName.steerTempUnavailableSilent)


def events_of(d: Drive, script):
  """every car update of the script (n, epas) through CarEvents: [(names, ending names)]"""
  CE = CarEvents(d.h.CI.CP)
  cc = car.CarControl.new_message()
  out = []
  prev = None
  for n, epas in script:
    for cs, *_ in d.run(n, epas):
      if prev is None:
        prev = copy.deepcopy(cs)
      events = CE.update(cs, prev, cc, True, True)
      names = list(events.names)
      out.append((names, {name for name in names if any(et in EVENTS.get(name, {}) for et in ENDING)}))
      prev = cs
  return out


def test_override_no_disengage_events():
  base = events_of(Drive(), [(300, CLEAR)])
  ending_base = set().union(*(e for _, e in base))
  for name, override in OVERRIDES.items():
    rows = events_of(Drive(), [(50, CLEAR), (60, override), (30, dict(CLEAR, EPAS3S_eacStatus=0, EPAS3S_eacErrorCode=3)),
                               (160, CLEAR)])
    assert all(EventName.steerDisengage not in names for names, _ in rows), name
    assert all(not (set(names) & set(STEER_EVENTS)) for names, _ in rows), name
    assert set().union(*(e for _, e in rows)) == ending_base, name


def test_fast_override_still_steer_disengage():
  rows = events_of(Drive(), [(50, CLEAR), (5, FAST)])
  assert EventName.steerDisengage in rows[50][0]
  assert ET.USER_DISABLE in EVENTS[EventName.steerDisengage]


def test_bit_off_steer_disengage_as_before():
  CP = hw45_CP()
  CP.safetyConfigs[0].safetyParam &= ~int(PAUSE)
  rows = events_of(Drive(CP), [(50, CLEAR), (5, HANDS_ON_3)])
  assert EventName.steerDisengage in rows[50][0]


def test_long_inhibit_after_the_grace_is_a_fault():
  # the EPS still EAC_INHIBITED 1.0 s after the last override frame: steerTempUnavailable(Silent) as for any EPS fault
  rows = events_of(Drive(), [(50, CLEAR), (20, HANDS_ON_3), (300, dict(CLEAR, EPAS3S_eacStatus=0, EPAS3S_eacErrorCode=3))])
  first = next(i for i, (names, _) in enumerate(rows) if set(names) & {EventName.steerTempUnavailable, EventName.steerTempUnavailableSilent})
  assert first == 50 + 20 + 100 - 1
