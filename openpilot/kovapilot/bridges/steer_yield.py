"""KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '1.A / 2. A / 3.A', 글 1580882925530914840): the alert while openpilot
steering pauses for the driver.

The Tesla Model Y HW4.5 (Gen2 layout) pauses openpilot steering on a hard steering override instead of disengaging (opendbc
car/tesla/carstate.py update_gen2_steer_pause, carState.kovaSteerPause; panda tesla.h). When that pause has lasted more than
STEER_YIELD_ALERT_TIME (3.0 s) with comma steering on (carControl.latActive: cruise with comma steering, or always-on steering
alone), selfdrived adds kovaSteerYield: the small "Yielding Steering" (Korean "핸들 양보 중" on the comma screen), no sound, no
visual, the lowest priority, so the lane change guidance, the blind spot and lane change block warnings and every other alert stay on
top. It goes in the step the pause ends (the wheel taken back) or the steering ends (disengaged), with the alert manager's one
step. No disengage, no soft disable, no sound, no change of the engaged state. carState.kovaSteerPause is false on every other car:
nothing changes there. No KovaParams setting (decision 4 of 12/11 17:59: no setting).

The two override placeholders of the alert manager (steerOverride and gasPressedOverride: no text, no sound, size none, the same
lowest priority) would win over it whenever the driver presses again, as a newer alert of the same priority (alertmanager sorts by
priority, then start): while it is in the list they are left out of it (without_empty_overrides), so it stays shown under the
driver's steering. They show nothing and only the alert list changes: the events, the engaged state and the override state stay.

KOVA kova_teslasoftovimpl_1211: 핸들 쉼(테슬라 HW4.5)이 콤마 조향 중 3.0초 넘게 이어지면 작은 '핸들 양보 중'(소리·화면 깜빡임 0,
가장 낮은 순위 — 차선 변경 안내·사각지대·차선 변경 차단 경고·다른 모든 알림이 위). 쉼이 끝나거나(다시 잡음) 조향이 끝나면(해제) 그 걸음에
사라짐. 해제·소프트 해제·소리·켜짐 상태 바뀜 0. 다른 차는 늘 거짓 = 그대로. 설정 칸 0. 이 글이 있는 동안 같은 순위의 빈 덮어쓰기 자리
(steerOverride·gasPressedOverride: 글·소리 0)는 알림 목록에서만 뺌 — 운전자가 다시 누를 때 새 빈 자리가 이 글을 가리지 않게.
"""
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import AlertSize, AudibleAlert, Priority, VisualAlert

STEER_YIELD_ALERT_TIME = 3.0  # s of the pause with comma steering on
STEER_YIELD_ALERT_FRAMES = round(STEER_YIELD_ALERT_TIME / DT_CTRL)  # 300 steps: shown from the 301st (more than 3.0 s)
STEER_YIELD_EVENT = "kovaSteerYield"


def steer_yield_frames(frames: int, paused: bool, lat_active: bool) -> int:
  """carState steps in a row of carState.kovaSteerPause with carControl.latActive, this one included (0 when either is off)."""
  return frames + 1 if (paused and lat_active) else 0


def steer_yield_alert(frames: int) -> bool:
  """kovaSteerYield this step: the pause has lasted more than STEER_YIELD_ALERT_TIME with comma steering on."""
  return frames > STEER_YIELD_ALERT_FRAMES


def _empty_placeholder(alert) -> bool:
  return (alert.priority == Priority.LOWEST and alert.alert_size == AlertSize.none and not alert.alert_text_1 and
          not alert.alert_text_2 and alert.audible_alert == AudibleAlert.none and alert.visual_alert == VisualAlert.none)


def without_empty_overrides(alerts):
  """The alert list for the alert manager: as it is, or while kovaSteerYield is in it without the empty placeholders."""
  if not any(alert.alert_type.split("/", maxsplit=1)[0] == STEER_YIELD_EVENT for alert in alerts):
    return alerts
  return [alert for alert in alerts if not _empty_placeholder(alert)]
