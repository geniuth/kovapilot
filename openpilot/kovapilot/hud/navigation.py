"""Cluster NAV icon: whether navigation info is being received (hudControl.navigationActive).

Navigation info is the car navigation road info (kovaNavigation.vehicleNaviValid: a speed limit or camera within
1 s, vehicle_navi.SIGNAL_TIMEOUT_NS, or a stock navigation event ahead within 120 s of the last one,
vehicle_navi.STOCK_PROFILE_HOLD_NS) or a navigation app reporting to navcamd (kovaNavigation.source kovaNaviV2,
kovaNaviLegacy or kovaNmirror: a packet within 4 s, kova_navi_udp.APP_TIMEOUT_NS). kovaNavigation itself comes every 200 ms; older than
1 s (navcamd stopped) counts as none. opendbc shows the NAV icon green only while openpilot longitudinal is engaged.

KOVA kova_navfix_1210 (janpoo 12/10 13:11 '신호가 들어올 때마다 타이머 갱신', 13:25 A 120초, 13:30 '앱은 따로'): 순정 앞길 사건 120초 더함
"""

NAVIGATION_FRESH_NS = 1_000_000_000
# a kovaNavigation logged this much after the carState of the same controls step still counts (controlsd runs at 100 Hz)
NAVIGATION_AHEAD_NS = 100_000_000
APP_SOURCES = ("kovaNaviV2", "kovaNaviLegacy", "kovaNmirror")  # KOVA kova_nmirrorimpl_1215: nMirror2 too


def navigation_active(navigation, navigation_mono_ns: int, now_ns: int) -> bool:
  """navigation: the last kovaNavigation (or None), navigation_mono_ns: its logMonoTime (0 never received)."""
  # A message logged just after now (kovaNavigation arriving between the carState and this controls step, a few ms) is
  # fresh, not missing: before, that turned the engaged NAV icon gray for one frame (rlog 000007b2 2026-11-30: 437
  # engaged frames, 192 NAV icon changes while engaged, 87 of them under 0.2 s apart). Further ahead is not trusted.
  if navigation is None or navigation_mono_ns <= 0 or not -NAVIGATION_AHEAD_NS <= now_ns - navigation_mono_ns <= NAVIGATION_FRESH_NS:
    return False
  try:
    return str(navigation.source) in APP_SOURCES or bool(navigation.vehicleNaviValid)
  except (AttributeError, ValueError):
    return False
