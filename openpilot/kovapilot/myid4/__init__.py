"""MyID4 phone app (geniuth/MyID4) link: telemetry, trips, parked-car live view and the on-device API server.

KOVA: ported from the carrot ID4 branch (openpilot/system/wayon_*.py), same author. Everything runs on the
comma; the app reaches it over the owner's own Tailscale (`tailscale serve` -> 127.0.0.1:8770). It runs only
when /data/wayon_cloud/config.json exists and its "endpoint" is this device, so no upload leaves the car.
With /data/wayon_local/fcm-service-account.json present, lock/parking pushes go to the phone through FCM.
Read-only for the car: no CAN is sent and no control value changes. The data paths and protocol names keep
"wayon" so the app and the history recorded under carrot keep working.
Left out: the Cloudflare tunnel (not used) and the remote preheat experiment (it sent CAN).
"""
import json
import os
import time
from pathlib import Path

CONFIG_PATH = Path(os.getenv("WAYON_CLOUD_CONFIG", "/data/wayon_cloud/config.json"))
LIVE_ACTIVE_PATH = Path(os.getenv("WAYON_LIVE_ACTIVE_PATH", "/tmp/wayon_live.active"))
LOOPBACK_ENDPOINTS = ("http://127.0.0.1", "http://localhost")

# Monitoring only: one of these dying must never raise processNotRunning (selfdrived ignores them).
PROCESS_NAMES = frozenset({"myid4_cloud", "myid4_live", "myid4_telemetry"})

RESTART_DELAY_S = 5.0

_endpoint_cache: list = [None, None, ""]  # [path, mtime, endpoint]


def endpoint() -> str:
  """The "endpoint" of the MyID4 config, re-read only when the file changes."""
  try:
    mtime = CONFIG_PATH.stat().st_mtime_ns
  except OSError:
    return ""
  if _endpoint_cache[:2] != [CONFIG_PATH, mtime]:
    try:
      value = str(json.loads(CONFIG_PATH.read_text(encoding="utf-8")).get("endpoint") or "")
    except (OSError, ValueError, AttributeError):
      value = ""
    _endpoint_cache[:] = [CONFIG_PATH, mtime, value]
  return _endpoint_cache[2]


def configured() -> bool:
  return endpoint().startswith(LOOPBACK_ENDPOINTS)


def live_active() -> bool:
  return LIVE_ACTIVE_PATH.is_file()


def run_guarded(name: str, run) -> None:
  """Low priority, and start again after an error: manager does not restart a process that died."""
  from openpilot.common.swaglog import cloudlog
  os.nice(10)
  while True:
    try:
      run()
      return
    except Exception:
      cloudlog.exception(f"{name}: failed, starting again")
      time.sleep(RESTART_DELAY_S)
