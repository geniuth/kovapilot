import os
import operator
import platform

from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.hardware import PC, COMMA_HARDWARE
from openpilot.kovapilot import myid4
from openpilot.kovapilot.bridges.cloud_upload import comma_connect_enabled, route_upload_enabled
from openpilot.kovapilot.config.driver_monitoring import monitoring_enabled
from openpilot.kovapilot.gateway.runtime import runtime_ready
from openpilot.kovapilot.display.navigation_off import navigation_enabled  # KOVA kova_navoff_1211: 길 안내 스위치(꺼 둠)
from openpilot.system.manager.process import PythonProcess, NativeProcess, DaemonProcess

WEBCAM = os.getenv("USE_WEBCAM") is not None

def driverview(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started or params.get_bool("IsDriverViewEnabled")

def driver_monitoring_model(started: bool, params: Params, CP: car.CarParams) -> bool:
  return params.get_bool("IsDriverViewEnabled") or (started and monitoring_enabled(params))

def notcar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and CP.notCar

def iscar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not CP.notCar

def logging(started: bool, params: Params, CP: car.CarParams) -> bool:
  run = (not CP.notCar) or not params.get_bool("DisableLogging")
  return started and run

def ublox_available() -> bool:
  return os.path.exists('/dev/ttyHS0') and not os.path.exists('/persist/comma/use-quectel-gps')

def ublox(started: bool, params: Params, CP: car.CarParams) -> bool:
  use_ublox = ublox_available()
  if use_ublox != params.get_bool("UbloxAvailable"):
    params.put_bool("UbloxAvailable", use_ublox, block=True)
  return started and use_ublox

def joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("JoystickDebugMode")

def not_joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("JoystickDebugMode")

def long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LongitudinalManeuverMode")

def lat_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LateralManeuverMode")

def not_long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("LongitudinalManeuverMode")

def qcomgps(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not ublox_available()

def always_run(started: bool, params: Params, CP: car.CarParams) -> bool:
  return True

def cloud_upload(started: bool, params: Params, CP: car.CarParams) -> bool:
  return route_upload_enabled()

def kovalink_gateway(started: bool, params: Params, CP: car.CarParams) -> bool:
  return params.get_bool("KovaLinkGatewayEnabled") if PC else runtime_ready()

def kovalink_gateway_prepare(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not runtime_ready()

def only_onroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started

def navigation(started: bool, params: Params, CP: car.CarParams) -> bool:
  # KOVA kova_navoff_1211 (janpoo 12/11 14:31:13 '그냥 콤마에서 길안내를 꺼두자. 지우진 말고 쓰지 않게.'): navd and mapsd
  # follow the KOVA switch (off: never started, no map tiles fetched). KOVA: navd·mapsd 는 KOVA 스위치를 따름(꺼 둠 — 안 띄움, 지도 받기 0).
  return started and navigation_enabled(params)

def volkswagen_onroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  # KOVA VW MEB: the ID.4 BEV app / Navdy HUD feed (kovapilot/hud/bev_udp.py) runs only on a VW while onroad
  return started and CP.brand == "volkswagen"

def only_offroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not started

def livestream(started: bool, params: Params, CP: car.CarParams) -> bool:
  return params.get_bool("IsLiveStreaming")

def myid4_ready(started: bool, params: Params, CP: car.CarParams) -> bool:
  # MyID4 phone app link (kovapilot/myid4): only with an on-device config; aiohttp comes from the gateway runtime
  return myid4.configured() and runtime_ready()

def myid4_live_view(started: bool, params: Params, CP: car.CarParams) -> bool:
  # the app is watching the parked car: cameras and the stream encoder run offroad only
  return not started and myid4.live_active()

def or_(*fns):
  return lambda *args: operator.or_(*(fn(*args) for fn in fns))

def and_(*fns):
  return lambda *args: operator.and_(*(fn(*args) for fn in fns))

procs = [
  DaemonProcess("manage_athenad", "openpilot.system.athena.manage_athenad", "AthenadPid", enabled=comma_connect_enabled()),

  NativeProcess("loggerd", "openpilot/system/loggerd", ["./loggerd"], logging),
  NativeProcess("encoderd", "openpilot/system/loggerd", ["./encoderd"], only_onroad),
  NativeProcess("stream_encoderd", "openpilot/system/loggerd", ["./encoderd", "--stream"], or_(myid4_live_view, or_(livestream, notcar))),
  PythonProcess("logmessaged", "openpilot.system.logmessaged", always_run),

  NativeProcess("camerad", "openpilot/system/camerad", ["./camerad"], or_(myid4_live_view, or_(driverview, livestream)), enabled=not WEBCAM),
  PythonProcess("webcamerad", "openpilot.system.camerad.webcam.camerad", driverview, enabled=WEBCAM),
  PythonProcess("proclogd", "openpilot.system.proclogd", only_onroad, enabled=platform.system() != "Darwin"),
  PythonProcess("journald", "openpilot.system.journald", only_onroad, platform.system() != "Darwin"),
  PythonProcess("micd", "openpilot.system.micd", iscar),
  PythonProcess("timed", "openpilot.system.timed", always_run, enabled=not PC),

  PythonProcess("modeld", "openpilot.selfdrive.modeld.modeld", only_onroad),
  PythonProcess("navd", "openpilot.selfdrive.navigation.navd", navigation),
  PythonProcess("mapsd", "openpilot.selfdrive.navigation.mapsd", navigation),
  PythonProcess("dmonitoringmodeld", "openpilot.selfdrive.modeld.dmonitoringmodeld", driver_monitoring_model, enabled=(WEBCAM or not PC)),

  PythonProcess("sensord", "openpilot.system.sensord.sensord", only_onroad, enabled=not PC),
  PythonProcess("ui", "openpilot.selfdrive.ui.ui", always_run),
  PythonProcess("soundd", "openpilot.selfdrive.ui.soundd", driverview),
  PythonProcess("locationd", "openpilot.selfdrive.locationd.locationd", only_onroad),
  NativeProcess("_pandad", "openpilot/selfdrive/pandad", ["./pandad"], always_run, enabled=False),
  PythonProcess("calibrationd", "openpilot.selfdrive.locationd.calibrationd", only_onroad),
  PythonProcess("torqued", "openpilot.selfdrive.locationd.torqued", only_onroad),
  PythonProcess("controlsd", "openpilot.selfdrive.controls.controlsd", and_(not_joystick, iscar)),
  PythonProcess("joystickd", "openpilot.tools.joystick.joystickd", or_(joystick, notcar)),
  PythonProcess("selfdrived", "openpilot.selfdrive.selfdrived.selfdrived", only_onroad),
  PythonProcess("card", "openpilot.selfdrive.car.card", only_onroad),
  PythonProcess("radartracksd", "openpilot.selfdrive.car.radartracksd", only_onroad),  # KOVA kova_cpu50impl_1202: radar CAN out of card
  PythonProcess("deleter", "openpilot.system.loggerd.deleter", always_run),
  PythonProcess("dmonitoringd", "openpilot.selfdrive.monitoring.dmonitoringd", driverview, enabled=(WEBCAM or not PC)),
  PythonProcess("qcomgpsd", "openpilot.system.qcomgpsd.qcomgpsd", qcomgps, enabled=COMMA_HARDWARE),
  PythonProcess("pandad", "openpilot.selfdrive.pandad.pandad", always_run),
  PythonProcess("paramsd", "openpilot.selfdrive.locationd.paramsd", only_onroad),
  PythonProcess("lagd", "openpilot.selfdrive.locationd.lagd", only_onroad),
  PythonProcess("ubloxd", "openpilot.system.ubloxd.ubloxd", ublox, enabled=COMMA_HARDWARE),
  PythonProcess("pigeond", "openpilot.system.ubloxd.pigeond", ublox, enabled=COMMA_HARDWARE),
  PythonProcess("plannerd", "openpilot.selfdrive.controls.plannerd", not_long_maneuver),
  PythonProcess("navcamd", "openpilot.kovapilot.navigation.navcamd", only_onroad),
  # KOVA VW MEB: ID.4 BEV app + Navdy HUD feed, UDP 5770 at the modelV2 rate; /data/bev_udp.json "enabled" turns it off
  PythonProcess("bev_udp", "openpilot.kovapilot.hud.bev_udp", volkswagen_onroad, enabled=COMMA_HARDWARE),
  PythonProcess("maneuversd", "openpilot.tools.longitudinal_maneuvers.maneuversd", long_maneuver),
  PythonProcess("lateral_maneuversd", "openpilot.tools.lateral_maneuvers.lateral_maneuversd", lat_maneuver),
  PythonProcess("radard", "openpilot.selfdrive.controls.radard", only_onroad),
  PythonProcess("hardwared", "openpilot.system.hardware.hardwared", always_run),
  PythonProcess("tombstoned", "openpilot.system.tombstoned", always_run, enabled=not PC),
  PythonProcess("updated", "openpilot.system.updated.updated", only_offroad, enabled=not PC),
  PythonProcess("uploader", "openpilot.system.loggerd.uploader", cloud_upload),
  PythonProcess("kovalink_gateway_prepare", "openpilot.kovapilot.gateway.bootstrap", kovalink_gateway_prepare, enabled=COMMA_HARDWARE),
  PythonProcess("kovalink_gateway", "openpilot.kovapilot.gateway.__main__", kovalink_gateway),

  # MyID4 phone app: on-device API server (127.0.0.1:8770, reached over Tailscale), parked live view, telemetry/trips
  PythonProcess("myid4_cloud", "openpilot.kovapilot.myid4.local_cloud", myid4_ready, enabled=COMMA_HARDWARE),
  PythonProcess("myid4_live", "openpilot.kovapilot.myid4.live_stream", myid4_ready, enabled=COMMA_HARDWARE),
  PythonProcess("myid4_telemetry", "openpilot.kovapilot.myid4.telemetry", myid4_ready, enabled=COMMA_HARDWARE),

  # debug procs
  PythonProcess("webrtcd", "openpilot.system.webrtc.webrtcd", or_(livestream, notcar)),
  PythonProcess("joystick", "openpilot.tools.joystick.joystick_control", and_(joystick, iscar)),
]

managed_processes = {p.name: p for p in procs}
