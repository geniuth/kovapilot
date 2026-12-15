"""Pure helpers of the MyID4 vehicle telemetry uploader, its CAN decoding and its process gating."""
import os

import pytest

from openpilot.kovapilot.myid4 import telemetry as wt


@pytest.mark.parametrize("value, expected", [
  (52000, 52000.0),
  ("41000.5", 41000.5),
  (0, None),
  (-5, None),
  (102300, None),          # MEB "invalid" sentinel
  (wt.MAX_VALID_ENERGY_WH + 1, None),
  ("x", None),
  (None, None),
])
def test_valid_battery_wh(value, expected):
  assert wt.valid_battery_wh(value) == expected


def test_haversine_one_degree_latitude():
  assert wt.haversine_m((37.0, 127.0), (38.0, 127.0)) == pytest.approx(111195, rel=1e-3)


def test_charge_eta_ac_and_dc():
  half = wt.USABLE_BATTERY_WH * 0.5
  # AC 7 kW from 50% to 80%: 30% of 64 kWh = 19.2 kWh -> ~164.6 min
  assert wt.estimate_charge_minutes(half, 7000, "ac", 80) == pytest.approx(19200 / 7000 * 60, rel=1e-6)
  assert wt.estimate_charge_minutes(half, 100, "ac", 80) is None   # not charging
  assert wt.estimate_charge_minutes(half, 7000, "ac", 50) == 0.0
  dc = wt.estimate_charge_minutes(half, 120000, "dc", 80)
  assert dc is not None and 5 < dc < 30


def _pack(name, values, bus):
  from opendbc.can import CANPacker
  addr, dat, src = CANPacker("vw_meb_generated").make_can_msg(name, bus, values)
  return addr, bytes(dat), src


def test_door_state_bits_match_the_dbc(monkeypatch):
  frames = [_pack("ZV_02", {"ZV_verriegelt_intern_ist": 1}, 0), _pack("Gateway_72", {"ZV_FT_offen": 1, "ZV_HD_offen": 1}, 1)]
  monkeypatch.setattr(wt, "drain_can", lambda sock: [(0, frames)])
  state = wt.read_door_state(None)
  assert state == {"door_locked_inside": True, "door_locked_outside": False, "door_safe": False,
                   "doors_open": ["driver", "tailgate"]}
  monkeypatch.setattr(wt, "drain_can", lambda sock: [])
  assert wt.read_door_state(None) is None


def test_vehicle_sample_reads_battery_and_odometer(monkeypatch):
  bms = bytearray(8)                                     # 0x0CF: AC charging, +14.6 A, 394.5 V
  raw_a, raw_v = 16300 + 146, int(394.5 / 0.25)
  bms[2], bms[3], bms[4] = 4, raw_a & 0xFF, raw_a >> 8
  bms[6], bms[7] = (raw_v & 0xF) << 4, raw_v >> 4
  frames = [_pack("Motor_16", {"MO_Energieinhalt_BMS": 41000}, 1), _pack("Diagnose_01", {"KBI_Kilometerstand": 41234}, 1),
            (wt.BMS_0CF_ADDR, bytes(bms), 1)]
  monkeypatch.setattr(wt, "_CAN_PARSERS", None)
  monkeypatch.setattr(wt, "get_can_sock", lambda: None)
  monkeypatch.setattr(wt, "drain_can", lambda sock: [(1, frames)])
  sample = wt.sample_vehicle_can(0.5)
  assert sample["battery_wh"] == 41000 and sample["odometer_km"] == 41234 and sample["bms_mode"] == 4
  assert sample["battery_current_a"] == 14.6 and sample["hv_voltage"] == 394.5


def test_processes_run_only_with_an_on_device_config(tmp_path, monkeypatch):
  pc = pytest.importorskip("openpilot.system.manager.process_config")
  from openpilot.kovapilot import myid4
  config, active = tmp_path / "config.json", tmp_path / "live.active"
  monkeypatch.setattr(myid4, "CONFIG_PATH", config)
  monkeypatch.setattr(myid4, "LIVE_ACTIVE_PATH", active)
  monkeypatch.setattr(pc, "runtime_ready", lambda: True)
  procs = [pc.managed_processes[name] for name in myid4.PROCESS_NAMES]

  def running():
    return {p.should_run(False, None, None) for p in procs}

  assert running() == {False}
  config.write_text('{"endpoint": "https://cloud.example.com", "token": "t"}')
  assert running() == {False}                            # never uploads off the car
  config.write_text('{"endpoint": "http://127.0.0.1:8770", "token": "t"}')
  os.utime(config, (1, 2))
  assert running() == {True}

  assert not pc.myid4_live_view(False, None, None)
  active.write_text("1")
  assert pc.myid4_live_view(False, None, None) and not pc.myid4_live_view(True, None, None)


def test_a_dead_myid4_process_does_not_alert():
  selfdrived = pytest.importorskip("openpilot.selfdrive.selfdrived.selfdrived")
  from types import SimpleNamespace as NS

  from openpilot.kovapilot import myid4
  dead = [NS(name=name, running=False, shouldBeRunning=True) for name in (*myid4.PROCESS_NAMES, "plannerd")]
  fake = NS(sm={"managerState": NS(processes=dead)}, _manager_state_msg=None)
  assert selfdrived.SelfdriveD.not_running(fake) == {"plannerd"}
