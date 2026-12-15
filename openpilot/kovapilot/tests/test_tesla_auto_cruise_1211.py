"""KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A', 22:02:10, plan 22:05:50): the Tesla Model Y HW4.5 automatic
cruise step 1 and the wheel cancel on the openpilot side.
- the setting: autoCruiseCapable (setting_conditions.auto_cruise_capable) and the panda flag (card apply_stock_auto_cruise) on the HW4.5
  with stock TACC and with openpilot longitudinal (3 A); the openpilot automatic engagement and the pedal resume stay off there (its
  pcmCruise stays True: the two paths never run together); other Teslas, the dashcam-only HW4.5 and Hyundai/Kia as before (the
  Hyundai/Kia answers of these functions are pinned to the 6829cb846 table).
- card: the Tesla car controller gets the openpilot entry block (onroadEvents noEntry, softDisable, immediateDisable); a controller
  without it is not touched.
- always-on lateral (bridges/always_lateral_runtime.py): the wheel cancel (carState.kovaWheelCancel) ends the steering with TACC, with
  no alert of its own while openpilot was engaged (the TACC end is the normal disengage), as the driver off ('Always-on Steering Off')
  while steering alone; the brake still keeps it; also during the steering pause; a new TACC engagement arms it again; other cars ignore it.
KOVA kova_teslaautocruiseimpl_1211: 테슬라 HW4.5 자동 크루즈 1단계·휠로 끔 콤마 쪽 시험 — 설정 조건·판다 비트(순정 TACC·콤마 종방향)·
콤마 자동 켜기·페달 재개 꺼짐 그대로·다른 테슬라·현대 표 6829cb846 과 같음 / card 진입 막힘 / 항시 조향: 휠로 끔 = 같이 끔(켜진 콤마면 글 0)·
브레이크 = 유지·쉼 중도·다시 켜면 무장·다른 차 무시."""
import hashlib
import json
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, gen2_fingerprint, get_params
from opendbc.car.tesla.values import CAR, CANBUS
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import log
from openpilot.kovapilot.config.setting_conditions import auto_cruise_capable, openpilot_auto_engage_capable
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, kova_flags_kw
from openpilot.kovapilot.tests.test_tesla_always_lateral_1210 import OFF, ON, Drive, _hyundai_cp
from openpilot.kovapilot.vehicle.pedal_resume import pedal_resume_supported
from openpilot.kovapilot.vehicle.stock_auto_cruise import apply_stock_auto_cruise, stock_auto_cruise_available, stock_auto_cruise_flag
from openpilot.selfdrive.car import card

EventName = log.OnroadEvent.EventName
AUTO = ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
# sha256 of hyundai_table() on 6829cb846 (opendbc 1e280cfd), computed there before this change (s/hy_pin.py)
HYUNDAI_TABLE_SHA256 = "aa1daee3f345227a713070ea94147789e5e5fa53524f229c9bfedbb6c5316f6c"  # 192 rows


def hw45(alpha_long=False):
  return get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint(), alpha_long)


# ------------------------------------------------------------------ the setting and the panda flag
@pytest.mark.parametrize("alpha_long", [False, True])
def test_hw45_takes_the_automatic_cruise(alpha_long):
  CP = hw45(alpha_long)
  assert CP.pcmCruise and CP.openpilotLongitudinalControl == alpha_long
  assert stock_auto_cruise_available(CP)
  assert auto_cruise_capable(CP)
  # the openpilot automatic engagement and the pedal resume stay off: only the wheel press path
  assert not openpilot_auto_engage_capable(CP)
  assert not pedal_resume_supported(CP)
  assert not stock_auto_cruise_flag(CP)
  assert apply_stock_auto_cruise(CP, True)
  assert CP.alternativeExperience & AUTO
  assert stock_auto_cruise_flag(CP)
  assert CarInterface(CP).CC.auto_cruise is not None
  assert not apply_stock_auto_cruise(CP, False)
  assert not CP.alternativeExperience & AUTO
  assert CarInterface(CP).CC.auto_cruise is None


def test_other_teslas_do_not():
  no_vehicle_bus = gen2_fingerprint()
  del no_vehicle_bus[CANBUS.vehicle][0x3F5]
  for CP in (get_params(CAR.TESLA_MODEL_Y_HW45, no_vehicle_bus), get_params(CAR.TESLA_MODEL_Y, gen1_fingerprint()),
             get_params(CAR.TESLA_MODEL_3, gen1_fingerprint())):
    assert not stock_auto_cruise_available(CP)
    assert not auto_cruise_capable(CP)
    assert not apply_stock_auto_cruise(CP, True)
    assert not CP.alternativeExperience & AUTO
  CP = hw45()
  CP.passive = True
  assert not stock_auto_cruise_available(CP)


def hyundai_table():
  """the answers of the kovapilot automatic cruise functions for Hyundai/Kia CarParams (a grid)"""
  rows = []
  flag_sets = {"angle": int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | KOVA_OLD_CANFD_ANGLE_STEERING),
               "canfd": int(HyundaiFlags.CANFD), "camera_scc": int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC), "can": 0}
  for name, flags in flag_sets.items():
    for model in ("hyundaiCanfd", "hyundai", "hyundaiLegacy"):
      for pcm in (False, True):
        for oplong in (False, True):
          for passive in (False, True):
            for alt in (0, AUTO):
              CP = car.CarParams.new_message(brand="hyundai", **kova_flags_kw(flags), pcmCruise=pcm, openpilotLongitudinalControl=oplong,
                                             passive=passive, alternativeExperience=alt, steerControlType="angle",
                                             safetyConfigs=[{"safetyModel": model, "safetyParam": 1}])
              row = [name, model, pcm, oplong, passive, alt, stock_auto_cruise_available(CP), stock_auto_cruise_flag(CP),
                     auto_cruise_capable(CP), openpilot_auto_engage_capable(CP)]
              builder = CP
              row += [apply_stock_auto_cruise(builder, True), int(builder.alternativeExperience),
                      apply_stock_auto_cruise(builder, False), int(builder.alternativeExperience)]
              rows.append(row)
  return rows


def hyundai_table_sha256():
  return hashlib.sha256(json.dumps(hyundai_table()).encode()).hexdigest()


def test_hyundai_as_6829cb846():
  assert hyundai_table_sha256() == HYUNDAI_TABLE_SHA256


# ------------------------------------------------------------------ card: the entry block
def _event(**kw):
  return log.OnroadEvent.new_message(name=EventName.belowEngageSpeed, **kw)


@pytest.mark.parametrize("kw,blocked", [({}, False), ({"noEntry": True}, True), ({"softDisable": True}, True),
                                        ({"immediateDisable": True}, True), ({"warning": True}, False), ({"permanent": True}, False)])
def test_card_entry_block(kw, blocked):
  c = card.Car.__new__(card.Car)
  c.CI = SimpleNamespace(CC=SimpleNamespace(auto_cruise_entry_blocked=not blocked))
  c.sm = {"onroadEvents": [_event(**kw)]}
  c._update_auto_cruise_entry()
  assert c.CI.CC.auto_cruise_entry_blocked == blocked
  c.sm = {"onroadEvents": []}
  c._update_auto_cruise_entry()
  assert not c.CI.CC.auto_cruise_entry_blocked


def test_card_leaves_other_controllers():
  c = card.Car.__new__(card.Car)
  c.CI = SimpleNamespace(CC=SimpleNamespace())
  c.sm = {"onroadEvents": [_event(noEntry=True)]}
  c._update_auto_cruise_entry()
  assert not hasattr(c.CI.CC, "auto_cruise_entry_blocked")
  c.CI = SimpleNamespace()
  c._update_auto_cruise_entry()


# ------------------------------------------------------------------ always-on lateral: the wheel cancel
def _wheel_cancel(d, *event_names):
  """the update the wheel ends TACC: openpilot disengages in the same step (pcmDisable)"""
  d.cs.kovaWheelCancel = True
  d.enabled = False
  added = d.step(EventName.pcmDisable, *event_names)
  d.cs.kovaWheelCancel = False
  return added


def test_wheel_cancel_ends_the_steering_with_tacc_without_its_own_alert():
  d = Drive()
  d.tacc_on()
  assert d.rt.engaged
  assert _wheel_cancel(d) == []
  assert not d.rt.engaged and not d.steering
  assert d.step(n=300) == []
  assert not d.rt.engaged
  # TACC on again: both on, the brake keeps the steering as before
  assert d.tacc_on() == []
  assert d.rt.engaged
  assert d.brake_ends_tacc() == ON
  assert d.steering


def test_brake_still_keeps_the_steering():
  d = Drive()
  d.tacc_on()
  assert d.brake_ends_tacc() == ON
  assert d.release_brake() == []
  assert d.step(n=100) == []
  assert d.steering


def test_wheel_cancel_during_the_steering_pause():
  d = Drive()
  d.tacc_on()
  d.cs.kovaSteerPause = True
  assert d.step(n=50) == []
  assert _wheel_cancel(d) == []
  assert not d.rt.engaged
  d.cs.kovaSteerPause = False
  assert d.step(n=100) == []
  assert not d.rt.engaged


def test_wheel_cancel_of_the_steering_alone_is_the_driver_off():
  d = Drive()
  d.tacc_on()
  d.brake_ends_tacc()
  d.release_brake()
  assert d.steering
  d.cs.kovaWheelCancel = True
  assert d.step() == OFF
  d.cs.kovaWheelCancel = False
  assert not d.rt.engaged


def test_no_wheel_cancel_is_as_before():
  d = Drive()
  d.tacc_on()
  d.enabled = False
  assert d.step(EventName.pcmDisable) == ON  # the stalk or anything else ending TACC
  assert d.steering


def test_other_cars_ignore_it():
  d = Drive(_hyundai_cp())
  d.tacc_on()
  assert d.rt.engaged
  d.cs.kovaWheelCancel = True
  d.enabled = False
  assert d.step(EventName.pcmDisable) == ON
  assert d.rt.engaged
