"""KOVA kova_teslaacfix_1212 (janpoo 12/12 16:00:41 'A' 1581204129076875398 = the A of 15:54:24 1581202545001365606, 16:10:21
1581206561693372478): the Tesla Model Y HW4.5 automatic cruise through the real card start. selfdrive/car/card.py Car with the CarInterface
given runs its own start on it after the controller exists: CP.alternativeExperience = 0, then apply_stock_auto_cruise from the saved
engagement.auto_cruise, then the CarParams param for pandad (selfdrive/pandad/panda_safety.cc reads it after ControlsReady). The
opendbc 1211 harness then drives that CarInterface (its first update is card's first CarInterface update).
- the setting on: the controller is made at the first update, the first accelerator press in TACC standby sends one PRESS_FRAME on bus 1
  within 0.4 s, and panda set from the CarParams card wrote lets it through; stock TACC and openpilot longitudinal alike
- the setting off: no flag in the CarParams, no controller, no press
KOVA kova_teslaacfix_1212: 진짜 card 시작 길(CarInterface 를 준 card.Car — 컨트롤러가 있은 뒤 비트 0 → 저장된 설정으로 apply_stock_auto_cruise →
pandad 용 CarParams)로 테슬라 HW4.5 자동 크루즈 — 설정 켬: 첫 갱신에 컨트롤러가 생기고 TACC 대기에서 악셀 첫 밟음에 0.4 s 안 누름 한 장(버스 1),
card 가 쓴 CarParams 로 건 판다 통과 · 설정 끔: CarParams 비트 0·컨트롤러 0·누름 0. 순정 TACC·콤마 종방향 둘 다."""
import gc
from types import SimpleNamespace

import pytest

from opendbc.car.structs import CarParams, car
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.stock_auto_cruise import PRESS_FRAME, SWC_ADDR, TeslaAutoCruise
from opendbc.car.tesla.tests import test_tesla_hw45_lateral_1210 as lateral_1210
from opendbc.car.tesla.tests.test_gen2_layout import gen2_fingerprint, get_params
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import Car, presses
from opendbc.car.tesla.values import CANBUS, CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
import openpilot.system.manager.manager as manager
from openpilot.kovapilot.config import kova_params_cache
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY, KOVA_PARAMS_KEY
from openpilot.selfdrive.car import card

AUTO = ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE


@pytest.fixture
def device(monkeypatch):
  """A comma of its own (Params prefix), card without sockets, and the manager start (test_tesla_dashcam_hold_1211.device)."""
  monkeypatch.setattr(manager, "save_bootlog", lambda: None)
  monkeypatch.setenv("PREPAREONLY", "1")
  monkeypatch.setattr(messaging, "sub_sock", lambda *args, **kwargs: None)
  monkeypatch.setattr(messaging, "SubMaster", lambda *args, **kwargs: SimpleNamespace())
  monkeypatch.setattr(messaging, "PubMaster", lambda *args, **kwargs: SimpleNamespace(sock={"sendcan": None}))
  monkeypatch.setattr(card, "publish_applied_cruise_sync", lambda enabled: None)
  with OpenpilotPrefix():
    manager.main()
    yield Params()
  kova_params_cache._shared = None
  gc.collect()


def card_start(monkeypatch, params, auto_cruise: bool, alpha_long: bool):
  """the saved setting, the CarInterface with its controller (no flag yet, as get_car returns it), card's start on it, then the 1211
  harness on that CarInterface"""
  params.put(KOVA_PARAMS_KEY, {"schemaVersion": 1, "revision": 0, "values": {AUTO_CRUISE_KEY: int(auto_cruise)}}, block=True)
  kova_params_cache._shared = None
  CI = CarInterface(get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint(), alpha_long))
  assert CI.CP.alternativeExperience == 0 and CI.CC.auto_cruise is None
  started = card.Car(CI=CI, RI=None)
  assert started.CI is CI and started.CP is CI.CP and CI.CC.CP is CI.CP and not started.CP.passive
  with car.CarParams.from_bytes(params.get("CarParams")) as written:  # what pandad sets panda safety from
    pandad = (int(written.alternativeExperience), str(written.safetyConfigs[0].safetyModel), int(written.safetyConfigs[0].safetyParam))
  monkeypatch.setattr(lateral_1210, "CarInterface", lambda CP: CI)
  return started, Car(started.CP), pandad


@pytest.mark.parametrize("alpha_long", [False, True])
def test_setting_on_the_first_press(device, monkeypatch, alpha_long):
  started, harness, pandad = card_start(monkeypatch, device, True, alpha_long)
  assert started.CP.alternativeExperience & AUTO and pandad[0] & AUTO
  assert pandad[1:] == ("tesla", int(started.CP.safetyConfigs[0].safetyParam))
  assert isinstance(started.CI.CC.auto_cruise, TeslaAutoCruise)  # made at the first update (the harness's)
  safety = libsafety_py.libsafety
  assert safety.set_safety_hooks(CarParams.SafetyModel.tesla, pandad[2]) == 0
  safety.init_tests()
  safety.set_alternative_experience(pandad[0])
  orig_update = harness.CI.update

  def update(can_packets, orig_update=orig_update):
    for t, frames in can_packets:
      safety.set_timer((t // 1000) % (1 << 32))
      for addr, dat, bus in frames:
        safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
    return orig_update(can_packets)
  harness.CI.update = update
  results: list[bool] = []
  orig_apply = harness.CI.apply

  def apply(cc, t, orig_apply=orig_apply):
    # each press to panda in the update it is sent (the panda time of that update)
    actuators, sends = orig_apply(cc, t)
    results.extend(bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))) for addr, dat, bus in sends if addr == SWC_ADDR)
    return actuators, sends
  harness.CI.apply = apply
  harness.run(1.5)  # standby, menu off, 40 km/h, no accelerator
  # KOVA kova_teslaliftfix_1214 (janpoo 12/14 21:38:52 '2. A'): none while held, the press at the release (it was the press) / 밟는 동안 0, 뗄 때
  assert presses(harness.run(0.5, gas=True)) == 0
  rows = harness.run(0.5)
  assert presses(rows) == 1
  first = next(i for i, (_, ours) in enumerate(rows) if ours)
  assert first <= 40  # within 0.4 s
  assert [(bytes(s[1]), s[2]) for s in rows[first][1]] == [(PRESS_FRAME, CANBUS.vehicle)]
  assert results == [True]  # panda let it through
  assert presses(harness.run(2.0)) == 0  # released: once


@pytest.mark.parametrize("alpha_long", [False, True])
def test_setting_off_no_press(device, monkeypatch, alpha_long):
  started, harness, pandad = card_start(monkeypatch, device, False, alpha_long)
  assert not started.CP.alternativeExperience & AUTO and not pandad[0] & AUTO
  harness.run(1.5)
  assert presses(harness.run(0.5, gas=True)) == 0
  assert started.CI.CC.auto_cruise is None
