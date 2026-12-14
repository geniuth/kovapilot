"""KOVA kova_bigmodelnan_1213: one NaN frame of the big model held (kovapilot/models/output_hold.py), its modeld blocks, the
next ignition and the chestnutGpuState rlog entry. janpoo 12/13 23:36:44 '1.A 2.A', 12/14 00:03:51 'B로 진행하자'.
큰 모델 NaN 한 장 참기 규칙·되돌리기(바이트까지)·진단 글(qlog)·modeld 덩이·다음 시동·services 한 칸 시험."""
import json
import logging
import math
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.kovapilot.models.output_hold import HOLD_MAX_AGE_S, REPEAT_WINDOW_S, OutputHold, StateBackup, nonfinite_summary


class Clock:
  def __init__(self, t: float = 1000.0):
    self.t = t

  def __call__(self) -> float:
    return self.t


class FakeBackup:
  """save/restore counted; the live memory counts 5 NaN before a rollback, `after` after it."""

  def __init__(self, backup_bad: int = 0, after: int = 0, restore_raises: Exception | None = None):
    self.saves = self.restores = 0
    self.bad, self.after, self.raises = backup_bad, after, restore_raises

  def save(self):
    self.saves += 1

  def restore(self):
    if self.raises is not None:
      raise self.raises
    self.restores += 1

  def backup_bad(self):
    return {"state_desire_q": 0, "state_feat_q": self.bad}

  def live_bad(self):
    return {"state_desire_q": 0, "state_feat_q": self.after if self.restores else 5}


class FakeModel:
  """A big model: 'good' gives an output; 'nan' does what ModelState.run does (kova_nonfinite, then RuntimeError); an
  exception is raised as it is."""
  output_slices = {"plan": slice(0, 4), "hidden_state": slice(4, 10)}

  def __init__(self, backup=None, chestnut=True):
    self.kova_hold_backup, self.chestnut, self.plan, self.ran = backup, chestnut, [], 0

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self.ran += 1
    what = self.plan.pop(0)
    if after_enqueue is not None:
      after_enqueue()
    if isinstance(what, BaseException):
      raise what
    if what == "nan":
      out = np.zeros(10, np.float32)
      out[[1, 6]] = np.nan
      out[7] = np.inf
      self.kova_nonfinite = out
      raise RuntimeError("model output not finite")
    return {"frame": self.ran}


def frames(hold, model, clock, seq, dt=0.05, after=None):
  """One frame of seq every dt seconds; what hold.run gave, or the exception it raised."""
  got = []
  for what in seq:
    model.plan.append(what)
    try:
      got.append(hold.run(model, {}, {}, {}, after() if after else None))
    except Exception as e:
      got.append(e)
    clock.t += dt
  return got


def parsed(line: str) -> tuple[str, dict]:
  head, kind, body = line.split(" ", 2)
  assert head == "kova_bigmodelnan"
  return kind, json.loads(body)


def setup(backup=None):
  clock, lines = Clock(), []
  backup = FakeBackup() if backup is None else backup
  return OutputHold(clock, lines.append), FakeModel(backup), clock, lines, backup


# --- the rule ------------------------------------------------------------------------------------------------------------
def test_one_nan_50ms_after_a_good_frame_is_held_not_sent_and_the_big_model_goes_on():
  hold, model, clock, lines, backup = setup()
  got = frames(hold, model, clock, ["good", "good", "good", "nan", "good"])
  assert got[3] is None  # held: modeld sends nothing for it
  assert got[4] == {"frame": 5} and model.chestnut  # the big model ran on
  assert backup.restores == 1 and backup.saves == 4  # saved after each good frame, rolled back once
  kind, d = parsed(lines[0])
  assert len(lines) == 1 and kind == "held" and d["why"] == [] and d["good_ago_ms"] == 50.0 and d["n"] == 1 and d["holds"] == 1


def test_two_nans_in_a_row_switch():
  hold, model, clock, lines, backup = setup()
  got = frames(hold, model, clock, ["good", "nan", "nan"])
  assert got[1] is None and isinstance(got[2], RuntimeError) and str(got[2]) == "model output not finite"
  kind, d = parsed(lines[1])
  assert kind == "switch" and "a_twice_in_a_row" in d["why"] and d["n"] == 2 and backup.restores == 1


def test_last_good_frame_150ms_old_switches():
  hold, model, clock, lines, backup = setup()
  got = frames(hold, model, clock, ["good", "nan"], dt=0.150)
  assert isinstance(got[1], RuntimeError) and backup.restores == 0
  kind, d = parsed(lines[0])
  assert kind == "switch" and d["why"] == ["b_last_good_too_old"] and d["good_ago_ms"] == 150.0
  assert HOLD_MAX_AGE_S == 0.100


def test_b_a_nan_30s_after_a_held_one_switches_even_not_in_a_row():
  hold, model, clock, lines, backup = setup()
  frames(hold, model, clock, ["good", "nan", "good"])
  clock.t += 30.0 - 0.15
  got = frames(hold, model, clock, ["good", "nan"])
  assert isinstance(got[1], RuntimeError)
  kind, d = parsed(lines[1])
  assert kind == "switch" and d["why"] == ["e_within_60s_of_a_held_nan"] and d["hold_ago_s"] == 30.0
  assert REPEAT_WINDOW_S == 60.0


def test_a_nan_61s_after_a_held_one_is_held_again():
  hold, model, clock, lines, backup = setup()
  frames(hold, model, clock, ["good", "nan", "good"])
  clock.t += 61.0 - 0.15
  got = frames(hold, model, clock, ["good", "nan", "good"])
  assert got[1] is None and got[2] is not None and backup.restores == 2
  kind, d = parsed(lines[1])
  assert kind == "held" and d["hold_ago_s"] == 61.0 and d["n"] == 2 and d["holds"] == 2


def test_backup_not_finite_switches():
  hold, model, clock, lines, backup = setup(FakeBackup(backup_bad=3))
  got = frames(hold, model, clock, ["good", "nan"])
  kind, d = parsed(lines[0])
  assert isinstance(got[1], RuntimeError) and kind == "switch" and d["why"] == ["c_backup_not_finite"] and backup.restores == 0
  assert d["backup_bad"] == {"state_desire_q": 0, "state_feat_q": 3}


@pytest.mark.parametrize("backup, why", [(FakeBackup(restore_raises=RuntimeError("AMD failed with -1")), "d_rollback_failed_RuntimeError"),
                                         (FakeBackup(after=2), "d_rollback_left_nan")])
def test_rollback_failure_switches(backup, why):
  hold, model, clock, lines, _ = setup(backup)
  got = frames(hold, model, clock, ["good", "nan"])
  kind, d = parsed(lines[0])
  assert isinstance(got[1], RuntimeError) and kind == "switch" and d["why"] == [why]


@pytest.mark.parametrize("err", [RuntimeError("chestnut failed with -7"), RuntimeError("AMD signal wait timed out"),
                                 TimeoutError("timed out"), ValueError("bad shape")])
def test_other_errors_switch_at_once_as_before(err):
  hold, model, clock, lines, backup = setup()
  got = frames(hold, model, clock, ["good", err])
  assert got[1] is err and lines == [] and backup.restores == 0


def test_no_backup_and_first_frame_nan_switch():
  hold, model, clock, lines, _ = setup()
  model.kova_hold_backup = None
  got = frames(hold, model, clock, ["good", "nan"])
  kind, d = parsed(lines[0])
  assert isinstance(got[1], RuntimeError) and kind == "switch" and "no_backup" in d["why"]
  hold, model, clock, lines, _ = setup()
  got = frames(hold, model, clock, ["nan"])
  kind, d = parsed(lines[0])
  assert isinstance(got[0], RuntimeError) and d["why"] == ["b_last_good_too_old"] and d["good_ago_ms"] is None


def test_the_small_model_goes_straight_through():
  hold, _, clock, lines, backup = setup()
  small = FakeModel(backup, chestnut=False)
  got = frames(hold, small, clock, ["good", RuntimeError("anything")])
  assert got[0] == {"frame": 1} and isinstance(got[1], RuntimeError) and backup.saves == 0 and lines == []


# --- the log line ----------------------------------------------------------------------------------------------------------
class FakeGpu:
  """ChestnutGpuState.send: every 3rd send reads the SMU (a new metrics dict), as the 100th does in modeld."""

  def __init__(self):
    self.sends, self.metrics = 0, {}

  def send(self):
    self.sends += 1
    if self.sends % 3 == 1:
      self.metrics = {"tempC": 71.5, "memoryTempC": 64.0, "powerDrawW": 38.25, "powerLimitW": 120, "gpuUsagePercent": 97,
                      "gpuClockMhz": 2100, "fanSpeedRpm": 0}


def test_line_has_counts_slice_names_memory_temperature_age_and_the_smu_read():
  hold, model, clock, lines, backup = setup()
  gpu = FakeGpu()
  hold.watch(gpu)
  frames(hold, model, clock, ["good", "good", "good"], after=lambda: gpu.send)  # an SMU read on the 1st (t=1000.0)
  frames(hold, model, clock, ["nan"], after=lambda: gpu.send)  # the 4th send: a read in the NaN frame itself
  kind, d = parsed(lines[0])
  assert kind == "held" and d["nan"] == 2 and d["posinf"] == 1 and d["neginf"] == 0
  assert d["first"] == [[1, "plan"], [6, "hidden_state"], [7, "hidden_state"]]
  assert d["state_bad"] == {"state_desire_q": 0, "state_feat_q": 5} and d["backup_bad"] == {"state_desire_q": 0, "state_feat_q": 0}
  assert d["smu_frame"] is True and d["smu_ok"] is True and d["gpu_age_s"] == 0.0 and d["gpu"]["tempC"] == 71.5
  assert d["gpu"]["powerDrawW"] == 38.25 and d["usb_err"] is None and d["run_ms"] >= 0 and d["saves"] == 3
  frames(hold, model, clock, ["good", "good"], after=lambda: gpu.send)  # sends 5, 6: no read
  clock.t += 61.0
  frames(hold, model, clock, ["good", "nan"], after=None)  # no send in this frame
  kind, d = parsed(lines[1])
  assert kind == "held" and d["smu_frame"] is False and d["gpu_age_s"] == 61.2  # the last read was in the NaN frame at t=1000.15


def test_line_is_an_error_level_record_for_errorlogmessage_and_the_qlog():
  from openpilot.cereal.services import SERVICE_LIST
  from openpilot.common.swaglog import cloudlog
  records = []

  class Keep(logging.Handler):
    def emit(self, record):
      records.append(record)
  handler = Keep(level=logging.ERROR)
  cloudlog.addHandler(handler)
  try:
    clock = Clock()
    hold = OutputHold(clock)  # modeld's default: cloudlog.error
    model = FakeModel(FakeBackup())
    frames(hold, model, clock, ["good", "nan"])
  finally:
    cloudlog.removeHandler(handler)
  ours = [r for r in records if str(r.msg).startswith("kova_bigmodelnan held")]
  assert len(ours) == 1 and ours[0].levelno == logging.ERROR
  # logmessaged sends level >= 40 as errorLogMessage, and the qlog keeps every errorLogMessage
  text = (Path(__file__).parents[2] / "system" / "logmessaged.py").read_text()
  assert "if level >= 40:  # logging.ERROR" in text and "errorLogMessage=record" in text
  assert SERVICE_LIST["errorLogMessage"].should_log and SERVICE_LIST["errorLogMessage"].decimation == 1


def test_nonfinite_summary_names_the_output_slices():
  values = np.arange(20, dtype=np.float32)
  values[[0, 3, 15, 19]] = [np.nan, np.inf, -np.inf, np.nan]
  s = nonfinite_summary(values, {"a": slice(0, 10), "b": slice(10, 18)})
  assert s == {"nan": 2, "posinf": 1, "neginf": 1, "first": [[0, "a"], [3, "a"], [15, "b"], [19, "?"]]}
  many = np.full(30, np.nan, np.float32)
  assert len(nonfinite_summary(many, {})["first"]) == 8


# --- the copies on this tinygrad (the CPU device) -----------------------------------------------------------------------------
def view(t):
  """modeld input_view: a tensor of its own on t's buffer (the model writes its next_* outputs through such views)."""
  from tinygrad.tensor import Tensor
  from tinygrad.uop.ops import UOp
  buf = t._buffer()
  return Tensor(UOp.from_buffer(buf.view(math.prod(t.shape) * t.dtype.itemsize, 0).ensure_allocated(), t.dtype)).reshape(t.shape)


class TinyModel:
  """ModelState's memory on the CPU device, the big model's names: queues the run writes in place through views, the host
  desire record with the rising edge of ModelState.run, one output vector checked like modeld (kova_nonfinite, raise)."""
  chestnut = True
  output_slices = {"plan": slice(0, 6), "hidden_state": slice(6, 12)}

  def __init__(self, device="CPU"):
    from tinygrad.tensor import Tensor
    self.device = device
    self.state_pairs = {n: f"next_{n}" for n in ("state_img_q", "state_desire_q", "state_feat_q")}
    shapes = {"state_img_q": ((3, 2, 4), np.uint8), "state_desire_q": ((5, 1, 8), np.float32), "state_feat_q": ((4, 1, 6), np.float32)}
    self.input_queues = {n: Tensor(np.zeros(s, dtype=d), device=device).realize() for n, (s, d) in shapes.items()}
    self.prev_desire = np.zeros(8, dtype=np.float32)

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    from tinygrad.tensor import Tensor
    desire = np.where(inputs["desire_pulse"] - self.prev_desire > .99, inputs["desire_pulse"], 0).astype(np.float32)
    self.prev_desire[:] = inputs["desire_pulse"]
    q, k = self.input_queues, float(inputs["frame"])
    img = q["state_img_q"][1:].cat(Tensor(np.full((1, 2, 4), int(k) % 251, np.uint8), device=self.device), dim=0).contiguous().realize()
    des = q["state_desire_q"][1:].cat(Tensor(desire.reshape(1, 1, 8), device=self.device), dim=0).contiguous().realize()
    row = q["state_feat_q"].mean(axis=0, keepdim=True) * 0.5 + des.sum() * 0.25 + k
    if inputs.get("nan"):
      row = row + Tensor(np.full((1, 1, 6), np.nan, np.float32), device=self.device)
    feat = q["state_feat_q"][1:].cat(row, dim=0).contiguous().realize()
    for name, new in (("state_img_q", img), ("state_desire_q", des), ("state_feat_q", feat)):
      view(q[name]).assign(new).realize()
    out = np.concatenate([feat.numpy()[-1].reshape(-1), des.numpy().sum(axis=0).reshape(-1)[:6]]).astype(np.float32)
    if not np.all(np.isfinite(out)):
      self.kova_nonfinite = out
      raise RuntimeError("model output not finite")
    return {"out": out}

  def memory(self) -> dict[str, bytes]:
    return {n: t.numpy().tobytes() for n, t in self.input_queues.items()}


def tiny_inputs(frame, lane_change=False, nan=False):
  pulse = np.zeros(8, np.float32)
  pulse[3 if lane_change else 0] = 1.0  # a desire that rises in this frame (laneChangeLeft), the rising edge as ModelState.run
  return {"frame": frame, "desire_pulse": pulse, "nan": nan}


def test_rollback_restores_memory_and_desire_record_to_the_byte_and_the_next_frame_is_as_if_the_nan_never_ran():
  clock, lines = Clock(), []
  a = TinyModel()
  a.kova_hold_backup = StateBackup(a)
  hold = OutputHold(clock, lines.append)
  for f in (1, 2, 3):
    hold.run(a, {}, {}, tiny_inputs(f))
    clock.t += 0.05
  good3, desire3 = a.memory(), a.prev_desire.copy()
  assert hold.run(a, {}, {}, tiny_inputs(4, lane_change=True, nan=True)) is None  # the NaN frame, a desire rising in it
  clock.t += 0.05
  assert a.memory() == good3 and a.prev_desire.tobytes() == desire3.tobytes()  # back to the byte
  out_a = hold.run(a, {}, {}, tiny_inputs(5, lane_change=True))["out"]
  kind, d = parsed(lines[0])
  assert kind == "held" and d["state_bad"] == {"state_desire_q": 0, "state_feat_q": 6} and d["backup_bad"]["state_feat_q"] == 0

  b = TinyModel()  # the same frames without the NaN one
  for f in (1, 2, 3):
    b.run({}, {}, tiny_inputs(f))
  out_b = b.run({}, {}, tiny_inputs(5, lane_change=True))["out"]
  assert out_a.tobytes() == out_b.tobytes() and a.memory() == b.memory()
  assert out_b[6 + 3] > 0  # the desire that rose in the held frame still reaches the model (its pulse comes one frame later)

  c = TinyModel()  # left out without the rollback: the next frame is broken too
  for f in (1, 2, 3):
    c.run({}, {}, tiny_inputs(f))
  with pytest.raises(RuntimeError):
    c.run({}, {}, tiny_inputs(4, lane_change=True, nan=True))
  with pytest.raises(RuntimeError, match="not finite"):
    c.run({}, {}, tiny_inputs(5, lane_change=True))


def test_backup_counts_see_nan_and_inf_in_the_memory_and_in_the_backup():
  m = TinyModel()
  b = StateBackup(m)
  assert b.names == ("state_img_q", "state_desire_q", "state_feat_q") and b.float_names == ("state_desire_q", "state_feat_q")
  assert b.nbytes == 3 * 2 * 4 + 5 * 8 * 4 + 4 * 6 * 4
  bad = np.zeros((4, 1, 6), np.float32)
  bad[0, 0, 1], bad[2, 0, 3] = np.nan, np.inf
  from tinygrad.tensor import Tensor
  view(m.input_queues["state_feat_q"]).assign(Tensor(bad)).realize()
  assert b.live_bad() == {"state_desire_q": 0, "state_feat_q": 2} and b.backup_bad() == {"state_desire_q": 0, "state_feat_q": 0}
  b.save()
  assert b.backup_bad() == {"state_desire_q": 0, "state_feat_q": 2}


def test_save_and_restore_only_queue_work_on_an_hcq_device_and_wait_for_nothing(monkeypatch):
  """The NULL device runs the same HCQ path as the eGPU (AMD) without hardware: a save/restore is one queued batch, with no
  device synchronize and no copy back to the host. 기다림 0·호스트로 끌어옴 0(HCQ 길, NULL 장치)."""
  from tinygrad.device import Device
  m = TinyModel(device="NULL")
  b = StateBackup(m)
  dev, calls = Device["NULL"], {"sync": 0, "copyout": 0}
  real_sync = dev.synchronize

  def sync(*a, **k):
    calls["sync"] += 1
    return real_sync(*a, **k)

  def copyout(*a, **k):
    calls["copyout"] += 1
  monkeypatch.setattr(dev, "synchronize", sync)
  monkeypatch.setattr(type(dev.allocator), "_copyout", copyout)
  for _ in range(5):
    b.save()
  b.restore()
  assert calls == {"sync": 0, "copyout": 0}
  assert len(b._save._linear.src) == 1 and len(b._restore._linear.src) == 1  # one batch for the three buffers
  assert len(b._save._linear.src[0].without_after.arg.aux.kernels) == 3


def test_build_never_raises():
  assert StateBackup.build(SimpleNamespace(chestnut=True)) is None


# --- chestnutGpuState in the rlog -------------------------------------------------------------------------------------------------
BASE_8D39107D7 = {  # openpilot/cereal/services.py at 8d39107d7: (should_log, frequency, decimation, queue_size)
  'gyroscope': (True, 104.0, 104, 256000), 'accelerometer': (True, 104.0, 104, 256000),
  'temperatureSensor': (True, 2.0, 200, 256000), 'deviceState': (True, 2.0, 1, 256000),
  'chestnutState': (True, 10.0, 1, 256000), 'chestnutGpuState': (False, 10.0, None, 256000),
  'touch': (True, 20.0, 1, 256000), 'can': (True, 100.0, 2053, 10485760),
  'controlsState': (True, 100.0, 10, 2097152), 'selfdriveState': (True, 100.0, 10, 256000),
  'pandaStates': (True, 10.0, 1, 256000), 'peripheralState': (True, 2.0, 1, 256000),
  'radarState': (True, 20.0, 5, 256000), 'narrowRoadEncodeIdx': (False, 20.0, 1, 256000),
  'radarTracks': (True, 20.0, None, 256000), 'sendcan': (True, 100.0, 139, 2097152),
  'logMessage': (True, 0.0, None, 10485760), 'errorLogMessage': (True, 0.0, 1, 10485760),
  'extrinsicsCalibration': (True, 4.0, 4, 256000), 'lateralTorqueParameters': (True, 4.0, 1, 256000),
  'lateralDelay': (True, 4.0, 1, 256000), 'operatingSystemLog': (True, 0.0, None, 256000),
  'carState': (True, 100.0, 10, 256000), 'carControl': (True, 100.0, 10, 256000),
  'carOutput': (True, 100.0, 10, 256000), 'longitudinalPlan': (True, 20.0, 10, 256000),
  'lateralManeuverPlan': (True, 20.0, None, 256000), 'driverAssistance': (True, 20.0, 20, 256000),
  'procLog': (True, 0.5, 15, 10485760), 'gpsLocationExternal': (True, 10.0, 10, 256000),
  'gpsLocation': (True, 1.0, 1, 256000), 'navInstruction': (True, 1.0, 10, 256000),
  'navRoute': (True, 0.0, None, 256000), 'kovaCameraEvents': (True, 0.0, None, 256000),
  'kovaNavigation': (True, 5.0, None, 256000), 'kovaLaneLine': (True, 2.5, None, 256000),
  'kovaRoadLimitSync': (True, 100.0, None, 256000), 'ubloxGnss': (True, 10.0, None, 256000),
  'qcomGnss': (True, 2.0, None, 256000), 'clocks': (True, 0.1, 1, 256000), 'ubloxRaw': (True, 20.0, None, 256000),
  'deviceMotion': (True, 20.0, 4, 256000), 'vehicleParameters': (True, 20.0, 5, 256000),
  'cameraOdometry': (True, 20.0, 10, 256000), 'thumbnail': (True, 0.016666666666666666, 1, 256000),
  'onroadEvents': (True, 1.0, 1, 256000), 'carParams': (True, 0.02, 1, 256000),
  'narrowRoadCameraState': (True, 20.0, 20, 256000), 'cabinCameraState': (True, 20.0, 20, 256000),
  'cabinEncodeIdx': (False, 20.0, 1, 256000), 'driverStateV2': (True, 20.0, 10, 256000),
  'driverMonitoringState': (True, 20.0, 10, 256000), 'wideRoadEncodeIdx': (False, 20.0, 1, 256000),
  'wideRoadCameraState': (True, 20.0, 20, 256000), 'drivingModelData': (True, 20.0, 10, 256000),
  'modelV2': (True, 20.0, None, 10485760), 'managerState': (True, 2.0, 1, 256000),
  'qNarrowRoadEncodeIdx': (False, 20.0, None, 256000), 'userBookmark': (True, 0.0, 1, 256000),
  'soundPressure': (True, 10.0, 10, 256000), 'rawAudioData': (False, 20.0, None, 256000),
  'bookmarkButton': (True, 0.0, 1, 256000), 'narrowRoadEncodeData': (False, 20.0, None, 10485760),
  'cabinEncodeData': (False, 20.0, None, 10485760), 'wideRoadEncodeData': (False, 20.0, None, 10485760),
  'qNarrowRoadEncodeData': (False, 20.0, None, 10485760), 'uiDebug': (True, 0.0, 1, 256000),
  'testJoystick': (True, 0.0, None, 256000), 'alertDebug': (True, 20.0, 5, 256000),
  'livestreamWideRoadEncodeIdx': (False, 20.0, None, 256000),
  'livestreamNarrowRoadEncodeIdx': (False, 20.0, None, 256000),
  'livestreamCabinEncodeIdx': (False, 20.0, None, 256000),
  'livestreamWideRoadEncodeData': (False, 20.0, None, 2097152),
  'livestreamNarrowRoadEncodeData': (False, 20.0, None, 2097152),
  'livestreamCabinEncodeData': (False, 20.0, None, 2097152), 'customReservedRawData0': (True, 0.0, None, 256000),
}


def test_chestnut_gpu_state_is_logged_in_the_rlog_only_at_10hz_and_nothing_else_changed():
  import openpilot.cereal.services as services
  now = {k: (v.should_log, v.frequency, v.decimation, int(v.queue_size)) for k, v in services.SERVICE_LIST.items()}
  assert now["chestnutGpuState"] == (True, 10.0, None, 256000)  # logged, the same 10 Hz, no qlog decimation = rlog only
  assert set(BASE_8D39107D7) <= set(now)  # none gone
  assert {k: v for k, v in now.items() if k in BASE_8D39107D7 and k != "chestnutGpuState"} == \
    {k: v for k, v in BASE_8D39107D7.items() if k != "chestnutGpuState"}
  # what loggerd is built with (services.h): logged, frequency 10, decimation -1 (not in the qlog)
  assert '{ "chestnutGpuState", {"chestnutGpuState", true, 10.000000, -1, 256000}},' in services.build_header()


def test_chestnut_gpu_state_message_fields_and_size():
  from openpilot.cereal import messaging
  msg = messaging.new_message("chestnutGpuState")
  s = msg.chestnutGpuState
  for k, v in {"tempC": 71.5, "memoryTempC": 64.0, "powerDrawW": 38.25, "powerLimitW": 120.0, "gpuUsagePercent": 97,
               "gpuClockMhz": 2100, "fanSpeedRpm": 1500}.items():
    setattr(s, k, v)
  assert set(s.to_dict()) >= {"tempC", "memoryTempC", "powerDrawW", "powerLimitW", "gpuUsagePercent", "gpuClockMhz", "fanSpeedRpm"}
  assert len(msg.to_bytes()) <= 128  # one message; 10 Hz x 3600 s = 36,000 a hour (before the rlog compression)


# --- modeld.py itself, the camera, the models and the messaging replaced ----------------------------------------------------------
class _Stop(BaseException):
  pass


class Box:
  """Any message: attributes made on reading, 0.0 when indexed or turned into a float."""

  def __getattr__(self, name):
    value = Box()
    object.__setattr__(self, name, value)
    return value

  def __getitem__(self, key):
    return 0.0

  def __float__(self):
    return 0.0


class Anything:
  """A received message: every field 0."""

  def __getattr__(self, name):
    return 0


def _main(monkeypatch, tmp_path, plan, start=None, small_frames=2, big_loads=True):
  """modeld.main with a fake big model running plan ('good' / 'nan'), then the fake small model for small_frames frames.
  Returns the params values and what was sent: (service, modelV2.big)."""
  import openpilot.selfdrive.modeld.modeld as modeld
  from openpilot.kovapilot.tests.test_vehicle_info import FakeParams, _model_files
  from openpilot.kovapilot.vehicle.model_provenance import ModelProvenance
  local, big = _model_files(tmp_path)
  params = FakeParams(start)
  sent, ran, backups = [], [], []

  class RecordingParams:
    def __init__(self, *a, **k):
      pass

    def __getattr__(self, name):
      return getattr(params, name)

  class Vipc:
    frames = 0

    def __init__(self, *a, **k):
      self.width, self.height, self.buffer_len = 1928, 1208, 1
      self.frame_id, self.timestamp_sof, self.timestamp_eof = 0, 0, 0

    @staticmethod
    def available_streams(*a, **k):
      return {modeld.VisionStreamType.VISION_STREAM_NARROW_ROAD}

    def connect(self, *a):
      return True

    def recv(self):
      Vipc.frames += 1
      self.frame_id, self.timestamp_sof, self.timestamp_eof = Vipc.frames, Vipc.frames * 10 ** 9, Vipc.frames * 10 ** 9
      return SimpleNamespace(data=b"")

  class Model:
    def __init__(self, w, h, is_big):
      if is_big and not big_loads:
        raise RuntimeError("no chestnut")
      self.chestnut, self.vision_input_names, self.output_slices = is_big, ("img", "big_img"), {"plan": slice(0, 2)}

    def warmup(self):
      pass

    def run(self, bufs, transforms, inputs, after_enqueue=None):
      if self.chestnut and not plan:
        raise _Stop
      if not self.chestnut and sum(1 for r in ran if r[0] == "small") >= small_frames:
        raise _Stop
      what = plan.pop(0) if self.chestnut else "good"
      ran.append(("big" if self.chestnut else "small", what))
      if what == "nan":
        self.kova_nonfinite = np.array([np.nan, 1.0], np.float32)
        raise RuntimeError("model output not finite")
      return {"frame": len(ran)}

  class Backups:
    @staticmethod
    def build(m):
      backups.append(FakeBackup())
      return backups[-1]

  class Sub:
    def __init__(self, *a, **k):
      self.updated = {"extrinsicsCalibration": False}
      self.seen = {}

    def update(self, *a):
      pass

    def __getitem__(self, key):
      return Anything()

  class PM:
    def __init__(self, *a, **k):
      pass

    def send(self, name, msg):
      sent.append((name, getattr(msg.modelV2, "big", None) if name == "modelV2" else None))

  def fill(msg, *a, **k):
    pass

  class Helper(SimpleNamespace):
    def __getattr__(self, name):
      return lambda *a, **k: None if name in ("return_curvature", "settle_curvature") else 0.0

  paths = {True: big, False: local}
  monkeypatch.setattr(modeld, "Params", RecordingParams)
  monkeypatch.setattr(modeld, "VisionIpcClient", Vipc)
  monkeypatch.setattr(modeld, "ModelState", Model)
  monkeypatch.setattr(modeld, "StateBackup", Backups)
  monkeypatch.setattr(modeld, "PubMaster", PM)
  monkeypatch.setattr(modeld, "SubMaster", Sub)
  monkeypatch.setattr(modeld.messaging, "new_message", lambda *a, **k: Box())
  monkeypatch.setattr(modeld, "ChestnutGpuState", lambda *a, **k: None)
  monkeypatch.setattr(modeld, "config_realtime_process", lambda *a, **k: None)
  monkeypatch.setattr(modeld, "chestnut_compiled", lambda: True)
  monkeypatch.setattr(modeld, "chestnut_present", lambda: True)
  monkeypatch.setattr(modeld, "cable_connected", lambda: False)
  monkeypatch.setattr(modeld, "usb_host_connected", lambda: False)
  monkeypatch.setattr(modeld, "wait_for_chestnut", lambda *a, **k: None)
  monkeypatch.setattr(modeld, "modeld_pkl_path", lambda is_big: paths[is_big])
  monkeypatch.setattr(modeld, "get_action_from_model", lambda *a, **k: SimpleNamespace(desiredCurvature=0.0, desiredAcceleration=0.0,
                                                                                      shouldStop=False))
  for name in ("fill_model_msg", "fill_driving_model_data", "fill_pose_msg"):
    monkeypatch.setattr(modeld, name, fill)
  monkeypatch.setattr(modeld, "lane_change_available", lambda *a, **k: False)
  monkeypatch.setattr(modeld, "lane_centering_model_key", lambda *a, **k: "key")
  for name in ("DesireHelper", "AutoLaneChange", "NavBlinker"):
    monkeypatch.setattr(modeld, name, lambda *a, **k: Helper(desire=0, lane_change_state=0, lane_change_direction=0,
                                                              one_touch_hold=None))
  monkeypatch.setattr(modeld, "LaneCentering", lambda *a, **k: Helper(model_key="key"))
  monkeypatch.setattr("openpilot.kovapilot.vehicle.model_provenance.ModelProvenance._hash_in_thread", ModelProvenance._hash_now)
  monkeypatch.setitem(sys.modules, "tinygrad.runtime.ops_amd", types.SimpleNamespace(AMDDevice=SimpleNamespace()))
  with pytest.raises(_Stop):
    modeld.main(demo=True)
  return params.values, sent, ran, backups


def test_modeld_holds_one_nan_frame_sends_nothing_for_it_and_keeps_the_big_model(monkeypatch, tmp_path):
  values, sent, ran, backups = _main(monkeypatch, tmp_path, ["good", "good", "good", "nan", "good", "good"])
  models = [s for s in sent if s[0] == "modelV2"]
  assert len(models) == 5 and all(big is True for _, big in models)  # 6 frames, the NaN one not sent, all from the big model
  assert [n for n, _ in sent].count("drivingModelData") == 5 and [n for n, _ in sent].count("cameraOdometry") == 5
  assert values.get("ChestnutActive") is True and values["KovaModelProvenance"]["running"] == "big"
  assert values["KovaModelProvenance"]["big"]["state"] != "failed"
  assert backups[0].restores == 1 and backups[0].saves == 5 and not any(r[0] == "small" for r in ran)


def test_modeld_two_nans_in_a_row_switch_to_the_small_model_as_before(monkeypatch, tmp_path):
  values, sent, ran, _ = _main(monkeypatch, tmp_path, ["good", "good", "nan", "nan", "good"])
  models = [big for n, big in sent if n == "modelV2"]
  assert models == [True, True, False, False]  # the two NaN frames not sent, then the small model
  assert values.get("ChestnutActive") is False
  record = values["KovaModelProvenance"]
  assert record["running"] == "local" and record["big"]["state"] == "failed"


@pytest.mark.parametrize("retry", [True, None])
def test_next_ignition_loads_the_big_model_again_after_a_switch(monkeypatch, tmp_path, retry):
  start = {"ChestnutActive": False, "KovaModelProvenance": {"running": "local", "big": {"state": "failed"}}}
  if retry:
    start["ChestnutRetry"] = True
  values, sent, ran, backups = _main(monkeypatch, tmp_path, ["good"], start=start)
  assert values.get("ChestnutActive") is True and values["KovaModelProvenance"]["running"] == "big"
  assert [big for n, big in sent if n == "modelV2"] == [True] and len(backups) == 1
