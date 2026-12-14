"""KOVA kova_bigmodelnan_1213: one NaN frame of the big (eGPU) model is held instead of a switch to the small model.

janpoo 12/13 23:36:44 '1.A 2.A' (hold one NaN frame, the carrot way; the eGPU temperature/power in the rlog) and 12/14 00:03:51
'B로 진행하자' (B: a NaN within 60 s after a held one switches, in a row or not).

The model writes its memory (the state_pairs inputs: image, desire and feature queues) in place, so a frame only left out would
carry its broken memory into the next one. After every good big-model frame StateBackup copies that memory into buffers of its
own on the same device - queued after the frame, waiting for nothing, nothing moved to the host - and keeps the host desire
record (prev_desire). A frame whose outputs are not finite is held (not sent; memory and desire record back to the last good
frame; ChestnutActive, the provenance and the alerts untouched; the big model goes on) only when
  (a) the frame before was good (a second NaN in a row switches)
  (b) the last good frame is at most HOLD_MAX_AGE_S old
  (c) the backup is all finite
  (d) the rollback raised nothing and left the memory finite
  (e) no NaN frame was held in this modeld (this ignition) less than REPEAT_WINDOW_S before
Anything else, and every other error (the USB error word, timeouts, exceptions), raises as before: modeld switches to the small
model ('big model failed, fall back to small'). Each held or switched NaN frame leaves one cloudlog.error line (logmessaged
sends level >= ERROR as errorLogMessage, which the qlog keeps).

큰 모델 NaN 한 장 참기: 정상 장마다 기억칸을 같은 장치(eGPU) 안 여분 버퍼에 복사(기다림 0)·desire 기록도 저장. NaN 장은
ⓐ 앞 장 정상 ⓑ 직전 정상 100 ms 안 ⓒ 저장본 유한 ⓓ 되돌리기 성공 ⓔ 앞서 참은 NaN 뒤 60초 지남 이 다 맞으면 안 보내고
되돌린 뒤 큰 모델 계속, 아니면(다른 오류도) 지금처럼 작은 모델. 참을 때·바꿀 때 qlog 한 줄(cloudlog.error).
"""
import json
import math
import time
from collections.abc import Callable

import numpy as np

from openpilot.common.swaglog import cloudlog

HOLD_MAX_AGE_S = 0.100  # (b) the last good frame at most this old / 직전 정상 100 ms 안
REPEAT_WINDOW_S = 60.0  # (e) janpoo 12/14 00:03:51 B: a NaN this soon after a held one switches / 앞서 참은 NaN 뒤 60초
FIRST_BAD = 8  # bad output places named in the line / 처음 깨진 자리 8개


def nonfinite_summary(values: np.ndarray, output_slices: dict[str, slice] | None) -> dict:
  """NaN/+inf/-inf counts of a model output and its first FIRST_BAD bad places with the output slice each falls in."""
  flat = np.asarray(values).reshape(-1)
  first = np.flatnonzero(~np.isfinite(flat))[:FIRST_BAD].tolist()

  def slice_of(i: int) -> str:
    for name, s in (output_slices or {}).items():
      if (s.start or 0) <= i < (s.stop if s.stop is not None else flat.size):
        return name
    return "?"
  return {"nan": int(np.count_nonzero(np.isnan(flat))), "posinf": int(np.count_nonzero(np.isposinf(flat))),
          "neginf": int(np.count_nonzero(np.isneginf(flat))), "first": [[i, slice_of(i)] for i in first]}


def _view(t):
  """A tensor of its own on t's buffer: assigning to it writes that buffer and leaves the model's tensor object untouched
  (the same view modeld makes for its next_* outputs)."""
  from tinygrad.tensor import Tensor
  from tinygrad.uop.ops import UOp
  buf = t._buffer()
  return Tensor(UOp.from_buffer(buf.view(math.prod(t.shape) * t.dtype.itemsize, 0).ensure_allocated(), t.dtype)).reshape(t.shape)


def _capture(*tensors):
  """Scheduled and compiled once (modeld compile_copy, for several tensors): each jit([], {}) queues the same work again."""
  from tinygrad.engine.jit import CapturedJit
  from tinygrad.engine.realize import compile_linear
  return CapturedJit(tensors, compile_linear(tensors[0].schedule_linear(*tensors[1:])), [], [])


class StateBackup:
  """A copy of the model's memory (its state_pairs input buffers) in buffers of its own on the same device, and of prev_desire.

  save and restore are captured once, here, off the frame loop: a call only queues the copy on the device behind the work
  already queued and waits for nothing; nothing moves between the device and the host. The two counts read back one small
  number per float buffer and so wait for the device: they run on a NaN frame only.
  기억칸 여분 버퍼(같은 장치): 저장·되돌리기는 장치 큐에 넣기만(기다림 0), 세기는 NaN 장에서만(작은 수 하나 읽음)."""

  def __init__(self, model):
    from tinygrad.dtype import dtypes
    from tinygrad.tensor import Tensor
    self.model = model
    self.names = tuple(model.state_pairs)
    live = {n: model.input_queues[n] for n in self.names}
    if not live:
      raise ValueError("the model keeps no memory")
    self.nbytes = sum(math.prod(t.shape) * t.dtype.itemsize for t in live.values())
    self.backup = {n: Tensor.zeros(*t.shape, dtype=t.dtype, device=t.device).contiguous().realize() for n, t in live.items()}
    self._save = _capture(*[self.backup[n].assign(_view(live[n])) for n in self.names])
    self._restore = _capture(*[_view(live[n]).assign(_view(self.backup[n])) for n in self.names])
    self.float_names = tuple(n for n in self.names if dtypes.is_float(live[n].dtype))  # uint8 images cannot be NaN

    def count(src):
      return _capture(Tensor.stack(*[_view(src[n]).isfinite().logical_not().cast(dtypes.int32).sum() for n in self.float_names]))
    self._count_backup = count(self.backup) if self.float_names else None
    self._count_live = count(live) if self.float_names else None
    self.prev_desire = np.array(model.prev_desire, copy=True)
    self.saves = 0

  @staticmethod
  def build(model) -> "StateBackup | None":
    """Never raises: None (a NaN frame then switches to the small model as before) when the copies cannot be made."""
    try:
      return StateBackup(model)
    except Exception:
      cloudlog.exception("kova_bigmodelnan: no memory backup, a NaN frame of the big model switches to the small model")
      return None

  def save(self) -> None:
    self._save([], {})
    np.copyto(self.prev_desire, self.model.prev_desire)
    self.saves += 1

  def restore(self) -> None:
    self._restore([], {})
    np.copyto(self.model.prev_desire, self.prev_desire)

  def _counts(self, jit) -> dict[str, int]:
    if jit is None:
      return {}
    return dict(zip(self.float_names, (int(x) for x in jit([], {})[0].numpy().reshape(-1).tolist()), strict=True))

  def backup_bad(self) -> dict[str, int]:
    return self._counts(self._count_backup)

  def live_bad(self) -> dict[str, int]:
    return self._counts(self._count_live)


def usb_error(model) -> int | None:
  """The USB error word modeld checks after a run (0 = fine), None where the device has none."""
  try:
    from tinygrad.device import Device
    return int(Device[model.outputs['outputs'].device].error_state.host.view(fmt='q')[0])
  except Exception:
    return None


def _round(v):
  return round(v, 2) if isinstance(v, float) else v


class OutputHold:
  """The 'one NaN frame held' rule for the big model, with an injected clock (time.monotonic in modeld)."""

  def __init__(self, clock: Callable[[], float] = time.monotonic, log: Callable[[str], None] | None = None):
    self.clock = clock
    self.log = log if log is not None else cloudlog.error
    self.last_good: float | None = None  # when the last good big-model frame ended (its memory saved)
    self.prev_bad = False  # the frame before was a held NaN frame
    self.last_hold: float | None = None  # when this modeld last held a NaN frame
    self.nans = 0  # NaN frames of the big model in this modeld (this ignition)
    self.holds = 0
    self.disabled: str | None = None  # a backup that failed: no more holding
    self.gpu = None  # the ChestnutGpuState watch() looks at
    self.smu_reads = 0
    self.smu_time: float | None = None
    self.smu_ok: bool | None = None

  def watch(self, chestnut_state) -> None:
    """Notes when ChestnutGpuState.send read the SMU: a read that worked leaves a new metrics dict, a failed one empties it
    (a failed read right after a failed one is not seen). SMU 읽은 때를 적음(진단 글의 온도 나이)."""
    if chestnut_state is None or not hasattr(chestnut_state, "send"):
      return
    self.gpu = chestnut_state
    send = chestnut_state.send

    def send_watched() -> None:
      before = chestnut_state.metrics
      had = bool(before)
      try:
        send()
      finally:
        after = chestnut_state.metrics
        if after is not before or (had and not after):
          self.smu_reads += 1
          self.smu_time = self.clock()
          self.smu_ok = after is not before and bool(after)
    chestnut_state.send = send_watched

  def run(self, model, bufs, transforms, inputs, after_enqueue=None):
    """model.run; for the big model a held NaN frame returns None (not sent), anything else raises as model.run did."""
    if not getattr(model, "chestnut", False):
      return model.run(bufs, transforms, inputs, after_enqueue)
    model.kova_nonfinite = None
    smu_reads, t0 = self.smu_reads, time.perf_counter()
    try:
      out = model.run(bufs, transforms, inputs, after_enqueue)
    except RuntimeError:
      bad = getattr(model, "kova_nonfinite", None)  # set by ModelState.run right before 'model output not finite' only
      model.kova_nonfinite = None
      if bad is None or not self._nan(model, bad, (time.perf_counter() - t0) * 1e3, self.smu_reads != smu_reads):
        raise
      return None
    self._good(model)
    return out

  def _good(self, model) -> None:
    self.prev_bad = False
    backup = getattr(model, "kova_hold_backup", None)
    if backup is None or self.disabled:
      return
    try:
      backup.save()
      self.last_good = self.clock()
    except Exception:
      self.disabled, self.last_good = "save_failed", None
      cloudlog.exception("kova_bigmodelnan: memory backup failed, a NaN frame of the big model switches to the small model")

  def _nan(self, model, bad, run_ms: float, smu_frame: bool) -> bool:
    try:
      return self._decide(model, bad, run_ms, smu_frame)
    except Exception:
      cloudlog.exception("kova_bigmodelnan: hold check failed, switching to the small model")
      return False

  def _decide(self, model, bad, run_ms: float, smu_frame: bool) -> bool:
    t0, now = time.perf_counter(), self.clock()
    self.nans += 1
    backup = getattr(model, "kova_hold_backup", None)
    why = []
    if backup is None or self.disabled:
      why.append(self.disabled or "no_backup")
    if self.prev_bad:
      why.append("a_twice_in_a_row")
    good_ago = None if self.last_good is None else now - self.last_good
    if good_ago is None or not 0 <= good_ago <= HOLD_MAX_AGE_S:
      why.append("b_last_good_too_old")
    hold_ago = None if self.last_hold is None else now - self.last_hold
    if hold_ago is not None and hold_ago < REPEAT_WINDOW_S:
      why.append("e_within_60s_of_a_held_nan")
    state_bad = backup_bad = None
    if backup is not None:
      try:
        state_bad, backup_bad = backup.live_bad(), backup.backup_bad()
      except Exception as e:
        why.append(f"c_count_failed_{type(e).__name__}")
      if backup_bad and any(backup_bad.values()):
        why.append("c_backup_not_finite")
    if not why:
      try:
        backup.restore()
        if any(backup.live_bad().values()):
          why.append("d_rollback_left_nan")
      except Exception as e:
        why.append(f"d_rollback_failed_{type(e).__name__}")
    held = not why
    self.prev_bad = True
    if held:
      self.last_hold, self.holds = now, self.holds + 1
    gpu = getattr(self.gpu, "metrics", None) or {}
    line = {"n": self.nans, "holds": self.holds, "why": why, **nonfinite_summary(bad, getattr(model, "output_slices", None)),
            "state_bad": state_bad, "backup_bad": backup_bad, "run_ms": round(run_ms, 1), "usb_err": usb_error(model),
            "good_ago_ms": None if good_ago is None else round(good_ago * 1e3, 1),
            "hold_ago_s": None if hold_ago is None else round(hold_ago, 1), "smu_frame": smu_frame, "smu_ok": self.smu_ok,
            "gpu_age_s": None if self.smu_time is None else round(now - self.smu_time, 1),
            "gpu": {k: _round(float(v)) for k, v in gpu.items()}, "saves": getattr(backup, "saves", None),
            "hold_ms": round((time.perf_counter() - t0) * 1e3, 1)}
    self.log(f"kova_bigmodelnan {'held' if held else 'switch'} " + json.dumps(line, separators=(",", ":")))
    return held
