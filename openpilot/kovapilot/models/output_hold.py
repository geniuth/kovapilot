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

KOVA kova_modelholdfast_1215 (janpoo 12/15 08:17:23 'A로 하고'): on 12/15 07:57 (IONIQ 9) the held frame took hold_ms 246, modeld
stood 0.34 s, 4 camera frames were dropped (frameDropPerc 1.95 %) and 'Driving Model Lagging' disabled. The checks of a NaN frame
waited for the eGPU three times (memory count, backup count, count after the rollback), each through a copy that tinygrad
scheduled and linked anew, and the count and rollback programs ran for the first time there. Now StateBackup.check queues the
three counts and the rollback behind each other and reads them back once (one wait, through a copy compiled once), and every
program runs once when the backup is made (off the frame loop). The rule (a)-(e), the 60 s, the memory and desire rollback are
the same; the line now has the time of each step (t_ms) and the number of reads.

큰 모델 NaN 한 장 참기: 정상 장마다 기억칸을 같은 장치(eGPU) 안 여분 버퍼에 복사(기다림 0)·desire 기록도 저장. NaN 장은
ⓐ 앞 장 정상 ⓑ 직전 정상 100 ms 안 ⓒ 저장본 유한 ⓓ 되돌리기 성공 ⓔ 앞서 참은 NaN 뒤 60초 지남 이 다 맞으면 안 보내고
되돌린 뒤 큰 모델 계속, 아니면(다른 오류도) 지금처럼 작은 모델. 참을 때·바꿀 때 qlog 한 줄(cloudlog.error).
12/15: NaN 장 검사를 eGPU 읽기 3번 → 1번으로(세기·되돌리기·다시 세기를 큐에 잇달아 넣고 한 번에 읽음), 처음 돌리기는 켤 때
미리. 규칙·60초·되돌리기 뜻은 그대로, 글에 단계별 ms(t_ms)·읽기 횟수(reads).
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


def _view(t, start: int = 0, n: int | None = None):
  """A tensor of its own on t's buffer (n elements from element start, all by default): assigning to it writes that buffer
  and leaves the model's tensor object untouched (the same view modeld makes for its next_* outputs)."""
  from tinygrad.tensor import Tensor
  from tinygrad.uop.ops import UOp
  buf, size = t._buffer(), math.prod(t.shape) if n is None else n
  view = UOp.from_buffer(buf.view(size * t.dtype.itemsize, start * t.dtype.itemsize).ensure_allocated(), t.dtype)
  return Tensor(view).reshape(t.shape if n is None else (n,))


def _capture(*tensors):
  """Scheduled and compiled once (modeld compile_copy, for several tensors): each jit([], {}) queues the same work again."""
  from tinygrad.engine.jit import CapturedJit
  from tinygrad.engine.realize import compile_linear
  return CapturedJit(tensors, compile_linear(tensors[0].schedule_linear(*tensors[1:])), [], [])


class StateBackup:
  """A copy of the model's memory (its state_pairs input buffers) in buffers of its own on the same device, and of prev_desire.

  save and restore are captured once, here, off the frame loop: a call only queues the copy on the device behind the work
  already queued and waits for nothing; nothing moves between the device and the host. check (the NaN frame) queues the counts
  and the rollback and reads the counts back once; the counts of live_bad/backup_bad read one each.
  기억칸 여분 버퍼(같은 장치): 저장·되돌리기는 장치 큐에 넣기만(기다림 0), NaN 장 검사는 한 번 읽음(check)."""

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

    def bad(src):
      return [_view(src[n]).isfinite().logical_not().cast(dtypes.int32).sum() for n in self.float_names]
    self._count_backup = _capture(Tensor.stack(*bad(self.backup))) if self.float_names else None
    self._count_live = _capture(Tensor.stack(*bad(live))) if self.float_names else None
    # KOVA kova_modelholdfast_1215: the NaN frame's counts land in one small buffer (memory, backup, memory after the rollback),
    # copied to the host by one copy compiled here / 세 세기를 작은 버퍼 하나에, 호스트로는 한 번(여기서 만든 복사)
    self._check_before = self._check_after = self._read = None
    if nf := len(self.float_names):
      counts = Tensor.zeros(3 * nf, dtype=dtypes.int32, device=live[self.float_names[0]].device).contiguous().realize()
      self._check_before = _capture(_view(counts, 0, 2 * nf).assign(Tensor.stack(*bad(live), *bad(self.backup))))
      self._check_after = _capture(_view(counts, 2 * nf, nf).assign(Tensor.stack(*bad(live))))
      self._read = _capture(counts.to("CPU"))
    self.prev_desire = np.array(model.prev_desire, copy=True)
    self.saves = 0
    # every program once, here (its first run links it): the backup is the memory, so the rollback writes the same bytes
    # 처음 돌리기는 여기서(켤 때) — 저장본 = 기억칸이라 되돌리기는 같은 바이트를 씀
    self._save([], {})
    self._restore([], {})
    if self._read is not None:
      self._check_before([], {})
      self._check_after([], {})
      self._read([], {})[0].numpy()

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
    self.restore_desire()

  def restore_desire(self) -> None:
    np.copyto(self.model.prev_desire, self.prev_desire)

  def _counts(self, jit) -> dict[str, int]:
    if jit is None:
      return {}
    return dict(zip(self.float_names, (int(x) for x in jit([], {})[0].numpy().reshape(-1).tolist()), strict=True))

  def backup_bad(self) -> dict[str, int]:
    return self._counts(self._count_backup)

  def live_bad(self) -> dict[str, int]:
    return self._counts(self._count_live)

  def check(self, rollback: bool, t_ms: dict[str, float]) -> tuple[dict | None, dict | None, dict | None, str | None]:
    """The NaN frame in one wait (kova_modelholdfast_1215): the counts of the memory and of the backup, then (rollback) the
    device rollback and the count after it, queued behind each other, read back once. Returns (memory, backup, memory after
    the rollback (None without one), the failure ('c_count_failed_<error>'/'d_rollback_failed_<error>') or None); the time
    of each step in t_ms. The device rollback goes ahead of the backup count: when the backup is not finite the big model is
    left anyway (modeld switches for good), and the host desire record comes back only through restore_desire.
    NaN 장 검사 한 번 읽기: 세기 → (되돌리기 → 다시 세기) 를 큐에 잇달아 넣고 한 번 읽음, 단계별 ms 는 t_ms 에."""
    def step(name, fn):
      t0 = time.perf_counter()
      try:
        return fn()
      finally:
        t_ms[name] = round((time.perf_counter() - t0) * 1e3, 1)
    nf, failed = len(self.float_names), None
    try:
      if nf:
        step("count", lambda: self._check_before([], {}))
    except Exception as e:
      return None, None, None, f"c_count_failed_{type(e).__name__}"
    try:
      if rollback:
        step("restore", lambda: self._restore([], {}))
        if nf:
          step("recheck", lambda: self._check_after([], {}))
    except Exception as e:
      failed, rollback = f"d_rollback_failed_{type(e).__name__}", False
    if not nf:
      return {}, {}, {} if rollback else None, failed
    try:
      got = [int(x) for x in step("read", lambda: self._read([], {})[0].numpy().reshape(-1).tolist())]
    except Exception as e:
      return None, None, None, f"c_count_failed_{type(e).__name__}"
    part = [dict(zip(self.float_names, got[i * nf:(i + 1) * nf], strict=True)) for i in range(3)]
    return part[0], part[1], part[2] if rollback else None, failed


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

  def _checks(self, backup, why: list[str], t_ms: dict[str, float]) -> tuple[dict | None, dict | None, int]:
    """(c) and (d) on the backup; returns the memory and backup counts and the reads from the device. A StateBackup reads
    once (check); a backup without check (a test double) is asked count by count as on 12/14.
    ⓒ·ⓓ 검사 — StateBackup 은 한 번 읽음(check), check 가 없는 것은 12/14 처럼 하나씩."""
    def step(name, fn):
      t0 = time.perf_counter()
      try:
        return fn()
      finally:
        t_ms[name] = round((time.perf_counter() - t0) * 1e3, 1)
    if hasattr(backup, "check"):
      state_bad, backup_bad, after, failed = backup.check(not why, t_ms)
      reads = 1 if backup.float_names else 0
      if failed and failed.startswith("c_"):
        why.append(failed)
      if backup_bad and any(backup_bad.values()):
        why.append("c_backup_not_finite")
      if not why:
        if failed:
          why.append(failed)
        elif after and any(after.values()):
          why.append("d_rollback_left_nan")
        else:
          try:
            backup.restore_desire()
          except Exception as e:
            why.append(f"d_rollback_failed_{type(e).__name__}")
      return state_bad, backup_bad, reads
    state_bad = backup_bad = None
    reads = 0
    try:
      state_bad = step("live", backup.live_bad)
      backup_bad = step("backup", backup.backup_bad)
      reads = 2
    except Exception as e:
      why.append(f"c_count_failed_{type(e).__name__}")
    if backup_bad and any(backup_bad.values()):
      why.append("c_backup_not_finite")
    if not why:
      try:
        step("restore", backup.restore)
        after = step("recheck", backup.live_bad)
        reads += 1
        if any(after.values()):
          why.append("d_rollback_left_nan")
      except Exception as e:
        why.append(f"d_rollback_failed_{type(e).__name__}")
    return state_bad, backup_bad, reads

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
    t_ms: dict[str, float] = {}  # KOVA kova_modelholdfast_1215: the time of each step / 단계별 ms
    reads = 0
    if backup is not None:
      state_bad, backup_bad, reads = self._checks(backup, why, t_ms)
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
            "reads": reads, "t_ms": t_ms, "hold_ms": round((time.perf_counter() - t0) * 1e3, 1)}
    self.log(f"kova_bigmodelnan {'held' if held else 'switch'} " + json.dumps(line, separators=(",", ":")))
    return held
