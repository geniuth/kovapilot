"""KOVA kova_modelholdfast_1215: the NaN-frame check of the big model in one read (janpoo 12/15 08:17:23 'A로 하고').

12/15 07:57 (IONIQ 9) a held NaN frame took hold_ms 246: modeld stood 0.34 s, 4 camera frames dropped, frameDropPerc 1.95 % ->
'Driving Model Lagging'. These check that the NaN frame now waits for the device once and links nothing, that the rule
(test_bigmodelnan_1213, unchanged) holds on the one-read way too, and that the line has the time of each step.
NaN 장 검사 한 번 읽기 — 장치 기다림 1번·link 0번, 규칙 그대로, 글에 단계별 ms.
"""
import numpy as np
import pytest

from openpilot.kovapilot.models.output_hold import OutputHold, StateBackup
from openpilot.kovapilot.tests.test_bigmodelnan_1213 import Clock, FakeModel, TinyModel, frames, parsed, tiny_inputs, view


class Calls:
  """Counts the device waits (the model device and the CPU side of a copy), the copies back and the links in a block."""

  def __init__(self, monkeypatch, device):
    import tinygrad.engine.jit as jit
    import tinygrad.engine.realize as realize
    from tinygrad.device import Device
    self.n = {"sync": 0, "cpu_sync": 0, "copyout": 0, "link": 0}

    def counted(key, fn):
      def f(*a, **k):
        self.n[key] += 1
        return fn(*a, **k)
      return f
    monkeypatch.setattr(Device[device], "synchronize", counted("sync", Device[device].synchronize))
    if device != "CPU":
      monkeypatch.setattr(Device["CPU"], "synchronize", counted("cpu_sync", Device["CPU"].synchronize))
    alloc = type(Device[device].allocator)
    if hasattr(alloc, "_copyout"):
      monkeypatch.setattr(alloc, "_copyout", counted("copyout", alloc._copyout))
    monkeypatch.setattr(jit, "link_linear", counted("link", jit.link_linear))
    monkeypatch.setattr(realize, "link_linear", counted("link", realize.link_linear))

  def zero(self):
    for k in self.n:
      self.n[k] = 0
    return self


def nan_frame(hold, model, clock):
  """5 good frames (saved), then a NaN frame through the hold; returns whether it was held."""
  for _ in range(5):
    hold._good(model)
    clock.t += 0.05
  bad = np.zeros(12, np.float32)
  bad[[2, 7]] = np.nan
  return hold._nan(model, bad, 40.0, False)


# --- ① the waits of a NaN frame -------------------------------------------------------------------------------------------
def test_a_nan_frame_waits_once_and_links_nothing_on_an_hcq_device(monkeypatch):
  """NULL = the eGPU's (AMD) HCQ path without hardware. 12/14: 3 device waits and 3 links each NaN frame (+3 first runs)."""
  m = TinyModel(device="NULL")
  m.kova_hold_backup = StateBackup(m)
  calls = Calls(monkeypatch, "NULL")
  clock, lines = Clock(), []
  hold = OutputHold(clock, lines.append)
  for _ in range(2):  # the first NaN frame of a modeld and a later one (61 s on)
    calls.zero()
    assert nan_frame(hold, m, clock) is True
    waits = calls.n["sync"] + calls.n["cpu_sync"] + calls.n["copyout"]
    assert waits == 1 and calls.n["link"] == 0, calls.n
    kind, d = parsed(lines[-1])
    assert kind == "held" and d["reads"] == 1
    clock.t += 61.0


def test_the_12_14_way_waited_three_times(monkeypatch):
  """The same counts the 12/14 way (count, count, rollback, count): 3 waits, a link each - what the one read replaces."""
  m = TinyModel(device="NULL")
  b = StateBackup(m)
  b.live_bad()
  b.backup_bad()  # their first runs (they link once) out of the count
  calls = Calls(monkeypatch, "NULL").zero()
  b.live_bad()
  b.backup_bad()
  b.restore()
  b.live_bad()
  assert calls.n["sync"] + calls.n["cpu_sync"] + calls.n["copyout"] == 3 and calls.n["link"] == 3, calls.n


def test_the_good_frame_save_still_waits_for_nothing(monkeypatch):
  m = TinyModel(device="NULL")
  b = StateBackup(m)
  calls = Calls(monkeypatch, "NULL").zero()
  for _ in range(5):
    b.save()
  assert calls.n == {"sync": 0, "cpu_sync": 0, "copyout": 0, "link": 0}


def test_building_the_backup_runs_every_program_once_and_leaves_the_memory_as_it_was():
  from tinygrad.tensor import Tensor
  m = TinyModel()
  feat = np.arange(24, dtype=np.float32).reshape(4, 1, 6)
  view(m.input_queues["state_feat_q"]).assign(Tensor(feat)).realize()
  before = m.memory()
  b = StateBackup(m)
  assert m.memory() == before and b.saves == 0
  assert all(len(j._linears) == 1 for j in (b._save, b._restore, b._check_before, b._check_after, b._read))  # linked


# --- ② the rule on the one-read way (the 12/14 tests run the rest unchanged) -------------------------------------------------
class FastBackup:
  """check() as StateBackup's: memory counts 5 NaN before a rollback, `after` after it; the backup `bad`."""
  float_names = ("state_desire_q", "state_feat_q")

  def __init__(self, bad=0, after=0, fail=None):
    self.saves = self.desires = 0
    self.bad, self.after, self.fail, self.checks = bad, after, fail, []

  def save(self):
    self.saves += 1

  def restore_desire(self):
    self.desires += 1

  def check(self, rollback, t_ms):
    self.checks.append(rollback)
    t_ms.update({"count": 0.1, "read": 0.2} | ({"restore": 0.1, "recheck": 0.1} if rollback else {}))
    if self.fail == "count":
      return None, None, None, "c_count_failed_RuntimeError"
    live, backup = {"state_desire_q": 0, "state_feat_q": 5}, {"state_desire_q": 0, "state_feat_q": self.bad}
    if self.fail == "restore":
      return live, backup, None, "d_rollback_failed_RuntimeError"
    return live, backup, ({"state_desire_q": 0, "state_feat_q": self.after} if rollback else None), None


def setup(backup):
  clock, lines = Clock(), []
  return OutputHold(clock, lines.append), FakeModel(backup), clock, lines


@pytest.mark.parametrize("backup, seq, dt, kind, why, rollbacks, desires", [
  (FastBackup(), ["good", "nan", "good"], 0.05, "held", [], [True], 1),
  (FastBackup(bad=3), ["good", "nan"], 0.05, "switch", ["c_backup_not_finite"], [True], 0),
  (FastBackup(after=2), ["good", "nan"], 0.05, "switch", ["d_rollback_left_nan"], [True], 0),
  (FastBackup(fail="restore"), ["good", "nan"], 0.05, "switch", ["d_rollback_failed_RuntimeError"], [True], 0),
  (FastBackup(fail="count"), ["good", "nan"], 0.05, "switch", ["c_count_failed_RuntimeError"], [True], 0),
  (FastBackup(), ["good", "nan"], 0.150, "switch", ["b_last_good_too_old"], [False], 0),
])
def test_the_rule_is_the_same_on_the_one_read_way(backup, seq, dt, kind, why, rollbacks, desires):
  hold, model, clock, lines = setup(backup)
  got = frames(hold, model, clock, seq, dt=dt)
  k, d = parsed(lines[0])
  assert k == kind and d["why"] == why and backup.checks == rollbacks and backup.desires == desires
  assert (got[1] is None) == (kind == "held")
  if kind == "switch":
    assert isinstance(got[1], RuntimeError)


def test_twice_in_a_row_and_within_60s_switch_without_a_rollback_on_the_one_read_way():
  backup = FastBackup()
  hold, model, clock, lines = setup(backup)
  frames(hold, model, clock, ["good", "nan", "nan"])
  clock.t += 30.0
  frames(hold, model, clock, ["good", "nan"])
  assert [parsed(x)[1]["why"] for x in lines] == [[], ["a_twice_in_a_row", "e_within_60s_of_a_held_nan"],
                                                 ["e_within_60s_of_a_held_nan"]]
  assert backup.checks == [True, False, False] and backup.desires == 1


def test_a_backup_not_finite_leaves_the_desire_record_and_the_counts_are_the_real_ones():
  """The device rollback goes ahead of the backup count; with a broken backup modeld switches for good and the host desire
  record is not rolled back (the 12/14 way did not roll back at all) - the counts are what is on the device."""
  from tinygrad.tensor import Tensor
  m = TinyModel()
  m.kova_hold_backup = b = StateBackup(m)
  clock, lines = Clock(), []
  hold = OutputHold(clock, lines.append)
  hold.run(m, {}, {}, tiny_inputs(1))
  bad = np.zeros((4, 1, 6), np.float32)
  bad[1, 0, 2] = np.nan
  view(b.backup["state_feat_q"]).assign(Tensor(bad)).realize()  # the backup broken after it was saved
  clock.t += 0.05
  with pytest.raises(RuntimeError, match="not finite"):
    hold.run(m, {}, {}, tiny_inputs(2, lane_change=True, nan=True))  # its run records the laneChangeLeft pulse
  kind, d = parsed(lines[0])
  assert kind == "switch" and d["why"] == ["c_backup_not_finite"] and d["backup_bad"]["state_feat_q"] == 1
  assert d["state_bad"]["state_feat_q"] == 6 and m.prev_desire[3] == 1.0 and b.prev_desire[3] == 0.0  # not rolled back


# --- ③ the time of each step in the line ----------------------------------------------------------------------------------
def test_the_line_has_the_time_of_each_step_and_the_reads():
  m = TinyModel()
  m.kova_hold_backup = StateBackup(m)
  clock, lines = Clock(), []
  hold = OutputHold(clock, lines.append)
  for f in (1, 2, 3):
    hold.run(m, {}, {}, tiny_inputs(f))
    clock.t += 0.05
  assert hold.run(m, {}, {}, tiny_inputs(4, nan=True)) is None
  kind, d = parsed(lines[0])
  assert kind == "held" and d["reads"] == 1 and set(d["t_ms"]) == {"count", "restore", "recheck", "read"}
  assert all(v >= 0 for v in d["t_ms"].values()) and d["hold_ms"] >= 0 and list(d)[-1] == "hold_ms"
  assert {"n", "holds", "why", "nan", "posinf", "neginf", "first", "state_bad", "backup_bad", "run_ms", "usb_err", "good_ago_ms",
          "hold_ago_s", "smu_frame", "smu_ok", "gpu_age_s", "gpu", "saves"} <= set(d)  # the 12/14 fields stay


def test_a_switch_before_the_counts_has_the_count_and_read_steps_only():
  m = TinyModel()
  m.kova_hold_backup = StateBackup(m)
  clock, lines = Clock(), []
  hold = OutputHold(clock, lines.append)
  hold.run(m, {}, {}, tiny_inputs(1))
  clock.t += 0.150  # (b)
  with pytest.raises(RuntimeError):
    hold.run(m, {}, {}, tiny_inputs(2, nan=True))
  kind, d = parsed(lines[0])
  assert kind == "switch" and set(d["t_ms"]) == {"count", "read"} and d["reads"] == 1


def test_the_12_14_backups_without_check_log_their_steps_too():
  from openpilot.kovapilot.tests.test_bigmodelnan_1213 import FakeBackup
  hold, model, clock, lines = setup(FakeBackup())
  frames(hold, model, clock, ["good", "nan"])
  kind, d = parsed(lines[0])
  assert kind == "held" and set(d["t_ms"]) == {"live", "backup", "restore", "recheck"} and d["reads"] == 3
