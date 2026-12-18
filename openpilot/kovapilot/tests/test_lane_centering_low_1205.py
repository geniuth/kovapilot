"""KOVA steering.lane_centering_low (kovapilot/lateral/lane_centering.py LowLearner), kova_lclowflag_1205.

janpoo 2026-12-05 22:50 "make the correction a switch, I take it out if it is not needed" and 23:05 "put it in switched on"
(default 1): below 30 km/h the target moves by what was learned, like the sr learner (the kova_centerpath2_1205 prototype
lc_L2; the learning time grows from 60 s to 600 s with what was learned, janpoo 2026-12-06 01:14 "B", 300 s fixed as the
other choice). Off: the same bytes as before at every speed (pinned from b23d3ee69) and nothing saved. On: the
same bytes from 30 km/h; never past the lane centre from the first frame; the bound at once, the regrowth at 1 cm/s, the
17 s filter; the learning, its cap and the growing time constant; it holds while standing, with faint lines or a lane jump;
out over 3 s for the KOVA conditions and over 5 s once the lines were lost for 10 s; another model or car starts from 0;
saved every minute and when steering ends, restored on the next start; broken model output takes it out.

KOVA: 저속 가운데 맞춤 — 끄면 모든 속도에서 지금과 바이트 같음(b23d3ee69 핀)·저장 안 함 / 켜면 시속 30부터 바이트 같음·켜는 첫 칸부터
가운데 넘어 안 옮김·묶음은 그 칸에·다시 늘 때 1 cm/s·거름 17초·배움(늘어나는 빠르기 60→600초, 고정 300초도)·상한 30 cm·서 있음/선 흐림/차로 뜀 그대로·
조건 3초·선 10초면 5초·모델/차 바뀌면 0·저장/되살림·모양 이상/NaN이면 0."""
import hashlib
import json
import math
import struct
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import custom, log, messaging
from openpilot.kovapilot.lateral import lane_centering as lc
from openpilot.kovapilot.lateral.lane_centering import DT, Inputs, LaneCentering, State, corrected_curvature

ROOT = Path(__file__).resolve().parents[2]
XS = np.array([192. * (i / 32.) ** 2 for i in range(33)])  # the modelV2 x grid
KEY = "local:" + "a" * 64
OTHER_KEY = "big:" + "b" * 64
CAR = "HYUNDAI_IONIQ_9"
SECOND = int(round(1. / DT))
K = 1. / 250.  # a gentle curve (no learning there: over 1/300) where the shift still acts


class Store:
  """Params with what lane_centering_low reads and writes (LEARNED_PARAM, JSON as Params keeps it) and the puts."""

  def __init__(self, record=None):
    self.values = {} if record is None else {lc.LEARNED_PARAM: json.loads(json.dumps(record))}
    self.puts = []
    self.gets = 0

  def get(self, key, *args, **kwargs):
    self.gets += 1
    return json.loads(json.dumps(self.values[key])) if key in self.values else None

  def put(self, key, value, block=False):
    self.values[key] = json.loads(json.dumps(value))
    self.puts.append((key, json.loads(json.dumps(value))))


def record(s, n=(0., 0., 0.), car=CAR, key=KEY, version=None):
  return {"version": lc.LEARNED_VERSION if version is None else version, "carFingerprint": car, "modelKey": key,
          "s": list(s), "n": list(n)}


def low(s=None, n=(0., 0., 0.), setting=0, store=None, key=KEY, car=CAR, on=1):
  """steering.lane_centering_low on (on=1) with the model known; s: learned before (saved), None for none."""
  if store is None:
    store = Store(None if s is None else record(s, n))
  return LaneCentering(params=store, setting=setting, low=on, car=car, model_key=key), store


def lane(car=0.23, path=0., kph=15., k=0., prob=0.9, **kw):
  """One frame: the car `car` m right of the lane centre, the model path `path` m right of the car's straight line (so
  the model path is path + car right of the lane centre), a road curvature k, both lines at prob."""
  bend = k * XS * XS / 2.
  centre = -car + bend
  i = Inputs(lat_active=True, v_ego=kph / 3.6, steering_pressed=False, driver_blinker=False, lane_change=False,
             auto_lane_change=False, returning=False, nav_turn_signal=False, desire=0., model_curvature=k, lane_x=XS,
             left_y=centre - 1.75, right_y=centre + 1.75, left_prob=prob, right_prob=prob, path_x=XS,
             path_y=np.full(33, float(path)) + bend)
  for name, value in kw.items():
    setattr(i, name, value)
  return i


def run(lcn, i, seconds):
  return [lcn.step(i) for _ in range(int(round(seconds / DT)))]


def model_msg(car=0.23, path=0., k=0., prob=0.9, lines=4, probs=4, edges=2, points=33, nan=False):
  msg = messaging.new_message('modelV2')
  md = msg.modelV2
  xs = XS[:points]
  bend = k * xs * xs / 2.
  centre = -car + bend
  ll = md.init('laneLines', lines)
  for n, y in enumerate((centre - 5.25, centre - 1.75, centre + 1.75, centre + 5.25)[:lines]):
    ys = y.tolist()
    if nan and n == 1:
      ys[3] = float("nan")
    ll[n].x = xs.tolist()
    ll[n].y = ys
  md.laneLineProbs = [0.5, prob, prob, 0.5][:probs]
  edge = md.init('roadEdges', edges)
  for n in range(edges):
    edge[n].x = xs.tolist()
    edge[n].y = (centre + (7. if n else -7.)).tolist()
  md.position.x = xs.tolist()
  md.position.y = (path + bend).tolist()
  md.action.desiredCurvature = k
  md.meta.desireState = [1.] + [0.] * 7
  return msg


def modeld_step(lcn, msg, kph=15., lat=True, settling=False, steering=False, blinker=False):
  sm = {"carControl": SimpleNamespace(latActive=lat)}
  cs = SimpleNamespace(steeringPressed=steering, leftBlinker=blinker, rightBlinker=False)
  alc = SimpleNamespace(active_dir=log.LaneChangeDirection.none, returning=False, settling=settling)
  return lcn.update_modeld(sm, msg.modelV2, cs, log.LaneChangeState.off, alc, kph / 3.6)


def shift_curvature(g, s_use, kph):
  return -2. * g * min(max((30. - kph) / 5., 0.), 1.) * s_use / lc.lookahead(kph / 3.6) ** 2


# *** the setting ***

def test_the_setting_defaults_to_on_and_is_its_own(monkeypatch):
  from openpilot.kovapilot.config import kova_params_cache
  from openpilot.kovapilot.config.kova_params import load_bundled_catalog
  from openpilot.kovapilot.tests.test_settings_structure import FakeParams
  catalog = load_bundled_catalog()
  settings = catalog["settings"]
  keys = [s["key"] for s in settings]
  setting = settings[keys.index(lc.LOW_KEY)]
  base = settings[keys.index(lc.LANE_CENTERING_KEY)]
  assert keys.index(lc.LOW_KEY) == keys.index(lc.LANE_CENTERING_KEY) + 1
  assert setting["order"] == base["order"] + 1 and setting["groupId"] == base["groupId"] == "steering"
  for field in ("type", "control", "options", "offValue", "applyPolicy", "savePolicy", "readers", "risk", "access"):
    assert setting[field] == base[field], field
  assert setting["defaultValue"] == lc.LOW_DEFAULT == 1 and base["defaultValue"] == 0
  assert setting["title"] == {"ko": "저속 가운데 맞춤", "en": "Low-speed lane centering"}
  assert lc.read_low_setting(None) == 1
  monkeypatch.setattr(kova_params_cache, "_shared", None)
  for values, want in (({}, (0, 1)), ({lc.LOW_KEY: 0}, (0, 0)), ({lc.LANE_CENTERING_KEY: 1, lc.LOW_KEY: 0}, (1, 0)),
                       ({lc.LANE_CENTERING_KEY: 1}, (1, 1))):
    kova_params_cache._shared = None
    lcn = LaneCentering(params=FakeParams(values))
    assert (lcn.setting, lcn.low) == want, values
  # read every second like the setting above
  lcn = LaneCentering(params=object())
  assert lcn.low == 1
  monkeypatch.setattr(lc, "read_low_setting", lambda params: 0)
  for _ in range(lc.SETTING_POLL_FRAMES - 1):
    lcn.poll_setting()
  assert lcn.low == 1
  lcn.poll_setting()
  assert lcn.low == 0


def test_on_or_off_apart_from_the_lane_centering_above():
  # 15 km/h, the car 0.23 m right of the centre where the model keeps it, 0.10 m learned
  for setting in (0, 1):
    lcn, _ = low([0.1] * 3, setting=setting)
    out = run(lcn, lane(k=K), 4.)
    assert out[-1] == pytest.approx(shift_curvature(1., 0.1, 15.)) and out[-1] < 0.  # toward the centre (left)
    assert lcn.state == State.active and lcn.accel == 0.  # kovaLaneCenteringAccel stays the correction above
    off, _ = low([0.1] * 3, setting=setting, on=0)
    assert all(x == 0. for x in run(off, lane(), 4.))
    assert off.state == (State.off if setting == 0 else State.idle)


# *** off: the same bytes as before (b23d3ee69) at every speed, nothing saved; on: the same bytes from 30 km/h ***
# _pin_rows() through update_modeld() and publish(): 120 s from standing to 120 km/h and back with the lane centre, the
# model path and the road curvature moving, faint lines, a turn signal, the driver's steering and steering off. The hashes
# are of b23d3ee69 lane_centering.py (sha256 c1d047ee29bea025) on the same rows, made by kova_lclowflag_1205 mkpin_lf.py.
PIN_ALL = {0: "bd6ac795effb7b625168333e6bf4c39fee0105f9e85030b3ffe05395df0b36dd",
           1: "93699a3b363057873485e29e8ddac85a4de784d8980d46b4a9418151b9aebb4b"}
PIN_FROM_30 = {0: "f03f9d705c387b8f13dd46f272419fdb7380227a1a111a161faca3cf5fcbfb1d",
               1: "27e1212babee8286a55ffc152819d481331a1f6476ffd709ea27e81d230faaf3"}
PIN_FRAMES = (2400, 981)  # all rows, rows from 30 km/h


def _pin_kph(t):
  return float(np.interp(t, (0., 10., 25., 40., 50., 60., 75., 90., 100., 110., 120.),
                         (0., 0., 20., 29., 31., 60., 120., 40., 15., 3., 0.)))


def _pin_rows(make, setting):
  """(km/h, the correction, the curvature sent, kovaLaneCentering, kovaLaneCenteringAccel) per frame (kovaModelMeta's after kova_up10_1215
  5부 B, the same Float32 - so the same pins)."""
  lcn = make(setting)
  rows = []
  for j in range(int(round(120. / DT))):
    t = j * DT
    kph = _pin_kph(t)
    k = 0.004 * math.sin(2. * math.pi * t / 53.)
    msg = model_msg(car=0.25 * math.sin(2. * math.pi * t / 37.), path=0.15 * math.sin(2. * math.pi * t / 23. + 1.), k=k,
                    prob=0.3 if 70. <= t < 72. else 0.9)
    out = modeld_step(lcn, msg, kph=kph, lat=not (105. <= t < 107.), steering=95. <= t < 96., blinker=80. <= t < 82.)
    kmeta = custom.KovaModelMeta.new_message()  # kova_up10_1215 5부 B: our meta fields are in kovaModelMeta
    lcn.publish(kmeta)
    rows.append((kph, out, corrected_curvature(k, out), kmeta.kovaLaneCentering.raw,
                 kmeta.kovaLaneCenteringAccel))
  return rows


def _pin_hash(rows, from_kph=None):
  h = hashlib.sha256()
  n = 0
  for kph, out, sent, state, accel in rows:
    if from_kph is None or kph >= from_kph:
      h.update(struct.pack("<ddif", out, sent, state, accel))
      n += 1
  return h.hexdigest(), n


def _new(on):
  return lambda setting: low([0.2] * 3, setting=setting, on=on)[0]


@pytest.mark.parametrize("setting", (0, 1))
def test_off_is_the_same_bytes_as_before_at_every_speed_and_saves_nothing(setting):
  store = Store(record([0.2] * 3))
  rows = _pin_rows(lambda s: LaneCentering(params=store, setting=s, low=0, car=CAR, model_key=KEY), setting)
  assert _pin_hash(rows) == (PIN_ALL[setting], PIN_FRAMES[0])
  assert store.puts == [] and store.values[lc.LEARNED_PARAM] == record([0.2] * 3)
  # the same with the model not known yet (nothing of it runs either)
  assert _pin_hash(_pin_rows(lambda s: LaneCentering(params=Store(), setting=s, low=1, car=CAR), setting)) == \
    (PIN_ALL[setting], PIN_FRAMES[0])


@pytest.mark.parametrize("setting", (0, 1))
def test_on_is_the_same_bytes_from_30_kph_and_acts_below(setting):
  on = _pin_rows(_new(1), setting)
  assert _pin_hash(on, 30.) == (PIN_FROM_30[setting], PIN_FRAMES[1])
  off = _pin_rows(_new(0), setting)
  assert _pin_hash(off, 30.) == (PIN_FROM_30[setting], PIN_FRAMES[1])
  below = [(a[1], b[1]) for a, b in zip(on, off, strict=True) if a[0] < 30.]
  assert sum(x != y for x, y in below) > 200  # it does act below 30 km/h in this drive
  assert all(a[1] == b[1] for a, b in zip(on, off, strict=True) if a[0] >= 30.)


def test_exactly_zero_at_30_kph():
  lcn, _ = low([0.2] * 3)
  run(lcn, lane(path=0.2, kph=20.), 4.)
  assert lcn.learner.g == 1. and lcn.step(lane(path=0.2, kph=29.9)) != 0.
  for kph in (30., 30.01, 45., 100.):
    assert lcn.step(lane(path=0.2, kph=kph)) == 0. and lcn.low_dk == 0.


# *** from the first frame never past the lane centre ***

@pytest.mark.parametrize("kph", (6., 15., 25.))
def test_a_centred_model_with_the_most_learned_gets_nothing_from_the_first_frame(kph):
  # the model goes to the lane centre (path offset 0 at the lookahead); 0.30 m learned: nothing to move, from the first frame
  lcn, _ = low([0.3] * 3)
  out = run(lcn, lane(car=0.23, path=-0.23, kph=kph), 10.)
  assert all(x == 0. for x in out)
  assert lcn.learner.s_use == 0. and lcn.learner.clamped == -1 and lcn.learner.s == [0.3] * 3  # and no growth that way


def test_the_right_shift_is_bound_at_the_outside_of_a_left_curve():
  # learned -0.30 m (the car stays left), a left curve (0.6 m/s^2) whose model path is on the centre: right is its outside
  kph = 25.
  k = -0.6 / (kph / 3.6) ** 2
  lcn, _ = low([-0.3] * 3)
  out = run(lcn, lane(car=-0.23, path=0.23, kph=kph, k=k), 5.)
  assert all(x == 0. for x in out) and lcn.learner.clamped == 1


# *** the bound at once, the regrowth at 1 cm/s, the 17 s filter (its first frame as it is) ***

def test_the_bound_cuts_in_that_frame_regrows_at_1_cm_a_second_and_filters_over_17_s():
  lcn, _ = low([0.2] * 3)
  lcn.step(lane(path=0.02, k=K))  # the model path 0.25 m right of the centre
  first = lcn.learner
  assert first.p_f == first.p_last and first.p_f == pytest.approx(0.25)
  run(lcn, lane(path=0.02, k=K), 5.)
  assert lcn.learner.s_use == pytest.approx(0.2)
  # the model path moves to 0.05 m: the filter follows over 17 s, the shift used is held under it in the same frame
  pf0 = lcn.learner.p_f
  cut = 0
  for n in range(1, 30 * SECOND):
    lcn.step(lane(path=-0.18, k=K))
    learner = lcn.learner
    assert learner.p_f == pytest.approx(0.05 + (pf0 - 0.05) * (1. - DT / lc.LOW_CLAMP_TAU_S) ** n, abs=1e-12)
    assert learner.s_use <= learner.p_f + 1e-15
    if learner.p_f < 0.2:
      assert learner.s_use == pytest.approx(learner.p_f, abs=1e-15) and learner.clamped == -1
      cut += 1
  assert cut > 0
  assert lcn.learner.p_f - 0.05 == pytest.approx((pf0 - 0.05) * (1. - DT / 17.) ** (30 * SECOND - 1))
  # the model path back at 0.45 m: the shift used grows again at 1 cm/s at most, back to what was learned
  before = lcn.learner.s_use
  for _ in range(30 * SECOND):
    lcn.step(lane(path=0.22, k=K))
    assert lcn.learner.s_use - before <= lc.LOW_SHIFT_RATE * DT + 1e-15
    before = lcn.learner.s_use
  assert lcn.learner.s_use == pytest.approx(0.2)
  # after steering came back the filter starts again from the path as it is
  lcn.step(lane(path=0.22, k=K, lat_active=False))
  lcn.step(lane(path=-0.1, k=K))
  assert lcn.learner.p_f == lcn.learner.p_last == pytest.approx(0.13)


# *** learning ***

def test_learning_with_the_fixed_300_s_when_chosen_and_the_30_cm_cap(monkeypatch):
  # open loop: the car stays 0.23 m right of the centre (e = 0.23) at 15 km/h (the 15 km/h band only)
  assert lc.LOW_LEARN_T_S == 300.
  monkeypatch.setattr(lc, "LOW_LEARN_T_GROW", False)  # the other choice: 300 s fixed
  lcn, _ = low()
  assert not lcn.learner.t_grow and lcn.learner.t_learn == 300.
  run(lcn, lane(path=0.2), lc.LOW_LEARN_DELAY_S)
  assert lcn.learner.s == [0., 0., 0.]  # not in the first 3 s
  learned = 0
  for _ in range(60 * SECOND):
    lcn.step(lane(path=0.2))
    learned += lcn.learner.learning
  assert learned >= 60 * SECOND - 1
  s = lcn.learner.s
  # (15 km/h is 15.000000000000002 after the m/s round trip: the 25 km/h band takes 2e-16 of it)
  assert s[0] == 0. and abs(s[2]) < 1e-15 and s[1] == pytest.approx(0.23 * learned * DT / 300., rel=1e-9)
  assert lcn.learner.n[1] == pytest.approx(learned * DT, rel=1e-9)
  # keeps growing toward the car side up to 0.30 m, never more
  run(lcn, lane(path=0.2), 400.)
  assert lcn.learner.s[1] == lc.LOW_SHIFT_MAX == 0.3 and lcn.learner.at_cap
  # 20 km/h learns into the 15 and 25 km/h bands by their weights
  lcn, _ = low()
  run(lcn, lane(path=0.2, kph=20.), lc.LOW_LEARN_DELAY_S + 10.)
  s = lcn.learner.s
  assert s[0] == 0. and s[1] == pytest.approx(s[2], rel=1e-9) and s[1] > 0.


def test_no_learning_in_a_curve_above_30_kph_below_5_kph_or_while_blocked():
  for i in (lane(path=0.2, k=1. / 250.), lane(path=0.2, kph=31.), lane(path=0.2, kph=4.),
            lane(path=0.2, steering_pressed=True), lane(path=0.2, prob=0.4)):
    lcn, _ = low()
    run(lcn, i, 20.)
    assert lcn.learner.s == [0., 0., 0.], i


def test_the_growing_time_constant_is_the_default():
  # janpoo 2026-12-06 01:14 "B": 60 s + 0.9 x the seconds learned in the band, 60-600 s
  assert lc.LOW_LEARN_T_GROW is True
  lcn, _ = low()
  assert lcn.learner.t_grow
  run(lcn, lane(path=0.2), lc.LOW_LEARN_DELAY_S)
  s, n = lcn.learner.s[1], lcn.learner.n[1]
  for _ in range(200 * SECOND):
    lcn.step(lane(path=0.2))
    assert lcn.learner.learning
    s = min(s + DT / min(max(60. + 0.9 * n, 60.), 600.) * 0.23, 0.3)
    n += DT
  assert lcn.learner.s[1] == pytest.approx(s, rel=1e-9) and lcn.learner.n[1] == pytest.approx(n, rel=1e-9)
  assert s == 0.3 and n == pytest.approx(200., rel=1e-9)  # quicker than 300 s fixed (0.15 m in 200 s): at the cap
  lcn, _ = low()
  run(lcn, lane(path=0.2), lc.LOW_LEARN_DELAY_S + 60.)  # the first minute: 60 s at first, 114 s after 60 s learned
  assert lcn.learner.s[1] == pytest.approx(0.23 / 0.9 * math.log((60. + 0.9 * lcn.learner.n[1]) / 60.), rel=2e-3)
  # learned long already (700 s): the time constant is 600 s
  lcn, _ = low([0., 0.1, 0.], n=(0., 700., 0.))
  run(lcn, lane(path=0.2), lc.LOW_LEARN_DELAY_S)
  before = lcn.learner.s[1]
  lcn.step(lane(path=0.2))
  assert lcn.learner.s[1] - before == pytest.approx(DT / 600. * 0.23, rel=1e-6)


# *** it holds while standing, with faint lines or a lane jump ***

def _engaged(s=0.1):
  lcn, store = low([s] * 3)
  out = run(lcn, lane(k=K), 5.)
  assert lcn.learner.g == 1. and out[-1] == pytest.approx(shift_curvature(1., s, 15.))
  return lcn, out[-1]


def test_it_holds_while_standing_with_faint_lines_or_a_lane_jump():
  lcn, held = _engaged()
  out = run(lcn, lane(kph=2., k=K), 20.)  # standing (under 3 km/h): nothing changes (the 5 km/h value: the same 0.10 m)
  assert out == pytest.approx([held] * len(out), rel=1e-12, abs=0.)
  assert lcn.learner.held == 'stopped' and lcn.learner.g == 1. and lcn.learner.s == [0.1] * 3
  out = run(lcn, lane(prob=0.3, k=K), 9.5)  # faint lines up to 10 s: nothing changes
  assert out == pytest.approx([held] * len(out), rel=1e-12, abs=0.)
  assert lcn.learner.held == 'lines' and lcn.learner.g == 1. and lcn.learner.s == [0.1] * 3
  lcn, held = _engaged()
  lcn.step(lane(car=0.23 - 0.8, k=K))  # the lane centre jumps 0.8 m for one frame (the model swaps lanes) and back
  out = run(lcn, lane(k=K), 1.)
  assert all(x == held for x in out[:-1]) and lcn.learner.g == 1. and lcn.learner.s == [0.1] * 3


# *** out over 3 s for the KOVA conditions, over 5 s once the lines were lost for 10 s ***

@pytest.mark.parametrize("field,value,reason", (
  ("steering_pressed", True, "steering"), ("driver_blinker", True, "blinker"), ("lane_change", True, "lane_change"),
  ("auto_lane_change", True, "lane_change"), ("returning", True, "returning"), ("nav_turn_signal", True, "nav_turn_signal"),
  ("desire", 0.25, "desire")))
def test_each_condition_takes_it_out_over_3_s(field, value, reason):
  lcn, held = _engaged()
  out = run(lcn, lane(k=K, **{field: value}), 4.)
  assert lcn.cond_reason == reason
  ramp = int(round(lc.LOW_RAMP_S / DT))
  assert all(0. < x / held < 1. for x in out[:ramp - 1]) and all(x == 0. for x in out[ramp - 1:])
  assert out[0] / held == pytest.approx(1. - 1. / ramp)
  assert lcn.learner.s == [0.1] * 3  # what was learned stays


def test_the_settle_after_a_lane_change_takes_it_out_over_3_s_too():
  lcn, _ = low([0.1] * 3)
  for _ in range(5 * SECOND):
    held = modeld_step(lcn, model_msg(k=K))
  assert held == pytest.approx(shift_curvature(1., 0.1, 15.))
  out = [modeld_step(lcn, model_msg(k=K), settling=True) for _ in range(4 * SECOND)]
  assert lcn.cond_reason == "returning"
  assert all(x != 0. for x in out[:59]) and all(x == 0. for x in out[59:])


def test_lines_lost_for_10_s_take_it_out_over_5_s():
  lcn, held = _engaged()
  out = run(lcn, lane(prob=0.3, k=K), 16.)
  assert all(x == held for x in out[:195])
  assert 0. < out[250] / held < 1. and all(x == 0. for x in out[305:])
  assert lcn.learner.g == 0.


def test_not_steering_is_0_at_once_and_keeps_what_was_learned():
  lcn, _ = _engaged()
  assert lcn.step(lane(k=K, lat_active=False)) == 0. and lcn.learner.g == 0. and lcn.learner.s == [0.1] * 3


# *** the model and the car; saved and restored ***

def test_nothing_is_learned_or_used_before_the_model_is_known():
  store = Store(record([0.3] * 3))
  lcn = LaneCentering(params=store, setting=0, low=1, car=CAR)
  assert all(x == 0. for x in run(lcn, lane(path=0.2), 30.))
  assert lcn.learner.s == [0., 0., 0.] and store.gets == 0 and store.puts == []
  lcn.set_model_key(KEY)  # known: what was learned with it on this car is taken
  assert lcn.learner.s == [0.3] * 3 and lcn.low_active()


def test_saved_every_minute_and_when_steering_ends_and_restored():
  lcn, store = low()
  run(lcn, lane(path=0.2), 59.)
  assert store.puts == []
  run(lcn, lane(path=0.2), 1.)
  assert len(store.puts) == 1
  key, saved = store.puts[0]
  assert key == lc.LEARNED_PARAM and saved == record(lcn.learner.s, lcn.learner.n)
  assert saved["version"] == lc.LEARNED_VERSION and saved["s"][1] > 0. and saved["n"][1] > 0.
  run(lcn, lane(path=0.2), 10.)
  lcn.step(lane(path=0.2, lat_active=False))  # steering ends: saved at once
  assert len(store.puts) == 2 and store.puts[1][1]["s"] == lcn.learner.s
  run(lcn, lane(path=0.2, kph=2.), 130.)  # nothing learned standing: nothing written
  assert len(store.puts) == 2
  # the next start (same car and model) takes it
  again, _ = low(store=Store(store.values[lc.LEARNED_PARAM]))
  assert again.learner.s == lcn.learner.s and again.learner.n == lcn.learner.n


@pytest.mark.parametrize("why,saved,car,key", (
  ("another car", record([0.1] * 3), "KIA_EV9", KEY),
  ("another model", record([0.1] * 3), CAR, OTHER_KEY),
  ("another version", record([0.1] * 3, version=lc.LEARNED_VERSION + 1), CAR, KEY),
  ("beyond 0.30 m", record([0.1, 0.31, 0.1]), CAR, KEY),
  ("not a number", record([0.1, float("nan"), 0.1]), CAR, KEY),
  ("negative seconds", record([0.1] * 3, n=(0., -1., 0.)), CAR, KEY),
  ("other bands", record([0.1] * 6, n=(0.,) * 6), CAR, KEY),
  ("broken", {"version": 1}, CAR, KEY),
  ("none", None, CAR, KEY),
))
def test_another_car_model_or_version_or_a_bad_record_starts_from_0(why, saved, car, key):
  lcn = LaneCentering(params=Store(saved), setting=0, low=1, car=car, model_key=key)
  assert lcn.learner.s == [0., 0., 0.] and lcn.learner.n == [0., 0., 0.], why


def test_a_model_change_while_driving_saves_the_old_and_starts_from_0():
  lcn, store = low([0.1] * 3)
  run(lcn, lane(path=0.2), 20.)
  learned = list(lcn.learner.s)
  lcn.set_model_key(OTHER_KEY)  # the eGPU model failed: the local one runs
  saved = store.puts[-1][1]
  assert saved["modelKey"] == KEY and saved["s"] == learned and learned[1] > 0.1
  assert lcn.learner.s == [0., 0., 0.] and lcn.learner.g == 0.
  run(lcn, lane(path=0.2), 61.)
  assert store.puts[-1][1]["modelKey"] == OTHER_KEY


def test_the_model_key():
  sha = "c" * 64
  provenance = {"local": {"sha256Full": "d" * 64}, "big": {"sha256Full": "e" * 64}}
  assert lc.model_key(True, sha, provenance) == "big:" + sha  # the chosen eGPU model (checked at its load)
  assert lc.model_key(True, None, provenance) == "big:" + "e" * 64  # the bundled one, once hashed
  assert lc.model_key(False, sha, provenance) == "local:" + "d" * 64
  for bad in ({"local": {"sha256Full": None}}, {"local": {"sha256Full": "d" * 12}}, {}, None):
    assert lc.model_key(False, None, bad) is None


def test_modeld_gives_the_car_and_the_model():
  # kova_up10_1215 5부: modeld calls its record and lane change parts in kovapilot/addon/modeld.py (ModelChoice, lane_parts,
  # LaneCurvature) - the same lines there (model.chestnut, big_sha and provenance as the arguments it is given); modeld's call order
  src = (ROOT / "selfdrive/modeld/modeld.py").read_text()
  addon = (ROOT / "kovapilot/addon/modeld.py").read_text()
  assert "LCN = LaneCentering(params, car=CP.carFingerprint)" in addon
  a = addon.index("LCN.set_model_key(lane_centering_model_key(chestnut, models.big_sha, models.provenance.record()))")
  # kova_up10_1215 5부 B: + kova_meta (kovaModelMeta, our meta fields)
  b = addon.index("centering = LCN.update_modeld(sm, modelv2_send.modelV2, driver_cs, DH.lane_change_state, ALC, v_ego, kova_meta)")
  assert "self.provenance.start_hashes()" in addon[addon.index("  def running("):addon.index("  def fell_back(")] and a < b
  assert src.index("kova_models.running(model.chestnut)") < src.index("kova.lane_parts(CP, params, AutoLaneChange, NavBlinker, LaneCentering)") < \
    src.index("kova_curvature.update(sm, modelv2_send, kova_meta_send.kovaModelMeta, DH, ALC, LCN, driver_cs, v_ego, action,\n")
  header = (ROOT / "common/params_keys.h").read_text()
  assert '{"KovaLaneCenteringLearned", {PERSISTENT, JSON}},' in header


def test_the_saved_record_in_real_params(tmp_path):
  from openpilot.common.params import Params, ParamKeyType
  params = Params(str(tmp_path))
  assert params.get_type(lc.LEARNED_PARAM) == ParamKeyType.JSON
  params.put(lc.LEARNED_PARAM, record([0.1, -0.05, 0.3], n=(1.5, 0., 600.)), block=True)
  lcn, _ = low(store=params)
  assert lcn.learner.s == [0.1, -0.05, 0.3] and lcn.learner.n == [1.5, 0., 600.]
  run(lcn, lane(path=0.2), 60.)  # saved at the minute (without waiting for the write) and never raised
  assert lcn.stored == record(lcn.learner.s, lcn.learner.n) and lcn.learner.s[1] > -0.05


# *** broken model output ***

@pytest.mark.parametrize("why,kw", (
  ("3 lane lines", {"lines": 3}), ("3 line probabilities", {"probs": 3}), ("1 road edge", {"edges": 1}),
  ("32 points", {"points": 32}), ("NaN", {"nan": True})))
def test_broken_model_output_takes_it_out_over_3_s(why, kw):
  lcn, _ = low([0.1] * 3)
  for _ in range(5 * SECOND):
    held = modeld_step(lcn, model_msg(k=K))
  assert held == pytest.approx(shift_curvature(1., 0.1, 15.))
  out = [modeld_step(lcn, model_msg(k=K, **kw)) for _ in range(4 * SECOND)]
  assert all(x == 0. for x in out[59:]) and lcn.learner.g == 0., why
  assert lcn.learner.s == [0.1] * 3 and lcn.shape_ok == (why == "NaN")


def test_a_nan_curvature_or_too_few_lines_give_0():
  lcn, held = _engaged()
  out = run(lcn, lane(k=K, model_curvature=float("nan")), 4.)
  assert all(x == 0. for x in out[59:])
  lcn, _ = low([0.1] * 3)
  for _ in range(5 * SECOND):
    modeld_step(lcn, model_msg(k=K))
  assert modeld_step(lcn, model_msg(lines=2)) == 0.  # without the ego lines: 0 in that frame (as the correction above)



def test_low_speed_car_offset_gate_stays_at_previous_limit():
  controller, _ = low(s=(0.20, 0.20, 0.20))
  outputs = run(controller, lane(car=0.90, path=-0.45, kph=20.0), 12.0)
  assert all(out == 0.0 for out in outputs)
  assert controller.learner.s == [0.20, 0.20, 0.20]
