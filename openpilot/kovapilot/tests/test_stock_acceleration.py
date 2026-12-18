from openpilot.cereal import log
from openpilot.kovapilot.config import upstream_v10
from openpilot.kovapilot.longitudinal.free_accel import RaiseState
from openpilot.kovapilot.tests.test_free_road_raise import drive as drive_free_road
from openpilot.kovapilot.tests.test_recovery_free_raise import drive as drive_recovery


def test_default_follows_a_model_that_holds_speed():
  assert upstream_v10.ACCEL_BOOST
  def steady_path(t, sm):
    model = sm["modelV2"]
    model.position.x = [sm["carState"].vEgo * horizon for horizon in model.position.t]

  rows = drive_free_road(seconds=8.0, model_accel=0.0, personality=log.LongitudinalPersonality.relaxed, event=steady_path)
  assert all(row[-1] == RaiseState.off for row in rows)
  assert max(abs(row[2]) for row in rows) < 0.01


def test_stock_acceleration_keeps_the_recovery_cap(monkeypatch):
  # Replay the same lead-free inputs, including a 60 km/h restriction and its end.
  inputs = {"seconds": 25.0, "open_loop_v": lambda t: (75.0 if t < 12.0 else 60.0) / 3.6}
  stock = drive_recovery(**inputs)
  with monkeypatch.context() as legacy:
    legacy.setattr(upstream_v10, "ACCEL_BOOST", False)
    before = drive_recovery(**inputs)

  assert [(row.cap, row.recovery) for row in stock] == [(row.cap, row.recovery) for row in before]
  assert any(row.recovery and row.cap is not None for row in stock)
  assert all(row.raise_state == RaiseState.off for row in stock)
  assert any(row.recovery and row.raise_state == RaiseState.raising for row in before)
