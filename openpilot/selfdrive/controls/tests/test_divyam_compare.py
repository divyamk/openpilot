from dataclasses import replace

import numpy as np
import pytest

from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN
from openpilot.common.realtime import DT_MDL

from openpilot.tools.longitudinal_maneuvers.divyam_compare import (
  ACTUATOR_DELAY, ALL_SCENARIOS, BASELINE, MPC_PATH, REPO_ROOT, SCENARIOS, SolverMonitor, git, integrate_ego, load_mpc, run_scenario,
)


@pytest.mark.parametrize("speed,accel,dt,expected", [
  (1., -2., 1., (0.25, 0.)),
  (1., -2., 0.25, (0.1875, 0.5)),
  (0., -2., 1., (0., 0.)),
  (1., 2., 1., (2., 3.)),
])
def test_point_mass_stops_without_reversing(speed, accel, dt, expected):
  assert integrate_ego(0., speed, accel, dt) == pytest.approx(expected)


def test_lead_acceleration_matches_frozen_speed_profiles():
  for scenario in ALL_SCENARIOS:
    for t in (0.25, 5.25, 8.25, 13.25):
      derivative = (scenario.speed(t + 0.0001) - scenario.speed(t)) / 0.0001
      assert derivative == pytest.approx(scenario.acceleration(t), abs=1e-8)


def test_solver_error_count_survives_controller_reset():
  class NativeSolver:
    def __init__(self):
      self.status = 1

    def solve(self):
      return self.status

    def reset(self):
      self.status = 0

  monitor = SolverMonitor(NativeSolver())
  assert monitor.solve() == 1
  monitor.reset()
  assert monitor.solve() == 0
  assert monitor.statuses == {1: 1, 0: 1}


def test_native_disabled_path_and_repetition_match_baseline():
  baseline = load_mpc("comparison_test_baseline", git("show", f"{BASELINE}:{MPC_PATH}") + "\n")
  candidate = load_mpc("comparison_test_candidate", (REPO_ROOT / MPC_PATH).read_text())
  scenario = replace(SCENARIOS[2], duration=1.)
  reference = run_scenario(baseline, scenario, candidate=False)
  repeated = run_scenario(baseline, scenario, candidate=False)
  disabled = run_scenario(candidate, scenario, candidate=False)
  for result in (reference, repeated, disabled):
    assert result["completed"]
    assert result["solver_errors"] == 0
    assert not result["collision"]
    requested = [row["requested_accel_mps2"] for row in result["trace"]]
    assert all(ACCEL_MIN <= a <= ACCEL_MAX for a in requested)
    delay_steps = round(ACTUATOR_DELAY / DT_MDL)
    expected_applied = [0.] * delay_steps + requested[:-delay_steps]
    np.testing.assert_allclose([row["applied_accel_mps2"] for row in result["trace"]], expected_applied, atol=1e-10, rtol=0.)
  for key in ("gap_m", "ego_speed_mps", "requested_accel_mps2", "applied_accel_mps2"):
    expected = [row[key] for row in reference["trace"]]
    np.testing.assert_allclose([row[key] for row in repeated["trace"]], expected, atol=1e-9, rtol=0.)
    np.testing.assert_allclose([row[key] for row in disabled["trace"]], expected, atol=1e-9, rtol=0.)
