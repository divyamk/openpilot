#!/usr/bin/env python3
"""Offline, synthetic MPC comparison. This never connects to or commands a vehicle."""
import argparse
from collections import Counter, deque
from dataclasses import asdict, dataclass
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import platform
import subprocess
import time
from types import ModuleType, SimpleNamespace as NS

import numpy as np

from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan
from openpilot.selfdrive.modeld.constants import ModelConstants

REPO_ROOT = Path(__file__).resolve().parents[3]
MPC_PATH = "openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py"
BASELINE = "b1e81e15580e9a5455cfe9a40f5275efe04b5885"
ACTUATOR_DELAY = 0.30
PERSONALITY = log.LongitudinalPersonality.standard
BRAKING_THRESHOLD = -0.1
NUMERIC_TOLERANCE = 1e-6


@dataclass(frozen=True)
class Scenario:
  name: str
  duration: float
  ego_speed: float
  initial_gap: float
  times: tuple[float, ...]
  lead_speeds: tuple[float, ...]
  forecast: str
  event_time: float
  model_probability: float = 1.0
  filtered_probability: float = 1.0

  def speed(self, t: float) -> float:
    return float(np.interp(t, self.times, self.lead_speeds))

  def acceleration(self, t: float) -> float:
    index = int(np.searchsorted(self.times, t, side="right") - 1)
    if index < 0 or index >= len(self.times) - 1:
      return 0.
    return (self.lead_speeds[index + 1] - self.lead_speeds[index]) / (self.times[index + 1] - self.times[index])

  def prediction(self, t: float) -> list[float]:
    if self.forecast == "perfect_future":
      return [self.acceleration(t + dt) for dt in ModelConstants.LEAD_T_IDXS]
    if self.forecast == "false_pullaway":
      return [0., 2., 2., 2., 2., 2.]
    if self.forecast == "false_braking":
      return [0., -2., -2., -2., -2., -2.]
    raise ValueError(self.forecast)


# Freeze these inputs before looking at results; changes require a new protocol version.
SCENARIOS = (
  Scenario("routine_slowdown", 22., 20., 35., (0., 6., 12., 22.), (20., 20., 14., 14.), "perfect_future", 6.),
  Scenario("abrupt_braking", 18., 20., 35., (0., 6., 10., 18.), (20., 20., 6., 6.), "perfect_future", 6.),
  Scenario("stopped_false_pullaway", 18., 20., 86., (0., 18.), (0., 0.), "false_pullaway", 0.),
  Scenario("low_confidence_false_braking", 18., 20., 35., (0., 18.), (20., 20.), "false_braking", 0., 0.05, 0.6),
  Scenario("lead_restart", 18., 0., 6., (0., 4., 12., 18.), (0., 0., 10., 10.), "perfect_future", 4.),
)


SUPPLEMENTAL_SCENARIOS = (
  Scenario("high_confidence_false_braking", 18., 20., 35., (0., 18.), (20., 20.), "false_braking", 0.),
)
ALL_SCENARIOS = (*SCENARIOS, *SUPPLEMENTAL_SCENARIOS)


def git(*args: str) -> str:
  return subprocess.check_output(["git", "-C", str(REPO_ROOT), *args], text=True).strip()


def source_hash(source: str | bytes) -> str:
  return hashlib.sha256(source.encode() if isinstance(source, str) else source).hexdigest()


def load_mpc(name: str, source: str) -> ModuleType:
  module = ModuleType(name)
  module.__file__ = str(REPO_ROOT / MPC_PATH)
  exec(compile(source, module.__file__, "exec"), module.__dict__)
  return module


class SolverMonitor:
  """Count native solver status before LongitudinalMpc can reset it."""
  def __init__(self, solver):
    self.solver = solver
    self.statuses = Counter()

  def __getattr__(self, key):
    return getattr(self.solver, key)

  def solve(self):
    status = int(self.solver.solve())
    self.statuses[status] += 1
    return status


def integrate_ego(x: float, v: float, a: float, dt: float) -> tuple[float, float]:
  # Integrate to the stop time when braking would otherwise reverse the point mass.
  travel_time = min(dt, -v / a) if a < 0. and v + a * dt < 0. else dt
  return x + v * travel_time + 0.5 * a * travel_time ** 2, max(0., v + a * dt)


def run_scenario(module, scenario: Scenario, candidate: bool) -> dict:
  mpc = module.LongitudinalMpc()
  mpc.solver = SolverMonitor(mpc.solver)
  delay_steps = round(ACTUATOR_DELAY / DT_MDL)
  assert abs(delay_steps * DT_MDL - ACTUATOR_DELAY) < 1e-9
  commands = deque([0.] * delay_steps)
  ego_x, ego_v, ego_a, lead_x = 0., scenario.ego_speed, 0., scenario.initial_gap
  trace = []
  executions_ms = []
  native_ms = []
  previous_applied = 0.

  for frame in range(round(scenario.duration / DT_MDL)):
    t = frame * DT_MDL
    lead_v = scenario.speed(t)
    radar_lead = NS(present=True, dRel=lead_x - ego_x, vLead=lead_v, aLeadK=scenario.acceleration(t),
                    aLeadTau=0.3, modelProb=scenario.filtered_probability)
    radar = NS(leadOne=radar_lead, leadTwo=NS(present=False))

    start = time.perf_counter_ns()
    mpc.set_weights(prev_accel_constraint=ego_v > 0.01, personality=PERSONALITY)
    mpc.set_cur_state(ego_v, ego_a)
    if candidate:
      mpc.update(radar, personality=PERSONALITY, comfort_following=True)
    else:
      mpc.update(radar, personality=PERSONALITY)
    requested = float(np.clip(get_accel_from_plan(mpc.v_solution, mpc.a_solution, module.T_IDXS,
                                                action_t=ACTUATOR_DELAY + DT_MDL), ACCEL_MIN, ACCEL_MAX))
    executions_ms.append((time.perf_counter_ns() - start) / 1e6)
    native_ms.append(mpc.solve_time * 1e3)
    if not np.isfinite(requested):
      raise RuntimeError(f"Nonfinite acceleration in {scenario.name} at {t}")

    commands.append(requested)
    delayed = commands.popleft()
    new_x, new_v = integrate_ego(ego_x, ego_v, delayed, DT_MDL)
    applied = (new_v - ego_v) / DT_MDL
    lead_x += 0.5 * (lead_v + scenario.speed(t + DT_MDL)) * DT_MDL
    gap = lead_x - new_x
    trace.append({
      "time_s": round(t + DT_MDL, 8), "command_time_s": round(t, 8), "gap_m": gap, "ego_speed_mps": new_v,
      "lead_speed_mps": scenario.speed(t + DT_MDL), "requested_accel_mps2": requested,
      "applied_accel_mps2": applied, "applied_jerk_mps3": (applied - previous_applied) / DT_MDL,
    })
    ego_x, ego_v, ego_a, previous_applied = new_x, new_v, applied, applied
    if gap <= 0.:
      break

  def onset(key, threshold, above=False):
    for sample in trace:
      if (sample[key] > threshold) if above else (sample[key] < threshold):
        timestamp = sample["command_time_s"] if key == "requested_accel_mps2" else sample["time_s"]
        return timestamp - scenario.event_time
    return None

  pre_event = [x["requested_accel_mps2"] for x in trace if scenario.event_time - 0.5 <= x["command_time_s"] < scenario.event_time]
  pre_event_accel = float(np.median(pre_event)) if pre_event else 0.
  braking_event = scenario.acceleration(scenario.event_time) < 0. or scenario.ego_speed > scenario.speed(0.)
  response = [x["command_time_s"] - scenario.event_time for x in trace
              if x["command_time_s"] >= scenario.event_time and x["requested_accel_mps2"] < pre_event_accel + BRAKING_THRESHOLD]
  additional_braking = response[0] if response and braking_event else None
  status_counts = {str(k): v for k, v in sorted(mpc.solver.statuses.items())}
  return {
    "scenario": scenario.name, "side": "candidate" if candidate else "baseline",
    "steps": len(trace), "completed": len(trace) == round(scenario.duration / DT_MDL),
    "collision": any(x["gap_m"] <= 0. for x in trace), "min_gap_m": min(x["gap_m"] for x in trace),
    "min_ego_speed_mps": min(x["ego_speed_mps"] for x in trace),
    "final_ego_speed_mps": trace[-1]["ego_speed_mps"], "final_gap_m": trace[-1]["gap_m"],
    "max_speed_deficit_mps": max(max(0., x["lead_speed_mps"] - x["ego_speed_mps"]) for x in trace),
    "p95_abs_applied_jerk_mps3": float(np.percentile([abs(x["applied_jerk_mps3"]) for x in trace], 95)),
    "max_abs_applied_jerk_mps3": max(abs(x["applied_jerk_mps3"]) for x in trace),
    "min_applied_accel_mps2": min(x["applied_accel_mps2"] for x in trace),
    "braking_onset_relative_s": onset("requested_accel_mps2", BRAKING_THRESHOLD),
    "post_event_braking_response_s": additional_braking,
    "pullaway_relative_s": onset("ego_speed_mps", 0.3, above=True) if scenario.ego_speed == 0. else None,
    "solver_status_counts": status_counts, "solver_errors": sum(v for k, v in mpc.solver.statuses.items() if k != 0),
    "execution_ms": {str(p): float(np.percentile(executions_ms, p)) for p in (50, 95, 99, 100)},
    "native_solver_ms": {str(p): float(np.percentile(native_ms, p)) for p in (50, 95, 99, 100)},
    "trace": trace,
  }


def summarize(runs: list[dict]) -> dict:
  result = {}
  for scenario in ALL_SCENARIOS:
    sides = {side: [r for r in runs if r["scenario"] == scenario.name and r["side"] == side]
             for side in ("baseline", "candidate")}
    medians = {}
    for side, values in sides.items():
      medians[side] = {
        key: float(np.median([v[key] for v in values]))
        for key in ("min_gap_m", "p95_abs_applied_jerk_mps3", "max_abs_applied_jerk_mps3", "min_applied_accel_mps2",
                    "min_ego_speed_mps", "max_speed_deficit_mps", "final_ego_speed_mps", "final_gap_m")
      }
      for key in ("braking_onset_relative_s", "post_event_braking_response_s", "pullaway_relative_s"):
        medians[side][key] = values[0][key]
      medians[side]["collision"] = any(v["collision"] for v in values)
      medians[side]["solver_errors"] = sum(v["solver_errors"] for v in values)
      p99s = [v["execution_ms"]["99"] for v in values]
      medians[side]["execution_p99_ms_median_range"] = [float(np.median(p99s)), min(p99s), max(p99s)]
      medians[side]["repeat_max_gap_difference_m"] = max(abs(v["min_gap_m"] - values[0]["min_gap_m"]) for v in values)

    a, b = medians["baseline"], medians["candidate"]
    jerk = a["p95_abs_applied_jerk_mps3"]
    change = None if jerk < NUMERIC_TOLERANCE else 100. * (jerk - b["p95_abs_applied_jerk_mps3"]) / jerk
    result[scenario.name] = {
      **medians, "p95_jerk_reduction_percent": change,
      "routine_15_percent_goal_met": bool(change is not None and change >= 15.) if scenario.name == "routine_slowdown" else None,
      "candidate_min_gap_not_worse": b["min_gap_m"] >= a["min_gap_m"] - NUMERIC_TOLERANCE,
    }
  return result


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--output", type=Path, required=True)
  parser.add_argument("--repetitions", type=int, default=5)
  args = parser.parse_args()
  if args.repetitions < 1:
    parser.error("--repetitions must be positive")

  mpc_path = REPO_ROOT / MPC_PATH
  generated = mpc_path.parent / "acados_ocp_long.json"
  solver_config = json.loads(generated.read_text())
  if solver_config["solver_options"]["qp_solver_iter_max"] != 10:
    raise RuntimeError("Rebuild the native MPC with the baseline 10-iteration cap before comparing")
  baseline_source = git("show", f"{BASELINE}:{MPC_PATH}") + "\n"
  candidate_source = mpc_path.read_text()
  modules = {"baseline": load_mpc("divyam_baseline_mpc", baseline_source),
             "candidate": load_mpc("divyam_candidate_mpc", candidate_source)}
  runs = []
  for repeat in range(args.repetitions):
    order = ("baseline", "candidate") if repeat % 2 == 0 else ("candidate", "baseline")
    for scenario in ALL_SCENARIOS:
      for side in order:
        run = run_scenario(modules[side], scenario, candidate=side == "candidate")
        run["repetition"] = repeat
        runs.append(run)
  if mpc_path.read_text() != candidate_source:
    raise RuntimeError("Candidate source changed during comparison; discard this run and repeat")

  spec = importlib.util.find_spec("openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.c_generated_code.acados_ocp_solver_pyx")
  binary_paths = [Path(spec.origin), *sorted((mpc_path.parent / "c_generated_code").glob("libacados_ocp_solver_long.*"))]
  report = {
    "protocol": "divyam-mpc-synthetic-v1", "candidate_feature": "ComfortFollowing enabled; observed lead only",
    "scope": "SIMULATED MPC-only, synthetic perception, no model inference, full planner, Honda actuator or vehicle validation",
    "baseline_revision": BASELINE, "candidate_head": git("rev-parse", "HEAD"),
    "baseline_source_sha256": source_hash(baseline_source), "candidate_source_sha256": source_hash(candidate_source),
    "native_binaries_sha256": {str(p.relative_to(REPO_ROOT)): source_hash(p.read_bytes()) for p in binary_paths if p.is_file()},
    "generated_solver_sha256": source_hash(generated.read_bytes()), "qp_solver_iter_max": 10,
    "environment": {"platform": platform.platform(), "python": platform.python_version(), "numpy": np.__version__,
                    "cpu_count": os.cpu_count(), "load_average_at_end": os.getloadavg()},
    "assumptions": {"dt_s": DT_MDL, "actuator_fifo_delay_s": ACTUATOR_DELAY, "personality": "standard",
                    "accel_limits_mps2": [ACCEL_MIN, ACCEL_MAX], "lead_accel_tau": 0.3,
                    "plant": "point mass, exact bounded acceleration after fixed delay, speed clipped at zero",
                    "forecast": "forecasts retained for comparison with rejected prototypes; neither final side consumes model predictions",
                    "timing": "includes weights/state/native MPC/action extraction and monitoring; excludes perception/full planner"},
    "scenario_definitions": [asdict(s) for s in SCENARIOS],
    "supplemental_scenario_definitions": [asdict(s) for s in SUPPLEMENTAL_SCENARIOS], "repetitions": args.repetitions,
    "summary": summarize(runs), "runs": runs,
  }
  args.output.parent.mkdir(parents=True, exist_ok=True)
  args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
  print(json.dumps(report["summary"], indent=2, allow_nan=False))
  if any(run["solver_errors"] or run["collision"] or not run["completed"] for run in runs):
    raise SystemExit(1)


if __name__ == "__main__":
  main()
