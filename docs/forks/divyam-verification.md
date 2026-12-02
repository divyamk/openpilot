# Verification of the MVL feature port

Verified on December 1, 2026, on Apple Silicon macOS with Python 3.12.13 in the clone's isolated `.venv`.

## Results

- Native parameter library, messaging extensions, and longitudinal MPC solver built successfully.
- The compiled `AcadosOcpSolverCython` initializes and runs in the lead-prediction and planner integration tests.
- Combined suite: 123 passed, 1 skipped, 23 maneuver subtests passed.
- Focused feature tests account for 78 passes. Settings compilation and schema tests account for 43 passes. Two existing maneuver tests account for the remaining passes.
- Ruff and `git diff --check` passed.
- Model code, model selection files, `.gitmodules`, and the Honda `opendbc_repo` pointer match the MVL base.

## Reproduce

These commands assume the pinned submodules are initialized and the repository's native build and test dependencies are available in `.venv`.

```sh
export PATH="$PWD/.venv/bin:$PATH"
export PYTHONPATH=.:opendbc_repo:msgq_repo:rednose_repo:tinygrad_repo
scons --minimal -j4 openpilot/common/libparams_c.dylib msgq_repo/msgq/ openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/
python -m pytest -q \
  openpilot/selfdrive/controls/tests/test_planted_gates.py \
  openpilot/selfdrive/controls/tests/test_lead_prediction.py \
  openpilot/selfdrive/controls/tests/test_stop_line_assist.py \
  openpilot/selfdrive/controls/tests/test_divyam_planner.py \
  openpilot/sunnypilot/sunnylink/tests/test_compile_settings_ui.py \
  openpilot/sunnypilot/sunnylink/tests/test_settings_schema.py \
  openpilot/selfdrive/test/longitudinal_maneuvers/test_longitudinal.py
```

The `.dylib` build target above is for macOS. Linux uses `.so`.

Local run logs remain in `.context/native-build-final.log` and `.context/final-tests.log`. The initial build required adding setuptools and zstandard to the isolated environment. No project dependency file changed.

## Coverage

Steering tests exercise disabling and restoring stock behavior, wobble attenuation, higher-speed and curved-road behavior, driver opposition, unwind behavior, state reset, and torque bounds.

Lead tests exercise missing and nonfinite predictions, low confidence, predicted pull-away, hard-braking fallback, acceleration caps, and actual native solver calls. Boost tests cover personality settings, malformed trajectories, and reset behavior.

Stopping tests exercise real sign-message extraction, stale and future timestamps, unrelated CAN frames, model-planned full stops, sign-confirmed rolling stops, hold and release, driver overrides, inactive control, nearer leads, invalid model trajectories, and no added acceleration. Planner integration tests exercise stop intent, stock-longitudinal bypass, preserved MVL boost selection, and cruise acceleration limits.

## Remaining limits

These tests do not establish comma-four inference or solver latency, physical braking distances, Honda sign-message behavior on this particular car, or road performance. No device installation or road test occurred. The comma-four settings code was checked statically; the UI was not visually exercised on hardware.

Independent code review found no blocking defect. Its comment findings were corrected. An early review used an intermediate test file with a stubbed solver; the final run above uses the actual compiled solver. No cross-vendor reviewer or cursor-team-kit deslop tool was available. Manual diff review, comment review, and Ruff were used.
