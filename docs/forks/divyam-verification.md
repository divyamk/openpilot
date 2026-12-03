# Verification of the repaired MVL Accord branch

Verified December 2, 2026, on Apple Silicon macOS with Python 3.12.13 in the clone's isolated `.venv`. This report supersedes the original port's verification at `32369cc1`.

## Revisions

- MVL comparison: `b1e81e15580e9a5455cfe9a40f5275efe04b5885`.
- Failing original-port regression tests: `76266ce04`.
- Steering repair: `90874ecba`.
- Integrated longitudinal, stopping, settings and replay repair: `605a52e4c3f2335a90b0816db98a9fc24922a7e7`.
- Honda opendbc remains `0a12a896c4725986aee821aec5e4207654ef08e1`.

## Results

- Fifteen behavior regressions failed on the original production code before repairs. All now pass. When future prediction was removed, its two regressions were migrated to paired full-planner tests proving conflicting future forecasts do not change commands for the same observed lead.
- Native parameter library, messaging extensions and longitudinal MPC solver built successfully. The generated MPC cap is 10, matching MVL.
- Combined native suite: **350 passed, 2 skipped, 1 deselected; 23 maneuver subtests passed**. The actual compiled solver is used.
- All-off planner parity: **1,600 cycles**, comparing the original pinned MVL planner and MPC with the repaired planner, using both MVL boost selections. Acceleration and trajectories agree within `1e-9`; stop intent and selected source agree. Cases include lead loss, slowdown, gas override, disengagement, standstill and Experimental Mode changes.
- All-off steering parity: **1,000 cycles**, comparing actual pinned MVL PID source. Commands, targets and recorded PID state match exactly in the defined fixtures.
- Retained full planner/LongControl stop regression: a synthetic 20 m stop finishes at 20.1145 m, with one approach-to-stop transition, zero added boost and 22.6 seconds of stable hold. It runs 20 Hz planning and 100 Hz control on a clipped point mass without additional actuator delay, camera inference or Honda CAN actuation.
- Synthetic following comparison: **60 runs / 22,400 native MPC steps**, zero simulated collisions and solver errors. See [the full measurements](divyam-measurements.md) and [aggregate JSON](divyam-measurements-summary.json), including the failed comfort target and response tradeoffs.
- Ruff passed for all 23 changed Python files; `git diff --check` passed.
- Model code, model selection, `.gitmodules`, Honda vehicle code and the opendbc submodule pointer match the pinned MVL base. No models or extra hardware were added.

## Reproduce the software suite

These commands assume initialized pinned submodules, repository build dependencies and the pinned MVL Git object. The optional schema validator used locally was `jsonschema==4.25.1`; `pycryptodome==3.23.0` was added from the repository lock to run existing suites. These changes were confined to `.venv`, with no project dependency edits.

```sh
export PATH="$PWD/.venv/bin:$PATH"
export PYTHONPATH=.:opendbc_repo:msgq_repo:rednose_repo:tinygrad_repo
scons --minimal -j4 openpilot/common/libparams_c.dylib msgq_repo/msgq/ openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/
python -m pytest -q -rs \
  openpilot/selfdrive/controls/tests/test_planted_gates.py \
  openpilot/selfdrive/controls/tests/test_steering_repair.py \
  openpilot/selfdrive/controls/tests/test_lead_prediction.py \
  openpilot/selfdrive/controls/tests/test_stop_line_assist.py \
  openpilot/selfdrive/controls/tests/test_divyam_planner.py \
  openpilot/selfdrive/controls/tests/test_divyam_regressions.py \
  openpilot/selfdrive/controls/tests/test_longitudinal_repair.py \
  openpilot/selfdrive/controls/tests/test_planner_parity.py \
  openpilot/selfdrive/controls/tests/test_honda_signs.py \
  openpilot/selfdrive/controls/tests/test_divyam_settings.py \
  openpilot/selfdrive/controls/tests/test_divyam_compare.py \
  openpilot/sunnypilot/sunnylink/tests/test_compile_settings_ui.py \
  openpilot/sunnypilot/sunnylink/tests/test_settings_schema.py \
  openpilot/sunnypilot/sunnylink/tests/test_settings_changes.py \
  openpilot/sunnypilot/sunnylink/tests/test_capabilities.py \
  openpilot/cereal/messaging/tests/test_services.py \
  openpilot/common/tests/test_params.py \
  openpilot/selfdrive/controls/tests/test_latcontrol.py \
  openpilot/system/manager/test/test_manager.py \
  openpilot/selfdrive/test/longitudinal_maneuvers/test_longitudinal.py \
  -k 'not test_set_params_with_default_value'
```

The `.dylib` target is for macOS; Linux uses `.so`. The measurement report has the separate comparison command. Local detailed logs are `.context/repair-native-build.log`, `.context/repair-final-tests.log`, `.context/repair-repros.log`, `.context/repair-ruff.log` and `.context/repair-measurements.json`.

## Coverage and exclusions

Steering tests cover compound turns, steady convergence, symmetric reversals, synthetic wobble attenuation, driver opposition/recovery, no active gain switching, integral reset, Accord PID scope and diagnostics. These are controller-input tests, not a measured Honda steering plant.

Stop tests cover 33-point trajectories, small negative jitter, substantial invalidity/staleness, near-standstill continuity, model departure, pedal cancellation/release, event reuse and bounded handoff. Decoder tests use native DBC parsing with bus offsets, short/corrupt packets, counters, brief events and periodic sign codes. The production verified-car allowlist is empty; synthetic CAN packets do not verify the real Accord encoding.

Planner/boost tests cover actual native solver use, forecast independence, following-time selection, braking/stop/curve suppression, nonfinite input, configuration application, lifecycle reset and runtime capability gating. Replay-clock tests use recorded-time fixtures with the repository's `REPLAY=1` path; no real recorded route was replayed.

Settings tests cover generated UI schema, parameter defaults, capabilities, process gating and supported/unsupported conditions. They do not visually exercise comma-four hardware.

The two skipped tests are the parameterized maneuver base class and the repository's already-disabled flaky manager clean-exit test. The deselected manager default-parameter test calls `manager.main()` in PREPAREONLY mode, preparing all processes and model dependencies beyond this partial desktop build. Manager configuration and parameter/default tests ran, but the full manager preparation lifecycle did not.

The two parity fixtures and the integrated stop fixture emit an existing straight-road SmartCruiseControl divide-by-zero warning while computing the infinite curve speed limit. Both MVL and candidate output comparisons pass; no change to that upstream code is included. The native build also prints the existing CasADi compatibility notice; compilation and solver tests pass with the installed version.

The 23 existing maneuver subtests exercise baseline behavior; they are not evidence that every new feature runs on a vehicle. New feature tests and the separate candidate-enabled comparison supply their own evidence.

## Review and interpretation

Independent review found and corrected an unsupported-vehicle stop-assist gate and replay timestamp handling during this repair. Final code review found no remaining proven blocker in the reviewed scope. This is an engineering review result, not proof of universal safety. Cross-vendor reviewer models and cursor-team-kit were unavailable; independent same-family review, manual comment/diff review and Ruff were used.

The original `32369cc1` verification reported 123 passing tests and no blocking review defect. Those checks ran, but missed the later-reproduced failures. That conclusion is superseded, not retained as evidence that the original port was safe.

The routine comfort target remains **unmet**: about 3% lower synthetic P95 jerk versus the planned 15%. Routine additional-braking response is 50 ms later. The specified urgent cases retain response timing and improve minimum gaps, while the stopped case has slightly worse peak jerk. These tradeoffs are reported rather than collapsed into a claim that braking is universally smoother.

No comma-four timing, actual Crumbly inference/lead-acquisition measurement, actual CAN validation, hardware UI check, road test or device installation occurred. All added controls default off, existing saved values remain, and all-off comparison is available. Do not treat the original defective `32369cc1` as a recommended rollback; the unchanged pinned MVL baseline is the software comparison point. Vehicle deployment and physical validation remain separate work.
