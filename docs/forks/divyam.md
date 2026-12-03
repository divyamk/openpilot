# Divyam's MVL Accord branch

This branch keeps MVL `sp-honda-dev-202608` as its base and adds optional steering, following and model-stop changes for the 2023 Accord Hybrid on comma four. The December 2, 2026 repairs supersede the original port at `32369cc1`; that original revision had reproducible control defects.

## Source versions

- MVL baseline: `b1e81e15580e9a5455cfe9a40f5275efe04b5885`.
- Original Eyezenheim feature source: `88c7550e07290fa70d640984b98d15c6137e51b9`.
- Honda vehicle code remains MVL's pinned `opendbc` commit `0a12a896c4725986aee821aec5e4207654ef08e1`.
- Development branch: `divyamk/openpilot`, `sp-honda-divyam`.

## Controls

Four added controls appear in comma-four and Sunnylink Developer settings. All default off; existing saved values are not overwritten. Settings take effect while the relevant control is inactive. Capability checks are enforced in the controller as well as the UI.

| Control | Current behavior |
| --- | --- |
| Planted steering | Accord 11G PID tuning, bounded target smoothing, low-speed wobble attenuation and driver-opposition torque reduction. A sustained turn request converges to its full angle; the old persistent angle multiplier is removed. |
| Comfort following | Adds 0.3 seconds to the selected following gap, with MVL's observed-lead extrapolation and solver weights. At 20 m/s this adds 6 m of requested room. It does not change lead detection. |
| Comma acceleration boost | Selects personality-based acceleration assistance, suppressed during braking, stop intent, pedal override and invalid input, and reduced as curve demand rises. With it off, MVL's existing boost selection remains in use. |
| Stop-line assist | Supports a model-planned full stop in Experimental Mode through the final low-speed approach and hold. Tiny numerical jitter no longer erases the stop; substantial invalid or stale perception causes a bounded handoff. |

All longitudinal additions require the Accord 11G fingerprint and actual openpilot longitudinal control. Planted steering requires Accord 11G PID control. The MPC iteration cap is restored to MVL's 10. Future model-lead acceleration fusion is removed: it caused false braking or worse jerk in the tested alternatives.

With all added controls off, matched tests reproduce the pinned MVL control outputs. The processing-delay reporting units correction remains. This is tested parity on specified inputs, not proof for every possible state.

## What this addresses

The steering repair retains smoothing while preventing a transient turn exit from permanently reducing a real turn. The test target is less than 1% steady-angle error within one second; synthetic low-speed request oscillations are attenuated. This does not establish the actual car's steering feel.

Comfort following gives braking more room after a lead is detected. The synthetic routine-slowdown comparison improved P95 absolute jerk by about 3%, below the original 15% target. See [the complete measurements](divyam-measurements.md) for stopped-lead results, response timing and tradeoffs. There is no demonstrated fix for a lead that the model detects late. On this pinned Accord configuration, `radarUnavailable=True`; the `radarState` service is not evidence of independent physical radar tracks.

Stop-line assist improves execution when the selected model already plans to stop. Model-based holds can resume after a sustained model departure plan. Driver gas/brake override cancels the assist, and cancellation history prevents immediate reuse of the same stop. A hypothetical verified sign hold requires driver resumption, not a one-second timer.

## Honda signs and traffic lights

**Camera-confirmed conversion of a rolling stop is unavailable.** The verified vehicle allowlist is empty, so the sign daemon and its planner subscription do not run on the Accord. The old raw byte-2/value-121 decoder is removed.

An offline candidate decoder uses the pinned DBC's `ROAD_SIGN` field (byte 3, stop value 89), actual camera-bus mapping, message length, checksum and counter checks. Event identity is separate from packet freshness, so repeated packets cannot refresh an old sign indefinitely. Synthetic decoder tests do not prove that the actual Accord emits this encoding. Synchronized CAN captures with sign, no-sign and speed-limit observations are required before adding vehicle support.

Traffic-light assistance still depends on the model planning a stop. This branch adds neither independent red/green recognition nor right-of-way judgment. It does not make signal stopping reliable in all circumstances.

## Reported setup and scope

Target setup: comma four; Crumbly Cheddar; Blendful on; SPLC off; Alpha longitudinal on; Experimental Mode on. These are the user's reported settings, not device-verified facts. The branch does not change the selected model, model runner or settings, and adds no Chestnut dependency. Blendful's upstream processing and Honda actuator/safety limits remain unchanged.

No BSM or automatic-lane-change changes are included. The Honda sign path is unrelated to forward lead detection or blind-spot monitoring.

## Evidence and remaining work

[Verification](divyam-verification.md) records native tests and exact limitations. [Measurements](divyam-measurements.md) records the frozen synthetic comparison, including rejected designs. [Plan status](divyam-fix-plan.md) distinguishes software work from outstanding measurements.

No car installation, road test, real-route replay, comma-four timing measurement or hardware UI check was performed. These driver-assistance changes still require supervision; passing desktop tests is not a vehicle validation result.
