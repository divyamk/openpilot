# Divyam's MVL feature port

This branch adds selected Eyezenheim control changes to MVL for a comma four and an 11th-generation Honda Accord Hybrid.

## Source versions

- MVL base: `b1e81e15580e9a5455cfe9a40f5275efe04b5885`, branch `sp-honda-dev-202608`.
- Feature source: `eyezenheim2/openpilot` at `88c7550e07290fa70d640984b98d15c6137e51b9`. Both source branches pointed to this commit when inspected.
- Honda vehicle code remains MVL's pinned `opendbc` commit `0a12a896c4725986aee821aec5e4207654ef08e1`.

The source comparison is https://github.com/mvl-boston/openpilot/compare/b1e81e15580e9a5455cfe9a40f5275efe04b5885...eyezenheim2:88c7550e07290fa70d640984b98d15c6137e51b9.

## Controls

New toggles appear in the comma four Developer settings and the sunnylink Developer page. All three default off.

| Control | Behavior |
| --- | --- |
| Planted steering | Applies Eyezenheim's PID gains, target smoothing, low-speed wobble filter, driver-opposition torque reduction, and turn-unwind logic. |
| Comma acceleration boost | Selects the personality-based acceleration boost. With it off, MVL's existing boost selection remains in use. |
| Stop-line assist | Adjusts an existing model-planned stop in Experimental Mode. Converts a model-planned rolling stop only when a recent Honda camera stop-sign message confirms it. |

The MPC also uses valid model-predicted lead acceleration trajectories when openpilot controls longitudinal motion. Missing or invalid predictions use the existing lead extrapolation. The stock ACC path does not receive model predictions. The MPC solver iteration limit changes from 10 to 20, as in the source port.

## Existing setup

The intended setup is comma four, Crumbly Cheddar selected through MVL's existing model manager, Blendful on, SPLC off, Alpha longitudinal on, and Experimental Mode on. This branch does not write those settings or change the model runner. It adds no model weights or Chestnut dependency. Switching branches does not constitute verification of the selected model or settings on the device.

Planted steering modifies the PID controller downstream of the model's curvature request. Blendful's existing curvature processing stays in place. The shared Accord 11G configuration uses PID; this port does not select a different controller by model year.

## Changes from the feature source

The port preserves MVL's newer cruise acceleration limits and Honda vehicle-code fixes. It excludes Eyezenheim's model bundling, fixed-steering-ratio overrides, traffic visualization, narration, weather, USB audio, and reverted turn-slowdown experiment.

A small Honda sign decoder publishes only actual camera sign messages. Each payload contains its original CAN-message timestamp. Repeated object messages cannot refresh an old sign. The decoder is scoped to `HONDA_ACCORD_11G`; it does not supply forward radar tracks to the planner.

Stop assist clears its state on driver override, disengagement, inactive longitudinal control, disablement, or invalid model trajectories. A latched stop sign supplies low-speed stopping intent to the longitudinal controller. These changes address integration issues in the source implementation.

## Limits

Stop-line assist depends on the model's planned trajectory. It is not an independent traffic-light detector. Honda stop-sign decoding uses the source fork's reverse-engineered bus 2 message `0x35E`, byte 2, value 121. This has not been confirmed from this car's logs.

A stop-sign hold releases after about one second and returns control of acceleration to the existing planner. It does not decide right of way or whether an intersection is clear. The added braking remains subject to acceleration, jerk, actuator, and safety limits. No stopping-distance guarantee follows from the target calculation.

The local checks are development checks. No software was installed on the car, and no road test or comma-four runtime-latency measurement was performed. Bench and offline replay validation remain appropriate before evaluating driving behavior.

## Verification

The companion `divyam-verification.md` records commands, results, and remaining coverage limits for the published revision.
