# Divyam's MVL repair plan and implementation status

Updated December 2, 2026. Software repair implemented; native verification and publication evidence are recorded in [divyam-verification.md](divyam-verification.md). Vehicle/CAN validation and the original comfort target remain incomplete.

## Goals retained

1. Smoother following and gentler braking after lead acquisition, with separate diagnosis of late detection.
2. Steadier low-speed steering without persistent understeering or delayed turn transitions.
3. Continuous execution of model-planned light/sign stops, including the final approach and meaningful driver override.
4. Comma four alone, retaining the reported Crumbly Cheddar, Blendful-on, SPLC-off, Alpha-longitudinal-on and Experimental-Mode-on setup.

The repair compares against MVL `b1e81e15580e9a5455cfe9a40f5275efe04b5885`, originally ported at `32369cc1e102d3c5aea3b2c039bd2d30c8416222`, with unchanged opendbc `0a12a896c4725986aee821aec5e4207654ef08e1`. Work stays on `sp-honda-divyam`; no additional permanent branches or public PR are needed.

## Delivered software

| Set | Implementation and evidence | Remaining limit |
| --- | --- | --- |
| P0: reproducible failures | Fifteen regressions failed on the original production code before repair. Native solver, planner parity, stop/longcontrol integration and a frozen closed-loop MPC comparison now exercise the changes. | No real routes or measured Honda actuator response. |
| P1: controlled configuration | Four default-off settings; runtime Accord/capability gates; inactive application; bounded parameter polling; boost/filter lifecycle resets; MPC cap restored to 10. All-off planner and steering parity tests use actual pinned MVL source. | Real comma-four UI and timing not exercised. |
| P2: following and boost | ComfortFollowing adds 0.3 seconds to headway with unchanged MVL observed-lead extrapolation and costs. Future prediction fusion removed after comparing alternatives. Comma acceleration boost cannot add acceleration during braking/stopping and uses actual curvature suppression. | Routine synthetic jerk improvement is about 3%, below the 15% target. Lead acquisition remains unchanged. |
| P3: steering | Persistent WindInStop multiplier removed. Bounded smoothing, symmetric cross-zero behavior, proper mode/integral lifecycle, Accord PID scope and optional diagnostics. Tests cover compound turns and steady convergence. | Synthetic target attenuation is not measured on-car wobble reduction. |
| P4: model stops | Explicit idle/approach/hold/cancelled/handoff states; narrow jitter tolerance; model freshness/grace; continuous low-speed stopping; durable cancellation; no arbitrary 4.5 m stop offset. | Actual model stop quality and road behavior unmeasured. |
| P5: Honda signs | Candidate native-DBC decoder, bus offsets, packet integrity, retained event identity and freshness tests. Production support allowlist remains empty; daemon/subscription disabled. | Actual CAN encoding not verified. Rolling-stop conversion unavailable; diagnostic daemon mode not implemented. |
| P6: combined validation | Native build, focused regressions, relevant existing suites, independent review and reproducible simulation report. Existing branch is the publication target. | No device timing, UI, real-route replay or vehicle evaluation. |

## Design decision: following room instead of future prediction

The initial plan proposed confidence checks, timestamp association and conservative future-lead fusion. Testing did not justify retaining that design:

- Uncorroborated predictions improved the routine synthetic case with perfect future knowledge but caused needless braking when the forecast was wrong.
- Requiring observed braking removed that false-braking behavior but made routine jerk worse. Tapering the preview did not meet the comfort target.
- Adding 0.3 seconds of headway with MVL's existing extrapolation improved the tested approaches with much less code. Extra comfort-cost tuning added response/restart delay for a modest benefit.

The final implementation therefore removes the forecast API, cache and fallback heuristic entirely. `ComfortFollowing` is explicit and default off. The rejected prototypes and final comparison remain in [the measurement report](divyam-measurements.md); the failed 15% goal is not redefined as success.

## Original review coverage

| Gemini finding | Resolution |
| --- | --- |
| 1. Tiny model noise erases stop/hold | Narrow numerical tolerance plus explicit state and bounded invalid-input grace. |
| 2. Steering ratio stays reduced | Persistent ratio logic deleted; steady targets converge. |
| 3. Optimistic/stale-confidence prediction and no opt-out | Future prediction fusion deleted; optional headway setting only. |
| 4. Same sign re-latches after pedal release | Cancellation preserves consumed event identity; model cancellation requires a clear interval before rearming. |
| 5. Dropout below 1 m/s | Full-stop assist continues into the existing stopping controller. |
| 6. CAN field, bus, validation and event defects | Offline DBC candidate and integrity/event tests; actual support unavailable until verified captures. |
| 7. Boost weakens braking and ignores curves | New boost suppresses braking/stop/curve/override cases; filters reset on invalid input. MVL boost behavior is retained when the new mode is off. |
| 8. Slow cross-zero return | Unwinding includes requests crossing zero. |
| 9. Live gains, integral lifecycle and all-PID scope | Inactive application, resets, attenuation-aware integration and Accord PID scope. |
| 10. Tick-level parameter reads and solver cap | Throttled reads, state lifecycle tests, cap10. Actual device timing still pending. |
| 11. UI gates and always-running decoder | Device/Sunnylink capability gates; unsupported sign process and subscription absent. |

## Acceptance targets retained

These are project engineering targets, not a safety certification.

- **Routine following:** at least 15% lower event P95 absolute jerk on the frozen routine slowdown. **Not met** by the chosen change; report all final metrics and response tradeoffs.
- **Urgent following:** no collision or solver error in the defined suite, no degraded minimum gap beyond 1e-6 m, and no later required braking onset. The synthetic report distinguishes early gap building from post-event reaction; neither one proves road performance.
- **Steering:** less than 1% steady-target error within one second, reduced synthetic low-speed oscillation, symmetric turn transitions and no persistent target reduction. Software tests cover these; vehicle tracking remains open.
- **Stops:** no lost hold from one tiny noisy frame, no cancelled-event re-latch, and no threshold-driven brake/creep loop in the specified tests.
- **Disabled behavior:** match actual pinned MVL control outputs within declared tolerance (planner 1e-9; steering exact on the tested fixtures). Processing-delay units are an intentional non-control correction.
- **Hardware timing:** matched warm 30-minute comma-four runs with selected model, Blendful and logging. Record P50/P95/P99/max and misses against 50 ms planner and 10 ms lateral periods. Original limits remain no new attributable deadline misses and P99 added time at most 1 ms planner / 0.1 ms lateral. **Not measured.**

## Remaining sequence

1. Use real recorded routes to separate first visible lead, first usable model lead, planner braking and actual deceleration. Planner changes cannot supply a lead the model missed. Keep Crumbly as the first reference.
2. Verify the installed fingerprint/model/runner/settings, parked device UI, configuration application and actual comma-four execution time. Desktop timing is not a substitute.
3. Validate synchronized Accord CAN captures against signs, no-sign and speed-limit cases. Only then consider enabling sign-confirmed rolling-stop conversion; the current decoder is an offline candidate.
4. Evaluate actual closed-loop steering/following/stop behavior deliberately after reviewing software evidence. Publishing the branch does not install or validate it on the car.

No new hardware, model swap, safety-limit change, BSM change or automatic-lane-change work is part of this repair.
