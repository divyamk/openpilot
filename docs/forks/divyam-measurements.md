# Synthetic following comparison

This protocol evaluates the MPC following-policy change on a simplified closed-loop plant. It does not run Crumbly Cheddar, the full longitudinal planner, stop assist, boost, Honda control messages or a real vehicle. It cannot establish actual lead-acquisition performance or comma-four timing.

## Frozen protocol

Protocol `divyam-mpc-synthetic-v1` was selected before viewing results.

- Baseline Python MPC source is loaded verbatim from MVL commit `b1e81e15580e9a5455cfe9a40f5275efe04b5885`.
- Candidate source is loaded from the working tree with ComfortFollowing explicitly enabled. Both source hashes, current HEAD and native binary hashes are recorded.
- Both sides use the same native solver rebuilt with the MVL 10-iteration cap.
- The simulation runs at 20 Hz, standard personality, with a declared 0.30-second FIFO actuator delay.
- The plant is a point mass with bounded acceleration and zero-clipped speed. It is not an identified Honda actuator model.
- Forecast assumptions are retained for comparison with rejected prototypes. The final observed-only candidate and baseline consume no future model prediction. Earlier prototype forecasts were synthetic, with perfect future knowledge in specified cases and deliberately wrong predictions in the stress cases.
- Both sides use the repository acceleration-extraction helper and acceleration limits. No end-to-end model or cruise/stop candidate selection is included.
- Five repetitions alternate which side runs first. Native return codes and collisions are counted. Desktop timing is diagnostic only.

| Case | Initial ego/lead speed | Gap | Lead profile | Historical prototype forecast (unused by final sides) |
| --- | --- | --- | --- | --- |
| Routine slowdown | 20 / 20 m/s | 35 m | −1 m/s² from 6 to 12 s, then 14 m/s | Perfect future |
| Abrupt braking | 20 / 20 m/s | 35 m | −3.5 m/s² from 6 to 10 s, then 6 m/s | Perfect future |
| Stopped false pull-away | 20 / 0 m/s | 86 m | Stopped throughout | Incorrect future +2 m/s² |
| Low-confidence false braking | 20 / 20 m/s | 35 m | Constant speed | Incorrect future −2 m/s², current confidence 0.05 / filtered 0.6 |
| Lead restart | 0 / 0 m/s | 6 m | +1.25 m/s² from 4 to 12 s, then 10 m/s | Perfect future |

A supplemental stress case, added explicitly to examine the conservative forecast tradeoff, repeats constant-speed following with the same false −2 m/s² forecast at high current/filtered confidence. It is separate from the frozen five-case comfort corpus and does not change its acceptance target. Minimum ego speed and maximum speed deficit quantify needless braking in this case.

Whole-event metrics include P95 absolute applied jerk, peak jerk, minimum gap, braking onset relative to the lead event, restart delay, completed steps and solver errors. Speed clipping at standstill can create artificial jerk in this simple plant; routine slowdown is the predeclared comfort case.

The routine comfort target is at least 15% lower P95 absolute applied jerk. A failed target is reported, not removed by changing the corpus. Minimum-gap comparisons use a 1e−6 m numeric tolerance. These are synthetic regression criteria, not road-safety guarantees.

## Reproduce

After rebuilding the native MPC, from the repository root:

```sh
PYTHONPATH=.:opendbc_repo:msgq_repo:rednose_repo:tinygrad_repo .venv/bin/python \
  openpilot/tools/longitudinal_maneuvers/divyam_compare.py \
  --output .context/repair-measurements.json --repetitions 5
```

The command writes complete scenario traces and provenance. It fails on collision, incomplete simulation or nonzero native solver status. It refuses a generated solver configuration with a cap other than 10 and rejects results if the candidate source changes during the run.

## Prototype results

The initial future-prediction implementation met the routine synthetic jerk target only with accurate future information. It also produced unnecessary braking when a high-confidence forecast was wrong. Two corroborated alternatives removed that false-braking behavior but did not meet the comfort target. This is evidence to guide the implementation, not a successful road-comfort claim.

| Shape | Routine P95 absolute jerk (m/s³) | Routine minimum gap (m) | Minimum ego speed with false braking forecast (m/s; simulated lead stays 20) |
| --- | ---: | ---: | ---: |
| MVL reference | 0.3446 | 23.59 | 20.000 |
| Uncorroborated future prediction | 0.2135 | 28.58 | 16.338 |
| Observed-braking gate | 0.4287 | 26.51 | 20.000 |
| Gate plus two-second preview taper | 0.3535 | 24.01 | 20.000 |

- Initial prediction: 38.1% lower routine P95 jerk, but it begins braking 3.45 seconds before the actual lead slowdown because the synthetic forecast knows the future. The false-braking stress case caused a 3.662 m/s speed deficit and peak deceleration of 1.022 m/s² while the simulated lead maintained speed.
- Observed-braking gate: routine P95 jerk is 24.4% higher than MVL, although braking starts 0.25 s after the lead event instead of 0.40 s and the minimum gap increases. Thresholds 0 and −0.1 m/s² produce the same results on these particular profiles; this does not calibrate a real sensor-noise threshold.
- Gate plus two-second taper: routine P95 jerk is 2.58% higher, braking onset matches MVL, and minimum gap improves slightly. The added preview logic did not earn a comfort claim.
- All compared cases completed with zero collisions and zero native solver errors. That does not establish correctness outside this synthetic corpus.

The initial shape used five repetitions per side with alternating order. The two follow-up prototypes used one deterministic simulation per side/case and are not timing comparisons. Native MPC timings are retained in the raw results, but no comma-four performance conclusion follows from concurrent desktop runs.

Evidence files, retained locally:

- `.context/repair-measurements-unbounded.json` and `.log`: original five-case corpus plus separate high-confidence stress case, five repetitions per side.
- `.context/repair-measurements-gate-prototype.json`: observed-braking thresholds 0 and −0.1.
- `.context/repair-measurements-preview-prototype.json`: observed-braking gate and two-second taper.

## Following-room and cost prototypes

The next prototypes kept the original observed-lead extrapolation and added 0.3 seconds of following time. At 20 m/s, this requests six additional metres. This is an explicit following-distance tradeoff, not earlier perception. The initial 35 m gap is MVL's equilibrium; the added-room variants gently create the larger gap. A separate 41 m steady diagnostic confirmed no continuing braking once the requested gap is already present.

| Shape | Routine jerk reduction versus MVL | Abrupt-braking jerk reduction | Stopped-lead jerk reduction | Restart delay |
| --- | ---: | ---: | ---: | ---: |
| C: observed lead + 0.3 s following time | 3.17% | 4.21% | 42.93% | 1.60 s |
| D: observed-braking forecast + 0.3 s | -18.44% | 2.18% | 42.93% | 1.60 s |
| E: observed lead + 0.3 s + conditional comfort cost | 6.15% | 3.57% | 42.93% | 1.70 s |

Negative reduction means worse jerk. All three fail the original 15% routine target. C is the smallest observed improvement and keeps the 1.6-second baseline restart delay. D makes routine jerk worse. E improves routine jerk only modestly and increases restart delay to 1.7 seconds; additional braking relative to the pre-event command also occurs later (0.55 s versus MVL 0.40 s and C 0.45 s). These timing metrics should not be confused with the earlier mild gap-building deceleration.

E's tested rule used a 1.5 multiplier on jerk and acceleration-change costs when estimated required deceleration was at most 0.8 m/s², tapering to baseline at 1.5 m/s², with baseline costs forced for observed lead deceleration at or below −2 m/s² or invalid/no lead. This heuristic is a tested prototype, not a physical safety guarantee. No production code was changed by these in-memory comparisons.

Additional evidence:

- `.context/repair-measurements-headway-prototype.json`: C/D and the separate settled-headway diagnostic.
- `.context/repair-measurements-comfort-cost-prototype.json`: E, cost-scale history, all frozen cases and the settled diagnostic.
- `.context/repair-measurements-unbounded-mpc.py`: exact original measured future-prediction source.

## Final selected implementation

The production change keeps MVL's observed-lead extrapolation and costs, and adds 0.3 seconds of following time when `ComfortFollowing` is enabled. It defaults off. Future model forecasts are no longer inputs to this MPC, so the final low/high-confidence false-forecast cases have the same physical outcome; this does not validate upstream perception confidence handling.

Five alternating repetitions per side completed all six cases: **60 runs, 22,400 MPC steps, zero simulated collisions and zero native solver errors**. Physical traces repeated exactly. Every candidate minimum gap was at least the baseline value in this corpus.

| SIMULATED case | MVL P95 absolute jerk (m/s³) | ComfortFollowing P95 (m/s³) | Reduction | Minimum gap MVL → candidate (m) |
| --- | ---: | ---: | ---: | ---: |
| Routine slowdown | 0.3446 | 0.3337 | 3.17% | 23.59 → 27.42 |
| Abrupt braking | 1.7027 | 1.6310 | 4.21% | 17.15 → 19.61 |
| Stopped lead | 1.0931 | 0.6239 | 42.93% | 5.58 → 5.92 |
| Lead restart | 0.4481 | 0.4393 | 1.96% | 5.9673 → 5.9679 |
| Steady lead, low/high-confidence false forecast | <0.000001 | 0.0672 | Not meaningful near zero baseline | 35.00 → 35.00 |

**The predeclared 15% routine comfort target was not met.** The change creates more following room and a small routine jerk improvement in this simulation; it does not establish that Divyam's complaint is solved.

The retained urgent-following criteria are met **only on the defined synthetic urgent cases**: abrupt braking and the stopped lead have no collision or solver error, larger minimum gaps, and the same first post-event commanded-braking response, 0.00 s on both sides at the 50 ms sample resolution. The declared 0.30 s actuator delay is identical. The routine response is 50 ms later, as detailed below; a blanket claim of no later braking across every case would be false. Real perception, planner selection and Honda actuator response remain unmeasured.

Important tradeoffs retained in the results:

- Initial mild braking begins 4.6 seconds before the routine/abrupt lead event solely to build the larger requested gap. There is no earlier lead detection. Additional braking after the routine lead event starts at 0.45 s versus MVL's 0.40 s, relative to each side's preceding acceleration command. Abrupt-event response is immediate on both sides in this synthetic input.
- The stopped-lead P95 reduction does not mean all braking is smoother: peak absolute jerk slightly increases from 13.247 to 13.377 m/s³, and both sides still reach the −3.5 m/s² limit. This MPC-only point-mass plant has no full-planner stopping state or real actuator dynamics; its near-zero final speed is not evidence of a complete vehicle stop or hold.
- With a simulated lead holding 20 m/s and a starting 35 m gap, the candidate gently opens the extra room: peak deceleration 0.115 m/s², minimum speed 19.573 m/s, and final gap 39.67 m after 18 s. Baseline stays near 20 m/s. The separate 41 m settled-headway prototype diagnostic has no meaningful braking. These outcomes are caused by gap preference, not a response to the unused false forecast.
- Restart time to exceed 0.3 m/s remains 1.60 s after the lead begins moving. The candidate's maximum speed deficit during restart grows slightly, 2.510 → 2.599 m/s, consistent with more following room.

### Provenance and validation

The run used working-tree MPC source SHA-256 `514efed75b2efe67e9a90d319edb579e3e7d6a82e87556e87e8ebf80b2a8b481`, with repository HEAD `90874ecba78fec890a50889453997ff7db22d840` at measurement time. The candidate was uncommitted at that point; the source hash identifies the measured implementation. Baseline source hash is `63b03a511d8e0a955f6abc3ef010e79e8304d5ee9fe13637741f9c13e0ca92d5`. Native binary and generated-config hashes are in `.context/repair-measurements.json`.

Both sides shared the same current native 10-iteration solver and common dependencies. This isolates the MPC policy difference; it is not a complete historical MVL-versus-fork installation comparison. The machine was macOS 27.0.1 arm64, Python 3.12.13 and NumPy 2.5.5, with other repository checks running concurrently. Per-run P99 measured MPC-call times ranged from 0.211 to 0.301 ms across both sides. Those desktop timings exclude perception and the full planner and cannot support a comma-four deadline or performance claim.

The harness's seven tests pass, covering point-mass kinematics without reverse motion, lead-profile consistency, native solver error accounting, repeatability, and the current disabled path matching the original baseline. The published [aggregate JSON](divyam-measurements-summary.json) records the final source/configuration hashes, scenario definitions and all aggregate metrics. The local `.context/repair-measurements.json` additionally contains every timestep and native return-code count. Raw run output is `.context/repair-measurements.log`.

No real route logs, comma-four runtime measurements or vehicle observations were available for this comparison.
