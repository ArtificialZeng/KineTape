# When is it time to correct course?

[Interactive decisions](https://artificialzeng.github.io/KineTape/results/compass.html?lang=en) · [中文](../docs/compass.zh-CN.md) · [Proof](THEORY.md) · [Scores](scores.json) · [Protocol](protocol.md) · [Measurement packets](https://github.com/ArtificialZeng/KineTape/releases/tag/compass-1)

[![A measured offset and its enclosing disk](../docs/compass.png)](https://artificialzeng.github.io/KineTape/results/compass.html?lang=en)

A robot meets an arm for the first time. It discovers how to move a level tray, takes on a box and loses reliable information about where the box sits. **Can it decide when a single correction will cover all positions that still fit the measurements?** One drive may have developed an unknown physical bias.

## Two decisions on one arm

[Reach](../reach/README.md) uses the task goal from the first movement. A noisy 3D point, joint positions and effort readbacks reveal the motor order, signed axes and an empty-arm dynamics predictor. No training, arm model, demonstration, velocity or acceleration feed is provided. It chooses when to attempt pickup. External tracking ends before the level approach. The robot then estimates weight and offset from support efforts. In our preceding study the same four forced deliveries failed with either exploration method, even though both methods recovered all orders.

This study adds a second decision **while carrying**. The known class remains a fixed-base serial hinge arm. It knows port count, units, gravity, the support square, pickup and delivery targets and the clock. The simulator selects a well-conditioned level starting pose. A fixed servo, prescribed approach, transfer duration and a single correction opportunity remain. Computation time is excluded from simulated time.

- Subtract the estimated empty-arm response and the effect of carrying the measured mass at the tray origin. Each joint's remaining response gives a strip of plausible horizontal offsets. Widths use that joint's residuals during the first reach.
- The robot allows any one strip to be wrong without choosing in advance which one to discard. The surviving regions can be disconnected. Compute the smallest disk covering them all. An empty region indicates conflict. A wide disk indicates ambiguity.
- Check every 50 ms. If the original plan still covers the possibilities, keep monitoring. With enough evidence of a shift and a small, stable disk, amend the path to land its center. Otherwise keep observing. At the deadline Strict declines unresolved decisions. Adaptive uses the weighted trimmed fit in those cases. [Decision code](policy.py) · [Planar geometry](disk.py)

## What happened in 42 new first encounters

[Code and protocol frozen before evaluation](https://github.com/ArtificialZeng/KineTape/commit/7401a9247be69a34f622fa88fbc424e84b1f300e). Seven modified MuJoCo Menagerie arms, each with three vertical and three oblique pickups. The two physical branches share every measurement through pickup. Both receive the same hidden lateral push. In Bias a randomly selected drive also changes its physical output without reporting the change. The controller's commanded effort and encoder feedback remain available. It never receives the push time, bias, true cargo location or contact state.

Require the correct order, pickup within 2 mm, mass error within 5%, and at most 5 mm combined cargo XY and tray height error from arrival through the next 200 ms. All policies inherit the early body gate. Refusals and exceptions count as failures.

| Policy | Push / 42 | Push + bias / 42 | Both on the same seed / 42 |
|---|---:|---:|---:|
| Adaptive, with fallback | 36 | 35 | **35** |
| Strict disk decision | 23 | 26 | 18 |
| Disk only at deadline, with fallback | 35 | 34 | 34 |
| Drop the best single row at deadline (Trim) | 35 | 34 | 34 |
| Weighted fit using all rows at deadline | 35 | 20 | 20 |
| Previous ten-parameter method | 29 | 13 | 12 |

All 42 recovered the order and passed the pickup and mass checks on diagnostic continuations. Five had already been declined. One other seed, 112027, exceeded a coordinate limit while planning transit. With **only the early launch forced**, Adaptive would pass 41 and 40, including 40 pairs. These are diagnostics. The two conditions share a seed and do not constitute 84 independent trials.

**Evidence for timing is narrow.** Adaptive's one additional win over Trim in each condition was the same scene, 112041. With bias it acted at 1260 ms and missed by 0.16 mm. Trim at 1510 ms missed by 5.38 mm. The much larger difference from Legacy includes parameter reduction, use of pickup mass, weighting, robustness, the shift threshold and timing. It cannot all be attributed to stopping. Among the 36 scored deliveries per condition, Trim had slightly lower median error than Adaptive in both (0.38 vs 0.43 mm, 0.41 vs 0.42 mm).

**What did the robot actually know?** Strict accepted 23 and 26 loaded branches. All 49 delivered. The controller committed before the last clock on 47 of them. The median correction times were 1110 and 910 ms. The other 13 and 10 loaded cases required Adaptive's fallback. In 112000 with bias, the final model was inconsistent. Adaptive proceeded and missed by 21.91 mm. Legacy succeeded in that case. In four Strict acceptances the true center violated the strip assumptions despite lying inside the covering circle. A disk can cover points between or beyond the surviving regions. This is conditional evidence with heuristic tolerances and a clear coverage cost.

## How much information can a turn buy?

A separate [idealized result](THEORY.md) concerns a fixed center and noisy scalar projections along a known accessible arc. With a 120° sweep and ordinary error bounded by 1 mm, the smallest worst-case miss is exactly √(3/2) mm. Looking only at the two most distant compatible points would predict 2/√3 mm. Three compatible centers can force a larger error.

For a fixed schedule and up to f individual arbitrary errors, precisely **5(2f+1) readings** are necessary and sufficient at this optimum. [Generate the schedule and recover a center](arc.py) or [check the finite upper and lower examples using fractions](certificate.py). The derived sweep formula covers the whole angular range. The simulated arm uses its own changing sensitivities and an estimated physical model. The 15-reading schedule for one fault was not imposed on it.

## Reproduce

From the repository root or the extracted source package. Measurements are separate, see [release](https://github.com/ArtificialZeng/KineTape/releases/tag/compass-1). Source XML files for simulation are fetched at their pinned revision by the existing model loader.

```sh
python -m compass.certificate
python -m pip install -r requirements-tested.txt pytest
python -m pytest -q tests/test_compass.py
python -m compass.score
python -m compass.view
unzip compass-measurements.zip -d packets
python -m compass.audit packets
python -m nameless.models models
python -m compass.bench models fresh
```

The packet audit reconstructs all 2,132 nominal windows using recorded inferred geometry, refits empty dynamics, checks first mass, recomputes the disks, checks angular support and checks the first accepted correction clock. It does not rerun the body search or resolve contacts. Full simulation is a separate command. The [records](data/) include evaluator truth, every branch outcome and sampled traces. The viewer uses nominal observations after commitment for counterfactual inspection. All results are author-run simulation or mathematical deductions under explicit assumptions. No physical replication or formal certification of the numerical controller is claimed.
