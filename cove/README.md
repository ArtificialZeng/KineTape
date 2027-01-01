# Cove · Learning a body while moving a load

[中文](../docs/cove.zh-CN.md) · [Inspect every trial](https://artificialzeng.github.io/KineTape/results/cove.html?lang=en) · [Mathematics](THEORY.md) · [Frozen protocol](PROTOCOL.md) · [Data release](https://github.com/ArtificialZeng/KineTape/releases/tag/cove-1)

A machine with no translation drive must move a newly attached load 20 mm, recover its heading and turn around the load. It never sees world XY. Every sample counts from pickup. A large detour to obtain a better measurement now fails even if placement is perfect.

[![The same simulated body, 9.1 mm versus 82.4 mm peak excursion](../docs/cove.png)](https://artificialzeng.github.io/KineTape/results/cove.html?lang=en#2201001-light)

In [trial 2201001 A](https://artificialzeng.github.io/KineTape/results/cove.html?lang=en#2201001-light) both methods satisfy both endpoint checks and the final hold. The old sensing pose takes the load 82.4 mm from the route. Joint planning keeps that distance to 9.1 mm. The corridor radius is 20 mm. Switch to Full path to see both trajectories.

## What the policy knows and learns

This is a simulation of a known family of free planar trees with 6–9 prismatic stages. It starts from rest. The controller knows the channel conventions, yaw reference, timing window for pickup, sensor axes and units, and a coarse prior on empty mass divided by payload mass. It receives a bearing and turn goal. It has no topology, metric slide gains, mass table, sensor location, pickup flag, world translation or prior training. A stationary cargo welds to the mechanism. Capture search, obstacles and ground contact are outside the model. The acceleration channel is a simulated centered average with noise, bias and per-axis saturation at ±8 g.

1. A fixed empty survey identifies the tree rooted at the unknown sensor link. Once the reference amplitude drops, a sustained change in acceleration residuals localizes capture. The loaded fit searches candidate paths from the sensor to the latch.
2. The controller estimates a displacement law and uses redundant slide directions to excite the mechanism as the load advances and then holds. It updates the fit using both phases. All 203 accepted runs finished this phase at 18 s. Five failed at 4 s. **The data give no evidence of adaptive stopping time among accepted runs.**
3. If every edge lies between the sensor and latch, internal records alone can leave metric displacement ambiguous. Only then does the robot seek one range. It plans a load waypoint, tries to align the sensor and decodes the reading. Otherwise it estimates scale directly. The policy generates slide commands for transport and yaw correction.

[Derivation](THEORY.md) gives a tight minimax endpoint error in an ideal one-range experiment with bounded error and free alignment. It also gives a differential equation for moving the load while exciting the internal shape. The simulation uses a nominal inverse with Gaussian noise. It tests neither a hard safety guarantee nor a universal optimum.

## Frozen outcomes

[Commit before evaluation](https://github.com/ArtificialZeng/KineTape/commit/bb36ebf01c16618ede9cd7e036b1b7a5094322bf) · [Per-trial scores](scores.json) · [Summary](report.json)

The independent units are 52 matched pairs and 104 singles. Far placement means a chain with the sensor opposite the load. A pair requires **both** bodies to pass. Side placement uses an independently sampled chain with the sensor elsewhere. Trees are independent branched machines. All refusals count. The structure column requires both the exact cargo-rooted tree and the correct sensor link. Event accuracy requires the exact 400 Hz sample. The last three columns count individual machines.

| Noise | Layout | Full success | Ignore corridor | Structure | Event | Ranges |
|---|---|---:|---:|---:|---:|---:|
| Regular | Far | 18/32 pairs | 20/32 | 64/64 | 60/64 | 64 |
| Regular | Side | 32/32 | 32/32 | 32/32 | 31/32 | 0 |
| Regular | Tree | 24/32 | 24/32 | 32/32 | 32/32 | 0 |
| Stress | Far | 5/20 pairs | 5/20 | 38/40 | 22/40 | 38 |
| Stress | Side | 12/20 | 13/20 | 20/20 | 15/20 | 0 |
| Stress | Tree | 6/20 | 6/20 | 16/20 | 16/20 | 0 |

The primary method completed 138/208 machine runs, with correlated twins included in this descriptive count. Three corridor breaches all occurred during discovery. Another two regular trees could not plan a feasible turn target. Under stress one accepted tree had an incorrect structure. Of 1,469,184 acceleration frames, 21,043 reached a clip limit. These include the empty survey.

Regular median absolute payload-fraction errors for far, side and tree bodies with parameter estimates were 0.00316, 0.000274 and 0.000689. Median worst per-machine stroke errors were 1.90, 1.08 and 2.98 mm per normalized unit. Under stress the last figure rose to 39.86 mm. Absolute kilograms remain unobserved.

### What helped

All methods inherit the same simulated state, including any early violation. The old pose comparator reuses Sounding's waypoint search and transition within Cove. It is a component comparison. Both models receive one range with the same error. Regular far pairs give the following results.

| Which decision changed | Both pass | Ignoring corridor | Pairs with a breach |
|---|---:|---:|---:|
| Guided | 18/32 | 20/32 | 2 |
| Omit sensor alignment | 19/32 | 21/32 | 2 |
| Query on centerline | 18/32 | 20/32 | 2 |
| Old pose rule | 0/32 | 23/32 | 32 |
| Freeze fit before balanced motion | 19/32 | 21/32 | 2 |

The old pose often improves endpoint precision. On completed regular far trajectories the median peak distance to the route was 94.01 mm for that rule and 7.09 mm for guided planning. **Choosing a waypoint with cargo motion in mind mattered. The extra alignment step and late refit did not establish a success advantage.** The centerline control passed exactly the same 18 pairs. In stress tests guided planning passed 5 far pairs, the frozen fit 4, and the old rule 0. On stressed trees the frozen fit passed 8 versus 6 with the update.

### A separate calculation after the study

Treat each fitted light member as exact, assume a continuous prior [1.4, 6.5] and replace Gaussian range noise by a hard ±4 mm error. With a free endpoint and ideal alignment, the 1 mm worst-case target becomes attainable for 10/32 regular geometries with zero waypoint allowance, 17/32 at 12 mm and 20/32 at 20 mm. The allowable waypoint region surrounds the second half of the segment for the upper mass ratio. [Profiles](profile.json) also report the sharper fixed-pose calculation. These are conditional model predictions. Empirical Gaussian successes need not agree.

## Reproduction

Use Python 3.12 and the [tested dependencies](../requirements-tested.txt). From the repository root or the extracted source bundle, run

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_cove.py
python -m cove.report
python -m cove.profile
python -m cove.view
```

The viewer opens offline at `results/cove.html`. For replay download `records-01.zip` through `records-13.zip` and `SHA256SUMS.txt` from the release. Extract all parts into the same directory. Each contains 16 independent files under `records/`. The ZIPs are individually readable.

```sh
for part in records-*.zip; do unzip -q "$part"; done
python -m cove.replay records --jobs 4
```

Replay reconstructs decisions from noisy discovery inputs, logged range poses, scalar readings and heading callbacks. It compares the main motor reference at 20 Hz, checks clipping, and recomputes the score from 400 Hz world traces stored as float32. The original evaluator uses double precision. Replay uses no MuJoCo simulation. To generate a new set of records use an empty output directory and `python -m cove.study new-run --jobs 4`. For the published cohort rebuild the embedded samples with `python -m cove.view --records records`. The display shows 10 Hz positions and peak excursions per bin. All thresholds use the original 400 Hz trajectories.

## Related questions

[Robot morphology discovery](https://pubmed.ncbi.nlm.nih.gov/38091427/) studies learning structure from sensorimotor signals. [Concurrent identification and control for free-floating systems](https://nereus.mech.ntua.gr/pdf_ps/ICRA20b.pdf) addresses parameter estimation in orbital servicing. [Kobayashi's preprint](https://doi.org/10.2139/ssrn.7507404) studies task-compatible excitation and terminal feasibility. Cove isolates a narrower question about the worst endpoint error from a single internal range under a delivery constraint. No head-to-head benchmark, hardware validation or priority claim is made.
