# Keystone · Learn from the turn after the switch closes

[中文](../docs/keystone.zh-CN.md) · [Interactive paired replays](https://artificialzeng.github.io/KineTape/results/keystone.html?lang=en) · [Derivation](THEORY.md) · [Frozen protocol](PROTOCOL.md) · [Download](https://github.com/ArtificialZeng/KineTape/releases/tag/keystone-1)

A robot has inferred an unfamiliar slide mechanism and committed to moving its cargo. The accelerometer shuts off. Any optical readings are over. A turn that should keep the cargo still may expose errors in the very model used to plan it. Can the robot use that information before it finishes its first attempt?

[![A 0.90 s correction and an identical-state hold for body 2223506](../docs/keystone.png)](https://artificialzeng.github.io/KineTape/results/keystone.html?lang=en#2223506-light)

In [2223506](https://artificialzeng.github.io/KineTape/results/keystone.html?lang=en#2223506-light), waiting would have left the cargo 1.141 mm from its goal. The new command brought it to 0.470 mm in the same 0.90 s. In [2223004 light](https://artificialzeng.github.io/KineTape/results/keystone.html?lang=en#2223004-light) the estimated error pointed the wrong way. A 0.776 mm miss became 1.199 mm.

## How it works

1. [Beam](../beam/README.md) discovers the tree, inertial sensor site, capture time and a continuous model from a fixed survey followed by adaptive stopping. It uses a series of switch signs only when it infers an ambiguous scale. The first positive disarms the switch.
2. After commitment, [refit](policy.py) the continuous parameters on that same tree at the end of each delivery or steering stroke. The new evidence comes solely from noisy slide and heading histories. The estimator retains early acceleration and reinterprets stored signs. World XY never enters the controller.
3. Use the final 0.90 s of the existing dwell. [One straight displacement in slide coordinates](chord.py) can set both cargo position and heading locally. Skew symmetry makes the angular numerator constant along that path. Two linear position constraints and a scalar root determine the displacement. If a joint correction is unavailable, try a zero-yaw slide, then hold. Subsequent steering starts at the corrected shape.

[The proof](THEORY.md) assumes a positive inertia, sufficient rank, stroke margin and exact tracking. The controller starts from its nominal end reference and the last 25 yaw measurements. The physical simulator includes motor delay, noise and tracking error. There is no guarantee of improvement on each attempt.

## Prospective comparison

[Controller and protocol freeze](https://github.com/ArtificialZeng/KineTape/commit/15bd079ee01fe544bed906cd3deed1c03fed0255) · [All scores](scores.json) · [Grouped results](report.json) · [Tests](../tests/test_keystone.py)

The robot must move a captured load 20 mm, restore its pickup heading, then turn by 0.19–0.31 radians in the requested direction. Both endpoints must stay within 1 mm and 0.006 rad for 250 ms. The load must stay within 2 mm of target throughout the turn and 20 mm of the delivery segment from pickup. The evaluator checks world motion at 400 Hz. The simulation branches at commitment. Each controller gets one attempt.

| Noise and layout | Beam | Frozen model | Position only | Zero yaw | Keystone |
|---|---:|---:|---:|---:|---:|
| Regular far | 32/32 | 32/32 | 32/32 | 32/32 | 32/32 |
| Regular side | 32/32 | 32/32 | 32/32 | 32/32 | 32/32 |
| Regular tree | 28/32 | 28/32 | 28/32 | 28/32 | 28/32 |
| Stress far | 13/20 | 11/20 | 16/20 | 15/20 | 14/20 |
| Stress side | 14/20 | 12/20 | 17/20 | 17/20 | 18/20 |
| Stress tree | 9/20 | 6/20 | 13/20 | 13/20 | 13/20 |
| **Stress total** | **36/60** | **29/60** | **46/60** | **45/60** | **45/60** |

A far draw requires both matched machines to pass. The other draws are singles. All refusals count. The 208 bodies make 156 independent draws. These are fresh seeds, so the Beam column differs from its earlier study. On the prespecified stress comparison against Beam, 11 draws improved and 2 regressed, a net **15 percentage points**, two-sided exact paired sign test $p=0.02246$. All five methods passed 92/96 regular draws.

### What the controls separate

| Stress executions | Pivot cycles in total | Median simulated seconds | Median terminal error, mm | Median terminal yaw error, mrad |
|---|---:|---:|---:|---:|
| Beam | 237 | 36.25 | 0.676 | 0.933 |
| Frozen model | 172 | 31.87 | 0.683 | 0.090 |
| Position only | 234 | 37.25 | 0.441 | 0.380 |
| Zero yaw | 227 | 36.25 | 0.445 | 0.473 |
| Keystone | 171 | 31.87 | 0.445 | 0.083 |

These diagnostics cover the same 75 stress bodies that reached execution. Five did not. The model update matters for success. Holding the model fixed with the same pose solver passed only 29 draws. **Position only passed the most draws**, one more than Keystone. The advantage of solving for pose together was fewer cycles and lower angular error. The controller uses more samples than Beam and the simulation clock excludes computation. No energy or hardware speed claim follows.

* The final position prediction error on these 75 paths had median 0.612 mm with the original model and 0.447 mm with the updated model at the same state. Median absolute error in inferred payload fraction went from 0.00395 at commitment to 0.00266. Absolute kilogram scale remains unknown.
* At each decision, the evaluator also held the previous command on a separate copy of the physical state. At the **last decision** 36/75 corrections improved instantaneous terminal distance relative to holding. Six crossed into 1 mm and one crossed out. Earlier decisions and heading changes also affect the full task. The passive comparison is local.
* Across 125 regular and 75 stress executions the policy made 618 adjustments, 398 joint corrections and 220 zero-yaw slides. No refit was rejected. The exact tree and sensor were recovered on 128/128 regular and 75/80 stress bodies. The exact capture frame was recovered on 126 and 57. Under stress 52 survey decisions met the agreement threshold, 26 used the time limit and two stopped early with errors. The switch was used on 64 regular and 38 stress bodies. Regular simulations used 247 pivot cycles compared with 295 for Beam.

### Scope

This is a planar MuJoCo family with 6–9 labeled slides, known sensor conventions, rest start, an initial empty interval, a capture window, a known mass-ratio interval and a stationary inelastic latch. No prior training, no external localization, no gravity in plane and no arbitrary contacts. The method has yet to show transfer to unknown mechanism classes or hardware. A key open problem is deciding when an uncertain correction is worse than leaving the command alone.

## Reproduce

Use Python 3.12 and [tested dependencies](../requirements-tested.txt) from the repository or the small source bundle. Run from its root. The [release](https://github.com/ArtificialZeng/KineTape/releases/tag/keystone-1) includes the bilingual offline page, 13 record archives, SHA-256 manifest and source. Extract the records into a shared directory. Each archive contains a distinct set of files in `records/`. The controller and replay run without MuJoCo. Only a fresh simulation needs the engine.

```sh
python -m pytest -q tests/test_keystone.py
python -m keystone.report
python -m keystone.replay records --jobs 4
python -m keystone.view
```

The replay reconstructs primary commands from sensor records, checks 20 Hz command samples, and independently scores 1,000 completed paths across five arms. Add `--scores-only` to skip controller replay. To regenerate traces separately run `python -m keystone.study fresh --jobs 4` with a new directory. The evaluator resumes saved cases in an existing directory.

Each NPZ stores `obs` and `acc` through commitment, optical tick, signed level and disturbance in `switch`, and available world traces in `early` and the five named arms. Completed primary runs include `post` for heading and encoders, `refs` for sampled commands and `passive` for local hold branches. World traces store heading and XY in radians and metres. Switch magnitudes and all world coordinates are evaluator-only. The viewer displays every fifth frame in micrometre increments.
