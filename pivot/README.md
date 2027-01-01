# Pivot · Identical sensor histories, different cargo positions

[Interactive study](https://artificialzeng.github.io/KineTape/results/pivot.html?lang=en) · [中文](../docs/pivot.zh-CN.md) · [Proof and inverse problem](THEORY.md) · [Frozen protocol](PROTOCOL.md) · [Data release](https://github.com/ArtificialZeng/KineTape/releases/tag/pivot-1)

Can a floating robot move an unseen payload 20 mm on its first pickup? On a serial arm with unknown geometry, even an arbitrarily long history of joint and base motion can leave the answer ambiguous. We construct a physical pair for which **any common feedback policy sees the same free-flight history while the cargo displacements differ by a constant factor**. Then we let a single uninstrumented point on the base turn freely in a socket before release. That brief support can reveal the missing geometry.

[![Inspect matched bodies, payload trajectories and failure cases](../docs/pivot.png)](https://artificialzeng.github.io/KineTape/results/pivot.html?lang=en)

## Three distinct experiments

1. **Can the ambiguity survive full dynamics?** In [48 pairs](twins.json), the maximum relative difference in the reduced free and loaded kinetic metrics was below 5.8 × 10⁻¹⁶. Base and joint pose components agreed within 1.5 × 10⁻¹⁵ under common commands. Median peak cargo separation was 12.97 mm. At a 20 mm target the analytic lower bound on the worse member's error ranged from 2.53 to 3.08 mm. Every pair diverged under a pivot. The [six MJCF models](example) describe the first example. Numerics illustrate the [analytic equivalence](THEORY.md) for that family.
2. **Does the pivot supply the missing information?** Feed both estimators byte-identical free and loaded data. Only their supported empty records differ. In [64 fresh pairs](pairs.json), both members had the correct path and mass fraction within one percentage point in **59 pairs** (exact 95% interval 82.7–97.4%). There were 119 correct estimates among 128 members. Swapping the support records between the labels gave **0/64** double passes. These are stitched identification records.
3. **Can the robot use this information?** In [168 separate continuous trials](scores.json) the controller gets six anonymous servo ports and encoders, base attitude, biased accelerometer readings and the target. It fits a tree and signed axes, solves for the unknown pivot and hinge lines, then takes a single load on an unreported link. An unobserved slider spring changes rest length during identification. The controller steers from provisional estimates, commits on agreement and stops on inferred cargo error. No training, simulator state, payload sensors or mass matrices enter the [policy](policy.py).

| Delivery group | Bodies | Exact tree | Path + fraction at 0.70 s, free equations / with support | Correct path + fraction at commitment | Declared and within 1 mm | False stops |
|---|---:|---:|---:|---:|---:|---:|
| Serial tip | 96 | 96 | 0 / 96 | 96 | **94** | 1 |
| Random tree | 40 | 40 | 40 / 40 | 40 | 28 | 0 |
| Serial tip, 6× noise | 32 | 32 | 0 / 31 | 31 | 14 | 17 |

The primary result is **94/96** (97.9%, exact 95% interval 92.7–99.7%). All 94 also had the correct tree, path and fraction. Seed 2353007 reported success at 1.269 mm actual error, and 2353083 exhausted its budget at 9.229 mm. The random trees exhausted 12 budgets. One high-noise case withheld. A diagnostic noise veto rejected every high-noise stop, including the 14 successes, and missed the primary false stop. No safety guarantee follows.

The 700 ms comparison removes only the support equations from the geometry solve on the same observations. All 96 discordances favored including the support (exact two-sided p ≈ 2.52 × 10⁻²⁹). It does not match observation time or compare against all free-flight methods. Random trees show no gain on this endpoint. A cross term between disjoint branches obstructs the particular serial equivalence under the conditions in [section 3](THEORY.md).

Across all 96 tip runs the median per-body mean transverse hinge error was 0.121 mm, maximum direction error 0.042°, pivot error 0.025 mm and absolute mass fraction error 0.000247. Median actual terminal error was 0.268 mm. The median total simulated time was 13.41 s including 3.26 s supported and 7.32 s free empty motion. The median sampled path traveled 101.0 mm for a 20 mm request. [Full report](report.json).

## Assumptions and limits

This is an ideal zero-gravity simulation with a known revolute class, port-to-encoder pairing, exact attitude, 500 Hz sampling, synthetic interval-mean acceleration and an available support and pickup primitive. Empty motions are prescribed. No hardware test, contact approach, collision, actuator power or computation deadline is modeled. The result recovers the load's fraction of combined mass and a task-relevant geometry. It leaves individual link inertias unresolved. A numerical rank test and agreeing prefixes can still lead to a false stop.

## Reproduction

Run from the repository root or the extracted KineTape-Pivot directory with Python 3.12. The sensor replay and report need NumPy and SciPy, while simulation and the dynamics test also use MuJoCo. [Tested versions](../requirements-tested.txt).

```sh
python -m pip install -r requirements-tested.txt
python -m pivot.report
python -m pivot.view
python -m pytest -q tests/test_pivot.py
```

Extract the three independent `pivot-records-*.zip` archives into the same directory. Each file contains commands `u`, hinge data `q`, scalar-first quaternions `att`, acceleration `a`, regime codes `mode` (−1 pivot, 0 empty, 2 loaded) and exclusive chunk ends `ends`. Delivery records also store the evaluator's displacement in metres at 10 ms intervals in `trajectory`. The paired files have two support chunks and one shared free and loaded stream. Replay checks each issued command and ignores evaluator coordinates.

```sh
python -m pivot.replay pivot-records/2352012.npz pivot-records/2353007.npz
```

To regenerate the simulations in a scratch copy, the following commands overwrite the case files. Platform floating-point differences can affect thresholds. See the [local protocol freeze](https://github.com/ArtificialZeng/KineTape/commit/a660de8818bd2c4dae7280ac7ebd459a4d78828e).

```sh
export OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python -m pivot.twins
python -m pivot.study --out records --jobs 4
python -m pivot.report > pivot/report.json
python -m pivot.view
```
