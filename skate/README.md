# Skate · Can a robot correct for motion it cannot see?

[Interactive cases](https://artificialzeng.github.io/KineTape/results/skate.html?lang=en) · [中文](../docs/skate.zh-CN.md) · [Theory](THEORY.md) · [Raw records](https://github.com/ArtificialZeng/KineTape/releases/tag/skate-1)

A floating robot gets a 20 mm displacement goal, six anonymous hinge ports with encoders, a base attitude stream and a noisy accelerometer. It has never seen the body. An unobserved sliding mass shifts during identification and may change again during transport. The robot chooses whether to use a surface for information, learns a dynamic model of its load and decides when to stop.

[![Reconstructing a hidden change during the first correction](../docs/skate.png)](https://artificialzeng.github.io/KineTape/results/skate.html?lang=en)

## What one direction buys

[Pivot](../pivot/README.md) constructed a family of spatial chains with identical free histories and different cargo displacements. It used a support fixing all three translations of a point. Here a guide constrains **one coordinate** of a point on the base. The point slides in the plane and the base rotates freely. Neither the guide normal nor the contact point is supplied.

The [proposition](THEORY.md) gives conditions under which one constrained coordinate breaks that specific ambiguity. The normalized angular momentum of the two bodies would have to scale differently, yet the same observed motion under the guide would impose the same change in that momentum. On a [new intervention](witness.json) with the earlier 48 pairs, all diverged. The median relative trajectory discrepancy between the integral formula and an independent sum of orbital and spin contributions was 0.044% across 96 members in noise-free simulation.

The controller estimates the response unexplained by each possible carrying path. A weak worst-case signal triggers a guide stroke designed from free-flight rotation data. After release the base retains its actual spin and drift. During the first pickup the controller estimates the holder, load fraction, slide direction, normalized stiffness and damping, and the first change's timing and amplitude. It uses measured hinge and attitude histories to predict an inertial signal during each correction. If a new change explains the residual, it updates the model before the next action.

## Main study · 256 simulated bodies

All tests use 0.006 m/s² acceleration noise SD, six times Pivot's nominal level. After the controller declares completion, the evaluator holds its last command without feedback for 200 ms. Success requires actual 3D error within 1 mm at declaration and each subsequent 10 ms sample. The controller never observes the error. [Protocol](PROTOCOL.md) · [Freeze](https://github.com/ArtificialZeng/KineTape/commit/791443fc7a318364bfe3c8c62019322f6df61e7f) · [All rows](scores.json) · [Report](report.json)

| Scenario | Bodies | Guided by choice | Correct tree | Accepted fit | Delivered and held | False stops |
|---|---:|---:|---:|---:|---:|---:|
| Serial tip, two shifts | 96 | 96 | 96 | 94 | **89** | 3 |
| Serial tip, one shift | 40 | 39 | 39 | 39 | 35 | 3 |
| Fork with variable side leverage | 80 | 39 | 70 | 62 | 52 | 7 |
| Random tree and holder | 40 | 0 | 38 | 38 | 28 | 0 |

The primary result is 89/96 (92.7%, exact 95% interval 85.6–97.0%). All 89 also recovered the tree, ordered load path, fraction within 0.01 and the second change vector within 1 mm and five ticks. Two withheld and two exhausted the action budget. Among the 94 commitments, 93 met the second-change criterion. Median relative errors for stiffness and damping divided by reduced mass were 0.379% and 0.138%. The median first-correction residual fell from 11.78 to 0.47 µm after fitting that window. This measures reconstruction. The median simulated duration through termination was 12.98 s.

**Controls.** Freezing the second-change update and its residual veto yielded 0/96 with 92 false stops. This arm shares all observations through the first correction. There were 89 discordances favoring revision and zero in reverse (two-sided exact p ≈ 3.23 × 10⁻²⁷). Both variants delivered 35/40 when there was no new change and the adaptive arm made no additional updates. On the same two-shift bodies original Pivot delivered 25/96 with 64 false stops. That comparison changes multiple components including support, planning and stopping. The perturbation timing is relative to each controller's first correction.

**Support cost.** On forks, always requesting support yielded 54/80 with 78 guide uses, adaptive selection 52/80 with 39 uses and skipping support 33/80. Two bodies failed before guide selection. Always requesting support helped three cases and lost one relative to selection. On random trees the respective delivery counts were 27, 28 and 28. Autonomy did not maximize every outcome.

## Separate transfer study · 128 new bodies

The step template failed when the hidden spring reference changed gradually. A follow-up model can instead infer a signed sequence of increments by fitting the same recurrence at three time scales. The controller gets no condition label. The initial identification change remains abrupt. Later gradual changes use 12–49 increments at 10 ms spacing. The inferred profile becomes available after the first corrective motion. [Protocol](TRANSFER.md) · [Freeze](https://github.com/ArtificialZeng/KineTape/commit/20d2ef938bf6622bb7946bf32bb3b56b23f9b63b) · [All rows](transfer.json) · [Summary](summary.json)

| Second change | Bodies | Step only | Multiscale | Multiscale false stops |
|---|---:|---:|---:|---:|
| Gradual | 64 | 0 | **42** | 13 |
| Abrupt | 32 | 30 | 29 | 2 |
| Absent | 32 | 26 | 26 | 0 |

In gradual cases the 42 improvements and zero reversals yield a two-sided exact p ≈ 4.55 × 10⁻¹³. The exact 95% interval for 42/64 is 52.7–77.1%. On 61 available histories, median vector RMS error of the reconstructed reference change decreased from 4.37 to 0.311 mm. Thirteen false stops remain. The multiscale arm lost one abrupt delivery and made no false updates on the 29 available unchanged histories.

## Reproduce

Use Python 3.12 at the repository root or in the extracted KineTape-Skate directory. The [tested environment](../requirements-tested.txt) includes SciPy 1.18.1 and MuJoCo 4.2.0. The reports, viewer and sensor replay need no simulator.

```sh
python -m pip install -r requirements-tested.txt
python -m skate.report
python -m skate.summary
python -m skate.view
python -m pytest -q tests/test_skate.py
```

Extract the independent `skate-records-*.zip` archives into the same directory. Each NPZ shares identical chunks between arms. The JSON `chunks` field indexes regime (0 free, −1 support, 2 loaded) and array name. Columns are 6 motor commands, 6 encoder readings, 4 scalar-first attitude components and 3 accelerations. Arrays with `_trajectory` are evaluator-only. The last 100 ticks after corrections are hidden from replay. In transfer rows `sample_ticks` gives actual trajectory times, including irregular samples across spring updates. Four arm records initially used the preceding subsample for the auxiliary `at_stop` label. It now uses the exact start of the hold. All scores and summaries used the full 21-point hold from the outset.

```sh
python -m skate.replay skate-records/2361000.npz skate-records/2365001.npz
python -m skate.replay --arm step skate-records/2365001.npz
```

To rerun the experiments in a scratch copy, expect small numerical differences across platforms. These commands overwrite the case files.

```sh
export VECLIB_MAXIMUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python -m skate.witness
python -m skate.study --out records --jobs 4
python -m skate.transfer --out records --jobs 4
python -m skate.report > skate/report.json
python -m skate.summary > skate/summary.json
python -m skate.view
```

## Boundaries

The robot knows the revolute-tree class, paired port and encoder convention, 500 Hz sampling and a single moving mass on a linear spring and damper. Attitude is exact. Acceleration is a synthetic interval mean with constant bias and independent noise. The free sweep and loaded probing pattern are prescribed. Guide engagement and co-moving pickup are ideal primitives. There is no prior training. The contact estimate can be poor even with good delivery, with median contact-point error 14.9 mm on the primary set. The slide reference is distinct from actual cargo motion. The hold test covers a short sampled interval. No hardware, gravity, collision approach, independent replication, open-world dynamics or real-time guarantee is claimed.
