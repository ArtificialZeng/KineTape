# Plumb · can a robot infer its body from its motors?

[Interactive six-axis example and 220 outcomes](https://artificialzeng.github.io/KineTape/results/plumb.html?lang=en) · [中文](../docs/plumb.zh-CN.md) · [Derivation](THEORY.md) · [Download measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/plumb-1)

[![Adjust an inferred six-axis load path and compare poses](../docs/plumb.png)](https://artificialzeng.github.io/KineTape/results/plumb.html?lang=en)

A simulated robot is asked to lift an unknown rigid load by 22–40 mm while preserving its orientation and horizontal position at delivery. It has one pickup, with no reset, training set, camera, force plate, link tracker or known arm geometry. Its observations are motor positions, velocities and efforts. It identifies the load-bearing path, estimates the mass and central inertia, builds a model of motion, proposes a command and decides when to stop measuring.

**What is supplied** is substantial. The policy knows the port count, sample period, gravity magnitude, pickup event, goal semantics and a fixed-base, fully actuated tree model with independent constant-pitch screw joints. There is an ideal clamp at a hidden link, ideal local servo feedback and room to probe. No grasp search, contact impact, obstacles, motor saturation or computation delay is simulated. All experiments are author-run simulations. The model is a local fit with programmed physics and excitation, without a learned policy.

## The inverse problem

Subtract how the free body resists acceleration from how the loaded body resists it. This gives the load contribution $G$ to motor inertia. Subtract static holding effort and divide by gravity to get $h$. At full rank, $G^+h$ produces unit vertical motion at the load center with zero spin and $h^\top G^+ h$ is the mass. This is already enough for a first-order action.

There is more information in how $G$ changes with posture. In a factorization $XX^\top=G$, the rows look like six-dimensional twists in unknown coordinates. The first derivatives of $G$ give linear equations for the 90 coefficients of the Lie bracket. Once recovered, that bracket separates translation from rotation and yields the finite motion law. A single camera-free pickup still leaves horizontal heading and reflection unobservable.

The [proof and exact witness](THEORY.md) establish a sufficient uniqueness condition given the correct order, an exact six-screw example, and generic **local** identifiability for unrestricted ordered twists. In that example the linear system with trace constraints has rank 75. Projecting the Jacobi equations away from the quadratic terms adds 15 directions. This is a result about ideal local measurements. Inferring the order, estimating the derivatives and handling near-singular systems are separate sources of failure.

## One continuous attempt

1. Excite all ports together for 2.1 s unloaded. Settle for 0.42 s and attach without resetting position or velocity. Use the effort change to bias the next movement up while continuing simultaneous excitation. First-stage identification therefore includes a dedicated unloaded probe.
2. Estimate kinetic coefficients at a shared origin and infer the ancestor graph from coupling. Orient tied chains by testing which metric derivatives must vanish. Fit a rigid model using the bracket, the change in gravity stiffness and a 15-variable least-squares projection.
3. Solve bounded inverse kinematics in the inferred coordinates. A numerical rank and physical plausibility check filters candidates. At 1.38 s of loaded data, or finally 2.22 s, require the previous estimate to predict that the new command meets an internal tolerance. Otherwise decline. The estimates overlap and can share bias. **This gate is empirical.**
4. From the measured state, apply a 0.9 s interpolated motion and 0.55 s hold. Score worst center and orientation errors over the last 200 ms. Matched controls branch from the identical snapshot. Refused commands are run separately for scoring when available.

MuJoCo supplies the plant mass matrix and bias only inside the simulator. A custom projected implicit servo step advances motor state at 1 kHz. The estimator differentiates measured velocities and fits the local equations. The simulator and estimator share the step convention and rigid-body assumptions. Effort has a hidden fixed per-drive offset.

## Frozen results

[First protocol](PROTOCOL.md) · [Public freeze](https://github.com/ArtificialZeng/KineTape/commit/7354cc1a14014a89d08fd4619de164cb3dae4477) · [Full outcomes](scores.json) · [Summary](report.json)

| Criterion | Standard, 100 | Stress, 40 |
|---|---:|---:|
| Correct set of loaded motors | 100 | 40 |
| Exact full parent array | 83 | 22 |
| Exact or changed ancestry only between slides with the same graph | 100 | 25 |
| Model returned | 95 | 37 |
| Committed early / total | 76 / 82 | 2 / 6 |
| Delivered within 1 mm and 0.5° | 82 | 6 |
| Declined, including potentially successful commands | 18 | 34 |
| Passed all 12 unseen poses | 72 | 0 |
| Both delivered and passed all 12 | 63 | 0 |

Standard has exact encoders and ±0.0001 effort noise. Stress has ±0.003 effort noise and ±0.000001 position and ±0.00001 velocity noise in motor units. Independent uniform errors apply at each sample. Mixed rotational and translational drives have different physical units. Neither condition is a sensor specification for real hardware.

On all 100 standard machines, gravity direction with a nominal scale delivered 0, the kinetic inverse 46, and its second-order correction 74. Forcing the full proposal wherever available delivered 90. The gate rejected eight viable moves. Among the 82 commitments, these same controls delivered 0, 41, 67 and 82 respectively. No false commitment was observed. In the initial stress group, the second-order correction delivered only 7 compared with 18 for first order. Forcing the proposal delivered 25 including 19 successes the gate declined. The six-active-axis subset in standard delivered 10/20. The exact example gives no universal noise tolerance.

In the 95 available standard models, the estimator classified 764/770 active joint types. Median absolute relative mass error was 0.00566% and median relative central inertia error was 2.57%. Across 1,140 unseen queries with models, median errors were 0.109 mm and 0.143°. Each machine uses one scoring-only orthogonal alignment at home, including reflection and a possible small tilt adjustment. The controller receives none of this alignment. Hold error uses the original simulator frame directly.

**A strong counterpoint** is the physical fit with a simple variance-based initialization. It passed all 12 queries on 68/100 standard machines, close to 72/100 with bracket initialization. Direct algebra alone passed 0/100. In the original stress group the cold fit had lower median errors and passed one entire set against zero. The exact inverse establishes identifiability in specified conditions. These data do not establish a decisive practical advantage for its initialization.

## Fresh paired experiment on noise

[Paired protocol](PAIRED.md) · [Public freeze](https://github.com/ArtificialZeng/KineTape/commit/2f6417ea9a1263adeada8dc25a087bae68ce971b) · [Paired rows](paired.json) · [Comparisons](comparison.json)

A derivative appears in effort multiplied by position and acceleration. We superimposed a slow posture change on fast excitation to enlarge that product. On 40 new noisy machines both arms used the same longer maximum duration, paired noise, smoothing and sign inversion. The slow component alone differed. These trials are separate from the first stress group.

| Measure | Fast | Fast + slow |
|---|---:|---:|
| Commitments / deliveries out of 40 | 15 / 15 | 21 / 21 |
| Forced full model successes | 29 | 35 |
| All 12 poses within tolerance | 3 | 19 |
| Median forecast mm / degrees, available models | 0.668 / 0.758 | 0.185 / 0.224 |
| Mean loaded observation seconds | 3.848 | 3.743 |
| Median peak probing effort | 44.86 | 46.99 |
| Median loaded effort RMS | 8.26 | 8.29 |
| Median loaded position RMS | 0.00242 | 0.00928 |

For **delivery**, 10 succeeded only with the slow component and 4 only without it. The two-sided paired sign test gives $p=0.180$. For the secondary **all-12 forecast** criterion the discordant counts were 16 and 0, $p=0.0000305$. These are exploratory unadjusted comparisons over generated machines. The extra motion increased RMS motor excursion about 3.84 times. Measured effort is in generalized motor units and does not establish equal energy. Neither paired arm passed all queries for a six-axis machine.

## Reproduction and audit

From the repository or extracted source bundle, with Python 3.12 and [tested dependencies](../requirements-tested.txt), run the following commands. SymPy is only needed for the integer witness. The two summaries and portable page use only the Python standard library.

```sh
python -m pip install -r requirements-tested.txt sympy==1.14.0
python -m plumb.witness
python -m pytest -q tests/test_plumb.py
python -m plumb.report
python -m plumb.pairs
python -m plumb.view
python -m plumb.study /tmp/first --jobs 4
python -m plumb.study /tmp/paired --paired --jobs 4
```

The optional [measurement archive](https://github.com/ArtificialZeng/KineTape/releases/download/plumb-1/plumb-measurements.zip) contains one compressed NumPy file per trial. The `empty` and `loaded` arrays have dimensions time × (position, velocity, effort) × port. Additional entries contain true attachment motor state for scoring, unseen queries, available commands and decimated continuation traces. The separate settling interval is excluded from the logs. Run `python -m plumb.example measurements/241905.npz` after extraction to recover the viewer's selected success. In the interactive diagram the axis directions and payload motion come from the estimated model. Link tubes, slider anchor and box are schematic. Free slider changes evaluate the product of exponentials without running a servo. The example is displayed at a fitted scale and the dashed amber line starts at the home center.

## Context and limits

[Proprioceptive information graphs](https://pubmed.ncbi.nlm.nih.gov/38091427/) already infer robot topology and joint geometry. [Differentiable robot-object interaction](https://arxiv.org/abs/2410.03920) identifies object properties through robot sensing. Relevant foundations include [branch-induced inertia sparsity](https://journals.sagepub.com/doi/10.1177/0278364905054928), [screw derivatives](https://arxiv.org/abs/2309.05055) and [limits of inertial parameter identification](https://arxiv.org/abs/1711.03896). Our specific question is how an unknown pickup changes the motor metric and when that change identifies the spatial composition law. The comparisons here are internal controls. There is no priority claim, direct benchmark against these systems, independent replication or hardware result.

A next decisive test would remove the known attachment event and derive a stopping bound that survives bias in both nested estimates. Recovery of individual off-path link shapes, compass heading or arbitrary bodies is outside this experiment.
