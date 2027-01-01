# Keel · When has a turn told us enough?

[Explore every trial](https://artificialzeng.github.io/KineTape/results/keel.html?lang=en) · [中文](../docs/keel.zh-CN.md) · [Angle proof](ANGLE.md) · [Transfer equations](THEORY.md) · [Download](https://github.com/ArtificialZeng/KineTape/releases/tag/keel-1)

[![A one-way turn and the range of possible angular gains](../docs/keel.png)](https://artificialzeng.github.io/KineTape/results/keel.html?lang=en)

A machine has just taken a load. Its ports are scrambled. It knows neither which drives carry the object nor how much the object turns when a motor moves. Can it choose one drive, start turning once, and decide during the turn when it can finish without further readings?

In the smallest-error condition **93 of 100 simulated machines finished within 0.5°**. All seven others had selected a slide. They had already moved when they declined. In a separate test with changing speed, **37 of 40** succeeded. The tests used prescribed motion and bounded current readings. A harder spatial delivery experiment used motor position and velocity alone and had a different result.

## One stroke with a conditional error bound

The task specifies only a change in orientation **magnitude**, between 70° and 115°. It does not prescribe a world axis, an endpoint position or a trajectory through obstacles. The mechanism has a fixed base, 6–10 load-bearing screw drives and 2–4 other drives. A positive movement at one chosen port is allowed. All other ports are locked. The controller knows an angular rate limit of 1.2 radians per motor unit. It receives the target and measurement bound. It has no diagram, external pose, transmission data or trained policy.

1. Read all currents at rest before and after a known pickup, at the same posture. An off-path drive cannot change beyond twice the error allowance. Choose the largest absolute change if it clears this threshold.
2. Begin one uninterrupted forward stroke. At constant speed the selected current is a sinusoid in motor travel plus an offset and bounded noise. The unknown masses, sensor gain and body orientation change the amplitude and phase. The unknown transmission appears in the frequency.
3. Every equally spaced quartet constrains that frequency. Intersect the possible rate intervals. A flat trace leaves zero possible. A machine on a slide can never certify the requested turn.
4. Given a positive target $\theta$ and retained angular rate interval $[\ell,u]$, the common total travel $2\theta/(u+\ell)$ minimizes worst angular error. Stop measuring at the first sufficiently small bound. Continue moving to this endpoint. If the next sample could leave too little room to brake, decline.

[Controller](turn.py) · [Protocol](STROKE.md) · [Frozen before evaluation](https://github.com/ArtificialZeng/KineTape/commit/fc66d55696f881033e186e8c6fe9e7f1c502e8dd) · [All records](strokes.json)

| Known error bound in sensor units | Delivered | Declined | Incorrect commitments | Median readings among commitments | Median fraction turned at decision |
|---|---:|---:|---:|---:|---:|
| 0.00001 | 93/100 | 7 | 0 | 6 | 32.4% |
| 0.0001 | 87/100 | 13 | 0 | 10 | 51.6% |
| 0.001 | 47/100 | 53 | 0 | 13 | 82.1% |

These are the same 100 machines at three noise levels. The count of moving readings excludes two static vectors. At the first level, 61 hinges and 32 helical joints completed the turn. Median error was 0.0447°, maximum 0.3814°. A nominal gain of 0.94 on the same selected drives passed 0/100 at each level. This is a simple open-loop reference. The bound held on all 227 accepted cases across levels, and every computed interval retained the hidden rate. The higher rejection rate under noise matters.

[Case 391801](https://artificialzeng.github.io/KineTape/results/keel.html?lang=en) requests 110.80°. At reading four the rate interval is about 0.7971–0.8150. The seventh reading narrows it to 0.8038–0.8069 radians per motor unit. The machine can now finish despite the remaining ambiguity. Its worst-case allowance is 0.210°, and the realized error is 0.112°. Choose the highest error level to see the same machine decline.

## Accelerations during the turn

[Controller](rate.py) · [Protocol](UNEVEN.md) · [Frozen before evaluation](https://github.com/ArtificialZeng/KineTape/commit/c67ef834291ed60e61dd63792e1dbcb280c86ad1) · [All records](uneven.json)

At changing speed the selected port's effort includes unknown multiples of speed and acceleration. Six equally spaced readings give three overlapping harmonic equations. Project away those two nuisance columns. The remaining constraint is a cubic polynomial in a transformed angular rate. The controller eliminates whole incompatible intervals using the measurement error budget. [Derivation](ANGLE.md#nonuniform-speed--six-readings-eliminate-two-nuisance-coefficients)

On 40 fresh machines, 37 finished and three declined on slides. The median number of moving readings on accepted arms was 11, range 6–14. Their median and maximum errors were 0.0394° and 0.1991°. No accepted case exceeded its predicted error. Applying the constant-speed rule to these varying-speed machines produced 40 inconsistent fits. The two controllers have different sampling grids. This diagnoses a violated assumption under different measurement schedules.

**Physical limits.** Both stroke experiments evaluate the required generalized efforts with MuJoCo at prescribed positions and exact velocities. The variable-speed experiment also uses exact accelerations. A current reading here is that effort through an unknown fixed affine map with bounded noise. The ramp and braking distances are reserved analytically. There is no simulation of closed-loop tracking transients, actuator saturation, collisions or changing contact. Correlated errors within the bound are allowed by the proof. Bias changes, unlocked joints and inaccurate kinematic derivatives can break it. The numerical code uses floating-point padding. No hardware guarantee is claimed.

## A harder transfer from encoders alone

[Protocol](PROTOCOL.md) · [Frozen before evaluation](https://github.com/ArtificialZeng/KineTape/commit/1258451006905f38357250bc1b590fe981824482) · [Every pair](scores.json) · [Audit](audit.json) · [Summary](report.json)

This was the first study in time. It retains [Tare's hidden pickup and pull twin](../tare/TWO.md), uncalibrated gains and full 3D goal depending on the velocity at pickup. The controller sees its own commands and noisy motor positions and velocities. It makes a simultaneous search movement and one dedicated loaded sweep. Relative gains, the bearing path and an initial pose model come from those data. The test requires all 200 final hold samples to meet 1 mm and 0.5° and no alarm on the pull.

Can this body model predict the change in motor inertia during a transfer? Fit the unknown mass distributions of the robot's subtrees as nuisance parameters. Generate twelve possible intermediate movements. Score them by predicted remaining uncertainty in the requested final pose. If the first gate declines, head toward the chosen intermediate position and take 320 ms of readings with a small superimposed excitation. Test the forecast and refit the action. All counterfactuals fork the same post-sweep state. [Equations and a non-identifiability example](THEORY.md)

All 20 machines found the bearing set and backdated the pickup to the correct millisecond. No pull alarms occurred. Eight complete trees and ten bearing orders were correct. **The autonomous policy passed 9/20 pairs.** Those nine chose to finish early. The other eleven visited a waypoint and declined. None of their revised commands passed when forced.

| Continuation from the shared snapshot | Forced successes | Median worst position | Median worst angle |
|---|---:|---:|---:|
| First load model | 9/20 | 0.404 mm | 0.705° |
| Updated model at home | 11/20 | 0.472 mm | 0.348° |
| Chosen waypoint | 9/20 | 0.438 mm | 0.761° |
| Fixed candidate | 9/20 | 0.828 mm | 0.966° |

Both waypoint policies accepted nine commands with no misses. Chosen and fixed coincided on one trial. The chosen motion had the lower maximum tolerance-normalized error in 11 comparisons, higher in eight and equal in one (two-sided sign test $p=0.648$). Median projected progress at the intermediate posture was 47.1% and 35.9% respectively. Cases 369707 and 369717 passed on the forced home command and failed after refitting. No net benefit of active motion selection is established.

The primary coupling prediction check at the chosen waypoint also failed to show an advantage. Median relative errors against the measured inertia change were 10.73% using the finite-motion formula and 10.36% with first-order extrapolation. The finite formula won nine times and lost eleven ($p=0.824$). Against the simulator reference the medians were 10.91% and 10.45%. The median mismatch between the measurement and that reference was 0.31%.

**Post-hoc diagnostic.** Split the twenty pairs by correctness of the inferred order. On the ten correct orders, the finite forecast had median error 2.12% versus 10.88% for the tangent and nine machines delivered. On the ten incorrect orders those medians were 34.35% and 8.22% and none delivered. The controller has no access to this split. Testing competing orders before continuous refitting is an open problem. These are small exploratory comparisons with no correction for multiple tests.

## Reproduction

Use CPython 3.12 and the [tested dependencies](../requirements-tested.txt). Run these commands in the repository or extracted Keel bundle. The recorded summary and viewer use the Python standard library.

```sh
python -m pytest -q tests/test_keel.py
python -m keel.report
python -m keel.view
```

To audit stored trajectories, unpack `keel-measurements.zip` from the [release](https://github.com/ArtificialZeng/KineTape/releases/tag/keel-1) and run `python -m keel.audit measurements`. The 20 NumPy archives have the common motor observations and references (`a,u`), first loaded sweep (`b,v`), branch records and counterfactual states. The suffix `_obs` denotes the intermediate move, `_end_obs` the final transfer. The selected and fixed branch share one archive entry if identical. Ground truth and hidden-model comparisons are for evaluation only. The two prescribed-motion studies store all sensor samples directly in JSON.

For new simulations, use a clean copy. Commands that regenerate records overwrite the corresponding tables.

```sh
python -m keel.spindle
python -m keel.uneven
python -m keel.study /tmp/keel --jobs 2
cp /tmp/keel/scores.json keel/scores.json
python -m keel.audit /tmp/keel
python -m keel.report
python -m keel.view
```

## Context

Relevant work includes [proprioceptive morphology discovery](https://pubmed.ncbi.nlm.nih.gov/38091427/), [inertial parameter observability](https://arxiv.org/abs/1711.03896), [active inertial self-calibration under task constraints](https://jkoba0512.github.io/jkoba-lab/blog/2026-09-22-active-inertial-self-calibration-preprint/) and [application-oriented dual control](https://www.sciencedirect.com/science/article/pii/S0947358016300024). The harmonic recurrence is related to [Prony's method](https://mathworld.wolfram.com/PronysMethod.html). Our specific tests connect load-path selection, rate ambiguity and the first point where a single terminal command covers that ambiguity. The spatial study tests a distinct prediction about motor couplings. All three studies are author-run simulations. There is no head-to-head ranking, independent replication or priority claim.
