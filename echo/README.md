# Echo · Learn the body by matching its motion across pickup

[Explore 80 fresh bodies and 8 development replays](https://artificialzeng.github.io/KineTape/results/echo.html?lang=en#1831401-1) · [中文说明](../docs/echo.zh-CN.md) · [Derivation](THEORY.md) · [Policy](policy.py) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/echo-1)

[![Echo and simple command replay in a coupled force field](../docs/echo.png)](https://artificialzeng.github.io/KineTape/results/echo.html?lang=en#1831401-1)

A robot carrying a new load will generally follow a different trajectory if it repeats the old commands. Echo keeps the unloaded motion as a reference. On the first loaded pass, it updates the commands every 24 ms to reproduce that motion. Matching the actual motion suppresses the difference in unknown forces shared by the two passes. The remaining difference reveals how the payload moves with the motors.

On **32 new simulated bodies with hidden forces coupling the motors**, Echo delivered on **30**. Repeating the earlier commands with the same estimator delivered on **zero**. Adding a flexible model of individual position forces to the passive estimator also delivered on zero. That control performed well when each force depended on only one motor. A follow-up giving it the true mixing directions recovered accurate rigid plans. The advantage depends on what the controller already knows.

[Public freeze before evaluation](https://github.com/ArtificialZeng/KineTape/tree/825cfecd2077de56668aaf5f556a705527b016b5/echo) · [Protocol](PROTOCOL.md) · [Scores](scores.json) · [Summary](report.json) · [Trace windows](traces.json)

## What the controller sees

`perform(n, read, delta, turn)` receives a port count, noisy motor positions and velocities at 1 kHz in response to position commands, and a relative translation and rotation. Gravity and two incoming motion chords define the task frame. No image, torque, true axis identity, load parameter, disturbance law, target joint coordinates, seed or training set enters the controller.

1. Detect a change in the free motion and reject an equal static pull. The first 1770 ms of recorded approach become the reference. After detection there is a 90 ms bridge and **one 1770 ms loaded measurement**. The policy updates an incremental inverse dynamics predictor from completed blocks and adds its prediction to the old references. Passive comparisons have the same duration.
2. Subtract the two command errors and correct for imperfect matching using a local free-motion fit. Recover relative gains by reciprocity and infer the carrying set and order from the **incremental** inertia field. Fit the screw axes, vertical, normalized mass and inertia against a finite rigid wrench. The solver gives low initial angular rates a strong prior toward zero.
3. Generate a pose plan and estimate the effect of posture on motor coupling without static force rows. Use [Crossdrive](../crossdrive/README.md) to integrate unknown nonlinear transmissions during the transfer, decide when to end each measurement and commit or decline. The geometry uncertainty and send gates are empirical. All calculations are per encounter.

The [theory](THEORY.md) gives the exact compensating command for a matched transition, a finite-record test for when two predictions can be separated under a Lipschitz nuisance, and the load wrench recursion. Matched torque subtraction and Lipschitz envelopes have prior literature. The study tests an adaptive, encoder-only version with unknown kinematics during a single encounter.

## Forward study

Use consecutive seeds, 6–8 carrying axes plus 2–4 other motors, and two-stage nonlinear transmissions on every carrier. A fixed hidden potential acts throughout pickup and delivery. In one group the potential separates over motors. In the other, an unknown orthogonal change of basis mixes all motors. A third group omits the extra potential. Each row below counts **individual robots**. All policies see the same bodies and initial histories within a group. Each must stay within 1 mm, 0.5°, motor box ±0.5 and tracking error 0.0004 throughout the last 200 ms of a 1.5 s finish. Pull alarms, missing fits and refusals count as failures.

| Policy | Individual forces, 32 | Coupled forces, 32 | Clean, 16 |
|---|---:|---:|---:|
| **Echo** | **29** | **30** | **15** |
| Same estimator with old commands | 1 | 0 | 15 |
| Same passive data with additive degree-eight position model | 27 | 0 | 14 |
| Previous Crossdrive policy | 0 | 0 | 14 |

Even forcing every available in-box endpoint through the final servo gives 31, 31, 15 physical successes for Echo, versus 3, 4, 15 for passive and 29, 1, 14 for polynomial. The comparison includes changes in the estimated body and in the subsequent motion.

Paired wins and losses for Echo against passive were 28–0 and 30–0 on the disturbed groups. Against the polynomial baseline they were **2–0** and **30–0**. Two-sided sign tests give $p=7.45\times10^{-9}$, $1.86\times10^{-9}$, **0.50** and $1.86\times10^{-9}$ respectively, exploratory without multiplicity adjustment. There is no clear advantage over the polynomial baseline on individual forces or over simple replay in the clean group.

| Echo diagnostic | Individual | Coupled | Clean |
|---|---:|---:|---:|
| Median motor position RMS gap, replay / Echo | 0.000312 / 0.00000493 | 0.000293 / 0.00000478 | 0.000279 / 0.00000425 |
| Median velocity RMS gap, replay / Echo | 0.0197 / 0.000162 | 0.0179 / 0.000132 | 0.0198 / 0.000139 |
| Exact carrying order | 28/32 | 26/32 | 14/16 |
| Order allowing consecutive slides to commute | 32/32 | 32/32 | 15/16 |
| Median relative error, mass / reference stiffness | 0.0114% | 0.0135% | 0.0203% |
| Median maximum angular scale error, rad per motor unit | 0.00203 | 0.00215 | 0.00201 |
| Rigid plan passes under perfect calibration | 32/32 | 32/32 | 15/16 |
| Median maximum error on sent trials | 0.084 mm, 0.060° | 0.099 mm, 0.065° | 0.096 mm, 0.050° |
| Wrong commitment / noncommit | 1 / 2 | 1 / 1 | 0 / 1 |

All 80 pickup sample estimates were exact. No pull triggered an alarm. RMS gaps compare the recorded motor traces after the first 400 ms of the loaded stroke. Motor units are distinct from end-effector distances. The reference stiffness is that of the smallest-index actual carrier, used only in scoring. Absolute mass is unobservable. A slide-equivalent order concerns payload kinematics only.

## Where the explanation holds and where it breaks

**Post hoc, coupled group.** The additive polynomial control produced 1/32 accurate rigid plans. Fitting all quadratic and cubic interactions on the free record gave 5/32. Supplying the hidden orthogonal basis and fitting powers through degree eight along those directions gave **32/32**. The latter has privileged information. These are endpoint tests assuming perfect transmissions and tracking. No additional deliveries were run. [Code](basis.py) · [Results](basis.json)

**Two wrong commitments.** [1823213-1](https://artificialzeng.github.io/KineTape/results/echo.html?lang=en#1823213-1) issued a motor endpoint that would give 0.144 mm error if tracked exactly. The final servo missed its tracking tube and position error reached 2.057 mm. [1831400-0](https://artificialzeng.github.io/KineTape/results/echo.html?lang=en#1831400-0) tracked accurately but the calibrated endpoint missed by 1.602 mm. Its final three slides were permuted. Reinterpreting the **same windows and stopping times** under all six orders, the smallest kinetic fit residual selected the true order. The resulting hypothetical endpoint error was 0.099 mm. This retrospective check motivates testing order before transfer. The original failure stands. [Audit](misses.py) · [Values](misses.json)

**Development only.** All eight earlier Crossdrive wrong commitments passed with Echo on their original goals, free histories and transmission laws. These cases informed development. They are four bodies with two terminal variants each and are excluded from the 80 new draws.

This author-run MuJoCo study assumes an initially free interval, intentional excitation, fixed-base trees, scalar screw joints, an ideal rigid pickup, diagonal servos of known form, stable disturbances and independent smooth monotone transmissions with a known central identity region. Computation delay, actuator limits, grasp search, backlash, hidden hysteresis and uncontrolled contacts remain open. No hardware, generic safe stopping or universal body recovery is claimed.

## Reproduction

Use [tested dependencies](../requirements-tested.txt) from the repository root. The report and viewer rebuild use saved results. For replay or audits, unpack all six `measurements-*.zip` downloads from the [release](https://github.com/ArtificialZeng/KineTape/releases/tag/echo-1) together.

```sh
python -m echo.report
python -m echo.view
python -m pytest -q tests/test_echo.py
python -m echo.replay measurements
python -m echo.view --extract measurements
python -m echo.basis measurements
python -m echo.misses measurements
```

Each `measurements/SEED-INDEX.npz` stores `a,u` and bridge observations and references, `pull,pull_ref`, adaptive `b,v` and passive `passive_b,passive_v`, and Echo transfer `obs,ref` and finish `final,cmd` when available. Forced evaluation of declined plans is separate from deployed replay. Suffixes `_plan,_end,_hold` label candidate rigid plans, motor endpoints and simulated hold states. Hidden parameters and targets are evaluator-only. Run `python -m echo.study /tmp/echo --jobs 5` in a fresh directory for new dynamics. Complete rows are reused on restart. Numerical fitting may depend on platform.
