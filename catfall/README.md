# Catfall · Turn without a steering motor

[Interactive trajectories](https://artificialzeng.github.io/KineTape/results/catfall.html?lang=en) · [中文](../docs/catfall.zh-CN.md) · [Proofs](THEORY.md) · [Protocol](PROTOCOL.md) · [Release](https://github.com/ArtificialZeng/KineTape/releases/tag/catfall-1) · [Free translation and a shared task equation](AFLOAT.md)

A bearing turns freely. A stationary payload locks to an unknown moving branch at an unannounced instant. The robot reads only its yaw angle and slide positions. It has to find the event, discover its body, move the loaded and idle tips in opposite directions and finish at a requested heading. There is **no motor on the bearing**. The robot turns by moving internal slides in closed loops. During this final steering phase the cargo must remain within 5 mm of its target on the deck.

[![Same robot, same three turns, different cargo excursions](../docs/catfall.png)](https://artificialzeng.github.io/KineTape/results/catfall.html?lang=en#2061004)

The controller knows the family, number of ports, clock, yaw channel, initial rest state and task. It receives no wiring, joint vectors, link masses, cargo parameters, velocities, torques, contact switch, noise level or tracking model. A fixed exploratory waveform starts the attempt. The observed path determines the decision time, terminal slide settings, steering plane, turn radius and number of corrections. No training data or reset is used.

## Why identifying the load path matters

A controller that knows the cargo Jacobian can command several carrying motors to cancel each other. Unequal tracking lags can spoil that cancellation. Another possibility is to infer which slides never carry the cargo and turn using only those slides. Under independent multiplicative displacement errors this is the largest set of changes that preserves the loaded point for every calibration. In real dynamics even a fixed reference can move. The experiment measures this effect.

The two policies fork from **the same already identified and positioned robot**. They have the same geometric optimizer, range, per-loop timing, feedback and eight-loop budget. Only the allowed motor subspace differs. Both require the same identification stage. This tests how to use structure after inference. It does not compare the cost of obtaining a Jacobian with the cost of learning the tree.

| 128 regular simulations | Only idle branches | Full cargo Jacobian null space |
|---|---:|---:|
| All tip and heading tolerances at finish | 127 | **128** |
| Also within 5 mm throughout steering | **126** | 104 |
| Median peak cargo deviation | **1.065 mm** | 2.708 mm |
| Median total simulated time | 30.85 s | **29.85 s** |
| Median turns | 2 | 2 |

Both passed on 103 machines. Only idle steering passed on 23, only cancellation passed on one, and both failed on one. Idle steering reduced peak excursion on 123/128. A descriptive two-sided exact binomial test on the 24 discordant pairs gives $p=2.98\times10^{-6}$ under equal conditional win probability and independent pair signs. This analysis was added after the runs. As another post hoc check, among 76 machines with equal turn counts the full scores were 76 and 67. Timing is affected by the policy, so this subset cannot replace the main comparison.

**The measurement problem.** The detector found the exact capture sample, labeled tree and carrying port for all 128 regular cases. Median survey RMS discrepancy between slide commands and observed physical positions was 0.245 normalized motor units. Decisions occurred 8–12 seconds from start. The median worst relative error among individual mass ratios was 0.75%, with a maximum of 16.27%. Only one bearing met the heading tolerance at the end of the initial positioning motion. The closed paths supplied the rest of the turn.

* [2061004](https://artificialzeng.github.io/KineTape/results/catfall.html?lang=en#2061004) used three loops in each branch. Peak deviations were 1.46 and 7.34 mm.
* [2061064](https://artificialzeng.github.io/KineTape/results/catfall.html?lang=en#2061064) ran out of turns with a 0.025 rad heading error using idle slides. Both policies failed the full task.
* [2061096](https://artificialzeng.github.io/KineTape/results/catfall.html?lang=en#2061096) is the counterexample. Cancellation passed. Idle steering peaked at 5.167 mm.

## Cases that should make a controller hesitate

**Tenfold position noise.** Idle steering delivered on 33 of 64 new free bearings. The gate committed 34 times and declined 30, including two false drag classifications. The one failed commitment exhausted its turn budget. The cancellation continuation passed on 25. The primary noise level is small, 0.00001 rad for yaw and 0.00001 normalized motor units, equivalent to roughly 1–2 micrometres at the slides. The gate is heuristic.

**Drag.** For the specified viscous bearing law and stationary pickup, angular momentum plus damping times unwrapped bearing angle stays zero. At final rest this forces the initial heading for any strictly positive damping. The policy identified drag in all 32 damped cases and declined the turn. The evaluator then forced the withheld plans for diagnosis. Eleven would have passed the entire short check. After 18 more seconds of fixed references **zero of 32** still met the heading tolerance. [Inspect the drift](https://artificialzeng.github.io/KineTape/results/catfall.html?lang=en#2063002). The simulation gate cannot distinguish arbitrarily small positive damping from zero.

**False pickup.** In 24 additional runs an internal slide impulse replaced cargo attachment. No run received permission to deliver. This is evidence for this impulse family only.

## What changed from Spindle

[Spindle](https://github.com/ArtificialZeng/KineTape/tree/main/spindle) measured yaw effort while imposing exact trajectories. Here MuJoCo integrates every DOF with hidden drive lag, damping, stiffness and inertia. Angular momentum supplies two position laws with unknown, different scales. The rank-one inertia change caused by pickup aligns them. The recovered model reveals the unloaded branches and the direction of loops that can produce a net turn. [The mathematical note](THEORY.md) gives the rank condition, orientation and mass recovery, the precise robust-motion statement, a curvature criterion and the positive-damping obstruction.

This is an author-run, fixed-axis planar simulation with a common root slide. All trees have 7–12 translation ports and 2–4 tips. Targets use the actual capture radius and its radial and tangential directions. The cargo attachment is an ideal inelastic weld with prescribed geometry. The survey is deliberate excitation. It has no grasp search, obstacle avoidance or collision model. The 5 mm guard begins at steering and uses a bearing-fixed frame. It allows the cargo to travel through world space as the bearing turns. No hardware test, external replication, universal body discovery or priority claim is implied.

## Reproduce

[Controller](policy.py) · [Physical rig](rig.py) · [Frozen branch commit](https://github.com/ArtificialZeng/KineTape/commit/731661cee1667581b8914239b6d0ce51bf6a3bce) · [Scores](scores.json) · [Summary](report.json)

Use [tested dependencies](../requirements-tested.txt) from the repository or extracted code bundle. Extract the six `positions-*.zip` assets into the same directory. The first two commands need no tapes. The replay checks decision history, reconstructed mass ratios and endpoints, phase predictions and scores. It uses stored angle feedback at the ends of the approach and each turn.

```sh
python -m catfall.report
python -m catfall.view
python -m catfall.replay positions
python -m pytest -q tests/test_catfall.py
```

Each `positions/SEED.npz` contains `obs` at 400 Hz, evaluator `actual` at 20 Hz and, when available, `approach` and branch-specific `_pose` at 20 Hz. The `_yaw` fields store the scalar feedback used after each turn. At 400 Hz `_trace` stores true angle, absolute cargo excursion in metres and worst normalized tip error. The optional `_coast` records unpowered drift with constant slide references. Evaluation traces use float32. The noisy survey is float64. Rows marked `drag` may have evaluator-only forced continuations. The viewer uses decimated positions and peak-preserving error bins.

For fresh dynamics run `python -m catfall.study /tmp/new-catfall --jobs 4`. Existing completed rows in that folder are reused. To regenerate display data from the original archives run `python -m catfall.view positions`. The optimizer and choice of singular vectors can be platform-sensitive.
