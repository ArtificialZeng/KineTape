# Crossdrive · How does the last drive calibrate itself?

[Interactive experiment](https://artificialzeng.github.io/KineTape/results/crossdrive.html?lang=en#1570839) · [中文说明](../docs/crossdrive.zh-CN.md) · [Mathematics](THEORY.md) · [Policy](policy.py) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/crossdrive-1)

[![Ratio observations and the two terminal commands](../docs/crossdrive.png)](https://artificialzeng.github.io/KineTape/results/crossdrive.html?lang=en)

Two simulated robots have the same pickup history and the same relative pose goal. Only the final drive behaves differently away from home. In [pair 1570839](https://artificialzeng.github.io/KineTape/results/crossdrive.html?lang=en#1570839) the controller chose **0.2955 and 0.1888** as final motor coordinates. Both deliveries stayed within 0.44 mm and 0.15°. Using any single terminal coordinate for both gives a worst-case angular error of at least 1.78° under the stated tracking tolerance.

[Protocol and implementation frozen before evaluation](https://github.com/ArtificialZeng/KineTape/tree/3c488380e26813068b74f6534de4a3d9687e9690/crossdrive) · [Protocol](PROTOCOL.md) · [Per-pair scores](scores.json) · [Summary](report.json) · [Window records](traces.json)

## What the robot learns

[Odometer](../odometer/README.md) measured one drive against downstream drives parked near their reference positions. It needed a linear final drive. Here **every carrying drive has an unknown nonlinear transmission**. All can move together. A constant unknown diagonal rotor inertia drops out of the cross terms. Each pair of motors reveals a product of local transmission ratios once the configuration-dependent rigid coupling has been accounted for.

In an ideal graph of nonzero couplings, a single odd cycle can replace a known reference ratio in its connected component. The algebra is established. Our [path result](THEORY.md) deals with the missing configuration in the denominator. Start at a known reference, use the current pose estimate to infer ratios, then integrate motor increments to update that same pose. We give sufficient conditions for uniqueness, a stability bound, a path ambiguity and a separate task-level lower bound. The interactive graph uses illustrative edges and true ratios to explain the rank test. The plotted estimates are from the actual noisy simulations.

The deployable entry point is `perform(n, read, delta, turn)`. It receives port count, noisy motor positions and velocities for its commands and a relative goal in the incoming gravity and two-chord frame. It receives no torque, camera data, gear parameters, body description, seed or target joint vector. No offline training. The shared [pickup routine](../unfold/README.md), excitation signals, model family, inverse kinematics and decision rules are programmed. The controller estimates which motors carry the load and in what order, a local rigid model and normalized physical parameters. It revises each endpoint during the same transfer, using an empirical error allowance to decide when to stop measuring. Only the evaluator forks a state.

## Forward results

The first cohort selects by axis types and conditioning. A spin may be helical. The second uses consecutive seeds with 6–8 carrying drives and partially reversing ratio curves. Both include 2–4 extra ports. Require the entire last 200 ms within 1 mm, 0.5°, motor box ±0.5 and 0.0004 per motor of the committed endpoint. Both twins must pass. Pull alarms, declines and exhausted windows count as failures.

| Method | Three spins, 36 pairs (72 runs) | Varied, 24 pairs (48 runs) |
|---|---:|---:|
| **Crossdrive, deployed** | **22 (44)** | **20 (40)** |
| Previous serial rule | 0 (0) | 3 (6) |
| Exchange twin endpoints | 0 (0) | 2 (4) |
| Keep the original endpoint | 0 (0) | 0 (0) |
| Estimate each ratio independently | 0 (0) | 2 (5) |
| Self-inertia only | 0 (1) | 0 (1) |
| Graph with home couplings | 1 (3) | 0 (0) |
| Graph with first-order couplings | 26 (52) | 15 (30) |

The comparisons force feasible endpoints. The last four inherit the active observation windows and stopping times. **Post hoc gate check** on the same windows gives 26 vs 26 pairs in the first cohort and 20 vs 15 in the second when forcing both finite and first-order graph estimates. Applying the finite model's send decisions to both gives 22 vs 22 and 20 vs 15. The first cohort supports joint estimation but shows no pair-count advantage for the more detailed coupling model.

Primary paired sign tests against serial and exchanged commands give 22 wins and no losses each in the first group, 17 and 18 wins respectively with no losses in the second. Two-sided exploratory p-values are $4.77\times10^{-7}$ twice, $1.53\times10^{-5}$ and $7.63\times10^{-6}$ without multiplicity correction. The comparisons target a specific limitation of the earlier method. They do not establish superiority over general robot identification systems.

For **35/36** three-spin pairs the numerical angular bound excludes any shared nominal tip coordinate even allowing arbitrary earlier rotations and terminal tracking deviations. All 22 successful pairs in this group are among those 35. The bound is inconclusive for [1571241](https://artificialzeng.github.io/KineTape/results/crossdrive.html?lang=en#1571241). It was not applied to the varied cohort. A shared feedback policy can still adapt to later readings.

| Diagnostic | Three spins | Varied |
|---|---:|---:|
| Exact pickup time, pull alarms | 36/36, 0 | 24/24, 0 |
| Exact carrying order | 36/36 | 23/24 |
| Median relative error of mass / reference stiffness | 0.0528% | 0.1205% |
| Median measurement duration, concurrent / serial | 1.325 / 3.949 s | 1.241 / 4.093 s |
| Finished traces with a window outside all reference intervals | 62/64 | 36/48 |
| Median absolute tip travel error against the fitted plan | 0.0000822 | 0.0000917 |
| Local ratio errors over 0.003 | 997/10,749 | 1,028/8,419 |
| Axis endpoints outside estimated error budgets | 0/384 | 4/338 |
| Sent and missed / declined / timed out | 4 / 16 / 8 | 4 / 4 / 0 |

Times cover the measurement transfer including failed attempts, excluding pickup, the 1.5 s finish and compute. The mass reference uses the lowest-numbered true carrier for scoring. A common effort scale is unobservable. Travel errors use effective joint coordinates, with no conversion to metres. They cover all completed traces, including declined proposals. The denominator of axis budgets uses inferred paths. [1590714](https://artificialzeng.github.io/KineTape/results/crossdrive.html?lang=en#1590714) includes an extra inferred carrier.

**Eight wrong commitments across the two cohorts.** For every one, even perfect transmission correction at the chosen rigid endpoint would miss the pose tolerance. See [1571753](https://artificialzeng.github.io/KineTape/results/crossdrive.html?lang=en#1571753) and the [timeout](https://artificialzeng.github.io/KineTape/results/crossdrive.html?lang=en#1570924). A good ratio fit alone cannot certify the body model. The next open problem is to make the motion distinguish rigid pose hypotheses as well.

This is an author-run MuJoCo simulation. It assumes a fixed-base tree of one-parameter joints, known servo form, timing and gravity magnitude, independent smooth monotone drives, an identity interval ±0.045, slope bounds and a sufficiently informative pickup. It does not cover arbitrary bodies, backlash, cross-coupled transmissions, unmodeled contact or hardware. The ideal theorem does not certify the noisy controller.

## Reproduce

Use the repository's [tested versions](../requirements-tested.txt) from the package root.

```sh
python -m crossdrive.report
python -m crossdrive.view
python -m pytest -q tests/test_crossdrive.py
```

Extract the five `measurements-*.zip` archives from the [release](https://github.com/ArtificialZeng/KineTape/releases/tag/crossdrive-1) into one directory. Replay three pairs plus a pull through the sensor-only interface, or rebuild the plots.

```sh
python -m crossdrive.replay measurements
python -m crossdrive.view --extract measurements
python -m crossdrive.view
```

Each `measurements/SEED.npz` has shared pickup `a,u,bridge,bridge_ref,b,v` and pull `pull,pull_ref`. The `slow_` and `fast_` prefixes identify the twin. `obs,ref` record the motion. On completed solves `ticks,x,H,d,sv,res,tail,plan,s,err,stop` describe the windows and stops. `truth` and the transmission laws are evaluator data. `active_cmd,active_final` record the final servo including forced scoring on declines. `hold` suffixes give the last 200 motor states by action. For fresh dynamics use `python -m crossdrive.study /tmp/crossdrive --jobs 5` with an empty directory. Completed rows are reused on restart. Nonlinear fits can vary by numerical platform.
