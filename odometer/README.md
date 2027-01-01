# Odometer · A robot measures the drive that is moving it

[Try a shared endpoint](https://artificialzeng.github.io/KineTape/results/odometer.html?lang=en#1208342) · [中文说明](../docs/odometer.zh-CN.md) · [Equations and proofs](THEORY.md) · [Controller](policy.py) · [Downloads](https://github.com/ArtificialZeng/KineTape/releases/tag/odometer-1)

[![Two motor transmissions carry the same load to the same target](../docs/odometer.png)](https://artificialzeng.github.io/KineTape/results/odometer.html?lang=en)

Two unfamiliar simulated robots receive the same task and share every observation through pickup. On one robot a transmission slows down beyond its central range. On the other it speeds up. **No common motor endpoint can meet the angular tolerance on both robots in any of 48 three-spin pairs** under the specified limits. Measuring in motion and revising the command passed on both twins in 41 pairs. Reusing the first command after the identical measurement motion passed in zero. A second group with different transmissions and more varied kinematics passed in 22/24 pairs.

[Protocol and code before evaluation](https://github.com/ArtificialZeng/KineTape/tree/e625df9ceb4e936b8cf2a147330e768d987263fd/odometer) · [Protocol](PROTOCOL.md) · [Scores](scores.json) · [Summary](report.json) · [Measured strokes](traces.json)

## What changed

In [Unfold](../unfold/README.md), a retrospective threshold could copy all the active decisions. Here the goal requires changing the endpoint itself. To isolate the effect, score the original and exchanged endpoints from the same post-measurement state with the same final feedback controller. Report all failures and all declines. Each deployed run has a single history. Only the evaluator forks states.

The controller receives a port count, its own commands, noisy positions and velocities at 1 kHz, and a relative goal in the incoming motion frame. No camera, torque readings, joint types, gear curves, seed or training data. It uses the [earlier pickup procedure](../unfold/README.md) to identify a load event, infer the carrying order and fit a reference geometry. A pull with identical static loading but no added inertia must remain undetected. The incoming axes use gravity and two 19 ms approach chords.

The position-dependent gear ratio on an upstream drive scales its cross-inertia with downstream drives. A constant diagonal rotor inertia cancels from that readout. The robot integrates these ratios to estimate actual joint travel. It chooses which drives to measure from the motion required and the pose sensitivity. It progresses from proximal to distal so later drives remain near their reference position. Small simultaneous excitations help estimate each coupling. A scalar minimax rule asks when the remaining unknown travel is sufficiently small to finish. [Derivation](THEORY.md)

## Results on fresh simulated bodies

The primary 48 mechanisms have three rotational or helical and three sliding axes on the load path, selected by axis type and conditioning before testing. The matched difference is on the middle spin. The other 24 are consecutive seeds with 6–8 carrying drives, no axis-type screen and a two-stage ratio law that partially reverses. The varying port is random. Each pair has 2–4 additional motor ports. The controller knows neither cohort nor twin.

Each cell reports successful **pairs** followed by individual deliveries in parentheses. The 200 final samples must all be within 1 mm and 0.5° of the target, within 0.0004 motor units of the endpoint and within the ±0.5 box. A refusal is a failure.

| Decision policy | Three spins, 48 pairs (96 runs) | Varied, 24 pairs (48 runs) |
|---|---:|---:|
| Immediate nominal command | 0 (0) | 1 (2) |
| Previous risk cutoff 1.25 | 0 (0) | 1 (2) |
| Same measurement, frozen endpoint | 0 (0) | 1 (2) |
| Exchange twins' endpoints | 0 (0) | 2 (4) |
| Diagonal inertia on the same windows | 0 (9) | 8 (19) |
| Remove injected excitation and decide again | 0 (1) | 0 (0) |
| **Integrate measured cross-inertia** | **41 (82)** | **22 (44)** |

Relative to frozen, active gained 41 and 21 pairs respectively, with no losses. Relative to swapped, the gains were 41 and 20 with no losses. Unadjusted two-sided paired sign tests give $p=9.09\times10^{-13}$ for both primary comparisons on three spins, and $9.54\times10^{-7}$ and $1.91\times10^{-6}$ on varied bodies. Sampling deliberately creates challenging twins. This comparison does not measure prevalence on real robots. The diagonal control inherits the active stop and extrapolates locally. Quiet redoes its own timing. Neither exhausts all possible alternative estimators.

| Audit | Three spins | Varied |
|---|---:|---:|
| Exact pickup sample | 48/48 | 24/24 |
| Exact carrier order | 48/48 | 23/24 |
| Pull alarms | 0 | 0 |
| Active commitments that failed | 4 | 2 |
| Active refusals | 10 | 2 |
| Median measurement motion after initial fit | 2.247 s | 2.535 s |
| Worst measurement duration | 6.116 s | 4.849 s |
| Median worst position / angle error among sent commands | 0.081 mm / 0.115° | 0.098 mm / 0.082° |
| Sampled ratios outside the assumed ±0.003 | 774/5372 | 170/2779 |
| End travel outside the estimated interval on measured strokes | 0/286 | 0/170 |

**The stopping rule is conditional.** Many local ratios exceeded the assumed error allowance. Integrated errors were smaller in this sample. The model fit, multi-axis combination and finite sensing errors have no unconditional guarantee. On [1208743](https://artificialzeng.github.io/KineTape/results/odometer.html?lang=en#1208743) the controller sent both commands and missed angular tolerance by about 0.05° on each. On [1209328](https://artificialzeng.github.io/KineTape/results/odometer.html?lang=en#1209328) both declined commands would have passed. In [1254201](https://artificialzeng.github.io/KineTape/results/odometer.html?lang=en#1254201) even exchanged endpoints succeeded.

**The lower bound has a separate basis.** The angle between the first spin and the rotated last spin depends on the middle coordinate alone. The polar-angle error lower bounds orientation error, even granting arbitrary outer rotations. With tracking allowance, numerical lower bounds on the worse twin range from 0.702° to 3.069° across the first 48 pairs. This concerns a common motor endpoint, with identical acquisition histories and bounded tracking. It does not rule out a different feedback strategy. There is no such claim for the second cohort.

**What is provided.** The fixed-base screw family, servo law, gravity magnitude, empty start and calibration waveform are specified. The central ±0.045 range is linear and the final carrying drive is linear. The controller knows bounds on transmission ratio and its variation. The loaded identification window takes 1.770 s after a 90 ms transition. Each final transfer adds 1.5 s. Computation pauses simulation. No obstacle, torque-limit, backlash, time-varying slip or hardware validation. MuJoCo supplies full-coordinate mechanics. The [reduction](rig.py) adds nonlinear transmission dynamics and the servo integrator.

## Relation to prior research

[Robot morphology discovery from sensorimotor data](https://pubmed.ncbi.nlm.nih.gov/38091427/) and [dual control for manipulation under payload uncertainty](https://arxiv.org/abs/2510.20483) are relevant prior directions. This experiment studies an unknown position-dependent transmission with indistinguishable central histories, a cross-inertia travel estimator and an endpoint incompatibility test. The comparison is internal. No external benchmark win or priority is claimed.

## Reproduction

Use the [tested environment](../requirements-tested.txt) from the repository root. Summaries, tests and the offline page rebuild without full rollouts.

```sh
python -m odometer.report
python -m odometer.view
python -m pytest -q tests/test_odometer.py
```

Extract all six `measurements-*.zip` files from the [release](https://github.com/ArtificialZeng/KineTape/releases/tag/odometer-1) into a shared directory. Replay both paths of three pairs plus one pull, or regenerate the display data.

```sh
python -m odometer.replay measurements
python -m odometer.view --extract measurements
python -m odometer.view
```

Each file is `measurements/SEED.npz`. Shared `a,u` and `b,v` are sensor windows and references. The `bridge` and `pull` windows have matching `_ref` arrays. The `slow` and `fast` prefixes distinguish the matched worlds. `_obs,_ref` store measured motion. Per-port trace columns record elapsed ticks, directed position, raw ratio, coupling residual, integrated travel, planned motor distance, remaining uncertainty, cumulative allowance, sensitivity and diagonal estimate. `_active_cmd,_active_final` are the final references and readings, including forced scoring on declines. `_hold` is evaluator truth for the last 200 samples. The hidden map and effective target occur only in the evaluator and viewer.

To run new dynamics, use `python -m odometer.study /tmp/odometer --jobs 4` with a fresh directory. It resumes complete rows. Optimizer details can depend on the numerical environment.
