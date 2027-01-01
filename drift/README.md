# Drift · One move toward the goal reveals a hidden failure

[Explore all 96 bodies](https://artificialzeng.github.io/KineTape/results/drift.html?lang=en) · [中文](../docs/drift.zh-CN.md) · [Theory](THEORY.md) · [Frozen protocol](https://github.com/ArtificialZeng/KineTape/blob/216833170b6330f88e61c9537afec40efcb73202/drift/PROTOCOL.md) · [Download](https://github.com/ArtificialZeng/KineTape/releases/tag/drift-1)

**87 of 96 simulated robots reached all four targets in every one of seven conditions.** The same robot with the same sensor history could be healthy or any one of six motors could have stopped accepting commands. A single simultaneous step toward the target let it observe the difference. It then planned the last 1.2 seconds without further feedback.

[![Seven paths toward the target under two policies](../docs/drift.png)](https://artificialzeng.github.io/KineTape/results/drift.html?lang=en)

## One continuous flight

[Chord](../chord/README.md) used a supporting guide, dedicated calibration and an announced power loss. Drift removes the guide and the failure label. It learns from a four-target task with deliberately structured exploration. Nothing is trained across machines.

1. An unfamiliar mechanism receives the four desired attitudes. The first 0.6 s provide exploratory motion. During the first three pointing tasks it steers by local encoder and attitude changes, with deliberate additional excitation. Each target must be held within 2° for the last 50 readings. After the third, infer the joint tree, axes, free inertia up to a scale and individual drive dynamics. The physical state carries over.
2. Turn partway toward the fourth target. A motor may lose drive torque or keep regulating to an old reference. There is no alarm. The controller compares the torque implied by motion with what its servo model would produce.
3. When evidence is insufficient, move all six ports in directions selected to advance toward the goal. Otherwise keep the same references. Both windows take 240 ms. Infer the port and mode again. Edit the model, estimate the current rates and simulate possible actions in the [C++ solver](../chord/engine.cpp).
4. Send one fixed 600-tick plan. MuJoCo scores a pass only if **all 101 samples** of the last 200 ms are within 0.25°. No retries, support, external position, camera, torque readings or joint-rate observations. A flight lasts 9.06 s in simulated time. The simulation waits for computation.

### What can and cannot be learned

For a serial chain there is an explicit family of different inertia and hinge parameters that lead to the same free rotations and relative joint motions, including after these changes to the drives. We choose one representative. We give a sufficient rank condition and an [algebraic construction](THEORY.md). At 20 previously unseen poses per robot, the median relative matrix error after **one scalar alignment per robot** was 0.0964%. The serial scale had median 1.445. The hidden physical matrices were used only to score. All 96 inferred parent maps were correct in this sample.

When a reference is constant, a motor that latches it can have the same observable history as a healthy motor indefinitely. Coupling measurement noise gave identical command and sensor arrays in all 96 matched sets of seven before the step and after waiting. The [action argument](THEORY.md#2-when-changing-a-command-is-necessary) proves that a simultaneous change on every channel can distinguish the seven in an ideal continuous model. The late latch time remains ambiguous. Noise, power loss and finite sampling require separate evidence.

## Predeclared comparison

Each of 48 serial and 48 random-tree bodies has seven paired continuations from a common flight. These are one healthy continuation and six possible late stale references. The primary unit is a body. It must pass all three earlier targets **and every final continuation**. The last column below shows the primary endpoint.

| Method | Fourth target, /672 | Four targets, /672 | All seven, /96 |
|---|---:|---:|---:|
| Decide, observe and replan | 660 | 648 | **87** |
| Wait, diagnose and replan | 213 | 210 | 0 |
| Wait, optimize one tape over seven models | 26 | 26 | 0 |
| Take the same action, plan as healthy | 207 | 204 | 0 |
| Always take the step | 660 | 648 | **87** |

The primary rate was 90.6% (exact 95% interval 82.9–95.6%), split 48/48 serial and 39/48 random trees. Each of the first three controls lost on 87 paired bodies and won on none (two-sided exact discordant-pair p = 1.29 × 10⁻²⁶ in the specified order). The common-tape solver had extra virtual trials but only three waypoints and one start. Its result does not rule out better blind control.

The adaptive policy **always moved in the seven-way test**. These results show no advantage of adaptive timing over always moving. In 640/672 cases the step also brought the body closer to the target. The median improvement was 0.686°. The diagnosis was correct on 671/672. Body 2391027, port 2, was classified as unpowered instead of stale and still succeeded. Try 2392001, port 1 for a correct diagnosis followed by a miss.

## Stress cases and uncertainty

Three additional branches per physical body exercise early loss, early stale and late loss. Each uses one random port. A power cut leaves inertia in place and removes drive torque and damping.

| Condition | Port and mode | Requested move | Fourth target | Whole route |
|---|---:|---:|---:|---:|
| Healthy | 96/96 | 96 | 96 | 94 |
| Late stale | 575/576 | 576 | 564 | 554 |
| Early loss | 96/96 | 0 | 85 | 85 |
| Early stale | 96/96 | 2 | 93 | 92 |
| Late loss | 96/96 | 68 | 91 | 90 |
| All paired branches | **959/960** | **742** | **929** | **915** |

79/96 bodies passed all ten routes. Across the 960 paired branches, always moving gave 913 route passes and waiting gave 448. The adaptive rule skipped 218 moves. The 2-pass difference from always moving is descriptive. All methods used the same time window. Of 921 plans with predicted worst hold error ≤0.12°, zero missed the **fourth** target. Eight more would have succeeded outside that threshold. This retrospective diagnostic does not certify safety. Actual execution did not depend on it.

### A simpler explanation tested after seeing the results

[Local controller](local.py) · [Paired evaluator](contrast.py) · [Per-case scores](local.json)

After the same measured step, flag the port with the lowest signed encoder travel if it moved less than half of its reference change. On the seven-way subset this simple rule located **672/672** including healthy cases. Then fit a weighted local turn Jacobian to recent and survey increments, exclude the flagged port and make one bounded correction. It reached the fourth target in 147/672 branches and all seven routes on 0/96 bodies. The matched input and observation history comes from the main policy, so this comparison isolates a terminal planning alternative. It does not compare the full system with a fully independent policy. The simple rule only labels the port, without classifying loss versus stale. It got 913/960 port labels across the always-move traces.

## Scope and reproduction

Six matched channels, a known hinge-tree and filtered servo family, a known fault vocabulary and a fault-free survey are strong priors. Base attitude is exact. Acceleration and encoders are noisy. Faults occur in designated windows of the last turn. Deliberate excitation and a fixed observation opportunity remain. No contact, gravity, slipping load, arbitrary damage or hardware evaluation. The evidence is internal. [Related work and proof boundaries](THEORY.md#4-context).

Use the repository root or extract KineTape-Drift.zip. Use CPython 3.12, a C++17 compiler and the [tested packages](../requirements-tested.txt). Install NumPy, SciPy, MuJoCo and pytest. Unpack the four records ZIPs into one directory named `records`. Open `drift.html` offline or run

```sh
python -m drift.report
python -m drift.replay records/2391027.npz --branch hold2
python -m drift.replay records/2391000.npz --branch early_off --save command.npy
python -m drift.view records
python -m pytest -q tests/test_drift.py
```

`replay` selects a recorded observation stream for the requested condition. Its policy receives only target attitudes and chronological observations, checks its own outgoing commands, and compares the generated plan with the archive afterward. No MuJoCo import is required for that path. The interactive figure uses all seven primary branches, samples rotations every 20 ms and projects rotation-vector errors onto a plane. Scores use full rotations every 2 ms. To regenerate in a fresh working copy, which replaces the score files, run

```sh
python -m drift.study --jobs 8 --out records
python -m drift.contrast records records/local
python -m drift.report > drift/report.json
python -m drift.view records
```

[Scores](scores.json) contain all branches, prediction errors and verdicts. [Report](report.json) includes medians, 90th percentiles and maxima in this order. Each `seed.npz` stores survey, slew and read arrays with six issued references, six encoders, a scalar-first quaternion and three accelerations. Shared arrays are stored once. The seven probes share `common_slew`. Waiting uses `healthy_wait_read` in these branches. `*_tape` holds issued commands. `*_actual` and `*_forecast` hold rotation vectors in radians. A duplicated ignore result can reuse the selected tape. `physical`, `poses` and `metric` are evaluator diagnostics. `local/seed.npz` holds only the extra local-control continuations. Use `allow_pickle=False`. The records and source archive are linked in the [release](https://github.com/ArtificialZeng/KineTape/releases/tag/drift-1).
