# Two indistinguishable loads, one motor program

[Interactive comparison](https://artificialzeng.github.io/KineTape/results/transport.html?lang=en) · [中文](../docs/transport.zh-CN.md) · [Full note, new work on pages 9–11](unknown-loads.pdf) · [Derivation](THEORY.md) · [Protocol](protocol.md) · [All results](data/summary.json)

[![Two alternative loads on a single arm and the least achievable worst error on three paths](../docs/transport.png)](https://artificialzeng.github.io/KineTape/results/transport.html?lang=en)

A robot that lacks enough information for a given maneuver can change the maneuver itself. On a single coupled arm, we construct a family of motions whose continuous-time inverse dynamics is identical for all payloads compatible with two observations. We also compute the least possible worst motor error for **any given discrete path**, instantiate extreme payloads, and test the same commands on each. This study concerns an ideal rigid-body model and simulated execution.

## Try record 103017

Imagine two rigid objects of the same mass and center, with different rotational inertias. They give the same static balancing torque and first acceleration. What happens next depends on the path.

| Plan | Prospective screen | Both selected objects passed | Original commands cover the entire family | Optimal commands cover the entire family |
|---|---:|---:|---:|---:|
| Point goal only | 8/28 | 17/28 | 9/28 | 15/28 |
| Constrain final orientation | 21/28 | 28/28 | 24/28 | 26/28 |
| Constrain the whole path | **28/28** | **28/28** | **28/28** | **28/28** |

The first two columns report a frozen test. All plans met the IK, motor and joint bounds. For comparison the evaluator executed every plan in simulation, including declined ones. All admitted plans passed on both tested objects. The point-only plan worked on the first object in **28/28** cases, yet failed on its alternative in eleven. Seven exceeded the 2 mm point tolerance, eight exceeded the 0.055 effort tolerance, with overlap.

The last two columns are a subsequent analysis of nominal motor efforts along the chosen path under all supported mass distributions consistent with the observations. Optimal commands use each row's interval midpoint. These columns **do not bound actual endpoint error**. Changing only the final orientation solved every original pair. Projecting the whole path lowered the least worst nominal error on all 28 paths. The median of the per-case ratios relative to the endpoint-only plan was 735. This is a conditional ambiguity reduction. It is not a speedup or a position accuracy ratio.

## What the arm knows and learns

1. An unfamiliar serial robot starts with no model file, labels, demonstrations or training. It uses the [three unordered point clouds and seven-plus-three measurements](../orbit/README.md) to find its body and reach a pickup while in motion. All 28 reaches passed. The full-state planner gets ten simultaneous motor observations during that phase. A 2 kHz servo reads exact position and velocity.
2. A simulated dock removes residual speed without changing joint position. An unseen rigid load attaches at the target point. Static balance gives the mass and two first-moment components. The first 0.5 ms torque step toward a second point goal supplies one more component and the inertia applied to the measured angular acceleration axis. Three independent inertia entries remain unknown. The planner gets motor data and goals, with a known model class, support radius and calibrated sensors.
3. Where the spatial Jacobian has full rank and physical moments are interior, the [derivation](THEORY.md) identifies the exact continuous-time family. The attachment can translate freely in the information model. Rotation must be about the measured axis. The controller solves IK with this freedom and corrects intermediate poses. Joint feasibility remains a separate check.
4. The controller precomputes the next 1,900 commands. It receives no more feedback during 750 ms of travel and 200 ms of holding. Discrete finite differences leave small errors, so it checks all nominal torque rows.

The seven modified serial arms are Panda, Gen3, iiwa14, Sawyer, Lite6, UR10e and UR5e. The external models retain their inertial chains from the [pinned MuJoCo Menagerie sources](../nameless/sources.json). The harness changes actuators, removes contacts and uses simulated landmarks. The three-joint leg in the earlier fixed-trunk Go2 is excluded by the wrench rank assumption.

## A physical counterexample to judging a plan by a successful pair

The initial twin splits the hidden ellipsoid into two half-density copies shifted 250 mm in opposite directions along the observed axis. Static efforts matched exactly. First-step acceleration differences were below 3.5×10⁻⁹ port units per second squared. Both copies fit the assumed ball of radius 0.52 m. Across the 28 projected pairs, maximum actual hold error was 0.00755 mm. The object pairs are deliberately related, not independent draws.

The endpoint-only policy declined seven plans. The sharper retrospective calculation splits them into three cases already covered by the original commands, two that can be covered by changing commands, and two that require changing the nominal path or obtaining more information. These last two passed on the original object pairs.

| Case | Minimum worst error on endpoint-only path | Minimum worst error on projected path |
|---|---:|---:|
| 103010 | 0.074692 | 0.000152 |
| 103017 | 0.085065 | 0.000209 |

At 0.055 tolerance these are strict separations. We turned the two endpoint-only extremizers in each case into **three point masses per object**, combined them with the original arm inertia and executed the frozen programs from the dock. The endpoint-only commands exceeded the effort limit on two of four objects. All four met the 2 mm point limit under both policies. The projected plans passed every check. [Offsets, masses and executed paths](data/extremes.jsonl) are public.

These are small simulated trials with exact sensing, rigid attachment, a support fixture, no collisions and no software latency. The worst-case computation assumes the inferred unloaded model is exact and evaluates nominal states. Neither hardware reliability nor priority has been independently assessed. See [related work and limitations](THEORY.md#4-what-is-established).

## Reproduce

Use Python 3.12 with the [tested dependencies](../requirements-tested.txt) at repository root. The analytic after-study and tests use archived observations only.

```sh
python -m pytest -q tests/test_transport.py
python -m transport.report
python -m transport.page
# Optional, with ReportLab
python -m transport.paper
```

To generate new simulations use a separate directory. The extreme-object replay uses the archived packets and independent MuJoCo scoring at the recorded dock configurations.

```sh
python -m nameless.models /tmp/kinetape-models
python -m transport.bench /tmp/kinetape-models /tmp/kinetape-loads
python -m transport.extremes /tmp/kinetape-models
```

The [controller](motion.py) contains no MuJoCo calls. The [evaluator](bench.py) mounts loads and forks each comparison. The [bound solver](bounds.py) gives endpoints for all rows and [archived witnesses](data/bounds.jsonl) for the widest one. The [atomic construction](extremes.py) realizes these moments in the support ball. The nominal observations and executed tracks are separated in [packets](data/packets/) and [evaluation records](data/results.jsonl). The two final columns were computed after the paired study, and their midpoint commands have not been validated as a tracking policy.
