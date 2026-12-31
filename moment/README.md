# Turn gravity. Will it hold?

[Explore 24 bodies](https://artificialzeng.github.io/KineTape/results/gravity.html?lang=en) · [Proofs](THEORY.md) · [中文](../docs/gravity.zh-CN.md) · [Protocol](protocol.md) · [Data](data)

A controller receives a goal for one or two points on a previously unseen robot. Each marker is attached 22–64 mm away from its unknown link center of mass. It must learn an entire formula for holding the reached posture. **The final direction of gravity is withheld until the formula is frozen.** A separate scorer chooses the direction maximizing nominal effort error.

[![Compare predicted efforts with static truth at any gravity direction](../docs/gravity.png)](https://artificialzeng.github.io/KineTape/results/gravity.html?lang=en)

## How much information is needed?

In a tree with $r$ hinges and $s$ slides, $3r+2s$ independent linear coefficients determine gravity compensation and linear zero-preload spring effort over every posture and every gravity direction. A hinge needs a two-dimensional projected subtree moment and a spring. A slide needs a subtree mass and a spring. Individual masses and centers can remain unknowable. Two links with a factor of two difference in mass can produce identical static data. See the [construction and proof](THEORY.md).

**Three generic simultaneous static readings suffice** with exact telemetry under stated visibility conditions. Two cannot suffice in general. The same acquisition can infer the joint tree and transmission from marker motion, given an additional home pose frame. This counts fully observed poses. It gives no robustness guarantee.

In an [ideal test on 36 new bodies](data/three.json), three upright configurations recovered 36 labeled trees. At one independent new configuration per body, the largest absolute effort error maximized over the entire unit sphere and all motors had median $5.31\times10^{-13}$ and maximum $5.67\times10^{-9}$. This was double precision without injected noise, using direct static queries. It did not involve reaching. [Compact model](compact.py) · [Scorer](three.py).

## Noisy MuJoCo challenge

The [earlier controller](../stranger/README.md) observed every center of mass. Here the marker offsets, masses, joint axes, port assignment, gains, springs, damping, armatures and rotational inertias are hidden. The policy knows the tree family, a fixed base, calibrated persistent pose tags, one independent motor per hinge or slide, bounded errors, gravity and physical bounds. It sees exact port encoders and settled control efforts. Position and orientation noise radii are 2 µm and 1 µrad, with 0.00025 allowed total effort error. There is no training or model reset in a trial.

A conservative [linear program](law.py) bounds compatible holding forces. At the target it must enclose error within 0.045 in generalized motor units simultaneously for all unit up vectors, with predicted marker errors below 2 mm. After a single upright approach a new gravity vector takes effect with active feedback off for 400 ms. Passive damping remains. The scorer checks the actual 2 mm hold limit every millisecond.

| Condition on the same 24 bodies | Passed | Measurements including refusals |
|---|---:|---:|
| Upright observation, only upright holding requested | 24/24 | 69 |
| Upright observation, every direction requested | 4/24 | 191 |
| Two upright readings, then fixed X/Y/Z cycling | 24/24 | 77 |
| Two upright readings, then joint choice of motion and direction | 24/24 | 77 |

The first two motions share a common history. In the fixed and chosen direction arms every individual measurement count matched. Both permit an extra intervention by changing the simulated uniform gravity vector during sensing. **There is no measured count advantage for adaptive direction selection.** The simulation omits actual platform tilting, its latency and energy costs. The upright-only method ran out of readings on 20 cases. Such refusals concern this conservative policy and budget. No impossibility for alternative policies follows.

In the selected-direction arm the largest nominal error over all directions and bodies was 0.004894 or less. The largest observed hold error at the adversarial nominal direction was 0.01616 mm or less. Without changing the upright effort at the switch, only 5/24 stayed within 2 mm. Using prior midpoint parameters but updating direction gave 20/24. These comparisons start from the same reached state. Each of 20 bodies retained an outer mass interval at least 0.20 kg wide for at least one link. This is uncertainty in the outer model. The separate exact ambiguity example establishes non-identifiability.

The [scorer](arena.py) maximizes nominal effort discrepancy exactly from four coefficient rows per motor. It executes the dynamic hold for **one** such direction per body and arm. That direction need not be worst for transient drift. The viewer uses the recorded coefficients to update nominal efforts and separately labels the one recorded dynamic test. [Full records](data/cases.jsonl) · [Summary](data/summary.json).

## Context, limitations and reproduction

[Gravity parameter identification](https://users.cs.utah.edu/~jmh/Papers/Ma_ICRA96.pdf) and [base inertial parameters](https://onlinelibrary.wiley.com/doi/10.1002/rob.4620080405) are established ideas. This experiment studies the observation count for a particular hidden-tree model, tests adversarial changes of direction and exposes the gap between exact recovery and noisy certification. It does not establish external priority or hardware performance. Free space, no collisions, ideal encoders, bounded marker errors, a common servo, attainable targets and static loads are strong assumptions.

Use the [tested dependencies](../requirements-tested.txt) in the repository root. Trial generation was frozen in [the protocol](protocol.md) before each run. The reference data remain in `moment/data`.

```sh
python -m pip install numpy==2.6.0 scipy==1.18.1 mujoco==4.2.0 pytest==9.2.0
python -m pytest -q tests/test_moment.py
python -m moment.batch scratch/gravity
python -m moment.three scratch/gravity
python -m moment.page
```
