# When is another measurement necessary?

[Change the travel cap](https://artificialzeng.github.io/KineTape/results/budget.html?lang=en) · [中文](../docs/budget.zh-CN.md) · [Full argument](THEORY.md) · [19-page note, new results on pages 17–19](knowledge-and-motion.pdf) · [Arm experiment](../lift/README.md)

[![Travel cap and the minimum unavoidable axial motion](../docs/budget.png)](https://artificialzeng.github.io/KineTape/results/budget.html?lang=en)

Keep the measurements and the goal fixed. The answer to “do I know enough?” changes with the permissible route. This is an analytical result with an executable construction. The [seven-arm MuJoCo experiment](../lift/README.md) uses a different measurement protocol and an approximate stopping test.

## A decision the robot can justify

After static support and two independent acceleration responses at rest, the remaining inertia varies along one axis. Suppose the requested turn is about that very axis, by **30°**. We require all compatible objects to use the same commands and follow exactly the same path from rest to rest. Allow arbitrary continuous rotations.

| Allowed cumulative angle | Least unavoidable axial travel | Consequence |
|---:|---:|---|
| 20° | Infeasible | Even the direct turn exceeds the allowance |
| 30° | 30° | Resolve the missing inertia |
| 90° | 19.091° | Resolve the missing inertia |
| 150° | 0° | Two readings suffice |

The shortest shared path turns through **143.875°** in total, rounded. It spins about known directions at every instant. The effect of those turns is a rotation about the unknown direction. The threshold concerns this remaining ambiguity **after** the two readings. A different probe design may leave a different unknown axis.

For target angle θ in [0,π] and cap C ≥ θ, using radians, define d² = θ(4π−θ). The minimum integrated absolute spin about the missing axis is max(0, (d²−C²)/(4π−2θ)). Multiplying by the remaining inertia interval radius r gives the sharp minimum integrated worst-case angular momentum error. For a maneuver lasting T, multiply this error by 4/T² for a lower bound on peak moment error. This second bound can be loose. The [proof](THEORY.md) separates the classical horizontal distance from the proposed uncertainty tradeoff.

## Beyond a free body

Once the unloaded mechanism is known, the remaining inertia differences at each mount define a set of body rates they all annihilate. Starting at rest, staying in those sets is necessary and sufficient for common joint commands along a common motion under the stated rank assumptions. If every set contains a plane, every joint configuration in the same connected regular open region is reachable given unlimited time and actuation. A point target only has to lie in the image of that region. Finite joint paths, torque limits, deadlines and singularities still matter.

With k independent rigid loads, static support and **two simultaneous rest queries** generically give these planes. Complete load prediction takes three. The result requires a known fully actuated mechanism, a stacked mount Jacobian of rank 6k at the query posture, rank 3k of the angular map along the regular region, exact sensing, physical interiority and no unmodeled forces. Each query returns an entire joint vector. A fixed seven-axis robot cannot supply independent wrench observations for eight loads by this argument.

[Algebraic witnesses](example.json) use 1, 2, 4 and 8 ideal wrists on a common carrier with 7, 13, 25 and 49 ports. The implementation reconstructs the measured inertia action and builds a physically distinct alternative at every mount. It checks two matching acceleration responses, common turn moments and a different off-plane effort. These are numerical checks of equations. The continuous trajectories are sampled analytically. There is no time-stepped multi-arm simulation or hardware test in this section.

## Reproduce

From the repository root with Python 3.12 and the [tested dependencies](../requirements-tested.txt), run the following. ReportLab is optional for the note.

```sh
python -m budget.example
python -m pytest -q tests/test_budget.py
python -m pip install reportlab
python -m budget.paper
```

```python
from math import radians
from budget.geometry import decide, trajectory

z = decide(radians(30), radians(150), radius=0.01, duration=2)
if not z.measure_again:
    R, omega, alpha = trajectory(z, [0, 0, 1], [0, 0.5, 1, 1.5, 2])
```

[Observation equations](bear.py) · [Decision and attaining trajectory](geometry.py) · [Constructed examples](example.py) · [Offline interactive plot](../results/budget.html)

This is a research proposal pending independent mathematical and empirical review. Prior work includes [sub-Riemannian distances on SO(3)](https://arxiv.org/abs/1411.4718) and [data informativity](https://arxiv.org/abs/1908.00468). No priority claim is intended.
