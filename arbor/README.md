# Which shaft comes first?

[Interactive trees](https://artificialzeng.github.io/KineTape/results/arbor.html?lang=en) · [中文](../docs/arbor.zh-CN.md) · [Proof and contact count](THEORY.md) · [35 records](records.json) · [Independent two-shaft construction](twins.json)

[![Two possible unloaded shaft orders reduced to one by a task load](../docs/arbor.png)](https://artificialzeng.github.io/KineTape/results/arbor.html?lang=en)

In the [original transfer](../fulcrum/README.md), a slight tilt revealed which shafts turned a box. The static signal alone could not determine their order. The earlier reach recorded another clue. A shaft closer to the carrier must accelerate all its descendants. How can a robot distinguish that extra inertia from an unknown motor gain?

**Divide two measurements of the same motor.** Fit its coupling to the axial angular acceleration of the flange during the unloaded reach. Divide that coefficient by the signed gain estimated from the change in holding effort after pickup. The unknown motor scale cancels. On the working path, the result decreases strictly from the flange to the load under the model.

Case 116020 gives the path **P11 → P9 → P10 → P2 → P6**. Estimated subtree inertias in $10^{-3}$ kg·m² are 14.70, 12.27, 7.38, 4.93 and 2.47. The unloaded model admits a second possibility with the last two exchanged. The load separates them. P7 is on an idle branch.

## Retrospective evidence

This analysis was devised after the [35 first encounters](https://github.com/ArtificialZeng/KineTape/releases/tag/fulcrum-1) were public. We first explored cases 116020, 116010 and 116036, then inspected 116032 as well. The counts include those cases. No new action or re-evaluation of delivery was used. The original controller did not use these inferred orders to act.

| Terminal shaft forest only | Empty approach | With one task contact |
|---|---:|---:|
| Single correct answer | 4/35 | 14/35 |
| Two candidates | 24/35 | 19/35 |
| Four candidates | 7/35 | 2/35 |
| True forest in returned set | 35/35 | 35/35 |

The ordered path to the loaded surface matched in **35/35**, including all 15 multi-shaft cases. Twenty paths contained just one shaft. In 21 cases the procedure retained multiple complete forests. These candidates are structural alternatives under the inference rule. They have not each been fitted to every known physical constraint. The upstream carrier order matched in 34/35. In 116032 the original policy refused to turn, and we used its provisional gain estimate. That refusal and incorrect carrier order remain failures in the original study.

## What can stay hidden?

The [derivation](THEORY.md) gives a recursive reconstruction for ideal coaxial mechanisms with nonzero gains and positive inertias. The only possible ordering ambiguities after using the unloaded coefficients are disjoint two-node subtrees. An informative load orders its own path. With selectable single-surface contacts, one per unresolved pair suffices to recover the complete topology. A family of mechanical counterexamples needs exactly that many in the worst case.

In the [numerical construction](twins.py), two opposed labeled orders differ by at most $1.53\times10^{-16}$ in encoder coordinates over 4,096 identical MuJoCo torque steps. A separate 0.7 kg static point load at a 70 mm offset and 0.1 rad inclination gives effort changes of 0.04079 and 0.04799. Swapping the order swaps the two readings. This is a constructed pair with role-specific inertias and armatures. The original free-box benchmark uses a fixed contact surface and offers no choice of test contact.

## Reproduce

Use the source archive and dependencies from [Fulcrum](../fulcrum/README.md#scope-and-reproduction) plus this directory and `tests/test_arbor.py`, or a checkout of the repository. Extract [the original measurement ZIP](https://github.com/ArtificialZeng/KineTape/releases/download/fulcrum-1/fulcrum-measurements.zip) as `packets`. The score, viewer, synthetic tests and two-rotor witness work without the ZIP. Only the final command requires raw data.

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_arbor.py
python -m arbor.score
python -m arbor.view
python -m arbor.twins
python -m arbor.scan packets > rebuilt.json
```

For the archive, use the saved carrier fit, measured encoders and efforts, and the last aligned gravity estimate. Reconstruct flange rotation from the carrier. Fit motor efforts on axial acceleration, shaft accelerations, shaft velocities and an intercept using sine-weighted 150-tick windows, stride 20. Symmetrize the fitted inertia block, threshold off-diagonal magnitudes at 0.0004 and rank candidate ancestors by relative spread. The threshold and fit are empirical. Wrong carrier geometry, weak excitation, friction, non-axisymmetry or a centered load can defeat inference. Tests include all 1,296 labeled five-shaft forests with one choice of synthetic parameters. This is simulation and conditional theory, with no general unknown-body or research-priority claim.
