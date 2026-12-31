# One unfamiliar body, three decisions

[Interactive records](https://artificialzeng.github.io/KineTape/results/orbit.html?lang=en) · [中文](../docs/orbit.zh-CN.md) · [Eight-page note](first-contact.pdf) · [Geometry](THEORY.md) · [Query count](COUNT.md) · [Frozen protocols](protocol.md) · [Machine-readable report](data/report.json)

[![The same measured data lead to different decisions for three target points](../docs/orbit.png)](https://artificialzeng.github.io/KineTape/results/orbit.html?lang=en)

Open body **102000** and select observation **5**. Switch between A, B and C. The three tasks have exactly the same exploration history. Only A is ready. B and C still admit unobserved coefficient directions that alter a future motor command. The planner has no XML, component label, topology library, prerecorded motor sequence or training set.

## One shared trajectory, three alternative goals

Each of 16 generated fixed-base mechanisms has ten shuffled ports. The high-level task is a point index in the home cloud and a reachable 3D destination. The simulator forks only when each alternative commits. All 16 produced this same triplet.

| Target component | High-level observations | Commit time | Median distance still to go | Passes |
|---|---:|---:|---:|---:|
| One hinge | 5 | 1.0675 s | 19.85 mm | 16/16 |
| Two hinges | 8 | 1.2925 s | 23.57 mm | 16/16 |
| Seven hinges | 10 | 1.4425 s | 266.50 mm | 16/16 |

The [selector](paired.py) keeps the entire moving component of the point, including any side branches. Other root branches can swing freely with zero input. Their peak absolute position reached 1.60 port units. The objective permits this because the base is immobile and contacts are disabled. The alternatives are dependent. These are 16 histories with 48 outcomes. They do not demonstrate a change in count when only the destination of the very same point changes.

## What the controller knows

1. It knows the number of encoders and that each independently drives one hinge in a fixed-base tree, one synthetic material point remains visible on each moving link, and coordinates share a calibrated 3D frame. It knows the model class, gravity, timestep, actuator bounds, and excitation and stopping rules. Bodies, points, axes, parent links, motor order, signs, scales, inertias, damping, springs and rotor coefficients are withheld. The home target is indicated among clutter.
2. A common multisine and opposite excursions move the ports together. Each of three unordered clouds adds 1 to n newly sampled distractors. After undoing each proposed parent's motion, a triangle's inscribed angles must reproduce the two encoder excursions at the same angular scale. The [solver](identify.py) uses this relation to recover point identities, parent links and motor screws. The initial motion is goal-blind.
3. The controller solves inverse kinematics, fits inertial and drive **combinations**, and synthesizes a trajectory. Individual masses need not be unique. If X holds the measured equations and Y holds every requested effort row, exact consistent solutions all agree on the commands iff ker X is contained in ker Y. The [planner](adaptive.py) uses a truncated-SVD implementation with numerical checks. A failed projection records one missing coefficient direction. It does not establish the physical realizability of a unit-size perturbation.
4. After passing, it locks 1,900 commands at 2 kHz. The final 750 ms of motion and 200 ms of holding have no feedback. Scoring requires every discrete point and directed edge, peak arrival-through-hold error ≤2 mm and nominal per-port effort error ≤0.055. The paired experiment scores effort on the commanded component. The evaluator alone sees the hidden plant.

In the exact protocol one observation contains simultaneous position, velocity, acceleration and effort at **all** ports. The low-level exploration servo reads position and velocity at 2 kHz. Acceleration uses adjacent exact velocities with the declared integrator. Simulated times exclude computation. No real-time or hardware claim follows.

## A count theorem for review

For a generic spatial hinge tree with fixed gravity and the specified diagonal drives, remove the fixed base. A moving component of m links has inverse dynamics dimension 10m−5. Its generic complete identification takes **10−floor(5/m)** simultaneous exact state queries. Multiple independent components share queries. The largest required count wins. The [argument](COUNT.md) gives lower bounds, leaf elimination and exact rational witnesses on all 37 rooted shapes through six links.

The theorem followed the paired experiment. The controller never looks up the count. The theorem is about freely chosen states and the full function. A specific reach may require less. Poor excitation, measurement noise and special geometries change the problem. The [three-cloud theorem](THEORY.md) has its own genericity and visibility assumptions. These are internal derivations pending independent review.

## Other cohorts, keeping every refusal

| Whole-body protocol | Passed | Declined | Failed after launch |
|---|---:|---:|---:|
| Precise positions, noisy effort, 3 views | 31/32 | 1 | 0 |
| Noisy positions and effort, 5–7 views | 30/32 | 2 | 0 |
| Ten exact observations before steering | 28/32 | 4 | 0 |
| Seven exact observations plus three on approach | 32/32 | 0 | 0 |
| Adaptive whole-body program | 48/48 | 0 | 0 |

The first two cohorts use 2 kHz position and effort histories without a velocity sensor, with effort error bounded by 0.00020. The second adds 5 µm point errors and 10⁻⁶ port position errors. All 32 noisy geometries were recovered. The 30 launches had median peak error 0.1435 mm and worst 1.282 mm. Cases 97026, 98008 and 98025 declined because of excursion signs, path bounds and unresolved force projection respectively. Earlier [position stress](../sweep/README.md) includes a launched miss of 11.7 mm.

In the fixed ten-observation group four UR10e cases declined, two for path limits and two for excursion signs. A longer protocol steered toward the goal during the last three measurements. In 31/32 the point moved closer during this phase. The cohorts differ in both seeds and timing. They are not a paired comparison.

In the adaptive whole-body group, 210 wait decisions preceded 48 launches. On 45/48 the endpoint was closer at launch than at observation four. Median remaining distance fell from 336.6 to 76.8 mm. All eight modified external models used nine observations except the fixed-trunk Go2, which used eight. Four eight-port generated families used 5 (independent), 6–7 (parallel axes), 8 (pairs) and 10 (spatial chain). The adaptive whole-body experiment steers toward the goal while observing. The paired shared-prefix experiment deliberately holds the excitation fixed.

The eight [pinned MuJoCo Menagerie models](../nameless/sources.json) retain inertial trees. The [importer](../nameless/models.py) removes contact, native actuation, floating bases and finger joints. The [harness](../glide/arena.py) changes motor dynamics. Position goals are sampled from reachable postures without exposing those postures. No obstacle, occlusion, computation delay, floating base or contact has been tested here.

## Reproduce

Use CPython 3.12 and the [tested dependencies](../requirements-tested.txt) from the repository root. The viewer is a standalone HTML file. No downloads or XMLs are needed for the packet tests, count witnesses or viewer generation once dependencies are installed.

```sh
python -m pytest -q tests/test_orbit.py
python -m orbit.count
python -m orbit.report
python -m orbit.page
# Optional paper regeneration with ReportLab
python -m orbit.paper
```

For new simulator runs, choose empty output directories. The model fetcher checks the [pinned upstream revision](https://github.com/google-deepmind/mujoco_menagerie/tree/75baad4273c9baa79bbafd158a96098831a96b3a). The generated paired experiment needs no download.

```sh
python -m orbit.paired /tmp/kinetape-new
python -m nameless.models /tmp/kinetape-models
python -m orbit.batch /tmp/kinetape-models /tmp/kinetape-new
python -m orbit.ten /tmp/kinetape-models /tmp/kinetape-new
python -m orbit.approach /tmp/kinetape-models /tmp/kinetape-new
python -m orbit.adaptive /tmp/kinetape-models /tmp/kinetape-new
```

The [archive](data/) separates planner packets in NPZ format from JSONL evaluation records. In shared cases, slice the measurements at each recorded stop and supply only the selected target and goal. The [viewer builder](page.py) does this to reconstruct the nominal program. The trace is subsampled every 10 ms and the simulation scores come from the separate executed rollouts.
