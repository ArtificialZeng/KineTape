# The first lift with an unfamiliar arm

[Interactive records](https://artificialzeng.github.io/KineTape/results/lift.html?lang=en) · [中文](../docs/lift.zh-CN.md) · [Research note, new material on pages 15–16](first-lift.pdf) · [Protocol](protocol.md) · [All input packets and outcomes](data)

[![A reconstructed arm and the decision to measure a second time](../docs/lift.png)](https://artificialzeng.github.io/KineTape/results/lift.html?lang=en)

The task specifies a point in a cluttered home view, a pickup location, a destination and an orientation change relative to home. In one episode the controller discovers its arm, plans a reach, takes on a new load and decides whether one measured acceleration is enough to carry it. **It can change the path to reduce its dependence on an unmeasured inertia.** No training, demonstrations, robot description or preset joint trajectory enter the controller.

In record **107027** the arm must carry the point 586 mm and turn 61°. The first effort uncertainty exceeds the tolerance. A second pulse and a different path let the arm commit. Switch between the shuffled cloud and the carry view. Green segments connect inferred material points along the kinematic chain. The orange trace comes from the first simulated object. The error panel uses the worse result across both physical alternatives. This is a replay with precomputed plans.

## What happens during one episode

1. **Discover and reach.** Each moving link has one synthetic 3D point that persists across three shuffled views with fresh clutter. The [geometry solver](../orbit/THEORY.md) matches the points and infers parents, axes and the mapping from scrambled, signed, scaled ports. The controller fits the combinations of inertial and drive parameters needed for inverse dynamics. Individual link masses need not be identifiable. Of ten simultaneous unloaded observations of position, speed, acceleration and applied effort across all ports, seven occur during an initial goal-blind maneuver and three while steering to the pickup. A 2 kHz servo also uses position and speed. The final reach locks 1,900 commands.
2. **Support and move.** A fixture stops residual speed without resetting position. An unknown off-center ellipsoid attaches rigidly. Read the static balancing effort and send a 0.5 ms command toward a pose solution. For generic full-rank measurements the mass, center and the action of the inertia on one axis are determined. Three inertia directions remain. On a direct path the [interval calculation](../transport/THEORY.md) chooses each effort at the midpoint of its range over compatible mass distributions supported within 0.52 m.
3. **Decide whether to measure again.** Check fit, motor and coordinate limits and a maximum nominal effort radius of 0.055 in port units. In the later protocols [propagate local sensitivity](risk.py) to missing parameters through the trajectory. Ask for a second response if the enclosing position or attitude box has corner norm above 0.8 mm or 0.08°. These thresholds were chosen using the first cohort. Local linearization gives a heuristic for stopping.
4. **Shape the action.** If needed the next 0.5 ms tick excites the part of the requested rotation transverse to the first response. There is no intervening brake. Truncate the fit to rank nine and approximate the remaining inertia variation by λnnᵀ. The [planner](control.py) keeps the endpoints fixed and minimizes the component of each incremental body rotation along n, with a regularized fit of 11 smooth modes per port. Among direct interpolation and the corrected path choose the admitted plan with smaller estimated effort radius before seeing either outcome. Decline if neither qualifies.
5. **Lock and score.** Execute 1,900 loaded commands, 750 ms of motion plus 200 ms of hold, without further feedback. Both loads must satisfy peak point error ≤2 mm and rotation error ≤0.2° from arrival through the hold. Maximum nominal effort error on each port must be ≤0.055. The evaluator alone has the hidden plant. Each failed reach, refusal or missed tolerance counts against the pair.

## Three separate cohorts

| Rules fixed before each run | Launched after one / two reads | Refused | Pairs passed | Same tasks with pose screen disabled |
|---|---:|---:|---:|---:|
| [Effort alone](data/summary.json) | 8 / 20 | 0 | 24/28 | Same rule |
| [Add pose screen](data/pose/summary.json) | 2 / 23 | 3 | 25/28 | 24/28 |
| [Revise pose and pulse solvers](data/robust/summary.json) | 6 / 22 | 0 | **28/28** | **28/28** |

The rows use different seeds. Only the last column gives a matched control. The first decisions count **loaded acceleration** readings, in addition to static effort and all unloaded data. The modified serial arms use inertial chains from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/75baad4273c9baa79bbafd158a96098831a96b3a) for Panda, Gen3, iiwa14, Sawyer, Lite6, UR10e and UR5e. Each has four newly sampled targets per cohort. All 84 pickups passed. The same seven arm families were used throughout.

- All four original misses occurred after one loaded reading. Every effort check passed. In the second cohort the pose screen changed two decisions and recovered **106012**, where worst attitude error fell from 0.251149° to below 0.000002°. One pose solve failed and two requested pulses exceeded 350. Alternative initial poses and damped pulses recovered those three **from stored docks**. [Retrospective continuations](data/followup.jsonl) are excluded from the table.
- On the last cohort the screen spent two extra observations without gaining a pass. Worst errors across both loads were 0.612 mm, 0.0894° rounded up and 0.02526 nominal port effort. No damped pulse was needed. On the 20 ordinary two-read pairs both paths passed all 20. The median of the direct-to-corrected **estimated effort radius ratios** was 6.55. This measures uncertainty, with no demonstrated improvement in pass rate here.
- **26 of 28** latest pairs shared a motor program. After one reading the alternative splits the mass along the measured axis. For ordinary two-read pairs the evaluator changes inertia along n. In that group maximum second response discrepancy was below 1.84 × 10⁻¹¹. In **107008 and 107028** the pose screen added a pulse on the original split pair. It distinguished the two loads, so the controller computed separate programs. The alternatives are deliberately related. A pair is one test.

## Scope

The [free-body result](../turn/THEORY.md) proves a separation between pose control and complete prediction in an exact rest-pulse interface. Here the second observation occurs in motion. We report the discarded relative singular value and fit in each ordinary two-read record. Numerical rank, local sensitivity and a successful pair cannot certify every compatible load. The arm knows its port count, calibrated sensing, gravity, integration rule and a fixed-base tree of independently actuated hinges. It receives exact measurements and reachable goals. There is no grasp synthesis, collision, slip, latency, noisy loaded sensing or hardware validation. This research draft awaits independent review.

## Reproduction

Use CPython 3.12 with [tested dependencies](../requirements-tested.txt) from the repository root. The first commands use archived inputs only. ReportLab is optional for the PDF.

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_lift.py
python -m lift.report
python -m lift.page
python -m pip install reportlab
python -m lift.paper
```

For fresh execution the downloader checks [source hashes](../nameless/sources.json). The harness removes meshes, contacts and original actuators and changes the port interface. Model files remain external. Use a fresh output directory to preserve the archive.

```sh
python -m nameless.models /tmp/kinetape-models
python -m lift.bench /tmp/kinetape-models /tmp/kinetape-runs/force
python -m lift.bench /tmp/kinetape-models /tmp/kinetape-runs/pose --pose
python -m lift.bench /tmp/kinetape-models /tmp/kinetape-runs/robust --robust
```

To inspect the three retrospective cases alone, run the following with the same model directory.

```python
from pathlib import Path
from lift.bench import trial
from lift.report import DATA

for seed in (106018, 106025, 106027):
    r, _ = trial(
        Path("/tmp/kinetape-models"), (seed - 106000) // 4, seed,
        robust=True, sensitive=True, prefix=DATA / f"pose/packets/{seed}.npz",
    )
    print(seed, r.get("chosen"), r.get(r.get("chosen"), {}).get("both"))
```
