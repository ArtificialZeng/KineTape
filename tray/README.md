# A slip out of sight

[Replay 63 recorded continuations](https://artificialzeng.github.io/KineTape/results/tray.html?lang=en) · [中文](../docs/tray.zh-CN.md) · [Three-page note](blind-transport.pdf) · [Protocol](protocol.md) · [Matched results](watch_data/with_last.json)

[![Top view of a late slip with and without one correction](../docs/tray.png)](https://artificialzeng.github.io/KineTape/results/tray.html?lang=en)

A robot gets an unfamiliar arm and an open tray. A box is released onto it. There is no camera after loading, no wrist force sensor, no contact flag and no supplied robot model. The arm must carry the box to a horizontal target with at most one change of route. A lateral push can invalidate an earlier decision.

**The best pass count came from waiting until the last permitted measurement.** The monitor usually acted earlier and had lower median error on disturbed trials. The difference matters if the task penalizes misses more heavily than small errors. These are numerical results on modified MuJoCo models.

## Try a decision

Choose **109023, late push**. The object ends up 41.94 mm off target under the initial plan. Intervening when the fitted displacement first exceeds 5 mm gives 59.27 mm. Waiting for a consistent load fit gives 0.59 mm. The last-clock point rule gives the same result here. Click a decision to inspect the fitted shift and the error in the load equations. The rendered traces use the evaluator's samples every 20 ms. Scoring covers every 0.5 ms from arrival through the 200 ms hold.

Choose **109013, late push** for the failure. The fitted load still conflicts with the measurements at 1.51 s, so the monitor keeps its original path. The box misses by 44.44 mm. Acting on that uncertain estimate at 1.51 s succeeds with 3.85 mm. A model can fail a consistency test while one of its predictions remains useful.

## What the controller knows

- The task identifies a home marker on a level tray, a loading site 30 mm above home and a requested object XY position with tray height specified. The known class is a fixed-base independently driven hinge tree. It knows port count, calibrated coordinates, gravity and the clock. It receives no name, file, parent map, drive order, signs, gains, object mass, dimensions, friction or push schedule. No controller training or demonstrations.
- Each episode starts with a shared goal-blind excitation. [Six shuffled, cluttered point clouds](../orbit/THEORY.md) and joint observations identify the chain, signed axes and an [empty dynamics predictor](../sweep/weak.py). One persistent synthetic point per moving link, 5 µm visual noise, ±10⁻⁶ position and ±0.00020 exploration effort noise. The approach and loaded effort channel have ±0.002 error. The noisy position servo runs throughout at 2 kHz.
- The evaluator selects a well-conditioned mount posture and attaches a 360 mm square plate. A free six-degree-of-freedom box with unknown mass, footprint, yaw, offset and friction is released from 1 mm above the loading site. The arm is never reset. Contact forces and rotation are solved by MuJoCo. No gripper or attachment constrains the box.
- The controller estimates mass and horizontal position from residual effort during support. It computes a level trajectory, tracks it, and can replace its remaining motion once. The servo keeps tracking the actual arm. A shared state and shared future sensor noise permit matched counterfactual interventions. The controller never receives the hidden scores.
- Move 60–100 mm horizontally in 1.84 s. Score the norm of object center XY error and tray top height error at each tick for 200 ms after arrival. Require ≤5 mm throughout, correct tree and point identities, and ≤2 mm loading error. A moved tray with a misplaced box fails.

## Timing challenge

For each of 21 new scenes, create three branches. One is quiet. Two apply the same 20 ms lateral force at an early or a late time. The seven serial arms are Panda, Gen3, iiwa14, Sawyer, Lite6, UR10e and UR5e. A triple passes only if all three outcomes pass.

| Intervention policy | Quiet | Early | Late | All | Triples |
|---|---:|---:|---:|---:|---:|
| Initial plan | 21 | 0 | 0 | 21/63 | 0/21 |
| React at the first apparent shift | 21 | 1 | 0 | 22/63 | 0/21 |
| Fixed 1.06 s | 21 | 21 | 0 | 42/63 | 0/21 |
| Fixed 1.42 s | 21 | 21 | 16 | 58/63 | 16/21 |
| Recheck the model and wait | 21 | 21 | 20 | **62/63** | 20/21 |
| Fixed 1.51 s, retrospective | 21 | 21 | 21 | **63/63** | 21/21 |

The [monitor](watch.py) looks every 90 ms from 340 to 1510 ms. It tests the largest absolute effort residual for the fitted load across five overlapping windows. If it exceeds 0.009, wait. Otherwise change course if the estimated offset differs by more than 5 mm. A decision to keep can be reopened. In 20 late cases the controller changed course after an earlier keep decision. The reactive comparator uses the same data and fitted positions without this consistency screen. Two reactive corrections failed IK, counted as failures. For a given clock the fixed rule uses one point estimate and the same 5 mm trigger.

The [first five outcomes](watch_data/summary.json) were evaluated under rules in commit `8689bdd`. We added the [last-clock control](last.py) after seeing them. Of its 63 results, 28 reused identical actions and outcomes. The other 35 had **zero** difference in every input position and effort sample before the fork. [All continuation checks](watch_data/last.jsonl) are available. Across the 42 disturbed branches median peak errors were 0.756 mm for the monitor and 1.289 mm for the last clock. Their worst errors were 44.44 mm and 3.85 mm. The late control benefits from this particular distribution of pushes, contact settling times and remaining motion budgets. No evidence here establishes an optimal universal observation time.

## First study, including every refusal

The earlier [28 pairs](data/summary.json) used only quiet and early pushes. A prospective interval rule enclosed possible cargo centers and waited when no consistent rigid fit existed or uncertainty was too high. It passed 24/28 pairs, with 24/24 accepted disturbed deliveries within 0.30 mm. One geometry fit failed, one path exceeded the coordinate limit and two remained unresolved. A fixed estimate at 1.06 s passed 26/28, at 0.52 s it passed 10/28, and carrying without correction passed 0/28 pairs. This prompted the timing challenge. We changed the stopping rule and used fresh scenes. Scores are not pooled.

## An independently checkable model failure

The [load test](METHOD.md) asks whether **any** constant load in a relaxed admissible set can explain the weighted motor rows. In late case 109000, four signed rows suffice to refute the load hypothesis at 1240 ms for the stated tolerance. A standalone [rational checker](verify.py) verifies lower and upper bounds for all 14 windows without MuJoCo, NumPy or an optimization solver. It certifies a claim about stored coefficients. It cannot identify the unique physical cause of a mismatch.

## Reproduction

Run from the repository root, CPython 3.12. A full repository checkout includes the [tested pins](../requirements-tested.txt). For the decimal witness alone use `python -m tray.verify` with standard Python.

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_tray.py
python -m tray.report
python -m tray.compare
python -m tray.page
python -m pip install reportlab
python -m tray.paper
```

The [sensor-only replay](replay.py) and [timing replay](watch.py) reconstruct decisions from the archived packets. To simulate the two cohorts independently use fresh directories. The downloader verifies [external source digests](../nameless/sources.json). For the retrospective branch use `python -m tray.last /tmp/kinetape-models` in a disposable copy after installing the timing outputs at `tray/watch_data` without `last.jsonl`. The script uses exclusive creation to protect original measurements.

```sh
python -m nameless.models /tmp/kinetape-models
python -m tray.bench /tmp/kinetape-models /tmp/new-tray-primary
python -m tray.watch /tmp/kinetape-models /tmp/new-tray-timing
```

## Boundaries

The same seven [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/75baad4273c9baa79bbafd158a96098831a96b3a) arm families were reused with new postures, ports and targets. Only tray and box contacts are present. The solver excludes computation delay, actuator bandwidth and other collisions. Starts are selected, sensor noise is small, the push is a single finite event, and branches within a scene are dependent. This work does not demonstrate a physical robot, arbitrary unfamiliar morphology, unrestricted online fault recovery or priority over prior research.
