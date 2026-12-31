# Can one moving point reveal the arm?

[Replay 21 first encounters](https://artificialzeng.github.io/KineTape/results/fingertip.html?lang=en) · [中文](../docs/fingertip.zh-CN.md) · [Identifiability proof](THEORY.md) · [Frozen design](https://github.com/ArtificialZeng/KineTape/commit/529416c) · [Scores](scores.json) · [Packets](https://github.com/ArtificialZeng/KineTape/releases/tag/fingertip-1)

[![One point and a recovered chain](../docs/fingertip.png)](https://artificialzeng.github.io/KineTape/results/fingertip.html?lang=en)

The only visual signal is one moving XYZ point at the center of a tray. The arm also senses its port positions and applied efforts. It has no picture of its links, wrist orientation sensor, joint ordering, description file, demonstrations or trained policy. Can it recover its rotation axes and motor sequence, then use them to transport a moving load?

**All three strategies recovered the order in 21/21 simulated first encounters.** In the example 110023, a short observation still gives a 58.42 mm delivery miss. With extra motion chosen for the pickup and destination, the miss drops to 0.60 mm. Spending the same time on a default motion gives 7.09 mm. The aggregate results give a more cautious answer.

## What one point tells us

For a serial chain of pure hinges, we derive a condition for recovering the kinematic map in exact arithmetic. The terminal hinge must move the point. Otherwise that hinge is invisible to position measurements. Up to adjacent commuting swaps and coordinate conventions, the mixed derivatives of the tip position through **order four** suffice at any reference posture. Some chains require the fourth order. If each port individually moves the point at the reference, three suffice and two suffice generically. The [derivation](THEORY.md) includes explicit counterexamples and a separate construction using **2n + 2** freely selected noiseless positions. This is an upper bound on queries, with potentially factorial decoding cost.

The simulation uses a different, practical procedure. Fit a quadratic approximation to concurrent motions of all ports. Generate plausible orders by subset dynamic programming, refine them against the measured tip trajectory and check their consistency with arm dynamics. Further movement can distinguish competing models. The only algorithmic interventions are from the measurements and task inputs. The mandatory initial 2.2 s exploratory pattern is common to each port count.

The reconstruction graphic uses the final fit for that branch at the observed port positions. The yellow marks are axes. Blue segments connect representative points on the lines in order. Those points are drawn near a guide from the world origin to the home tip. The housing, link endpoints and mesh cannot be recovered this way. The true axes are an evaluator overlay only.

## Matched results

Seven modified MuJoCo Menagerie arms, three scenes each. Every branch starts with the same recorded 2.2 s of sensing for its scene. At up to two decision times, Active can add 1.4 s of movement chosen from 24 splines for predicted accuracy at the two task poses. The equal-time comparator takes the first candidate for exactly as many movements as Active chose. This comparator inherits Active's budget. Duration is matched, energy and path length can differ. Active additionally screens readiness to launch. All approaches, carries and corrections come from the fitted model, under a common low-level servo. At 1.51 s into the loaded motion one correction is possible following a hidden lateral push.

| Criterion | Short | Active | Time matched |
|---|---:|---:|---:|
| Exact order | 21/21 | 21/21 | 21/21 |
| Full pass under the stated policy | 12/21 | 17/21 | **19/21** |
| Refusals | 0 | 4 | 0 |
| Full pass if forced to launch | 12/21 | 19/21 | 19/21 |
| Median worst signed generator error | 0.04559 | 0.00654 | 0.01027 |
| Median worst gain error | 0.02294 | 0.00463 | 0.00698 |
| Median worst anchor-to-line distance | 4.70 mm | 0.58 mm | 0.83 mm |
| Mean absolute mass error | 2.53 g | 1.40 g | 1.27 g |

Generator errors use Euclidean distance between angular vectors in radians per port unit. Each geometry statistic first takes the worst joint in a scene. Mass metrics include diagnostic forced launches. All 21 scenes in each branch passed the 2 mm pickup and 5% mass checks when forced. The visually best order was already correct in all scenes. This sample supplies no evidence that torque reranking was necessary for the discrete ordering.

Full success requires the correct order, pickup, mass, and at most 5 mm delivery error on **every 0.5 ms tick** from arrival through 200 ms of hold. Delivery compares cargo XY and tray height with the target. [Protocol](protocol.md) defines all thresholds. The simulated time budget excludes computer latency.

- Active chose one additional movement nine times and two additional movements twelve times. Its worst angular generator error was lower than the time-matched comparator's in 16/21 scenes, higher in four, tied once. The same number passed the forced delivery test.
- Active launched 17 times. All passed, with median peak delivery error 1.84 mm and worst 4.34 mm. The screen also refused two good deliveries, 110005 and 110021. In 110008 the forced result missed by 5.50 mm. In 110012 all branches exceeded a coordinate bound.
- In 110008 the matched path passed with 3.28 mm despite failing the readiness screen. In 110023 it failed where Active passed. Applying the readiness rule retrospectively to the equal-time branch's last model would pass only 8/21. The rule is conservative and cannot be interpreted as a calibrated probability.

## Reproduce

From the repository root, use Python 3.12 with NumPy, SciPy, MuJoCo and pytest as pinned in [requirements-tested.txt](../requirements-tested.txt). The offline HTML needs no installation. The release contains 62 distinct measured packets for 63 branches. One identical branch, 110019 matched, reuses the active packet.

```sh
python -m pytest -q tests/test_fingertip.py
python -m fingertip.report
# With the packet archive unpacked under /tmp/one-point
python -m fingertip.audit /tmp/one-point
python -m fingertip.view /tmp/one-point
# Optional full simulation from pinned third-party XML files
python -m nameless.models /tmp/arm-models
python -m fingertip.bench /tmp/arm-models /tmp/new-scenes
```

The [auditor](audit.py) uses direct rotations to recompute the final RMS error from reported axes and recorded sensors. It does not refit the model. [Raw outcomes](data) retain launches after refusals for diagnostic scoring. [The report](report.py) separates these from policy results. Differences in nonlinear fits and contact dynamics are possible across platforms.

## Scope

The arm is unknown within a known serial, independently driven hinge class. A metric tracker is already pointed at the tool. Port count, coordinate conventions, clock, known gravity, roughly bounded gains, a level home tray, a conditioned mounting posture and an evaluator-triggered drop are substantial assumptions. The plant uses modified actuators and sparse contact geometry. No arbitrary branch structure, missing port, full image perception, or live robot operation is tested. Our [offline physical-data study](../prefix/README.md) requires two known calibration lifts and addresses a separate question. Neither study demonstrates end-to-end transfer to an unfamiliar physical robot.
