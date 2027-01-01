# Ballast · Two different bodies, one command tape

[Interactive replay](https://artificialzeng.github.io/KineTape/results/ballast.html?lang=en) · [中文](../docs/ballast.zh-CN.md) · [Proof and limits](THEORY.md) · [Frozen experiment](https://github.com/ArtificialZeng/KineTape/tree/016b665c1ea7721ad4584bbdb35d44c27abafcc7/ballast) · [Download records](https://github.com/ArtificialZeng/KineTape/releases/tag/ballast-1)

**Can a robot move a payload by a specified number of millimeters while its own scale remains ambiguous?** For a family of planar sliding chains, temporarily carrying a second mass gives the controller a second displacement variable. Solving for both variables cancels the unknown scale in the ideal endpoint equation. No choice between the two hidden bodies is necessary.

In a matched MuJoCo test only one machine reported any readings. The other received every command and mass switch at exactly the same ticks. Under regular noise all 48 sources and **46 of 48 silent partners** passed. Replaying those commands with the extra masses disabled yielded **0 of 96** passes.

[![Paired cargo trajectories and endpoint errors](../docs/ballast.png)](https://artificialzeng.github.io/KineTape/results/ballast.html?lang=en)

## The crucial restriction

The station supplies a fresh, stationary, co-centered mass on request. The machines have **matched relative changes in their load fractions**, which usually requires different physical helper masses. The controller estimates the change from motion. The evaluator constructs the matched pairs. No known mass, world position, model file or partner observation enters the controller. This is a costly external resource. An isolated robot with a fixed set of internal masses cannot use this procedure to translate its center of mass.

When the silent partner was instead given the **same kilograms** as the source, **0/48** passed. When allowed its own readings, local replanning and a larger exchange budget, **46/48** passed. These are separate exploratory tests. One run took 49 assists and 757.75 simulated seconds. The main result does not establish plug-and-play transfer across arbitrary bodies or ordinary hardware.

## What is new in this experiment

With a fixed payload the same observed command endpoint means different physical displacements on the matched bodies. The [fixed-load lower bound](../wake/THEORY.md) exceeds the 1 mm tolerance even with an ideal planner. With exchange, let $D$ be the total change in the observable normalized coordinate and $W$ its accumulated change while extra mass is present. The actual displacement for each compatible body is

$$
f D-(k-1)s W .
$$

Here $f$ is the ordinary displacement gain, $s$ the load-induced center shift coefficient and $k$ the ratio of jointly carried to original load fraction. Solve two complex equations on the extreme models. The solution satisfies the entire ideal interval. On the opposite-end chain the coordinate returns to its original value, yet the payload travels the prescribed 20 mm. The program splits the required motion into strokes to limit excursions, then restores heading and turns while holding the target.

The companion [Overlap](../overlap/README.md) experiment uses different attachment points to **identify** a scale during handover. Here the attachment points coincide and an auxiliary mass is repeatable. Under those distinct assumptions a controller can **cancel** uncertainty that its sensors cannot remove.

## Results

One independent draw contains a same-end and an opposite-end pair. Scores check the full 20 mm corridor from first pickup, a 1 mm and 0.006 rad tolerance for 250 ms at each endpoint, and a 2 mm guard through a signed 0.19–0.31 rad turn. Score all 400 Hz frames. The source is chosen by a seeded coin. The partner is independently simulated, with no influence on feedback.

| Condition | All four pass, 95% exact interval | Pairs passing | Sources | Silent partners |
|---|---|---|---|---|
| Regular, primary | **22/24** [73.0%, 99.0%] | 46/48 | 48/48 | 46/48 |
| Stress | 12/12 [73.5%, 100%] | 24/24 | 24/24 | 24/24 |
| No helpers, same commands, regular | 0/24 | 0/48 | 0/48 | 0/48 |
| No helpers, same commands, stress | 0/12 | 0/24 | 0/24 | 0/24 |

The two regular failures were [a 20.92 mm corridor excursion](https://artificialzeng.github.io/KineTape/results/ballast.html?lang=en#23) and [a 2.25 mm pivot drift](https://artificialzeng.github.io/KineTape/results/ballast.html?lang=en#41). The largest regular terminal error was 0.0642 mm. The stress median terminal error rose from 0.00875 to 0.290 mm with a maximum of 0.996 mm. The smaller stress sample used different seeds. Its pass fraction is no evidence that noise helps.

The inferred topology and site were correct in all 72 source fits. The first pickup frame was exact in 47/48 regular and 19/24 stress pairs. Regular same-end runs used 1–2 assists with median duration 69 s. Opposite-end runs used 5–6 with median 134.25 s. The maximum gap in post-initial yaw or normalized slide readings within regular pairs was $6.38\times10^{-6}$ or less. Only the source readings entered control. Ideal indistinguishability assumes completely stationary switches. The finite runs retain residual velocities.

## Deliberate mismatch on the 48 regular receivers

These two additions followed the main result. The [first](shift.py) changes only the helper mass, preserving its central spin and the full action tape. The [second](adapt.py) changes the control protocol too. All rows refer to the same regular receiver set. Counts are paired.

| Helper and control | Same end | Opposite end | Total |
|---|---:|---:|---:|
| Matched gain | 24/24 | 22/24 | 46/48 |
| 20% lighter than matched | 22/24 | 1/24 | 23/48 |
| 5% lighter | 24/24 | 16/24 | 40/48 |
| 5% heavier | 24/24 | 18/24 | 42/48 |
| 20% heavier | 23/24 | 1/24 | 24/48 |
| Source kilograms, fixed commands | 0/24 | 0/24 | 0/48 |
| Source kilograms, local replanning | 24/24 | 22/24 | 46/48 |

The mass perturbation model predicts greater sensitivity on the opposite-end family. The median final error at the same kilograms was 4.07 mm at the same end and 30.16 mm at the opposite end. Local control uses the receiver's own initial acceleration and subsequent heading and encoder history. It broadens the accepted ratio range, intersects the fraction interval with physical feasibility, and allows up to 64 exchanges instead of 10. The median number at the opposite end was 9.5. [Primary report](report.json) · [Raw decisions](scores.json) · [Shift](shift.json) · [Local](adapt.json).

## Reproduction

Use CPython 3.12 and the [pinned packages](../requirements-tested.txt). Commands run from the repository or the extracted source bundle.

```sh
python -m ballast.report
python -m overlap.report
python -m pytest -q tests/test_ballast.py tests/test_overlap.py
python -m ballast.view
```

To run the experiments from scratch, use fresh directories. The main experiments cache completed groups. Run post-hoc tests against the supplied scores and matching recorded inputs or copy regenerated scores into a scratch checkout first.

```sh
python -m overlap.study /tmp/overlap --jobs 4
python -m ballast.study /tmp/ballast --jobs 4
python -m ballast.shift /tmp/ballast --jobs 4
python -m ballast.adapt /tmp/ballast --jobs 4
```

Extract the seven Ballast and eight Overlap archives side by side. Rebuild both displays with `python -m ballast.view --ballast ballast-records --overlap overlap-records`. Display traces are 5 Hz projections onto the goal axis. Score traces are yaw, X and Y at 400 Hz. Each Ballast pair NPZ contains the command tape, block lengths, source observations, initial accelerations and two active and two disabled traces. Shift files contain five alternative trajectories. Adapt files contain the local commands, observations, block lengths and path. Scoring precedes conversion to float32 for observations and paths. Commands in Ballast remain float64. Report triples give median, p95 and maximum.

The result is specific to an ideal station, free planar slides, known port conventions, known actuator family and synchronized calibrated sensing. The initial survey and lift construction are hand-designed. There is no policy pretraining, real hardware test, independent replication or claim of priority.
