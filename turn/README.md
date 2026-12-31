# Any pose before complete identification

[Replay the two objects](https://artificialzeng.github.io/KineTape/results/turn.html?lang=en) · [中文](../docs/turn.zh-CN.md) · [14-page note, new result on pages 12–14](action-and-prediction.pdf) · [Proof](THEORY.md) · [Frozen protocol](protocol.md) · [Recorded results](data/summary.json)

[![Measured paths from an initial pose to a target pose on two physical alternatives](../docs/turn.png)](https://artificialzeng.github.io/KineTape/results/turn.html?lang=en)

**A conditional separation between acting and predicting.** After one static measurement, two acceleration responses from rest are enough to synthesize a common exact trajectory to any requested position and orientation of a fully actuated rigid body. Complete inverse dynamics still requires a third independent response in this interface. We give a constructive proof, an algebraic witness for the remaining ambiguity and a paired simulation.

This extension isolates the rigid body. It assumes access to three force and three moment components at a marked point, expressed in body axes. Unknowns include the mass, center and central inertia. The [preceding studies](../transport/README.md) learn a serial arm from scratch and move an unknown load to a point. Arbitrary pose transfer on that arm remains open.

## An action that avoids the missing information

Apply a static balancing wrench plus a couple, measure the first acceleration, and compute one braking command without another reading. Use the measured axis to decide whether another direction is needed. Two nonparallel responses determine the inertia on a plane. The perpendicular diagonal entry can still vary. One more independent response would determine it.

A direct turn about an axis outside the plane depends on this last entry. The [controller](control.py) uses three successive turns about two perpendicular directions in the measured plane. Their axes move with the body. Each stops before the next starts. This realizes every orientation by classical Euler decomposition. All compatible inertias agree on the required torques. Translation of the center can be planned separately using the recovered offset and mass.

The proof addresses trajectories common to all compatible objects. It does not rule out methods that allow their transient paths to differ. It assumes exact observations, the declared discrete update, an interior physical inertia and no actuation limits. The experiment uses a goal-directed first couple and needs a nonvertical response for center recovery. A nonzero horizontal couple guarantees this in the ideal construction. See [hypotheses and lower bounds](THEORY.md).

## Paired outcomes

The actuator holds the initial pose once. Each dynamic read contains angular and marker acceleration at the start of a 1 ms pulse. Each pulse uses one unmeasured 1 ms brake. The controller never resets the pose. It commits to 2,150 further commands with no more readings. Movement lasts 1.95 s and holding 0.2 s. For both objects, marker position must stay within 2 mm and orientation within 0.2° from arrival through holding.

| Task | Dynamic reads | Direct turn, both passed | Constructed plan, both passed |
|---|---:|---:|---:|
| Vertical translation | 0 | — | 6/6 |
| 3D translation, restore attitude | 1 | — | 6/6 |
| Uniform random orientation and displacement | 2 | 1/24 | 24/24 |
| Half turn and displacement | 2 | 1/12 | 12/12 |

In each rotation case a second feasible inertia was chosen toward the more distant boundary of the unmeasured interval. Initial responses differed by at most 1.16×10⁻¹⁴. Both bodies received identical commands within each method. The direct comparator used the shortest remaining rotation and the midpoint of the consistent inertia interval, minimizing worst nominal torque error on that path. This is a comparison of two feedforward plans with equal duration. The alternative object is adversarial, not a random independent object. The table does not estimate real-world success probabilities.

Among the 36 turning tasks, total angular travel medians were 155.85° direct and 177.25° composed. The paired median peak moment ratio was 1.07. The direct plan's median worse-of-two position error was 27.79 mm and its orientation error 1.086°. Composed errors reached the floating-point floor under the matched model. They cannot predict laboratory precision. There is no comparison against a feedback controller, a general robust optimizer or hardware here.

## Evidence and reproduction

[Simulation harness](bench.py) · [All pulse histories and sampled poses](data/results.jsonl) · [Sensor-only replay and algebra tests](../tests/test_turn.py) · [Offline viewer](../results/turn.html)

Use the [tested dependencies](../requirements-tested.txt) from repository root. No models or assets are downloaded. The observer gets the static reading, target and a pulse interface. The logger separately records true inertia entries for evaluation. The viewer shows an orientation frame on each marker at 25 ms intervals from the recorded trajectory. Box dimensions are illustrative.

```sh
python -m pytest -q tests/test_turn.py
python -m turn.report
python -m turn.page
# To run the full simulator on the frozen cases in a new directory
python -m turn.bench /tmp/kinetape-turn
# To typeset the extended paper, with ReportLab
python -m turn.paper
```

[Two-axis rotation planning](https://epubs.siam.org/doi/10.1137/140986438) and [data informativity](https://arxiv.org/abs/1908.00468) are established ideas. The claim submitted for review is the separation under this sensing and actuation model, including how to obtain the two directions and brake without another measurement. No independent review or priority assessment has been completed.
