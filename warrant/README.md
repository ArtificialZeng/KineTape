# Same body, different stopping point

[Explore 132 paired machines](https://artificialzeng.github.io/KineTape/results/warrant.html?lang=en) · [中文](../docs/warrant.zh-CN.md) · [Proof](THEORY.md) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/warrant-1)

[![A single mechanism retains 120 orders on its near task and one on its far task](../docs/warrant.png)](https://artificialzeng.github.io/KineTape/results/warrant.html?lang=en)

**What does a robot actually need to learn before moving?** In trial 132021, all 120 candidate joint orders remained on the table for a 22.7 mm goal. One command covered them all. At 121.1 mm the same machine took more observations and used one intermediate move to single out its order. Try tightening the tolerance in the viewer. It checks the recorded proposal without re-planning.

### A case in which the distinction is necessary

The [swapped mechanisms](../screw/THEORY.md) have identical locked responses for every moving-base trajectory. With the same readings, one target 27.44 mm from the starting point admits a common command across 24 retained orders. Another target 131.64 mm away provably requires incompatible final joint coordinates in the two machines. One shared first move produced distinguishable reactions. Both machines then delivered. The first target also required a real move, with neutral outside both tolerance limits. [Four branches](twins.json) · [Construction](twins.py)

### What is being verified

During an empty reach and the first part of a loaded transfer, collect the reactions of an unfamiliar, locked tree with 4–7 shuffled ports. Choose smooth base excursions from 18 candidates per segment. Further segments use the estimated load to direct excitation. Estimate a set of screw axes, transmission scales, cargo masses and centers compatible with bounded sensor errors. Preserve joint orders until a measured holding effort excludes them. First try one coordinate target for every retained order. If needed, select an informative partial move toward the goal and measure the reaction with the brakes engaged.

The [numerical witness](check.py) checks that the proposed coordinates cover every retained order and its parameter enclosure within **3 mm and 0.015 rad**, conditional on an encoder tracking tube of ±0.00015 in working port units. Verify this tube and idle travel ≤0.005 at all 101 simulated hold samples over 200 ms. Hidden poses independently score delivery. The theorem is sufficient. Failure to find a witness can leave a perfectly serviceable command unproved.

### Results

The unit is a body with two counterfactual goals. There are 132 bodies, 264 goal branches, plus the separate constructed example. Near and far share an identical sensor history up to the earlier stop. A branch sees only its own task and observations.

| Paired group | Verified near | Verified far | Far after just one loaded segment | Delivered by the point-estimate control, near + far |
|---|---:|---:|---:|---:|
| Known error bound, 72 bodies | 72 | 72 | 57 | 144/144 |
| Loose bound, 12 bodies | 1 | 1 | 1 | 24/24 |
| Estimated bound, 48 fresh bodies | 48 | 48 | 46 | 96/96 |

* **Known bound.** All 72 near tasks used the first 961 loaded readings with no order measurement. On 71, multiple orders remained. For the far task 36 stopped acquiring base data after the first segment, 20 after two, and 16 after three. Seventy-one took a brake reading. Every one of those moves reduced actual combined pose distance, with a 49.1% median reduction. One all-slider path needed none. No true order was lost and no observed hold exceeded its envelope. Requiring unique order and the previous full parameter criteria instead gives 1/72 near and 70/72 far. The two far misses were type errors. These are different endpoints.
* **Loose bound.** Noise filled only half the declared range. The controller declined 22 tasks. Nine pairs failed the precision gate, one pair failed matrix conditioning and one pair did not return an optimal slab solution. All 24 were delivered by the empirical point-estimate control. This is strong evidence of conservatism.
* **Estimated bound.** A new study used a 0.5 s stationary pause at pickup. Estimate the unknown common error half-width from the maximum observed channel range. The additional probability of underestimating that cap is bounded by 0.0001 per body under the [independent uniform model](followup.md). All 48 estimates covered the true cap, with a median ratio of 1.00367. The 96 tasks passed. Rechecking these same commands and histories with the original loose cap certified only two. This comparison includes numerical failures and concerns the specific bound computation. It does not imply that only two commands were physically viable. Prior strict identification scores were 1/48 near and 46/48 far.

The point-estimate policy actually delivered **all 264**. There is no measured delivery advantage. The contribution is a checkable conditional error bound, a case where the goal changes what is identifiable enough to act, and a documented cost in refusals. Fewer measurements here means fewer recorded prefixes or intermediate motor readings. Computation and trajectory duration were not optimized.

[Primary freeze](https://github.com/ArtificialZeng/KineTape/commit/d46e7a3844081f2538d4aeed66ed895a567b10cf) · [Protocol](protocol.md) · [Ledger](scores.json) · [Calibration freeze](https://github.com/ArtificialZeng/KineTape/commit/c74e955b2c9596dca9dd14d01550b92323e08bed) · [Follow-up](calibrated.json) · [All counts](report.json)

### Limits

The task goal is the relative cargo pose. The robot also knows operating conventions, transit waypoints, the joint family, lower drive-gain bounds, gravity, exact base kinematics and the sensor error model. No CAD, prior episodes, demonstrations or observed cargo poses. The platform follows chosen prescribed trajectories, with ideal remaining transit and reorientation. Neutral locks, a six-axis base sensor, one rigidly attached load, a brake, exact encoders and constant effort offsets are available. Forward motor dynamics use projected MuJoCo inertia and bias with an implicit PD servo. No physical hardware, free grasp, collision handling, torque limits, backlash or time-delay tests. Idle branch geometry remains unknown. The numerical checker shares the derivation code and uses floating point. The conditional proof does not guarantee servo tracking or safe approach trajectories.

### Reproduce or check a download

From the repository root use CPython 3.12. [Download](https://github.com/ArtificialZeng/KineTape/releases/tag/warrant-1) the code and measurement archives. Extract `warrant-measurements.zip` at the repository root. With the pinned NumPy and SciPy versions alone the first three commands need neither the simulator nor a linear programming solver.

```sh
python -m warrant.report
python -m warrant.check measurements
python -m warrant.view
```

The checker replays the scalar enclosures from sparse weights, retains all remaining hypotheses and checks measured tracking, including extra admitted first-segment controls. It assumes the recorded sensor stream follows the specified model. It does not authenticate the underlying physical experiment. Each numbered NPZ contains the two design matrices, noisy efforts, sparse witness vectors per successful estimation stage and available hold positions. Prefix lengths are in the JSON ledgers.

For new simulations use fresh destinations. Float and solver differences can affect outcomes.

```sh
python -m pip install -r requirements-tested.txt -r warrant/requirements.txt
python -m pytest -q tests/test_warrant.py
python -m warrant.twins
python -m warrant.study primary-run
python -m warrant.calibrate follow-run
python -m warrant.contrast follow-run
```
