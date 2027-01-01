# Spindle · A body tree from one torque signal

[Interactive records](https://artificialzeng.github.io/KineTape/results/spindle.html?lang=en) · [中文](../docs/spindle.zh-CN.md) · [Proof and limits](THEORY.md) · [Release](https://github.com/ArtificialZeng/KineTape/releases/tag/spindle-1)

A robot turns to collect an unknown payload, then returns with it. During the return its carrying tip must move by a requested radial and tangential displacement. Every other tip must move by the opposite vector. The controller receives a motor count, a task vector, a noise specification and **one scalar effort stream** at the yaw axis. It knows the mechanism family and its own commanded motions. It starts with no port map, branch diagram, slide directions, gains, mass calibration, cargo identity or endpoint sensor.

[![One 12-slide example and the evidence available at four decision times](../docs/spindle.png)](https://artificialzeng.github.io/KineTape/results/spindle.html?lang=en#1941414-random)

**Why pickup helps.** Rotational inertia changes when a slide moves. When two slides move together, a mixed term measures the mass they carry in common. The torque contains both dot products and signed areas, so perpendicular axes leave a signature too. Picking up an object changes exactly the path to the carrying tip. That change fixes a reference for interpreting even the branches that never touch the object. Masses use payload units. Directions and travels use the pickup radius as the unit complex vector. Absolute kilograms and metres remain undetermined.

## Evidence from 576 simulations

All rows are author-run MuJoCo inverse dynamics with prescribed motion. A delivery requires the largest Euclidean tip error to be at most 0.8% of pickup radius, about 1.2–2.0 mm here. A declined run is incomplete. The last column scores the exact parent vector and carrying port among commitments.

| Policy and sample | Runs | Delivered | Declined | Over tolerance after commit | Exact tree and port |
|---|---:|---:|---:|---:|---:|
| Interval, random or orthogonal slides | 256 | 256 | 0 | 0 | 256 |
| Interval, matched four-slide worlds | 64 | 64 | 0 | 0 | 64 |
| Interval, 40× sensor noise | 64 | 0 | 64 | 0 | — |
| Joint fit, fresh 40× | 128 | 121 | 7 | 0 | 121 |
| Joint fit, fresh 120× | 64 | 38 | 26 | 0 | 37 |

**The tree can be correct before the action is accurate.** At the first resolved structure all 256 regular trees were right, yet using that plan immediately would have missed on 21. With the original interval rule the median worst-tip error was 0.097 mm and the maximum was 0.428 mm. Median across machines of the worst individual link mass-ratio error was 0.627%. On the same prefixes a target 35% as long would have cleared the gate earlier for 126 machines. These are counterfactuals from the original records. In [one 12-slide example](https://artificialzeng.github.io/KineTape/results/spindle.html?lang=en#1941414-random) at 2.25 seconds the tree is correct but the plan misses by 2.314% of radius. By 3.75 seconds the bound has shrunk to 0.652% and actual error to 0.015%.

**A lower bound for simpler measurements.** In [32 matched pairs](https://artificialzeng.github.io/KineTape/results/spindle.html?lang=en#1943300-fork) only the attachment point of the idle slide changes. All home and first-order observations agree even with arbitrary yaw motion. Every shared endpoint incurs at least 3.50% error on the worse member in this sample, by the [analytic bound](THEORY.md). The quadratic response resolves all pairs. Swapping commands failed on 64/64. Each pair shares a noise sequence.

**What broke at high noise.** With 40× measurement noise the interval rule declined all 64, including 55 unresolved overlap graphs. We used these records to develop a joint estimator that fits the physics of both turns and redistributes motion toward better determined directions. It would authorize 59/64 retrospectively. One actual error exceeded the local risk estimate. Those proposals are excluded from fresh results.

The new rule uses the final predeclared prefix of 1680 loaded samples. Applied at that same horizon on the same new records, the original rule authorized 0/128 and 0/64. On 122 of the 128 fresh 40× cases both candidate actions were in range. Minimizing propagated variance improved on minimum motor norm in 91 of those cases. Median normalized maximum error fell from 0.120% to 0.047%. This paired comparison includes declined candidates.

**A correct delivery can hide a wrong tree.** At [1952324](https://artificialzeng.github.io/KineTape/results/spindle.html?lang=en#1952324-random) the second method reversed slides 4 and 7 on a single idle branch. The same two motors still affect that tip. Both final command magnitudes were below 0.001. The worst tip missed by only 0.159 mm while one mass ratio had over 150% relative error. This remains a structure failure.

## Scope and related work

* One known vertical yaw port, a common slide ancestor, positive link masses, horizontal slides, synchronized samples, ideal rigid pickup at rest and exact tracking of positions, velocities and accelerations. Random trees use 7–12 slides and 2–4 tips with two independent exclusive slides per tip. Motion is deliberately excited. There is no action training or body library. The probe schedule is fixed. Motor endpoints and, for the interval method, the stopping time depend on observations.
* Each six-second half turn is sampled at 320 Hz including its endpoints. The two records share a dock instant with different load states. Sensor noise has Gaussian standard deviation 0.0001, 0.004 or 0.012 in meter units. Even 40× noise in the follow-up is a median 0.038% of observed effort standard deviation. High signal quality matters.
* The interval gate has a conditional-on-model, per-run 99% simultaneous coverage argument. The follow-up uses a local approximation. Neither establishes safety, hardware precision or identification under backlash, timing error, unknown contacts, drift, compliant pickup or tracking error. This trades the broader mechanism family in [Echo](https://github.com/ArtificialZeng/KineTape/tree/main/echo) for a scalar effort observable and a stronger analytic result in a narrower family.
* Prior work includes [proprioceptive morphology discovery](https://zenodo.org/records/10260273) and [inertial identification using base dynamics](https://doi.org/10.1177/0278364913495932). The question here is whether one scalar channel plus a payload change suffices to recover a labeled tree and certify a task command in this family. No priority claim or hardware comparison is implied.

## Reproduction

[Original plan](PROTOCOL.md) · [Follow-up plan](FOLLOWUP.md) · [First results](report.json) · [Second results](outcomes.json) · [Original rows](scores.json) · [Follow-up rows](refit.json)

The original [protocol commit](https://github.com/ArtificialZeng/KineTape/commit/ebfe7d4873f554bb49933bdc7b64a2775efc814a) preceded the 384 runs. The [second commit](https://github.com/ArtificialZeng/KineTape/commit/c5802480c7783f3088fe120db747575524166d4b) froze the follow-up before the 192 new runs. Both are author-controlled. No independent replication has been performed.

Run from the repository or unpacked code bundle with [tested versions](../requirements-tested.txt). The first two commands and viewer do not require physics. For replay extract `measurements.zip` from the release. Each `measurements/SEED-FAMILY.npy` contains 3842 scalar readings. Waveforms are regenerated by [signal.py](signal.py) using only port count and the chosen endpoint. Replay reads saved measurements, checks the stopping decisions and compares the emitted commands. Refit rows marked `retrospective` reuse the original high-noise histories.

```sh
python -m spindle.report
python -m spindle.outcomes
python -m spindle.view
python -m spindle.replay measurements
python -m pytest -q tests/test_spindle.py
```

For fresh dynamics on the fixed seed lists, choose new output directories and run `python -m spindle.study /tmp/spindle-first` then `python -m spindle.followup /tmp/spindle-next /tmp/spindle-first`. These commands generate separate score files. Fitting and borderline numerical decisions can depend on platform.
