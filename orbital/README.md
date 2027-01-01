# Orbital · Which way should a robot move to locate an unseen load?

[Interactive comparison](https://artificialzeng.github.io/KineTape/results/orbital.html?lang=en) · [中文](../docs/orbital.zh-CN.md) · [Derivation](THEORY.md) · [Download the records](https://github.com/ArtificialZeng/KineTape/releases/tag/orbital-1)

**Moving across the estimated line between the two centers of mass reduced radial error in 91 of 96 paired simulations.** The median absolute error along that line fell from 4.434 to 0.695 mm. The test holds command amplitude and predicted local displacement equal. The controller did not see the cargo, its three translation axes, its internal forces or its position.

[![All 96 pairs and the default body](../docs/orbital.png)](https://artificialzeng.github.io/KineTape/results/orbital.html?lang=en)

## What changed

[Skate](../skate/README.md) inferred a slide direction and modeled spring changes. Here the estimator eliminates the entire translation history from the parameter fit. The linear momentum balance expresses the moving center in terms of measured recoil and a small set of unknown constants. Inserting this history into angular momentum gives a linear regression for a mass **fraction**, initial moment and nuisance inertias. Two correction steps reduce accelerometer drift. The method then reconstructs the 3D history up to the current decision. No neural network or prior training is involved.

The price is a restrictive mechanical setting. The controller gets a 3D displacement goal, paired servo/encoder ports, base attitude and acceleration, plus guide and pickup operations. The machine belongs to a known class of six-hinge trees. It starts from rest in zero gravity, performs 7.32 s of empty motion, 1.92 s on an uninstrumented plane guide and 1.40 s of loaded probing before the first delivery correction. The load can translate freely in three directions but rotates with one link. The simulations provide exact attitude and noisy encoders and accelerations. These results leave open hardware transfer, unknown joint types, external contact and future disturbances.

## The delivery experiment came first

[Plan frozen at 5b8a1cf](https://github.com/ArtificialZeng/KineTape/blob/5b8a1cf4ef1085b278bb3e8bda87be54fedc86ec/orbital/PROTOCOL.md) · [All scores](scores.json) · [Summary and intervals](report.json)

Move the hidden center by 20 mm in a random direction. Withhold or declare a stop using only past observations. A success requires every 2 ms sample of a new 200 ms hold to stay within 1 mm. Up to six corrections follow the shared probe. The 3D carriage receives multiple hidden changes during the probe and the first correction. All arms share the same prefix and per-tick noise.

| Policy | Serial hits / 128 | False stops | Tree hits / 48 | False stops | Serial median post-probe travel |
|---|---:|---:|---:|---:|---:|
| Two most responsive port directions | 89 | 7 | 17 | 1 | 276.6 mm |
| Random orthogonal directions | **102** | 7 | 12 | 1 | 165.6 mm |
| Direct correction alone | 27 | 7 | 1 | 0 | 58.9 mm |

Extra motion helped on serial chains. The paired split for the chosen directions versus direct was 67 wins to 5 losses (exact two-sided p = 6.39 × 10⁻¹⁵). **Random directions beat our choice** by 20 to 7 (p = 0.0192). The designed pulses sometimes moved the cargo too far for a precise return. The stopping checks also have a cost. On the designed arm a simple point forecast would have achieved 102 hits with 9 false stops. Adding the sensitivity, holder separation and quiet-motion checks gave 89 hits with 7 false stops. There is no reliable completion certificate here.

### Can it find the body and the mass?

These are probe results before corrections. The last columns give medians over available estimates. RMS is the square root of the mean squared 3D distance over all 700 observations. The linear column uses the same angular inversion before drift correction.

| Group | Estimates | Correct tree | Correct holder and fraction within 0.01 | Linear RMS | Corrected RMS | 90th percentile RMS | RMS ≤ 1 mm |
|---|---:|---:|---:|---:|---:|---:|---:|
| Serial | 126/128 | 126 | 120 | 0.642 | 0.248 | 0.552 | 120 |
| Random tree | 46/48 | 45 | 34 | 1.220 | 0.461 | 1.579 | 37 |
| Internal thrust only | 64/64 | 64 | 35 | 2.345 | 1.987 | 6.171 | 9 |

Distances are in mm. The last group removes all restoring stiffness and damping. Unknown thrust moves a free carriage. Median actual displacement RMS was 53.67 mm. The inverse occasionally collapsed near zero mass fraction. Seed 2373055 produced a 28.28 m reconstruction error. A usable median can hide such failures. No placement was attempted for this group.

**Numerical incident.** The simulator reported a large acceleration at tick 561 of the loaded probe on seed 2371039. The inferred fraction was negative. This flight stays in the denominator as a failure for all arms and its outlier remains in the probe statistics. A [separate diagnostic](substep.py) halved only the loaded physics step, preserving the sensor clock. [Its RMS was 0.364 mm](substep.json) and all three controllers exhausted the budget. The original records are unchanged.

## Isolating direction after the adverse result

[Follow-up frozen at 858d999](https://github.com/ArtificialZeng/KineTape/blob/858d999abfd0f022c9b3007a2f26efe17dd94c31/orbital/DIRECTION.md) · [All matched trials](direction.json) · [Paired test](contrast.json)

An error in distance along a radius has no cross product with velocity along the same line. A transverse velocity makes that error visible in the angular balance. To isolate this, we took **96 fresh serial machines** through one common correction, then branched the simulation. Four identical envelopes over 4.44 s drove a pulse along the inferred radius or across it. A third branch kept the command fixed. The two pulse directions matched peak command norm (0.10 rad) and predicted local displacement on each body. The median predicted peak was 6.74 mm. Actual work was unconstrained.

| Median across 96 | Along | Across | Fixed command |
|---|---:|---:|---:|
| Absolute radial endpoint error | 4.434 mm | **0.695 mm** | 6.807 mm |
| Full 3D endpoint error | 4.485 mm | **0.815 mm** | 6.847 mm |
| Actual cargo travel | 56.34 mm | 53.79 mm | 1.25 mm |

The median paired reduction was 3.206 mm (exact two-sided sign test p = 1.63 × 10⁻²¹). The five exceptions are 2374038, 2374056, 2374076, 2374079 and 2374084. Both actions were scored against the same initial inferred radius. The viewer shows retrospective curves. The prespecified endpoint uses the final observed tick. **The 91 wins measure localization.** Delivery with the matched transverse action remains an open experiment.

## Reproduction

Use CPython 3.12 with [the recorded dependencies](../requirements-tested.txt) from the repository root. The two summary commands require no simulator runs. Unpack one or more record archives into the same directory. The first archive contains seed 2371000. Tape replay uses only the requested goal and observations, checks generated commands against the record and does not import MuJoCo. Small differences in numerical libraries can affect sensitive inverses.

```sh
python -m orbital.report
python -m orbital.contrast
python -m orbital.replay orbital-records/2371000.npz
python -m orbital.replay orbital-records/2374058.npz --arm across
python -m pytest -q tests/test_orbital.py
```

To regenerate all experiments in a separate checkout, run the following. The raw comparisons keep common command and sensor blocks only once per seed.

```sh
export OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python -m orbital.study --jobs 4 --out orbital-records
python -m orbital.direction --jobs 4 --out orbital-records
python -m orbital.view orbital-records
```

In each NPZ file the `free`, `guide`, `probe`, `approach` and `*_tape` arrays store commands (6), matching encoders (6), scalar-first quaternion (4) and acceleration (3). Delivery tapes include a final 101-tick hold. Along/across/still tapes contain only the four-pulse interval. True displacements and inferred histories are in metres. `*_alternative` holds the rejected point forecast's counterfactual trajectory when evaluated. `internal_force` is the externally programmed component of the internal generalized force in slide coordinates, before spring and damping. The score files identify seeds, physical parameters and decisions. The direction viewer needs the 96 direction records only.
