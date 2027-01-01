# Preload · One early helper on an unfamiliar body

[Interactive record](https://artificialzeng.github.io/KineTape/results/preload.html?lang=en) · [中文](../docs/preload.zh-CN.md) · [Theory](THEORY.md) · [Plan](PROTOCOL.md) · [Raw files](https://github.com/ArtificialZeng/KineTape/releases/tag/preload-1)

Give a simulated free flyer one unknown auxiliary mass **before** an unsignalled target arrives. It measures how its body responds under three loads, constructs a delivery trajectory, and checks whether possible pickup poses are close enough for the move. On the most exchange-intensive historical case, the previous local policy took 49 cycles and 757.75 simulated seconds. One early cycle took 40 s on that receiver. Across the 48 historical receivers, median cycles fell from **two to one** and median time from 69 to 40 s.

[![Two actual projected paths from the 49-cycle example](../docs/preload.png)](https://artificialzeng.github.io/KineTape/results/preload.html?lang=en)

## Why the order matters

With the target always aboard, two different chains can produce identical readings under repeated changes of load. The [new bound](THEORY.md) counts how many assisted excursions any common rest-to-rest policy would need to serve a matched pair inside a corridor. It is tight after projection and removal of joint and heading constraints. In one constructed ambiguity pair based on the 49-cycle case, the minimum in the relaxation is 13. The two-world requirement and the assumption of stationary exchanges are essential.

Earlier access gives the robot a helper-only interval. It can now use the conserved-mass equation from [Overlap](../overlap/THEORY.md), with coincident centers and no mass loss. The [controller](policy.py) excites the helper for 200 ms and brakes for 400 ms using encoder velocities. It omits every possible arrival tick from the fit, then measures the spread over possible pickup poses. It can withhold a plan without estimating an exact arrival time.

## Results

The controller and [evaluation plan](PROTOCOL.md) were committed locally at `1818df3` before the fresh runs. There was no external registration. Count every rejection or planning failure as a loss. Each fresh seed includes two light/heavy chain pairs with sensors at different ends, plus one tree, all given the same helper kilograms. Each machine controls itself. The exact 95% intervals use independent seeds, with success requiring every machine in the seed to pass.

| Cases | Full passes | Whole seeds | 95% interval | Chain quartets | Trees |
|---|---:|---:|---:|---:|---:|
| Historical receivers | 47/48 | 23/24 | 78.9–99.9% | — | — |
| Fresh regular | 157/160 | **29/32** | 75.0–98.0% | 32/32 | 29/32 |
| Arrival at 4.6 s | 76/80 | 12/16 | 47.6–92.7% | 16/16 | 12/16 |
| Higher noise | 92/100 | 13/20 | 40.8–84.6% | 16/20 | 16/20 |

- In the [historical protocol](../ballast/README.md), replaying source commands with source kilograms gave 0/48. Local sensing and repeated exchanges gave 46/48. Earlier access changes both the available interaction and the controller. The one-pass difference alone gives little evidence of a higher success probability. The strongest result concerns exchange cost.
- In fresh regular trials the parent tree, sensor attachment and every discrete drive delay were recovered together in 160/160. Median absolute error in **target mass fraction** was 0.000053. Absolute kilograms remain unobserved. The three failures were one travel plan and two turns. Historical far case 2261020 ended within 0.065 mm but drifted 2.121 mm during its turn, beyond the 2 mm guard.
- Paired evaluator forks replaced active braking with passive coasting. Median position radius over candidate pickup poses fell from 0.0506 to 0.0026 mm with braking in fresh regular runs. Both geometric spread thresholds held for 147/160 passive and 160/160 active traces. This diagnostic ends at the window boundary. It measures the effect on pose spread, without testing subsequent delivery on the passive branch.
- Every committed machine accepted the first prefix comparison. One stress machine exhausted the checks, one failed empty identification and other errors occurred after commitment. The gate is a heuristic consistency check with limited evidence of adaptive timing. [Scores](scores.json) · [Aggregate table](report.json) · [Code](report.py). Three-element summaries are median, 95th percentile and maximum. Endpoint summaries omit cases without a scored trajectory.

## Information and scope

No training, model file, global position, drive forces, payload mass readings or hidden timing message. Known inputs include the planar slide family, the gear interface, port count, clock, bounds on arrival, ideal station, common attachment point and intact transfers. Sensors supply noisy yaw and normalized slides throughout, plus a clipped accelerometer only during the initial four empty seconds. Commands are synthesized from fitted mechanics using existing planning routines. Changing the mass while on board, unknown attachment offsets, moving contacts, 3D rotations and hardware remain open.

Robot self-modeling has a long history, including [Bongard, Zykov and Lipson](https://pubmed.ncbi.nlm.nih.gov/17110570/), [morphology from proprioceptive information graphs](https://portal.fis.tum.de/en/publications/machine-learning-driven-self-discovery-of-the-robot-body-morpholo/) and [space manipulator parameter identification](https://www.sciencedirect.com/science/article/pii/S0921889022001993). Our question is narrower. How does the allowed order of loading affect the number of physical exchanges needed for one metric task? There is no claim of field priority or a hardware result.

## Reproduction

Run from the repository or the expanded source archive, using CPython 3.12 and the [tested versions](../requirements-tested.txt). Use a fresh directory for any new run. The archived records are sufficient to rebuild the figure data without running MuJoCo.

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_preload.py
python -m preload.report
python -m preload.view
# Optional complete simulation
python -m preload.study run-preload --jobs 4
cmp run-preload/scores.json preload/scores.json
python -m preload.view run-preload
```

The comparison checks byte identity on the original stack. Floating-point or library changes may alter outcomes. To rebuild the viewer from archived frames use `python -m preload.view preload-records` after extracting all nine data archives into a common directory. Each NPZ stores commands, noisy observations, initial clipped acceleration and block lengths. Path columns are yaw and physical XY from target pickup. For completed windows the two truth arrays are the active and coast poses. The online viewer projects the trajectories at 5 Hz. All tests of delivery use full-rate 400 Hz records.
