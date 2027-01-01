# Sounding · When does a robot need one more measurement?

[中文](../docs/sounding.zh-CN.md) · [Move the sensor](https://artificialzeng.github.io/KineTape/results/sounding.html?lang=en) · [Proof](THEORY.md) · [Frozen design and code](https://github.com/ArtificialZeng/KineTape/tree/f6baf7a0ef7bbd8f2f1fb2bfb933acc18784bdff/sounding) · [Data release](https://github.com/ArtificialZeng/KineTape/releases/tag/sounding-1)

A robot gets a new body and a compass command to move a load **20 mm**, recover the pickup heading and then turn around the load. It knows the class of mechanism and the sensor interface. The joint graph, physical strokes, masses, accelerometer link and pickup time are hidden. From the first motion it infers which information is missing. In some configurations it directly plans the delivery. In others it chooses a pose for a single internal range measurement.

[![A robot chooses how to position its accelerometer relative to the latch](../docs/sounding.png)](https://artificialzeng.github.io/KineTape/results/sounding.html?lang=en#2191000-heavy-far)

## A placement that hides metric scale

[Moor](../moor/README.md) could turn around an unseen load given a displacement in units of its capture radius. Commanding a distance in millimeters requires a physical scale and commanding a compass displacement also requires a direction.

Suppose a two-axis accelerometer is mounted at an unknown point. A load shifts the system center of mass. Comparing the package motion on either side of pickup reveals which slides carry the sensor relative to the latch. If even one slide lies outside this path, the equations yield the payload fraction and stroke vectors in meters. For a chain with the sensor at the opposite end, one scalar remains hidden. The [derivation](THEORY.md) constructs different bodies with identical observations under arbitrary adaptive probes, including their actuator transients and the pickup impulse.

The remaining scalar is the unloaded mass in payload units. At a given pose it moves the latch along a known ray relative to the sensor. A single range cuts this ray in up to two points. The controller searches the origin and command-box corners for a pose with a unique solution and a large minimum range derivative. It moves there, checks the measured configuration, and requests the scalar. No model is trained across bodies.

## Frozen MuJoCo evaluation

Each serial pair has different mechanisms that match at the far placement. Both must pass. Run the same pair again with the package attached to another link. Independent branched trees have arbitrary sensor locations. The table counts **128 independent draws, 192 distinct mechanisms and 320 first attempts**. The two placements share specimens and must be read separately. Each comparator starts from the same post-discovery state and shares the range noise. [Protocol](PROTOCOL.md) · [Scores](scores.json) · [Summary](report.json)

| Sensor and action | Regular | Stress | Both |
|---|---:|---:|---:|
| Far end, selected pose | 38/40 | 23/24 | **61/64** |
| Far end, random sign corner | 26/40 | 18/24 | 44/64 |
| Far end, return home | 30/40 | 18/24 | 48/64 |
| Far end, read immediately | 27/40 | 19/24 | 46/64 |
| Same pairs, package relocated | 39/40 | 24/24 | **63/64** |
| Independent trees | 35/40 | 16/24 | **51/64** |

A pass requires ≤1 mm and ≤0.006 rad over the last 250 ms at both placement and turn completion, plus ≤2 mm displacement throughout the turn at 400 Hz. Turn magnitude is 0.19–0.31 rad. The random corner uses the same ±0.38 box and three-second transition as active posing. On 17 pairs only the active policy passed compared with the random pose. The converse occurred on zero pairs. Replacing active by home lost 13 pairs, and immediate ranging lost 15. All active far-end runs used exactly one range. All relocated and branched runs used zero. No seeds were removed.

* **Before the range**, the 64 far pairs had equal discovery lengths. Maximum absolute differences were below $1.42\times10^{-13}$ for positions and $2.05\times10^{-6}$ m/s² for simulated acceleration. The largest read-pose difference was below $1.90\times10^{-13}$. Without any range, the ideal two-body bound on worst-member displacement error ranged from 4.67 to 10.46 mm across pairs.
* **Identification** located the event on every run. One noisy tree withheld a decision. All 319 accepted runs recovered the exact sensor link and cargo-rooted edge tree. Across far pairs the median worse-member absolute payload-fraction error was 0.00372, and the median of the worst stroke-vector error was 1.84 mm per normalized unit. The largest stroke error reached 31.84 mm. Link masses are relative to cargo mass. These are fitted parameters with no guarantee of calibrated uncertainty.
* **Cost** is substantial. As a post-study diagnostic the median individual maximum distance from the target during delivery on far-end runs was **114.5 mm** for active posing and **61.5 mm** after returning home. This interval starts at the measuring pose and excludes the earlier excitation and approach. There is no pre-placement guard. The [necessary sensing radius](THEORY.md#4-an-information-cost-in-millimetres) for bounded errors explains a potential trade-off. It does not establish optimality of these motions.
* **Failures** include a [guard violation](https://artificialzeng.github.io/KineTape/results/sounding.html?lang=en#2191015-light-far), [missed delivery](https://artificialzeng.github.io/KineTape/results/sounding.html?lang=en#2191020-heavy-far) and [exhausted yaw budget](https://artificialzeng.github.io/KineTape/results/sounding.html?lang=en#2192007-tree-any). In the stress trees five failed the terminal check, one missed placement, one lacked planned travel and one stopped for insufficient precision. The gate tests consistency of estimates. A stable model can still miss the goal.

### Instrumentation audit

In the frozen generator the draw for the new link also advanced the random stream used for constant accelerometer bias and the unused range error. This changed the bias in 128/128 relocated runs and the unused range error in 126. The mechanics, tasks and time-varying noise streams matched. The bias is a nuisance column in the fit. A [separate forward simulation](audit.py) matched both draws to the far placement. All 128 event and gate histories, inferred trees, sensor links and pass decisions agreed. The largest difference in checkpoint position error was below $5.4\times10^{-14}$ m. [Audit output](bias-check.json). The original frozen results remain intact.

### Sensor limits

The recorded peak acceleration norm had a median of 18.3 g and reached 93.4 g. A [post-study replay](clipping.py) clips each channel separately. At ±16, ±8 and ±4 g respectively, 284, 124 and 26 of 320 runs accepted with the right event, tree and sensor link by the end of the saved prefix. None accepted with the wrong discrete identification. There were 35, 196 and 293 censored runs needing more data than recorded. These are identification checks only. No completion rate follows from this stress test. [Output](clipping.json)

## What is assumed

The robot starts at rest. One passive free base translates and yaws. Six to nine internal slide drives have unknown gains and delays. A stationary payload attaches by an ideal weld during a fixed multichannel excitation. No search, latch control, collision check, external planar wrench or hard travel stop. The initial excitation and thresholds are engineered. Discovery uses unwrapped world yaw, internal positions and simulated acceleration. The latter is a centered triangular average in world coordinates expressed in axes aligned with the body at its center sample. It has calibrated gain, additive bias and noise, one-frame latency and no saturation. No translation or cargo trajectory is supplied to the controller.

The component noise levels are 0.00001 rad or normalized port units, 0.12 m/s² and 4 mm for a single range. Stress multiplies yaw and slide noise standard deviations by 10 and the acceleration standard deviation by √10. The range distribution is unchanged. This is an author-run simulation with a defined model family. No hardware or external replication is claimed.

Prior work includes [proprioceptive morphology discovery](https://pubmed.ncbi.nlm.nih.gov/38091427/), [visual self-modeling](https://www.nature.com/articles/s44182-025-00031-6) and [concurrent identification and control in orbit](https://nereus.mech.ntua.gr/pdf_ps/ICRA20b.pdf). The question here is which *placement* makes a metric goal unidentifiable under adaptive control and how a robot can diagnose and remove that ambiguity during the task. This comparison does not establish priority.

## Reproduce

[Plant](plant.py) · [Sensor inverse](inverse.py) · [Controller](policy.py) · [Study](study.py) · [Replay](replay.py) · [Tests](../tests/test_sounding.py)

Open `sounding.html` offline or extract `KineTape-Sounding.zip`, then unpack all eight `records-*.zip` assets inside the extracted project. From that directory or the repository root, using CPython 3.12 and the [tested versions](../requirements-tested.txt), run

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_sounding.py
python -m sounding.report
python -m sounding.replay records --jobs 4
python -m sounding.audit records --jobs 4
python -m sounding.clipping records --jobs 4
python -m sounding.view
```

The replay reconstructs the decisions from the full discovery records, replays the range and action plans using logged feedback, compares primary command samples at 20 Hz and checks the archived 400 Hz world trajectories for every executed method. Only the final 100 placement frames are saved at full rate. The delivery peak diagnostic uses the evaluator's original score. Each NPZ includes `obs` and `acc`. Where available, `command`, `actual` and `motion` contain the primary 20 Hz commands, yaw and slides, and yaw and cargo XY. Method suffixes `_sample`, `_place` and `_turn` denote the end of the range approach, the placement checkpoint and the guarded turn. The exhibition uses 5 Hz frames. The replay and bias audit are author checks.

For a fresh run use a new directory. Completed seed files are reused on resume.

```sh
python -m sounding.study new-run --jobs 4
python -m sounding.replay new-run --scores new-run/scores.json --jobs 4
```
