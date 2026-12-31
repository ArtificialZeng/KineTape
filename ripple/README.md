# Can a robot learn its body on its first reach?

[Interactive comparison](https://artificialzeng.github.io/KineTape/results/ripple.html?lang=en) · [中文](../docs/ripple.zh-CN.md) · [Theory](THEORY.md) · [Protocol](protocol.md) · [All 35 records](data) · [Scores](scores.json) · [Source and measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/ripple-1)

[![Ten shuffled motors, three side jobs, one free load](../docs/ripple.png)](https://artificialzeng.github.io/KineTape/results/ripple.html?lang=en)

Try **114037**. The robot has ten unlabeled motor ports, one tracked point on a tray and a job. Pick up a free box, move it through an unseen shove, and give as many side joints as possible a second tracking job. Motors 2, 3 and 5 track their secondary commands and the box arrives within **0.62 mm**. Substitute 7 for 5. All three still track their commands, but the miss reaches **96.14 mm**. Port 7 attaches at the end of the task path. Its motion disturbs the readings used to locate the sliding load.

The allocation depends on knowing where motor 7 joins the path. How can the arm learn that without an image of its other limbs, a body file or an ideal motion drive?

## What changed

[Bough](../bough/README.md) imposed exact joint motion to measure one-sided reactions. Here the same class of simulated mechanisms runs under **bounded motor torques from the first tick**. The controller sees measured port positions and noisy applied efforts at 2 kHz. It sees a single tray XYZ point at 50 Hz until the last unloaded approach. No joint velocities, accelerations, mass matrices or per-link poses are supplied. No separate calibration run, pose reset, demonstrations or pretrained model. There is online numerical model fitting.

1. Use measured motion and the pickup and destination to generate a new waypoint every 80 ms. While reaching, add independent small-duration torque changes to every motor. Estimate a local inertia matrix in each window from the continuous record. Infer the joints moving the marker by a centered quadratic regression, search their possible orders and fit rotation axes.
2. Identify side joints that seem mechanically connected. For each connected group find the deepest point of attachment to the task path. Compare estimates using all windows, the even ones and the odd ones. End excitation when the three depth vectors agree and the marker fit is accurate enough, or at the time cap. Allow only jobs supported by every view. Fit effective inverse dynamics during the rest of the approach with the side joints under feedback. Check marker residual, order separation, gains, goal sensitivity and effort fit.
3. Approach level, take a tare reading, receive and weigh the box, then choose how many proximal effort equations can be discarded while retaining load sensitivity. Allocate concurrent movements accordingly. During transport a 20 ms unannounced push moves the load. Estimate its offset from the remaining equations and permit one correction at 1.51 s. The secondary task is trajectory tracking, with no second object or contact.

**What counts as enough information?** Under reliable but partial pair comparisons and a known task path, each group has a feasible interval of attachment depths. Only groups whose interval straddles the chosen cut are undecided. We [prove](THEORY.md) that precisely one more binary comparison per such group is necessary and sufficient in the worst case. The simulation instead uses noisy scores. We also give the exact distance to changing this allocation in score space. Neither result turns a noisy absence of evidence into proof of independence.

## Frozen study

[Code and criteria frozen before evaluation](https://github.com/ArtificialZeng/KineTape/commit/71a9dd9eae7a7d2359872490e8968539007772c3). Five new draws each from seven modified MuJoCo Menagerie arms, 9–13 motors, including 3–6 additional joints invisible to the marker. The generator deliberately places at least one branch near the base and one near the wrist. Same family as Bough, different draws. No paired comparison of headline rates across studies.

| Policy after 1 second in transit | Deliveries / 35 | Both tasks / 35 | Secondary jobs on joint successes |
|---|---:|---:|---:|
| Inferred attachment | **31** | **31** | **82** |
| Smallest coupling norms | 21 | 21 | 51 |
| Random same count | 9 | 9 | 21 |
| All side motors | 4 | 4 | 13 |
| Hold side motors | 31 | 0 | 0 |

All 35 attempts count, including two refusals and one solver failure. Each of the first three policies assigned 84 jobs over the 32 accepted bodies. They share the same state until they differ, number of jobs, waveform list, sensing rows and correction rule. The fixed observer isolates allocation and can disadvantage alternative masks. The matched discordances on accepted trials were 10–0 against strength and 22–0 against random. Source designs repeat. These are descriptive comparisons. A separate all-moving single-row trim delivered four times.

Require exact ordered task path, pickup within 2 mm, mass within 5%, and combined cargo XY and tray height error ≤5 mm at arrival and every 0.5 ms through 200 ms. Both tasks also require at least one side job, with every assigned motor achieving RMS tracking error ≤0.02 and range ≥0.15 in port units. Accepted peak delivery errors for inferred attachment had median 0.765 mm and maximum 24.04 mm.

### What did it learn?

- All 35 markers ended the exploratory reach closer to pickup. Median remaining distance was 8.79 mm from approximately 30 mm initially. Excitation ended after 2.56 s on 31 bodies, 3.52 s on two and the 4.48 s cap on two. The agreement and RMS criterion held at termination in 33. Median time through dynamics fitting was 3.52 s among 34 with a fitted model. Simulated time excludes computation.
- The initial task order was right on 34 bodies. The final model returned the correct order on 33, a complete correct parent map on 33, every attachment depth on 32 and the exact allowed subset at the chosen cut on 33, including diagnostic cuts. The full-window estimator alone got the same two latter totals. These runs show no incremental gain in those totals from combining the windows.
- Across 34 estimates including forced diagnostics, median absolute load mass error was 0.39 g. The median per-body worst relative error in selected motor gain magnitude was 0.61%, maximum 15.13%. The effective dynamics coefficients are predictive combinations. Individual link masses and invisible 3D shapes are unresolved.

### Does the added motion matter?

The 34 completed fits have two extra exploratory controls. Replay **the same reference waypoints** with the same PD servo, initial state, noise and duration. Give both controls the primary inferred task order and keep the local estimator fixed. Only the excitation changes. No control supplies measurements to the primary policy.

| Torque sign update | Correct depths / 34 | Correct subset / 34 | Complete tree / 34 |
|---|---:|---:|---:|
| 2.5 ms | 32 | 33 | 33 |
| 10 ms | 0 | 5 | 0 |
| None | 0 | 0 | 0 |

The additive amplitude is 44 for both sign processes. Realized effort differs because feedback opposes slow changes. Median measured RMS effort was 44.76 across 35 primary reaches, 36.86 and 28.66 on the 34 slower and unexcited controls. Eleven primary bodies reached the 350 limit. Fast changes improve this short-window estimator under these assumptions. A controller tailored to slow motion, energy matching and hardware bandwidth are open comparisons.

### Four results that limit the claim

- **114017** inferred the wrong parent for port 9 in all views, depth six instead of seven. Both depths forbid that job at cut four. The combined task succeeded within 0.67 mm.
- **114032** obtained the entire parent map but missed port 0 at the very end of the tray path. The model gate rejected it. Even the largest [score margin](audit.json) in the study cannot protect against a wrong path assumption.
- **114022** found the initial order, then failed to solve a level pose. **114031** failed the load sensitivity gate. The latter delivered on forced continuation with no side jobs.
- **114008** passed both gates but missed by 24.04 mm. Holding all side joints missed by 24.24 mm. Only **12/32** accepted runs met the nominal 0.009 residual budget at the true load center. The gates are empirical.

## Scope and precedent

The controller knows the fixed-base independent hinge class, motor count, clock, sensing and drive interface, units, gravity, level zero pose and task specification. The evaluator chooses a well-conditioned start. Link collisions, actuator delay, backlash and computing delay are absent. The dither distribution, controller gains, model classes, check schedule, task definition and single correction clock are programmed. No unstructured real-robot or general world-model claim.

[Robot morphology from proprioception](https://pubmed.ncbi.nlm.nih.gov/38091427/), [body schema and dynamics identification with per-link twists](https://crlab.cs.columbia.edu/humanoids_2018_proceedings/media/files/0211.pdf) and [branch-induced sparsity](https://doi.org/10.1177/0278364905054928) precede this work. The question here is how much of an unknown body must be identified to allocate competing actions during the same task. The above experiments provide no head-to-head result against those methods or claim of priority.

## Reproduction

From the repository root or extracted study bundle, extract the measurement ZIP into `packets`. The audit uses the last discovery checkpoint, reconstructs all 35 final exploration decisions, checks the matched control comparisons and refits the second stage where logged. It reconstructs 137 distinct load estimation decisions including forced branches. The audit does not rerun contact dynamics. The last three commands fetch the pinned arm sources, run fresh simulations and score the resulting directory.

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_ripple.py
python -m ripple.intervals
python -m ripple.score
python -m ripple.view
python -m ripple.audit packets
python -m nameless.models models
python -m ripple.bench models fresh
python -m ripple.score fresh
```
