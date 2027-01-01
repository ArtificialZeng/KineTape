# Which way will the box turn?

[Interactive comparison](https://artificialzeng.github.io/KineTape/results/wrist.html?lang=en) · [中文](../docs/wrist.zh-CN.md) · [Derivations](THEORY.md) · [Study A](protocol.md) · [Study B](followup.md) · [Download](https://github.com/ArtificialZeng/KineTape/releases/tag/wrist-1)

[![The same box ends up at different orientations under two inferred wrist orders](../docs/wrist.png)](https://artificialzeng.github.io/KineTape/results/wrist.html?lang=en)

**A single observed point cannot reveal a wrist turning about that point.** In [117007](data/117007.json) the robot had to deliver a free box turned 41.40° relative to the flange. It inferred the path P8 → P0 → P3 → P1 and missed the target by 0.46°. Ordering the same estimated axes by raw inertial response instead gave 11.18° error. The motors moved concurrently. The order describes how the bearings connect.

The [earlier experiment](../arbor/README.md) reconstructed coaxial order after the fact. Coaxial rotations commute, so mistaken orders could still work. We now use the order to generate a physical action during the first encounter, on an unknown mixture of parallel and spatial wrists. We evaluate full 3D orientation, including whether the box is left tilted. All results here are from simulation.

## One episode

1. **Reach.** Fit the carrier geometry, joint order and effective dynamics from a single noisy XYZ trajectory, scrambled motor angles and applied efforts. Return the candidate wrist motors to their indicated zero during approach. Their reactions to the flange's angular acceleration reveal signed 3D axis directions. Vision closes before pickup.
2. **Weigh.** Estimate the free load's mass and offset. At a shared pivot with balanced isotropic rotors, the inertial coupling vector on port $i$ is $c_i=D_i w_i$. Here $D_i$ is the inertia of the shaft and all descendants, and $w_i$ is its angular axis including signed gain. After pickup, the change in holding effort on an active shaft is $y_i=w_i^\top t$ for the load moment $t$. With informative projections, $c_i^\top t/y_i$ gives $D_i$. It decreases strictly along the working path.
3. **Ask whether a turn is determined well enough.** Fit the lever and axes together. Keep plausible orders and bound their ideal terminal rotation errors under an assumed uncertainty set. If the decision fails, choose a tilt from 64 directions predicted to reduce uncertainty on relevant drives while moving toward the destination. One more tilt is available. Then execute a coordinated turn or decline. Time slots, priors, a travel limit and the feedback gains are programmed.
4. **Use the same wrist as a sensor.** In study B the robot revises the estimated carrier geometry before deciding. Fit the visible point while requiring the same rotation history to explain the efforts of unseen motors. Eliminate unknown coupling, damping, effective armature and bias by least squares. No additional sensors, demonstrations or training episodes.

## A · Does order change the outcome?

[Commit before evaluation](https://github.com/ArtificialZeng/KineTape/commit/936344cc3df152ae298c4fd91a6a58883013ff25) · [Ledger](scores.json) · [Post-hoc necessary conditions](bounds.json)

Seven modified Menagerie carriers, five new draws each, 9–13 randomly labeled drives. There are 28 spatial and seven parallel controls. Every attempt counts. All policies share pickup. Except for early commitment, the following variants share the measured axes, the decision to proceed and the exact transfer history up to the turn command.

| How the command was generated | Physical, spatial / 28 | Physical, parallel / 7 | Physical, total / 35 | Strict / 35 |
|---|---:|---:|---:|---:|
| Use inferred order | 24 | 7 | 31 | 31 |
| Sort by raw coupling magnitude | 22 | 7 | 29 | 29 |
| Minimize average chordal error over permutations | 2 | 7 | 9 | 9 |
| Linearize once at neutral | 3 | 7 | 10 | 10 |
| Reverse inferred order | 0 | 7 | 7 | 7 |
| Commit at pickup, skip extra tilts | 23 | 0 | 23 | 19 |

Physical scores isolate the command comparison. For the order ablations the strict column checks the shared identification result plus that variant's physical outcome. The permutation average uses bounded local optimization under uniform weights. Raw coupling magnitude is a much stronger comparator. Correcting for drive gain added two physical passes against it, with no losses. The parallel controls show no advantage from axis ordering. On spatial cases alone, adaptive measurement gained two physical passes over early commitment and lost one. Seven parallel cases needed inclination to expose their working shafts.

The ordered policy admitted 11 turns at pickup, 19 after one tilt and 3 after two. Its active path matched on all 34 loaded bodies, including a refusal. Of 33 executed turns, 28 met the full assumed order and axis uncertainty conditions. Two exceeded the predicted ideal and physical angle radius. Median peak hold error over the 33 was 0.283°.

* [117009](data/117009.json) failed carrier confidence before pickup.
* [117021](data/117021.json) declined after two tilts. The early branch physically passed with 0.45° error.
* [117013](data/117013.json) and [117019](data/117019.json) were overconfident. Their working orders matched but the largest signed-axis errors were 13.60% and 13.79%. Ideal command errors already reached 3.98° and 5.54°. Simulated relative slip stayed below 0.002° on both. Their failures motivated study B.

**An algorithm-independent question.** Given the true axes without their order, can one displacement vector work for every permutation? Moving the first factor to the end conjugates the resulting rotation. That constrains every allowable angular displacement. Our [post-hoc bound](THEORY.md#a-lower-bound-for-commands-that-must-tolerate-every-order) excludes a universal 0.030 rad solution on 22/28 spatial cases and none of the seven parallel cases. This concerns simultaneous validity over all permutations. It does not require all permutations to be equally likely and says nothing about adaptive actions with additional feedback.

## B · Can the wrist improve the carrier estimate?

[Separate freeze before 35 new draws](https://github.com/ArtificialZeng/KineTape/commit/fa9be3805588eee0d35304d39c192a7464ede9f9) · [Ledger](paired_scores.json) · [Earlier exploratory fit](calibration.json)

We first developed the joint fit using study A data. Study B shares one reach and pickup per **new** body across three continuations. Each continuation then decides its own measurements and actions. The recent-window control isolates the effect of fitting dynamics only after the wrist returned to neutral. Joint calibration uses that same interval and adds the inertial constraint to the geometry fit.

| Calibration | Strict / 35 | Physical / 35 | Exact wrist order / 35 | Median peak angle, completed | Extra tilts |
|---|---:|---:|---:|---:|---:|
| Original | 27 | 32 | 33 | 0.340° | 26 |
| Recent dynamics only | 27 | 32 | 33 | 0.331° | 26 |
| Joint geometry and dynamics | **31** | **34** | **34** | **0.115°** | 27 |

The joint fit gained four strict passes and lost none against each comparator. It reduced the worst active direction error per body on 30 of 34 paired loaded records. The median of this unit-vector chord distance fell from 0.00571 to 0.00241. The number of physical errors beyond the predicted radius fell from four to one. These results are descriptive, on repeated carrier families with a limited sample.

[118016](paired/118016.json) improved from 2.78° to 0.063° on the same pickup. [118030](paired/118030.json) failed the common carrier check. [118001](paired/118001.json), [118008](paired/118008.json) and [118032](paired/118032.json) completed the delivery with the joint fit but exceeded the 5% axis-vector limit. The last also exceeded its predicted angular radius. A successful delivery alone does not establish accurate identification.

## Scope

The controller has no robot description, wrist type label, contact path, known axes, individual gear values, torque offsets or load properties. It does assume a serial fixed-base carrier and balanced, common-pivot, isotropic wrist elements, level neutral frame, rough parameter scales, gravity, sensor and actuator conventions and task goals. The spatial generator conditions three axes for reachability. Only a single preselected friction surface contacts the cargo. Torque control runs from the first tick. The evaluator drops the box 1 mm onto the support. Computation time, backlash and self-collisions are excluded. This is neither arbitrary mechanism discovery nor hardware validation. Error sets are empirical. All admitted study A actions had a single retained order, so the multiple-order admission rule lacks a positive demonstration there.

Strict success requires exact carrier and working wrist orders, pickup within 2 mm, mass and every active signed axis vector within 5%. During every 0.5 ms tick over the final 200 ms require center error ≤3 mm, relative 3D cargo angle error ≤0.030 rad, relative cargo position error ≤4 mm and idle ports within 0.010 of pickup. Study B uses the same thresholds and a different sample. Do not pool the two experiments as tests of a single fixed policy.

The work builds on established [rotation kinematics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/4-1-1-product-of-exponentials-formula-in-the-space-frame/). Related work includes [self-discovery from proprioceptive information graphs](https://pubmed.ncbi.nlm.nih.gov/38091427/) and [online tool adaptation using a wrist force/torque sensor](https://arxiv.org/abs/2608.21592). Our tests focus on ordering noncommuting hidden shafts from motor reactions during the task. No head-to-head comparison or priority claim.

## Reproduce

Extract the release source ZIP. The two measurements ZIPs unpack into separate `study-a` and `study-b` directories. Use the HTML offline or run the following commands. The audits start from stored carrier fits and reconstruct decisions, including joint refitting for study B. They check 61 readings and 151 branch commands in A and 181 readings and 102 commands in B. Ground-truth contact outcomes come from the simulator. The last five commands fetch pinned models, rerun and score both experiments.

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_wrist.py
python -m wrist.score
python -m wrist.paired_score
python -m wrist.bound
python -m wrist.view
python -m wrist.audit study-a
python -m wrist.paired_audit study-b
python -m wrist.calibration study-a
python -m nameless.models models
python -m wrist.bench models fresh-a
python -m wrist.score fresh-a
python -m wrist.pairs models fresh-b
python -m wrist.paired_score fresh-b
```
