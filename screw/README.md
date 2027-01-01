# One move reveals the order of an unfamiliar body

[Interactive experiment](https://artificialzeng.github.io/KineTape/results/screw.html?lang=en) · [中文](../docs/screw.zh-CN.md) · [Theory and proofs](THEORY.md) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/screw-1)

[![Two mechanisms with the same first command produce different motor readings](../docs/screw.png)](https://artificialzeng.github.io/KineTape/results/screw.html?lang=en)

**A single reachable goal and perfect sensing can still leave a robot with two incompatible answers.** We built [two simulated machines](twins.py) with reversed X and Y bearings. Their locked sensor histories agree for every base trajectory, even after picking up the same object. Their last joints must end in disjoint intervals. Giving both the same first move toward the goal yields a 0.311 N·m difference on the Y drive. Each infers its own order and delivers. Swap the two terminal commands and the ideal positions miss by 19.6 and 20.0 mm. The interactive drawing shows the hidden axes. The policy sees only measurements.

## What the robot learns

* **Before pickup**, the rank of a 4×3 matrix recovered from one drive's effort during base motion distinguishes sliding, rotating and helical joints. This works on unused branches too, under excitation and full-dimensional mass assumptions.
* **Under load**, the change in the measured base wrench and motor efforts gives the working path, signed axis directions, locations and scales, as well as cargo mass and center. The program stops reading when an estimated precision threshold is met or the last sample arrives.
* **Toward the goal**, a first-moment calculation predicts simultaneous motor readings for every possible order. The program selects a displacement and base attitude that distinguish orders while predicting progress under each. It then reads the actual positions and efforts once, generates one command for the remaining orders or declines. Three all-slider cases needed no order measurement.
* **When is motion necessary?** For a pair of known active screw fields, a nonzero intersection of their homogeneous row spaces guarantees order from locked data for every admissible inertia. If the intersection is zero, an explicit construction produces indistinguishable swapped bodies. See the [proof and assumptions](THEORY.md). This analysis is separate from the controller.

## Results from 372 distinct simulated first encounters

The nominal study was [frozen](https://github.com/ArtificialZeng/KineTape/commit/b474b68b63dad365018b9dd428d8d27aea860c45) before running the first 172 bodies. Each further study used fresh draws and its own freeze. Counts include declines. The two illustrative machines above are separate.

| Study | All port types correct | Dynamic delivery | Strict |
|---|---:|---:|---:|
| [Primary](protocol.md), nominal | 120/120 | 120/120 | 120/120 |
| Pure translation | No estimate | 0/12 | 0/12 |
| Original at 10× noise | 1/40 | 36/40 | 1/40 |
| [Adaptive](followup.md) at 10× | 80/80 | 80/80 | 80/80 |
| Adaptive at 30× | 35/40 | 31/40 | 28/40 |
| [Adaptive with idle veto](guard.md) at 30× | 69/80 | 79/80 | 66/80 |

**Primary.** All 662 types matched (222 slides, 209 hinges, 231 helical drives). Seventy-seven controllers stopped reading before the 361st loaded sample. All 117 order measurements reduced the actual combined pose error, with a median reduction of 48.3%. The largest position and rotation errors across dynamic holds were 0.7662 mm and 0.0021 rad. A strong baseline fitting every order to the exact goal chose the right order 103 times and delivered 108 times. The paired delivery split was 108 both, 12 measured only, zero direct only, zero neither. The extra move costs 1.35 s. It is possible that a different query would work as well. The median predicted minimum effort gap was 0.145 for the selected move vs 0.041 for a fixed partial linear command, a design diagnostic.

Only **ideal terminal kinematics** were tested for the further controls. Sorted labels passed 36, linearization 23, and a reconstruction using loaded translation slopes and the measured order 118. The 12 translation controls were declined for insufficient rank. [Records](scores.json) · [Summary](report.json)

**Noise.** The original 10× failure prompted a [new freeze](https://github.com/ArtificialZeng/KineTape/commit/ebcd8ad807aa5d60b64f4cc740e600b24e4b0f78). On the same observations from 80 fresh 10× trials, all-type matches were 3 with the original fixed threshold, 74 with a rescaled threshold and 80 with covariance-weighted rank fitting. Median worst working-twist error fell from 1.496% to 0.311% with the full adaptive estimator. Only the latter drove these trials. At 30× the controller declined seven cases. In 130086 and 130112, the load reached the target but an idle motor displaced by about 0.6. [Records](follow.json)

**One-sided guarantee.** Given an absolute error cap and exact base motion, we can veto nonzero commands to every off-path port. On [80 new bodies](https://github.com/ArtificialZeng/KineTape/commit/b36b4a1ad6b06963dad95705a39226b4413e468a) at 30× noise the original activity rule added 15 spurious ports across 14 bodies. The veto eliminated all 15 without losing a working port on these data. Only the guarded system drove, with maximum passive idle excursion 0.000189. Trial 131055 was admitted with a correct order and 6.13% twist error. Its orientation missed by 0.0293 rad. [Records](guard.json)

## What is given and what counts

The task input is a relative cargo pose. No training, demonstrations, CAD or previous episode. The policy knows the interface and mechanics family. Motors are randomly labeled, with 4–7 ports on a tree and 3–5 on the working path. We recover the types of unused drives, leaving their geometry and parentage unresolved. Goals use hidden reachable configurations. Identification uses an instrumented moving platform with exact prescribed kinematics, six-axis base reactions, neutral locks, stable offsets, one rigidly attached payload and inverse dynamics in MuJoCo. The carrier motion is programmed, including substantial rotational excitation. It finishes even if sensing stops early. The base then reorients ideally. The motor actions use forward integration of the projected mass matrix and bias with a fixed high-gain position servo. No free grasp, collision checks, torque caps, latency or hardware trial. This experiment relaxes the joint assumptions of [Wrist](https://github.com/ArtificialZeng/KineTape/tree/main/wrist) while adding a stronger sensor interface.

Delivery requires ≤3 mm, ≤0.015 rad and idle displacement ≤0.005 throughout a 200 ms hold. Strict adds all types, working set and order modulo adjacent slides, ≤3% relative twist error, ≤1% mass error and ≤1 mm center error. A correct delivery can hide wrong physics. The veto guarantees only one fact under its assumptions. The stopping policy is empirical. We have not established general autonomy, external priority or real-world performance.

## Reproduce

Use CPython 3.12 and [tested versions](../requirements-tested.txt) from the repository root. The first group reads the ledgers, runs focused tests and builds the offline viewer.

```sh
python -m pip install -r requirements-tested.txt
python -m screw.report
python -m screw.follow
python -m screw.guard
python -m pytest -q tests/test_screw.py
python -m screw.view
```

For independent simulations use new output directories.

```sh
python -m screw.twins
python -m screw.study primary-run
python -m screw.follow adaptive-run
python -m screw.guard guarded-run
```

The [download](https://github.com/ArtificialZeng/KineTape/releases/tag/screw-1) includes compressed NumPy records keyed by seed. Each contains empty and consumed loaded effort arrays, the measured positions and efforts at the query when applicable, and admitted hold coordinates. The primary files also include available direct holds. Regenerate base kinematics from `plant.motion`. Records and generated pages are fixed outputs. Solver tolerances and hardware may affect new runs.
