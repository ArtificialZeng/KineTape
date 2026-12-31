# One Transfer · Learn the mechanics needed for the next lift

[Live paired replay](https://artificialzeng.github.io/KineTape/results/transfer.html?lang=en) · [Research PDF](one-transfer.pdf) · [Proof and experiments](STUDY.md) · [中文](../docs/transfer.zh-CN.md) · [Frozen protocols](protocol.md)

[![Two command assignments during a single support exchange](../docs/transfer.png)](https://artificialzeng.github.io/KineTape/results/transfer.html?lang=en)

The robot has one job before a new lift. A free plate must pass from support group A to B. Every tip has one monotone 12 mm commanded stroke. A holds while B rises, then B holds while A retracts. There is no dedicated sensing pose, pause, return stroke or empty measurement. The assignment of motion profiles is a design variable. Who moves together determines which springs the robot can see.

## Findings

**A general graph test.** In the ideal fixed-height model, a cycle of edges crossing the A/B cut can hide an alternating change in stiffness. Internal edges are governed by the equilibrium stress equations of the motion profiles. On growing open square grids two shared profile shapes per group cannot give size-independent worst-case stability for any split. Three shapes suffice on alternating two-column bands with boundary singles. The [direct inverse](local.py) uses four time coefficients from each moving row. It can refuse to predict a specified action and name the unobserved edge responsible.

**A controlled comparison.** In 48 paired MuJoCo layouts, aligned, shuffled and deliberately separated command assignments all passed the first transfer. The three schedules share an identical command histogram in every row and column at each instant, plus the same duration, assigned groups and commanded travel. Only the spatial pairing differs. After a new four-pad support change and 6 mm lift, complete pass counts were **0/48, 28/48 and 48/48**, respectively. All use the same estimator. With separated timings and an unchanged model the count was 0/48. True parameters gave 48/48.

The positive mechanical work of the first transfer was higher with separated timings, by a median paired 12.34% versus aligned and 2.30% versus shuffled. The actual travel ratios were 1.000008 and 1.000002. Equal commanded travel does not guarantee equal mechanical work. The records include both.

**A known next goal.** In 48 new paired layouts, the planner minimized a nominal work proxy under three information constraints. The full plan separates all horizontal pairs in each moving band. The goal-aware plan separates a band if its two columns must differ at any tip during the next lift. The third plan minimizes predicted work alone.

| Plan | Complete pass | Median link RMSE (N/m) | Median peak lift error (mm) | Positive work sum (J) |
|---|---:|---:|---:|---:|
| Full | 48/48 | 0.406 | 0.00990 | 79.718 |
| Goal-aware | 48/48 | 17.679 | 0.01000 | 77.475 |
| Cost only | 0/48 | 35.017 | 0.68506 | 71.226 |

The goal-aware plan allowed 563 present links to remain synchronized across 44 layouts. Under exact tracking those weights have no effect on the requested force histories. The simulator still fits a regularized whole matrix from finite, imperfect data. Comparing the two successful plans, the ratio of median link errors was 43.5, while total realized positive work fell 2.81%. For three alternate masks per layout, 61 of 144 would split a synchronized link. That is a structural warning, not a count of failed simulations.

## Inspect the evidence

- [First study](data/cases.json) · [summary](data/summary.json) · [first 9×9 paired trace](data/first.npz)
- [New goal-aware cohort](data/goals.json) · [summary](data/goal_summary.json)
- [The 60-edge witness](example.py) · [computed result](data/example.json) · [assignment optimization](planner.py)
- [Self-contained player](../results/transfer.html) · [physical trial](trial.py) · [schedules and estimator](motion.py)

The recorded controller uses an old model and continuous position feedback during transfer. Each moving tip contributes 15 effective response windows of 32 ms. Inertia and viscous damping are known. Contacts are excluded from estimation, with contact IDs and normal forces used only by the evaluation. The plate and tip coordinates come from forward simulation. The subsequent open-loop test starts immediately at the simulated boundary, with no allowance for computation latency. The estimator uses the known initial topology. Changing link presence, unknown actuator dynamics, sensor bias, arbitrary changes inside the sensing windows, comparison to strong downstream feedback and physical experiments remain open.

Commits `a47f947` and `431fd8e` froze the respective protocols before the two batches. `0679960` and `59c5187` archive their outputs. The second study was designed after observing the first cohort's work premium. There was no external preregistration. Shared assignments were reused twice within the first study and four times within the second. These are paired comparisons, not independent replications of each method.

### Reproduction

Open the shipped player directly for an offline view. To produce new results without altering the supplied records, start in the repository root with CPython 3.12.

~~~sh
python -m pip install numpy==2.6.0 scipy==1.18.1 mujoco==4.2.0
python -m transfer.example
python -m transfer.batch build/transfer
python -m transfer.next_goal build/transfer
~~~

The page generator reads the shipped traces with `python -m transfer.page`. The PDF generator uses `python -m transfer.paper` and requires Pandoc, pdfLaTeX and a full TeX Live installation. No Rust build is required for this study.

For each stored arm the NPZ contains X, Y (normalized, with withheld channels set to NaN), the prior, estimated and actual matrices, the transfer and delivery records and the desired delivery height. At 5 ms intervals, columns hold time, offset in mm from 12 mm, tilt in degrees, contact count, peak absolute command, normal force, 7 body coordinates, 81 tip positions in meters and 81 contact flags. The viewer subtracts the time-varying delivery target from the recorded offset. Pass/fail and peak scores use the original 1 ms trajectory. The first pair is seed 73000.

### Related work and supporting notes

[Task-relevant excitation during execution](https://openreview.net/pdf/26dac1f6a711e87b97f468889ee8c2f41a1f907b.pdf) is an existing research direction. This study builds on ideas from [robot identification](https://roahmlab.github.io/OnlineSafeSysID/), [rigidity](https://www.csun.edu/~ctoth/Handbook/chap63.pdf) and [sparse Hessian recovery](https://cscapes.cs.purdue.edu/pub/hessian-ijoc.pdf). No independent priority or hardware claim is made.

Ten complementary notes explore [multiple handoffs](notes/01_history.md), [speed limits](notes/02_information.md), [work](notes/03_effort.md), [force ambiguity](notes/04_goal.md), [plate tilt](notes/05_orientation.md), [sensor offsets](notes/06_bias.md), [temporal rank](notes/07_width.md), [missing channels](notes/08_loss.md), [online confidence](notes/09_anytime.md) and [moment matching](notes/10_balance.md). These notes include earlier candidate schedules and assumptions outside the final experiment. The three-profile protocol above governs the reported data. [Run metadata](data/workstreams.json) records CLI configuration and warnings, without independently authenticating backend routing.
