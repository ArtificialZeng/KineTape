# Chorus · One sequence for 57 motor configurations

[Interactive study](https://artificialzeng.github.io/KineTape/results/chorus.html?lang=en) · [中文](../docs/chorus.zh-CN.md) · [Proof](THEORY.md) · [Error bound](BOUND.md) · [Frozen study plan](https://github.com/ArtificialZeng/KineTape/blob/d15eb70ae224ec457defc8a9ab865be98a9352da/chorus/PROTOCOL.md) · [Source and data](https://github.com/ArtificialZeng/KineTape/releases/tag/chorus-1)

**When does a robot have to learn which motor failed?** [Drift](../drift/README.md) showed how motion can expose a hidden failure. Here we ask which goals the body can reach even if that ambiguity persists. A single command can create very different paths that end at the same attitude. With suitable mechanics, it can even encode a *different* destination for every set of working motors.

[![Measured angular distance to the goal under 57 fixed patterns of torque loss](../docs/chorus.png)](https://artificialzeng.github.io/KineTape/results/chorus.html?lang=en)

## Three levels of evidence

| System | What fails | Result | Scope |
|---|---|---|---|
| Generic free hinge tree | Erased angles stay fixed, surviving angles track exactly | Constructive reduction from two-channel loops to arbitrary rotations for every surviving subset of size ≥2 | Existence for a known mechanism at zero momentum, without a time bound |
| Six balanced rotors | Missing ports deliver zero torque | One 37° turn for 57 masks, final error ≤0.129628762° throughout a ±1% fixed gain box | Integer enclosure for a particular ideal system, 1,704 seconds |
| Unfamiliar six-servo bodies | One reference can freeze while its motor remains powered | 76/96 bodies passed the whole route under all seven conditions, 47/48 serial and 29/48 random trees | MuJoCo, a separate plan per fitted body, 4.8 s final turn, no certified error bound |

### How a sequence can encode a table

Start with a closed motion of two joints. If only one responds, its path retraces and cancels. When both respond, the order of rotations can produce any desired turn under a pair controllability condition. A commutator combines two such motions so the combined turn requires both. Repeating this step builds motions specific to larger sets of working joints. Correct each set in increasing order of size. No later correction can disturb a completed smaller set. [The proof](THEORY.md) gives a mechanical witness for each fixed tree topology, the analytic genericity argument, the full construction and related work on ensemble control.

For six motors, there are 15 pairs, 20 triples, 15 quadruples, six sets of five and one full set. The [torque compiler](words.py) implements all 57 cases on a balanced rotor model. Each doublet accelerates for one second and brakes for one second. Each port has zero signed angular sum. At the end every rotor has returned to its initial angle and rate. No fault classifier runs.

| Numerical experiment | Doublets | Maximum nominal MuJoCo error | Worst error with alternating ±1% gains in the rotation product |
|---|---:|---:|---:|
| One 37° target across 57 masks | 4,620 | 1.48 × 10⁻⁷° or less | 154.59° |
| 57 separately sampled targets in one sequence | 4,620 | 1.18 × 10⁻⁷° or less | 93.28° |

The tiny nominal errors are numerical checks. The last column shows how easily the long constructions fail. For the **common 37° target** we searched for shorter sequences suppressing first-order sensitivity and checked their higher-order errors by integer arithmetic. The verifier propagates a degree-three quaternion polynomial with a uniform remainder over all independent constant gains. The search was exploratory and the two integer sequences are fixed inputs to the check.

| Available motors | Gain range | Seconds | Worst tested alternating corner in MuJoCo | Upper bound over the box |
|---|---:|---:|---:|---:|
| Any 2–6 | ±1% | 1,704 | 0.033819° | 0.129628762° |
| Any 5–6 | ±2% | 312 | 0.081678° | 0.158576440° |

The 57-case sequence demands up to 12.41 N·m at nominal gain. Sampled excursions reach about 31 radians. Intermediate pointing errors can approach 180°. Exact timing, concentric spherical inertias, unrestricted travel, zero friction and a fixed fault from the start are major restrictions. See the [bound](BOUND.md), [inputs](pulses.json), [integer output](certificate.json), [nominal experiments](rotors.json) and [stress results](stress.json).

## One flight with an unfamiliar body

The controller receives four target attitudes, paired encoder and drive channels, exact base attitude and noisy acceleration and encoder readings. It knows the hinge-tree and filter family and seven possible conditions. It has no per-body geometry, inertias, link poses, fault label or cross-body training. Like Drift it explores deliberately during the first three pointing tasks, including an initial 0.6 s of excitation. It fits a tree, hinge geometry, a representative inertia model and servo dynamics. The body remains intact until the final turn. All 96 fresh parent maps matched. Physical parameters in this experiment need not be uniquely identifiable.

For each body [the planner](plan.py) stacks attitude errors at three times across the healthy model and six possible stale references, then searches over 25 common waypoints with a [sampled tangent model](tangent.py). It freezes all commands before any branch executes. MuJoCo scores each branch once from the same state. The controller receives no observations during the last turn. Computation pauses the simulated clock.

The fourth target is 8° from the third specified target. All three earlier targets must stay within 2° for their final 50 readings. On the last target all 101 samples over the final 200 ms must be within 0.25°, and **every** hinge must return within 0.001 rad of its starting angle throughout that hold. Each body must pass all seven alternatives. The frozen analysis counts a missed survey as a failure.

| Fresh 48 serial + 48 random trees | Healthy final /96 | Final branches /672 | All seven finals /96 | Whole route, all seven /96 |
|---|---:|---:|---:|---:|
| Common plan over seven worlds | 77 | 576 | 77 | **76** |
| Plan for healthy only | 96 | 107 | 0 | 0 |
| Reverse the common waypoint order | 0 | 0 | 0 | 0 |

The exact two-sided 95% interval for the pooled body rate is 69.7–86.8% under a binomial model. The fixed family balance and seeds limit interpretation. Each prespecified paired comparison gave 76 wins and zero losses (two-sided exact p = 2.65 × 10⁻²³). The branches of one body are dependent. Nominal planning does better on the healthy branch alone. Reversal preserves commanded variation and visits the same waypoints. Servo filtering still changes the physical path.

The maximum return error for the common plan was below 6.84 × 10⁻⁷ rad. The planner used a median 84 virtual forward trajectories excluding derivatives. Reference changes reached 0.101 rad per 2 ms tick. The largest hold forecast discrepancy was 0.7141°. Try body 2401025 in the viewer. It misses an earlier target by reaching a peak error of 4.58° yet holds the final target within 0.020° in all seven cases. Body 2402001 clears the survey, then misses the last tolerance at 0.284°.

### Reopening a failed control

We also reused [Drift's 96 previous bodies](../drift/README.md), their recorded task prefix and the 1.2 s continuation window. We checked the starting attitude against the archive. A common plan with 11 waypoints and no shape-return requirement passed **68/96** bodies (47 serial and 21 random trees, 574/672 final branches). The old three-waypoint common plan had 0/96 and 26/672. Drift's active measurement and feedback had 87/96 and 660/672. The earlier failure did not establish that diagnosis was necessary. This retrospective contrast changes compute, starts and allowed motion rates. It cannot isolate one cause or rank methods at equal budget.

## Reproduce and inspect

From the repository root or extracted `KineTape-Chorus.zip`, use CPython 3.12. The first command needs only the standard library. Simulation and replay use a C++17 compiler and the [tested packages](../requirements-tested.txt). The [release](https://github.com/ArtificialZeng/KineTape/releases/tag/chorus-1) includes a self-contained `chorus.html`. Extract the four `chorus-records-*.zip` archives and `chorus-wheels.zip` into `records/` for replay and viewer regeneration.

```sh
python -m chorus.certify
python -m pip install -r requirements-tested.txt
python -m chorus.report
python -m chorus.replay records/2401000.npz --save tape.npy
python -m chorus.replay records/2391000.npz
python -m chorus.view records/wheels
python -m pytest -q tests/test_chorus.py tests/test_chord.py
```

[Replay](replay.py) fits the prefix and takes the requested goal from the score file. Only afterward does it compare the output with the stored tape. It needs no MuJoCo import. Small numerical differences can change a nonlinear optimization path. To regenerate all studies, use a fresh copy as the following commands replace the score files. Extract the original [Drift records](https://github.com/ArtificialZeng/KineTape/releases/tag/drift-1) separately into `drift-records/` for the historical comparison.

```sh
python -m chorus.study --out records --jobs 8
python -m chorus.study --out records --drift drift-records --jobs 8
python -m chorus.rotors --out records/wheels
python -m chorus.stress --out records/wheels
python -m chorus.certify > chorus/certificate.json
python -m chorus.report > chorus/report.json
python -m chorus.view records/wheels
```

Optional search for new integer tapes uses `python -m chorus.robust new.json`, then `python -m chorus.certify new.json`. Keep the published inputs intact.

[Fresh](fresh.json) and [historical](matched.json) scores include all failures. Arrays of three descriptive statistics in the [report](report.json) give median, 90th percentile and maximum. Use `numpy.load(..., allow_pickle=False)`. The first two body archives hold historical serial and tree records, the last two fresh serial and tree records. Each `survey` and `approach` row has six commands, six encoders, a scalar-first quaternion and three accelerations. Commands sample every 2 ms. Evaluator rotations (rotation vectors in radians), forecasts and joint angles are sampled every 20 ms plus the complete final hold. Branch order is healthy then ports 0–5. Wheel records contain signed pulse pairs, torque rows and doublet-end quaternions and angles. For the robust sequences each case stores nominal first and the alternating corner second. The viewer plots the latter rounded to 0.01° with full precision retained for endpoint summaries.

These are author-run simulations and mathematical analyses. No independent replication, real-time feasibility or hardware performance is claimed.
