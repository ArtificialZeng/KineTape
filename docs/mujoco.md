# MuJoCo fleet experiments

A lead cart stops for one second. How far back does a braking wave travel, and how much progress does a second brake command actually cost once the first is in effect?

From the repository root, activate a Python virtual environment and build the extension in place. Both scripts use CPU physics, run without a display and print JSON. A failed check raises an exception.

```sh
python -m pip install maturin numpy 'mujoco>=3.3'
maturin develop --release
python -m examples.mujoco_fleet
python -m examples.mujoco_fleet --merge
python -m examples.mujoco_family
```

## How the carts interact

Each simulated cart has a free chassis, two actuated wheels and two low-friction spherical skids. MuJoCo advances the chassis and wheel joints under gravity with ground contacts. One control tick consists of 20 integration steps of 2 ms each. At the beginning of every tick all carts observe the same frozen positions. The heading servo and a forward range rule determine individual wheel velocity targets. A vehicle within 1 m can influence the controller. The rule considers forward vehicles within a lateral band of 0.27 m, then limits commanded speed according to the longitudinal gap.

This is **co-simulation**. A cart has its own MuJoCo world. Inter-cart coupling passes through sampled range observations. There is no vehicle-to-vehicle contact solver. Changes to shared rigid contacts, constraints or a global planner could affect vehicles beyond the declared sensor radius and would require a different dependency model.

The adapter stores two spatial indexing coordinates followed by the full [MuJoCo integration state](https://mujoco.readthedocs.io/en/stable/programming/simulation.html#integration-state), including solver warm starts. It restores the latter with `mj_setState` before each step. One scratch `MjData` is used serially. A parallel implementation needs one scratch instance per worker.

The continuous reference gives each car persistent `MjData`, uses an all-pairs range scan, and advances without restoring snapshots. It shares the cart model and controller with the adapter. The comparison tests scheduling, neighborhood selection, state restoration and reconstruction. It does not independently validate MuJoCo's physics or real vehicle behavior.

## One edit interval

[The fleet script](../examples/mujoco_fleet.py) records four parallel lanes with six carts each over 110 ticks. All carts initially target 0.8 m/s. From tick 20 through 44 inclusive the lead cart in lane zero receives a target of zero. The check compares all 2,664 snapshots per trajectory as float64 bit patterns, including the initial frame. It also checks the unchanged prefix and the three unaffected lanes.

In a local run with MuJoCo 4.2.0 and NumPy 2.6.0, the first ticks at which average forward speed fell more than 0.1 m/s below the original trajectory were **21, 27, 34, 42, 50 and 58**, ordered from lead cart to last. The last cart crossed the threshold 1.52 seconds after the brake command began. Four undirected sensor links appeared and four disappeared within the first lane. The smallest sampled center gap there was 0.362 m.

| Method | Cart updates | Physics substeps |
|---|---:|---:|
| Replay every car | 2,640 | 52,800 |
| Replay only the known affected lane from tick 20 | 540 | 10,800 |
| KineTape fork | 471 | 9,420 |

The last two rows reuse a recorded base trajectory. The hand-selected lane suffix assumes known isolation and uses a full recording of the suffix. KineTape discovers the affected updates from the moving neighborhood. It saved 82.2% of the cart updates relative to a complete rerun and 12.8% relative to the known lane suffix. These are operation counts. The JSON timings are single measurements and include Python overhead. Recording the initial trajectory also costs 2,640 updates.

## An interaction missing from the original graph

The `--merge` experiment puts three cars in each of two lanes and delays the second lane's launch by one second. The two groups stay at least 1.45 m apart over the entire original trajectory. An algorithm that always reused the original neighbor graph would keep these groups disconnected.

Starting at tick 37 the first car targets the other lane. Its steering controller moves the chassis under wheel contact. In the local run, the first cross-lane sensor link appeared at frame 69. At frames 108, 114 and 124 the three untouched cars first fell more than 1 mm behind the corresponding base trajectories. They finished 19.04 cm, 13.03 cm and 6.95 cm behind. The closest sampled separation across the two groups was 0.463 m. The script verifies the incremental fork and both compiled choices against continuous rollouts.

## Sixteen intervention combinations

[The family script](../examples/mujoco_family.py) uses two lanes, four cars per lane and 70 ticks. The four independent switches turn braking pulses on or off. Each lane has two commands that can interfere with each other.

| Bit | Lane | Rank from the lead cart, starting at zero | First tick | Duration in ticks |
|---|---:|---:|---:|---:|
| 0 | 0 | 0 | 10 | 20 |
| 1 | 0 | 1 | 21 | 12 |
| 2 | 1 | 0 | 11 | 22 |
| 3 | 1 | 2 | 27 | 11 |

The score is total forward progress in micrometers. Each local step subtracts rounded start position from rounded end position. Intermediate terms cancel, so a second check computes progress directly from just the first and last frame of each continuous rollout. A separate routine averages each switch's marginal contribution over all 24 permutations, using rational arithmetic.

The script compares all 16 combinations, including all 9,088 packed snapshots, to uninterrupted MuJoCo runs. It also runs a hand-built baseline that splits the lanes and branches from known prefixes at each brake onset. This optimization relies on the known isolation of the lanes and on the controller ignoring absolute IDs and tick numbers. Both assumptions hold for these scenarios. The script checks every reconstructed combination against the same continuous reference.

| Strategy | Cart updates across 16 combinations |
|---|---:|
| Full enumeration | 8,960 |
| Split by lane and enumerate each lane independently, analytical count | 2,240 |
| Split by lane and reuse each known prefix | 1,772 |
| KineTape recording and compilation | 1,648 |

For the prefix baseline, lane zero needs 4 × (70 + 60 + 49 + 49) updates. Lane one needs 4 × (70 + 59 + 43 + 43) updates. Wall times for compilation and tree construction exclude later materialization and verification of the 16 trajectories.

A counter wrapped around the physical callback measured 560 recording updates and 1,088 additional compilation updates. Subsequent queries for trajectories, scores, Shapley values and the best mask required zero further physics steps. The compiler used 7.0% fewer updates than the specialized prefix tree. In two local checks the prefix tree still finished sooner. The Python interface and representation of conditional states add overhead. Use the JSON output to check times on your machine.

With all commands active the eight carts advanced a combined 12.306681 m, down from 16.907856 m with none active. The two pulses in the first lane together cost 0.964151 m less progress than the sum of their separate costs. The corresponding difference for the second lane was 0.639536 m. These within-lane interactions make individual attribution depend on which other pulses are present. Averaging over all orders assigns progress changes of −1.6934345 m, −0.4831795 m, −2.104143 m and −0.320418 m to bits 0 through 3. These values come from quantized simulated positions. The displayed precision reflects the arithmetic.

## Reuse the adapter

```python
from examples.mujoco_fleet import scenario, brake_edits
from kinetape import Tape

tape = Tape(*scenario(lanes=2, depth=4, ticks=70))
edits = brake_edits(lane=1, rank=0, start=10, duration=20, depth=4)
branch = tape.fork(edits)
print(branch.evaluations, branch.states.shape)
```

Pass the same depth to both functions. The defaults use six carts per lane. Position columns are measured in meters. The remaining fields follow MuJoCo's integration state layout and can vary across engine versions. Byte comparisons apply to runs made with the same engine, floating-point environment and configuration.
