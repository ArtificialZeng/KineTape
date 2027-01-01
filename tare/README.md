# Tare · same weight, different worlds

[Explore all 160 pairs](https://artificialzeng.github.io/KineTape/results/tare.html?lang=en) · [中文](../docs/tare.zh-CN.md) · [Theory](THEORY.md) · [Source and measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/tare-1)

[![Pickup and pull residuals with a recorded transfer](../docs/tare.png)](https://artificialzeng.github.io/KineTape/results/tare.html?lang=en)

Two unfamiliar robots begin with the same body and motor readings. At an unannounced instant, one acquires a rigid load while moving. The other feels an equal downward pull at the same body-fixed point. **Every static posture yields identical holding effort in these two worlds.** A robot limited to static queries cannot distinguish them. During motion, the load also changes inertia.

The robot must recognize a real pickup, reconstruct its body, and deliver the object. The target depends on the center velocity at the hidden instant. It adds a prescribed 22–40 mm rise to 85 ms worth of incoming displacement and tilts forward by 0.65 radians per m/s of horizontal speed. This specifies a pose. The robot has seconds to measure and move. The pull twin should never initiate delivery.

## Strongest result

On **60 fresh pairs with hidden drive gains and no effort readings**, 48/60 passed both halves of the task. The controller observed its own position commands plus motor positions and velocities. It inferred relative actuator stiffness, spatial motion, and when to stop. Its median worst hold error over 51 commitments was 0.047 mm and 0.132°. Three commitments missed tolerance. Nine were declined.

In matched forced continuations, calibrating the gains delivered 50/60 compared with 2/60 when assuming equal gains. Of the discordant pairs, 48 favored calibration and none favored the equal-gain fit. The two-sided exact sign test gives $p=7.11\times10^{-15}$. The comparator produced 38 commands. Missing commands count as failures. This ablation uses the self-calibrating policy's data, stopping time and physical snapshot. It is an internal comparison against a deliberately simplified estimator. Both studies are author-run simulations with exploratory, unadjusted tests.

### How the force scale disappears

For an implicit diagonal position servo with constant unknown stiffness and damping, fit the coefficient $A$ of motor acceleration in reference minus next measured position. Reciprocity of the true motor inertia gives $k_i A_{ij}=k_j A_{ji}$. Each edge constrains a stiffness ratio. The estimator solves for log ratios over the coupling graph and chooses a numerical normalization. This puts the two motor equations on a common relative scale. It uses the static tracking offset as an additional gravity constraint because the servo itself has stable calibration.

A common factor on the physical masses, inertias, damping and drive gains leaves the entire position and velocity history unchanged. A unit test constructs two bodies related by a factor of two. The relative motion in meters and radians survives. Kilograms require one anchor stiffness on the active component. No anchor was given to the controller. The reported mass and inertia ratios use a single anchor **in scoring only**.

## Two frozen experiments

| Metric | Tared effort | Encoders alone |
|---|---:|---:|
| Paired bodies | 100 | 60 |
| Correct pickup sample after backdating | 100 | 60 |
| Alarm latency in ms, minimum / median / maximum | 13 / 34 / 82 | 13 / 39.5 / 65 |
| False pull alarms or commitments | 0 | 0 |
| First-sweep deliveries / first commitments | 62 / 63 | 23 / 25 |
| All deliveries / all commitments | 74 / 77 | 48 / 51 |
| Complete pair successes | 74 | 48 |
| Returned models / exact carrier sets | 97 / 97 | 60 / 60 |
| Exact whole parent array | 72 | 42 |
| Correct active drive types on correct sets | 772 / 782 | 475 / 480 |
| Passed all 12 unseen poses | 51 | 36 |
| Both complete delivery and all forecasts | 44 | 33 |

The populations and controllers differ. A comparison across columns cannot establish a benefit from removing an effort sensor. In respectively 89 and 56 cases the target shift and tilt both exceeded the task tolerances even before considering vertical motion. Of those, 65 and 44 passed the pair. The three accepted misses per study are listed in the reports and accessible in the viewer.

### First study · changes of sensor zero

[Protocol](PROTOCOL.md) · [Public freeze](https://github.com/ArtificialZeng/KineTape/commit/f5dd81a4d5ca0010986ed7aaee718c250d0f9a0b) · [Table](scores.json) · [Summary](report.json)

The estimator sees noisy position, velocity and effort, with a fixed offset. Both worlds subtract the static weight at the switch and add another unknown offset. We discard static intercepts when reconstructing the load. Changes in motor inertia reveal the energy geometry. A rank-three gravity stiffness condition then reveals the vertical and mass. Given estimated angular vectors $w_i$ and mass-scaled translations $u_j$, the upper triangular stiffness change divided by gravity has rows $(w_i\times u_j)^\top$ applied to $\sqrt m\,z$. See the [derivation and counterexample](THEORY.md).

Median mass and inertia errors among 97 models were 0.889% and 4.32%. The corresponding median errors across unseen poses were 0.460 mm and 0.214°. At the first decision, comparing matched free and loaded reference windows produced 69 successful forced commands compared with 59 using all available free data. The discordant counts were 15 and 5, $p=0.0414$. The additional targeted movement did **not** clearly improve delivery. On the 37 extensions, targeted and fixed-direction forced commands passed 17 and 18. With the gate they delivered 12 and 11. The primary rule rejected five potentially successful final commands.

**Post-study timing audit.** A constant effort reset affects only one differenced residual. Testing all three possible threshold categories shows that 96 real pickups still trigger by the recorded horizon under every such reset. All 100 pulls remain quiet. No case guarantees the same exact timestamp for every reset. This qualifies the 100/100 timing result. A separate [encoder replay](encoder.json) reproduced all 100 alarm times and exact estimates without reading effort. This motivated the second freeze.

### Second study · only commands, position and velocity

[Protocol](TWO.md) · [Public freeze](https://github.com/ArtificialZeng/KineTape/commit/19c1f768d14231a1720b4403019fc9167854a97e) · [Table](blind.json) · [Summary](two_report.json)

Six to ten load-bearing axes and two to four unrelated drives are shuffled and independently scaled. Stiffness varies independently from 2750 to 6200 and damping from 42 to 77. Neither value is supplied to the controller. The median across machines of the maximum relative active gain-ratio error was 0.0147%. Median mass per stiffness error was 0.0522% and the corresponding inertia error was 4.21%. Across the 720 novel poses, median errors were 0.170 mm and 0.216°. The hold tests use the original simulator coordinates with no alignment. Separate shape scores use one scoring-only orthogonal alignment at home.

## Where the autonomy ends

- The robot knows an initially unloaded interval, rigid-tree and servo families, gravity magnitude, sampling time, port count and task. The simultaneous search waveform, numerical optimizer, thresholds and second-sweep template are programmed. The order, geometry, gains in the second study, commands and stopping point are inferred during the encounter. No offline training or policy dataset is used.
- A pickup is a simulated switch with a co-moving rigid body. Physical grasp discovery, impacts, compliance, backlash, saturation, obstacles and clock jitter are absent. MuJoCo supplies the plant mechanics with an implicit servo update at 1 kHz. Fitting takes no simulated time. The simulator and estimator share a discretization convention.
- The controller watches changes in residuals, then uses one or two 1.77 s loaded sweeps. A 1.5 s continuation includes feedback based on position. Delivery requires every sample of the final 200 ms to stay within 1 mm and 0.5°. The goal imposes no intermediate path constraints. This is a first encounter with dedicated probing. No conclusion about arbitrary unfamiliar bodies or hardware follows.
- Ball containment for a fixed geometry is exact for position. Tilt uses a sufficient bound. The radius inferred from data and the local sensitivity filters are empirical. This is not a safety guarantee.
- The viewer charts use differenced residual norms relative to threshold, clipped below 0.1 for plotting. The example is a selected high-tilt success. Scrubbing shows every fifteenth sample of the actual or counterfactual final continuation, omitting earlier probes. The box is a pose glyph. Declines and equal-gain counterfactuals are labeled. Hold scores use all 200 recorded samples.

## Reproduction

From the repository or the extracted source bundle, use CPython 3.12 and the tested dependencies. The report and viewer commands only require the standard library. Numerical rank choices may vary across platforms.

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_tare.py
python -m tare.report
python -m tare.two_report
python -m tare.view
python -m tare.study /tmp/tared --jobs 6
python -m tare.two /tmp/two --jobs 6
```

Extract [the raw archive](https://github.com/ArtificialZeng/KineTape/releases/download/tare-1/tare-measurements.zip) to obtain `measurements/`. Each file stores one pair with shared prefix saved once. Prefix observations are `load_probe[:event]`. Append `pull_probe` to this prefix for the complete pull record. Reference arrays follow the same convention. Probe arrays use time × sensor × port. The second study has exactly two channels. True switch state, gains, post-decision states and commands are evaluator outputs. The `geometry.linear` and `geometry.completed` compatibility fields store the three-direction gravity rank in this study. The encoder table's `geometry.mass` is in the anchor-calibrated scoring convention. For a log-only reconstruction of the audits, run the following.

```sh
python -m tare.audit measurements /tmp/audit.json
python -m tare.encoder measurements /tmp/encoder.json
python -m tare.two_audit measurements /tmp/two_audit.json
```

## Related work

Prior work includes [proprioceptive morphology discovery](https://pubmed.ncbi.nlm.nih.gov/38091427/), [object identification from encoder discrepancies](https://arxiv.org/abs/2104.09858), [drive gain identification with a known inertial payload](https://skoge.folk.ntnu.no/prost/proceedings/cdc-ecc-2011/data/papers/0663.pdf) and [joint estimation of force-sensor bias and payload parameters](https://arxiv.org/abs/2612.35689). The specific contribution tested here joins an equilibrium-indistinguishable pair, relative gain recovery, inferred motion geometry and a velocity-defined task in a single encounter. No priority claim, head-to-head comparison with those systems, hardware result or independent replication is implied.
