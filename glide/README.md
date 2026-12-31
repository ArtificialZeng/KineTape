# Finish the first reach with feedback switched off

[Interactive records](https://artificialzeng.github.io/KineTape/results/glide.html?lang=en) · [中文](../docs/glide.zh-CN.md) · [Ten-query proof and lower bound](THEORY.md) · [Frozen protocol](protocol.md)

[![Actual task point path and effort record](../docs/glide.png)](https://artificialzeng.github.io/KineTape/results/glide.html?lang=en)

A target is one point in an unordered home cloud and a destination in world coordinates. A single controller receives no XML, motor-to-link map, segment labels, calibrated joint gains, inertial values or demonstrations. It starts moving, matches partially visible points, infers the joint tree, estimates a dynamics function and decides whether to release a **fixed 1,900-step program** while still in motion. From then on every effort is fixed, even during the final approach. There is no reset or assistance placing it at the destination.

The first excursion uses generic multisine position feedback. Once a tree and feasible endpoint are available, the controller either commits or biases the probing motion toward that endpoint while continuing to identify the dynamics. The last 750 ms of motion and 200 ms of holding use no active feedback. A detached scorer checks the nominal effort on every step of the proposed maneuver against MuJoCo inverse dynamics. Actual motion is separately scored by measuring the target point at arrival and every subsequent tick. No source XML is needed to replay a prediction.

## Two different results

1. **A sharp query bound for a model class.** With known geometry, ten generic simultaneous state and torque observations determine the entire inverse dynamics of any finite fixed-base hinge/slide tree in the [specified class](THEORY.md), in exact arithmetic. A six-hinge rational example has 55 independent directions, exceeding nine times six. Every query contains all n motor readings as well as q, velocity and acceleration. This is a derivation for review. In a separate numerical query experiment, two of those ten states plus a home cloud also identify the geometry. The worst error over twenty new states for each of eight external models was below 10⁻⁹. On the 24-joint generated chain it reached 0.001089. Long-chain elimination can be ill-conditioned.
2. **A continuous first attempt in simulation.** The noisy controller uses extra samples and an overdetermined fit. Main cases used 40, 87 or 135 simultaneous motor readings. No noiseless ten-sample performance is implied for this controller.

| Frozen cohort | Full passes | Refusals | Median peak hold error among launches | Worst peak |
|---|---:|---:|---:|---:|
| Noisy points and effort, exact encoders | 48/48 | 0 | 0.0879 mm | 1.7921 mm |
| Additional velocity jitter in identification | 6/16 | 10 | 0.0777 mm | 0.5038 mm |

All launches recovered every correspondence in the accepted views and the directed motor tree. In the main cohort 45 used three clouds. Two committed at 320 ms, 41 at 700 ms and five at 1,080 ms. Median remaining distance was 83.4 mm and the largest was 447.4 mm. Of 44 redirected movements, 37 ended nearer the target than when redirection began. This is descriptive and does not establish a causal advantage over another policy.

All 48 main fits were rank deficient in the redundant coordinates. The per-trial median RMS nominal effort error was 0.000455, versus 7.167 for a coupled affine ridge regression and 14.349 for separate six-term motor fits on identical observations and nominal paths. These are simple effort diagnostics. The decoupled fit can extrapolate catastrophically. Neither is a competing full control pipeline. The worst absolute error of our solver was 0.03568 against a predeclared 0.055 limit.

**Sufficiency remains imperfect.** Of 44 first rejections with an available force prediction, only three exceeded the nominal force tolerance. We did not roll out rejected actions. Six committed paths exceeded the calculated meter-only width despite meeting the task limit. The width does not cover geometry error. The stop decision is a heuristic under noise. Velocity differencing amplifies tiny measurement errors, as the separate stress cohort illustrates.

## Assumptions and risks

The eight [pinned external models](../nameless/sources.json) come from [Google DeepMind MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/75baad4273c9baa79bbafd158a96098831a96b3a). See each upstream folder for authors and license. These are modified dynamics models, six trials per model in the main set. Fixed bases, one axis per link, no contact or native servo, no dry friction, synthetic markers and gravity fixed downward. The apparatus adds rotor inertia, passive damping and springs. Port order, signs and scales are hidden. XYZ noise is bounded by 5 µm and effort noise by 0.00020. Six virtual points are present per link under the [cyclic visibility model](../nameless/THEORY.md). The optional joint cover and nonlinear pose check can still misassign or reject points.

The simulator pauses while the policy computes. There is no actuator lag, backlash, camera calibration error or command bandwidth model. Servo coordinates and velocities at handover are exact even in the velocity stress test. Peak simulated commands reached the 350-unit limit. Do not run these commands on hardware. No hardware trial, independent replication or real-time claim is made.

## Reproduce

From the root with [tested dependencies](../requirements-tested.txt), no XML needed for the first four commands.

```sh
python -m glide.witness
python -m pytest -q tests/test_glide.py
python -m glide.page
python - <<'PY'
import json
from glide.drive import replay
rows = map(json.loads, open("glide/data/flight.jsonl"))
r = next(x for x in rows if x["seed"] == 91021)
body, q, program, monitor = replay({k:r[k] for k in ("packet","rho","goal")})
print(body.labels, program.shape, monitor)
PY
python -m nameless.models scratch/external
python -m glide.batch scratch/external scratch/flight
python -m glide.ten scratch/external scratch/flight
```

[Summary](data/summary.json) · [64 records, inputs and failures](data/flight.jsonl) · [Ten-query records](data/ten.jsonl) · [Exact witness](witness.py) · [Controller](drive.py) · [Dynamics](dynamics.py) · [Live state](arena.py) · [Scorer](audit.py)

The JSON summary lists minimum, median and maximum for each continuous metric among launches. Replay returns the initial sparse screening values. The accepted decision record includes the dense path check.
