# Chord · A robot builds a simulator of its own body before a motor loses power

[Interactive replay](https://artificialzeng.github.io/KineTape/results/chord.html?lang=en) · [中文](../docs/chord.zh-CN.md) · [Derivation](THEORY.md) · [320 records](https://github.com/ArtificialZeng/KineTape/releases/tag/chord-1)

**126 of 144 unfamiliar robots turned eight degrees and held within 0.25° on the first attempt after a single motor lost power.** Each robot planned the entire command sequence before the cut. The controller received no feedback from the damaged mechanism. A second test used the same dynamics representation to move an unseen sliding load.

[![A passive hinge and the predicted and actual attitude histories](../docs/chord.png)](https://artificialzeng.github.io/KineTape/results/chord.html?lang=en)

## What it builds

1. Move the intact joint tree freely and on a planar guide. Infer connectivity, signed axes, hinge lines, center motion and normalized angular momentum from paired encoders, attitude and acceleration.
2. Recover the kinetic matrix at new configurations. Build an algebraically equivalent tree with the scalar mass on the base and first moments and spin tensors on the links. The virtual links need not be physically realizable in isolation. Fit separate drive gains, damping, rotor inertia and effective lag from the free stroke.
3. Set drive torque to zero at the specified port, leaving a passive hinge and rotor. Use the [standalone C++ engine](engine.cpp) to try possible command sequences. Send one sequence to the hidden MuJoCo mechanism.

The estimator never reads individual link masses or actuator settings. Its data determine combinations per unit empty mass. The [energy identity and its assumptions](THEORY.md) explain why these can suffice. No training set, torque sensor, camera, physical post-failure trial or backpropagation through MuJoCo is used.

## First attempt after a known power loss

[Protocol frozen at 2309d11](https://github.com/ArtificialZeng/KineTape/blob/2309d11be747cefc40f42d8550d258111693e382/chord/PROTOCOL.md) · [All cases](scores.json) · [Summaries](report.json) · [Policy](outage.py)

For every machine a random 8° target is independent of its body. The port identities are announced after calibration. Every policy sends zero command to the failed ports. The full and linear policies model a free hinge there. The powered control imagines that the zero reference will still be enforced. All tapes are frozen before simulating any power loss on that body. After one second the orientation must stay within 0.25° at every 2 ms sample through 1.2 s. Withholding, invalid models and unreachable targets all count as misses.

| Hidden machine | Full model | Powered assumption | One linear step |
|---|---:|---:|---:|
| Serial, one cut | 68/72 | 11/72 | 5/72 |
| Tree, one cut | 58/72 | 34/72 | 2/72 |
| **Combined single cut** | **126/144** | **45/144** | **7/144** |
| Seven ports, two cuts | 30/48 | 7/48 | 2/48 |

The single-cut rate is 87.5% (exact 95% interval 81.0–92.4%). Matched full versus powered gave 81 wins and zero losses. Full versus one update gave 119 wins and zero losses. Exact two-sided discordant-pair p values were 8.27 × 10⁻²⁵ and 3.01 × 10⁻³⁶. One update uses less computation. All controls are internal comparisons.

**Can the model predict the same physical action more accurately after the edit?** Among 141 single-cut machines with plans, forecast the full command tape using both models. Changing only the imagined power state reduced peak attitude prediction error on 140 bodies. Its median fell from 0.5905° to 0.0104°. The median peak base translation error was 0.0226 mm. Median worst held target error was 0.0190°. These are three different quantities. The full planner used a median of 81 virtual trajectories per planned case.

- 142/144 produced an inferred tree, all 142 correct. The normalized inertia matrix had 0.467% median relative error across bodies, with 90th percentile 1.248%. Each comparison stacks 20 fresh joint poses and removes the separately estimated rotor contribution from the physical reference.
- Two single-cut machines had no tree estimate and one more failed drive checks. In the double-cut stress group, 11 had no estimate and three more failed drive checks. The replay includes the 175 machines with executed tapes. All 192 are in the results.
- A simulated hold error at most 0.12° would accept 125 single-cut plans. Three accepted plans failed, and four successful plans would have been withheld. Examples 2381024, 2381058 and 2382052 expose false confidence. This diagnostic does not guarantee a safe action.

## Moving a hidden load

[Separate plan frozen at 87e1a5c](https://github.com/ArtificialZeng/KineTape/blob/87e1a5c4ae625b435316ac58bbb3c6741baf6203/chord/DELIVERY.md) · [All deliveries](delivery.json) · [Planner](planner.py)

In 128 further simulations the aim was a 20 mm cargo displacement with a declared stop followed by 200 ms within 1 mm. These machines had no motor outage. We kept the [Orbital](../orbital/README.md) observations, shared probe and multiple hidden changes in three translation directions. The model simulates several candidate motions using estimated local compliance and a transverse sensing movement. Local uses the same pulse rule and stop threshold without virtual rollout refinement. Random is the previous random-direction controller unchanged.

| Policy | Hits | False stops | Median post-probe cargo travel |
|---|---:|---:|---:|
| Virtual trials | **109/128** | 8 | 129.8 mm |
| Local correction | 92/128 | 6 | 188.3 mm |
| Previous random policy | 90/128 | 9 | 160.4 mm |

World versus random gave 27 wins and 8 losses (exact two-sided p = 0.00188). It also scored 19 wins to two losses against local. We cannot infer a reliable fall in false stops. In all 128 paired records the first correction encountered hidden changes and the second had no new ones. Their median endpoint prediction errors were 10.759 and 0.406 mm respectively. The virtual world cannot anticipate a future unseen disturbance.

## What remains unknown

This is a zero-gravity simulation of known mechanical families with an exact attitude channel, noisy acceleration and encoders, a guide operation, synchronized pickup for delivery and announced outage locations for the turn. Identification requires a dedicated intact interval. The robot does not discover an entirely unknown joint type or diagnose a failure from scratch. No physical hardware, contact-rich manipulation, external disturbances after deciding, or independent replication is claimed.

## Reproduction

Use the [recorded Python environment](../requirements-tested.txt) and a C++17 compiler named `c++` or selected by `CXX`. The engine builds in a temporary directory on macOS or Linux. Run from the repository root. The viewer opens offline. Unpack the raw ZIP files into one folder. The first archive contains 2381051 and the third contains 2384000.

```sh
export OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python -m chord.report
python -m chord.replay chord-records/2381051.npz --save first-tape.npy
python -m chord.replay chord-records/2384000.npz --mode world
python -m pytest -q tests/test_chord.py
```

The outage replay computes its plan from the two intact sensor blocks, target and port IDs before opening the saved command for comparison. The controller and engine require no MuJoCo imports. Delivery replay also reads subsequent sensor blocks in order. Numerical optimizer paths can vary by library and platform. To regenerate in a separate checkout use

```sh
python -m chord.study --jobs 6 --out chord-records
python -m chord.load --jobs 6 --out chord-records
python -m chord.view chord-records
```

Sensor arrays hold commands, encoders, scalar-first base quaternions and 3D acceleration. Outage `*_forecast` and `*_actual` hold port angles, rotation vector from release, and base displacement in metres. Delivery `*_truth` arrays include the hidden hold, `world_prediction` stores predictions before each correction, and `*_tape` stores the corresponding sensors and commands after the probe. Score files preserve missing cases and intervention details. The report's three-element metric arrays give median, 90th percentile and maximum.
