# Moor · Turning around a stationary load

[中文](../docs/moor.zh-CN.md) · [Replay all 240 bodies](https://artificialzeng.github.io/KineTape/results/moor.html?lang=en) · [Proof](THEORY.md) · [Frozen protocol](https://github.com/ArtificialZeng/KineTape/tree/46a01360a465fad6a8abb9ccaf76c91fc1117a55/moor) · [Raw records](https://github.com/ArtificialZeng/KineTape/releases/tag/moor-1)

**How much of an unfamiliar body must a robot identify before it can act?** Two sliding robots can return the very same position readings under every adaptive probe, despite carrying 14% and 45% of their total mass as cargo. During the first pickup each can still learn how far its load moves in units of its capture radius. A single differential equation then lets it rotate the body while holding the cargo nearly still in world space.

[![Measured turn and world excursion](../docs/moor.png)](https://artificialzeng.github.io/KineTape/results/moor.html?lang=en#2181003-light)

## Task and evidence

The robot starts at rest with no planar support, thruster, steering motor or cargo tracker. It knows the planar slide family, encoder units, port count, command limits, yaw channel and clock. It receives a displacement fraction and a signed turn. It gets neither a graph nor a model of the actuators. A stationary load attaches at the root during motion by an ideal inelastic weld. The time is hidden. There is no learning across machines.

Let $R$ be the distance from the cargo to the combined center of mass at capture. Deliver a displacement of 9–15% of $R$ at the capture heading, then turn 0.19–0.31 radians either way. Both checkpoints require errors within 0.8% of $R$ and 0.006 radians over the last 250 ms. Every 400 Hz sample during the turn must stay within 1% of $R$ of the world target. The evaluator uses integrated base translation and a rigid cargo offset. The controller sees neither. [Protocol](PROTOCOL.md) · [Scores](scores.json) · [Summary](report.json)

| Draws | Go and place | Path model | Smooth blend | Live yaw | No lag lead |
|---|---:|---:|---:|---:|---:|
| 48 pairs | 48 | 47 | 0 | 46 | 35 |
| 48 trees | 44 | 43 | 2 | 43 | 43 |
| 32 pairs, 10× noise | 24 | 23 | 0 | 23 | 21 |
| 32 trees, 10× noise | 4 | 4 | 0 | 4 | 4 |

A pair counts once and both members must pass. All 160 draws stay in the denominators. The 80 pairs have identical event and noise draws. They produced equal length primary histories. Maximum difference over all 400 Hz samples was below $1.30\times10^{-12}$ for commands and $3.30\times10^{-12}$ for noisy observations and true yaw and slide positions. This is numerical evidence for the matched construction. The universal claim follows from the reduced equations in the [proof](THEORY.md).

**Endpoint success is misleading.** In the regular cohort smooth blending passed the final checkpoint in 91/96, exactly as often as the path model. Only 2 blends passed the excursion test and both checkpoints, compared with 90 modeled turns. On accepted regular draws the median maximum deviation was 0.332% of $R$ on pairs and 0.220% on trees with the model, versus 2.752% and 2.537% with blending. Each pair uses the worse excursion.

**Live feedback was competitive.** The model completed one more regular draw than live yaw feedback and tied it on noisy completions. This difference does not establish a success advantage. The model reads yaw once per 7.25 s loop. The live comparator reads it 2,900 times per loop. Over accepted regular turns the counts were 164 versus 516,200 using the first member of each pair and all independent trees. Loop counts can differ. Both methods still use a 400 Hz discovery history and low-level drive control. This comparison concerns feedback at the planning layer during the turn.

**Failures matter.** Every accepted draw located the exact pickup frame and delivered. Four regular trees ran out of planned travel before release. [2181019](https://artificialzeng.github.io/KineTape/results/moor.html?lang=en#2181019-heavy) overshot the guard at 1.31% and [2182010](https://artificialzeng.github.io/KineTape/results/moor.html?lang=en#2182010-tree) missed the yaw goal by 0.179 rad after eight loops. At tenfold noise 20 draws lacked impulse contrast and 16 failed the sensitivity test. One accepted pair exceeded the excursion limit. The model completed 27/64 noisy draws. Just four of the 32 noisy trees were accepted. A refusal is an incomplete task. A pass is no guarantee of future safety.

## What the policy learns

1. A fixed multichannel sweep spans pickup. A change in slope suggests a capture frame. From second six, the policy reevaluates each second up to second 13.
2. Integrate the zero angular momentum equation over both position paths. Project out the shared coefficients, then fit the structured rank-one change. This recovers a complex row $b$ mapping slides to cargo displacement, a loaded yaw law, relative inertia terms and a low-frequency lag estimate. The worst error in any element of $b$ among accepted regular draws was 0.002313 or less, and 0.005023 or less at tenfold noise.
3. Require two agreeing pickup indices, range and local curvature checks, and a sensitivity diagnostic at 17 headings. The diagnostic combines variation between adjacent fits with a linearized residual estimate. It has no calibrated coverage guarantee.
4. Solve the two real delivery equations. Generate internal shape loops to reach the requested yaw. During the hold, integrate the predicted turn along each loop and compensate cargo motion at every point. All four continuations start at the same post-placement state. The blend shares the initial nominal loop and endpoints but substitutes a smooth net angle. The live comparator uses measured yaw and filtered speed. The last comparator omits reference lead.

[Capture signal](../catfall/identify.py) · [Fit](infer.py) · [Policy](policy.py) · [Constrained turn](plan.py) · [Physical evaluator](rig.py)

## Context and limits

Momentum reduction is standard in [free-floating robotics](https://www.frontiersin.org/journals/robotics-and-ai/articles/10.3389/frobt.2018.00041/full). Prior work includes [concurrent identification and control during orbital servicing](https://nereus.mech.ntua.gr/pdf_ps/ICRA20b.pdf) and [recovery of dynamics parameters](https://www.sciencedirect.com/science/article/pii/S0921889022001993). This experiment studies a specific information boundary under uncalibrated position control. Compared with [our earlier inverse](../catfall/AFLOAT.md), it matches actuator transients and impact under arbitrary feedback and tests a continuous, world-referenced maneuver.

This is an author-run planar MuJoCo study. Pickup is imposed, with no grasp search, collision handling or contact uncertainty. The controller does not infer a general skeleton. It assumes zero initial momentum, no external planar wrench and a synchronized event on the sample grid. The hold is checked at finite samples. A metric goal without a scale cue has a different information requirement. See the [20 mm impossibility bound](THEORY.md). There is no hardware validation or claim of priority.

## Reproduction

Run from the repository root or extracted source bundle. See [tested versions](../requirements-tested.txt). The release includes a standalone HTML replay. For numerical replay, extract all five `positions-*.zip` files into the same directory.

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_moor.py
python -m moor.report
python -m moor.replay positions --jobs 4
python -m moor.view
```

The replay repeats the decisions from noisy positions, reconstructs primary commands using recorded endpoint feedback, compares 20 Hz command samples and rescores all continuations from 400 Hz world trajectories. It checks the live yaw endpoints. It does not reconstruct every live command or verify the dynamics independently. Float32 world records are compared at a tolerance of $10^{-6}$ in the scores. To run forward dynamics separately, use a **fresh** output directory in your working copy. Completed seed files are reused on resume.

```sh
python -m moor.study fresh-run --jobs 4
python -m moor.replay fresh-run --scores fresh-run/scores.json --jobs 4
```

Only if building a new viewer, in a disposable copy replace `moor/scores.json` with `fresh-run/scores.json` and rebuild with `python -m moor.view fresh-run`. Different numerical libraries can affect threshold decisions. In each NPZ, `obs` is the noisy 400 Hz discovery record. `survey` shows yaw and the root attachment point at 20 Hz, a virtual point before capture. `delivery` and each continuation contain yaw and world cargo coordinates at 400 Hz. Each turn includes the last 100 placement frames. `feedback` contains live yaw samples during the servo turn. `refs` and `ports` give the primary reference and true yaw and motor positions at 20 Hz. The viewer keeps the peak sample per 100 ms interval.
