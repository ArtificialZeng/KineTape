# Learning the arm during a reach

[Interactive replay and path calculator](https://artificialzeng.github.io/KineTape/results/reach.html?lang=en) · [中文](../docs/reach.zh-CN.md) · [Derivation](THEORY.md) · [Protocol](protocol.md) · [Scores](scores.json) · [Packets](https://github.com/ArtificialZeng/KineTape/releases/tag/reach-1)

[![A tray center tracked during a first reach](../docs/reach.png)](https://artificialzeng.github.io/KineTape/results/reach.html?lang=en)

**Can the joints move enough to reveal the arm while the tray stays near pickup?** In 28 simulated first encounters the new controller recovered all 28 motor orders. It used less tray travel than continuous fixed exploration in every scene. Its stopping decisions still cost four successes.

Here one measured XYZ point on a tray is the only external visual signal. The arm also has joint position and applied effort readbacks. Once sensing ends, it must level the tray at the pickup location, take on a free box, estimate mass and location, and deliver it through a hidden lateral impulse. It receives no robot file, demonstrations, fitted network, motor order, velocity channel or direct cargo readings. The known class is a fixed-base, independently driven serial hinge chain.

## What changed

[The preceding study](../fingertip/README.md) began with 2.2 seconds of a prescribed multisine. Here the pickup enters the **first waypoint** and the movement is replanned after every four views, 80 ms apart. Changing the pickup to its reflection changed the first waypoint in all 28 cases. This test measures command dependence. It cannot guarantee first-step progress when even the drive signs are unknown.

1. Use previous positions and the single point to fit a local quadratic map. A reproducible sample of the unknown response breaks port symmetry. Generate a bank of waypoint alternatives around the estimated movement toward pickup. Most variation is in directions predicted to move the point little.
2. Trade pickup error against the information that a new position would add to the regression. When a chain estimate is available, allow a component along the subsequent transfer and score how much the observation would reduce linearized uncertainty at the pickup and destination. This uses virtual tray offsets in prediction only.
3. Check the inferred order, angle gains, point fit, agreement with joint efforts and task sensitivity. Investigate alternative single-port insertions on large residuals. Stop on the first accepted fit or decline at the budget cap. The gate is empirical.

The controller still has a sensing interval, a specified objective, prescribed servo and interpolation rules, fixed proposal distributions, a nominal reach after estimation and a predefined final correction opportunity. This is a first-execution system identification experiment. The agent is not discovering its sensor semantics from scratch. Many centimeters of tray movement can accompany a short pickup displacement. No claim of minimum travel for the complete arm is made.

## Frozen experiment

[The policy and protocol](https://github.com/ArtificialZeng/KineTape/commit/8ea3846) preceded evaluation. Seven modified MuJoCo arms, two vertical and two oblique pickups per arm. Same scenes, noise laws, time horizon and downstream controller per comparison. Exact order, pickup within 2 mm, relative mass error within 5% and delivery within 5 mm throughout a 200 ms hold are all required. Direct can decline. The other two controls are given its sensing time and launch with the best available estimate. Diagnostic forced launches evaluate the cost of declining.

| Metric | Direct | Fixed multisine | Greedy pickup |
|---|---:|---:|---:|
| Primary success | 20/28 | 24/28 | 0/28 |
| Vertical / oblique successes | 11/14 · 9/14 | 12/14 · 12/14 | 0/14 · 0/14 |
| Success with launch forced when possible | 24/28 | 24/28 | 0/28 |
| Exact motor order | 28/28 | 28/28 | 2/28 |
| Pickup within 2 mm | 28/28 | 28/28 | 17/28 |
| Mass within 5% | 28/28 | 28/28 | 9/28 |
| Tray travel | 0.834 m | 4.221 m | 0.187 m |
| Median distance to pickup | 12.0 mm | 70.5 mm | 3.5 mm |
| Positive work proxy | 140.8 J | 917.4 J | 15.9 J |
| Total absolute port travel | 13.23 | 27.45 | 1.80 |

The final four rows are medians across scenes, covering the **sensing interval only**. Travel sums distances between consecutive 50 Hz plant samples. Work sums positive measured effort times port displacement per channel at 2 kHz. It is a mechanical proxy subject to measurement and discretization error. It does not measure power drawn from a battery. Median paired Direct / Wave ratios are 0.186 for tray travel and 0.153 for positive work. The controls use different amplitudes and frequency content.

The median fraction of views closer to pickup than the start was 95.5% for Direct, 14.2% for Wave and 96.7% for Greedy. Greedy removed the information rewards and usually stayed closest to the goal. It rarely identified the chain and never completed the task. Direct's diagnostic mass MAE was 1.16 g, compared with 2.22 g for Wave. The 5% criterion passed for both throughout. All results are from a single simulator with modified arms.

### What went wrong?

Direct accepted 16 times at 2.56 s and seven times at 3.36 s. Five remained unresolved at 4.16 s. Four refusals would have succeeded. Three accepted deliveries missed. Both Direct and Wave failed the same four forced launches, 111009, 111011, 111016 and 111031. In 111011 the Direct miss was 17.76 mm despite a correct motor order. In 111017 it declined a model that would have delivered within 0.33 mm. Applying the final gate retrospectively to Wave would pass only four scenes. The size of a model residual alone is an unreliable measure of operational readiness.

No further observations from the simulated cargo enter the decision. The fixed 1.51 s correction uses a short window of joint measurements. A shared downstream limitation is plausible. This study does not isolate its cause.

## Extra intervention after seeing the results

[The additional design](https://github.com/ArtificialZeng/KineTape/commit/54aabef) froze one cyclic reassignment of Direct's recorded commands per scene. All planned per-channel waveforms, aggregate command travel and timings are preserved. Playback removes high-level feedback and changes the command-to-plant mapping. This is a diagnostic control and needs the original trajectory.

Direct's tip traveled less in 28/28 cases. Its median paired travel ratio was **0.387**, while the corresponding ratio for actual port travel was **0.978**. The [rewired control](rewired.json) recovered 26 orders and passed 18 forced launches. Direct passed 24 forced launches. The near equality of joint travel and large difference in tray travel indicate that coordination matters. They do not identify which individual term in the controller supplies the advantage.

## A separate worst-case result

In a reduced horizontal transfer problem with known local movements, unknown yaw and gain, bounded errors and an arbitrary additive drift in a known complex linear space, we derive an exact minimax miss. It depends on the distance of the measured motion from the drift space. With a constant offset, at most three supporting measurements suffice for a fixed design. A bias plus a linear drift can require five. We give a sharp family for polynomial drift and a standard-library [rational certificate](certificate.py).

For a vertical pickup with known unit scale, unknown yaw and a 30 mm lift, take an 80 mm horizontal delivery, 0.5 mm bounded sensor error and a 5 mm target tolerance. The least total travel in that ideal geometric model is 34 mm without offset and about 43.86 mm with a constant offset. [Change the inputs](https://artificialzeng.github.io/KineTape/results/reach.html?lang=en#math) or [read the assumptions and proof](THEORY.md). The exact local motion assumption is stronger than the information available to the arm. These bounds do not certify its stopping rule.

## Reproduce

Python 3.12, NumPy, SciPy, pytest and MuJoCo versions are listed in [requirements-tested.txt](../requirements-tested.txt). The self-contained HTML works offline. Commands from the repository root or the unzipped source bundle follow.

```sh
python -m reach.certificate
python -m pytest -q tests/test_reach.py
python -m reach.score
python -m reach.audit
python -m reach.view
# After extracting the packet zip to /tmp/reach-measurements
python -m reach.audit /tmp/reach-measurements
# Optional simulation using pinned external XML sources
python -m nameless.models /tmp/arm-models
python -m reach.bench /tmp/arm-models /tmp/reach-fresh
python -m reach.shuffle /tmp/arm-models /tmp/reach-fresh
```

[Primary rows](data) and [extra rows](rewired) retain all outcomes, including invalid plans and missed deliveries. The audit checks motion and command summaries against 112 saved packets. It does not regenerate the physics. New simulator outputs go to the specified directory. The reporting tools default to the archived JSON records. Numeric fits and contact results can vary across machines.
