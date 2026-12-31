# Let gravity reveal the drives before turning

[Interactive experiment](https://artificialzeng.github.io/KineTape/results/fulcrum.html?lang=en) · [中文](../docs/fulcrum.zh-CN.md) · [Derivation](THEORY.md) · [Frozen protocol](protocol.md) · [Scores](scores.json) · [Download](https://github.com/ArtificialZeng/KineTape/releases/tag/fulcrum-1)

[![A five-drive turn discovered during pickup](../docs/fulcrum.png)](https://artificialzeng.github.io/KineTape/results/fulcrum.html?lang=en)

**Six shafts, one invisible contact surface. Which motors turn the load together?** In [case 116020](data/116020.json) the controller inferred a 0.965 kg box. During the first 30% of the transfer it inclined the support by about 3°. The change in holding effort revealed two negative and three positive drive gains. Port 7 contributed nothing. At 0.90 s the robot had enough evidence to command all five drives at once. The target was −26.76° and peak hold error was 0.15°.

## What makes the measurement possible

1. During the first reach, observe one noisy XYZ point and noisy motor angles and applied efforts. Fit the carrier path, joint geometry and effective dynamics. Try adding omitted ports and dropping a spurious one. Vision closes before pickup. Estimate mass and horizontal offset from the difference between empty and loaded dynamics.
2. **Move the carrier while holding all candidate shaft references fixed.** Use the offset and goal angle to choose a tilt. An eccentric load generates a gravity moment about the shaft axis. Its change, multiplied by each signed gain, appears in the corresponding motor effort. Taking differences cancels constant offsets. A vector of effort changes reveals many gains in parallel. Each reading uses a 210 ms window and an earlier reference. Shaft servos remain live. The largest measured deviation before the commanded turn was 0.00001645 port units across the aligned trials. Shafts also moved during the unloaded reach.
3. Test which ports contribute. Ask whether any coordinated displacement can meet a 0.024 rad angular budget under a specified error model. If needed, tilt the other way at 54% progress, measure again and either turn or decline. Among sufficient directions, maximize nominal rotation per unit displacement. All actions are generated from the current episode. The time slots and feedback law are programmed.

[Swivel](../swivel/README.md) used a scalar estimate of how far the cargo turned after a probe. Here the controller reads the vector of holding efforts before commanding a loaded turn. This permits multiple working shafts and introduces an observability limit. The task-relevant signed transmission is identifiable in the ideal static model. The internal order of equivalent coaxial shafts remains ambiguous. See [the proof and its assumptions](THEORY.md).

## Results on 35 new simulated bodies

[Code, seeds and scoring before evaluation](https://github.com/ArtificialZeng/KineTape/commit/63ab74759dcafef89416370284d8da240e6f12c2). Seven modified MuJoCo Menagerie designs, five draws each, 9–13 shuffled motor ports. Each paired comparison shares the physical pickup. We keep every refusal and error.

| Policy | Full pass | Physical pass | Passed on first tilt | Second tilts | Total differences |
|---|---:|---:|---:|---:|---:|
| Align tilt with estimated gravity moment, check uncertainty | 34 | 34 | 25 | 10 | 45 |
| Fixed X direction, same uncertainty check | 29 | 29 | 13 | 22 | 57 |
| Aligned, commit on first tilt | 34 | 35 | 34 | 0 | 35 |

All three policies estimated every mass within 5% using the same pickup. The aligned policy passed all **15 multi-drive bodies**, including a five-drive output. Across 34 accepted commands the median worst relative gain error per body was 0.60%, maximum 3.39%. Peak angular error during the final hold had median 0.162° and maximum 0.932°. Median peak center error was 0.059 mm. These conditional metrics exclude the refusal.

**The direction helped. An extra measurement did not improve pass count here.** The fixed-direction policy declined six turns. On five of them the aligned policy passed. Forcing a decision after one aligned tilt delivered every load. The latter shares 25 identical early commitments and forks the other ten cases. A policy that always declines ambiguity can be overly conservative when a worst-case error is rare.

[Case 116032](data/116032.json) exposes two limits. The best model radius after two tilts was 0.024335 rad, just above 0.024. The policy declined. A first-tilt action reached the target with 0.153° angular error, yet both branches inherited the same incorrect carrier order. Ports 8 and 3 were reversed. In a [post-hoc diagnosis](diagnosis.json), refitting the five adjacent swaps on the same approach data gave the correct order the smallest effort RMS, 0.00350 versus 0.09728 originally. This diagnostic used no new motion, was designed after seeing the failure and changes no score.

The assumed bounds allow ±1.8% common moment-scale error and ±0.0008 per differenced effort. All 45 aligned observations admitted the true vector with one common scale. The fixed-direction policy violated this test once in 57 observations, on the first reading of 116033. All accepted radius checks covered both ideal commanded rotation and realized hold error. These observations do not establish statistical calibration or a physical guarantee.

## Scope and reproduction

The controller knows the fixed-base carrier and coaxial shaft family, initially level frame, gravity, units, timing, motor count, actuator and observation interfaces, minimum nonzero gain and goals. Hidden quantities include carrier length, joint axes, order, shaft forest, active contact, signed gains, constant shaft effort offsets and payload. The arm uses torque control from its first tick. The free box is deposited by the evaluator. One ideal preselected friction surface represents engagement. Starting postures are conditioned, and motors lack backlash and latency. No training or real-robot trials. [Full criteria and exclusions](protocol.md).

Extract the source ZIP and unpack the measurement ZIP as `packets` in the project root. The audit starts with the saved carrier fit, refits effective dynamics and reconstructs 35 loaded prefixes, 102 unique tilt decisions and 73 distinct commanded continuations. It checks sampled motor traces against the raw records. Physical ground truth comes from the simulator. The last three commands fetch pinned models, run a fresh experiment and score it. The HTML works offline.

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_fulcrum.py
python -m fulcrum.score
python -m fulcrum.view
python -m fulcrum.audit packets
python -m fulcrum.diagnose packets
python -m nameless.models models
python -m fulcrum.bench models fresh
python -m fulcrum.score fresh
```
