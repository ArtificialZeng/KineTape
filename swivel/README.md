# Which motor turns the load?

[Interactive experiment](https://artificialzeng.github.io/KineTape/results/swivel.html?lang=en) · [中文](../docs/swivel.zh-CN.md) · [Proof](THEORY.md) · [Protocol](protocol.md) · [Scores](scores.json) · [Source and measurement packets](https://github.com/ArtificialZeng/KineTape/releases/tag/swivel-1)

[![Six matching unloaded histories, six different output drives](../docs/swivel.png)](https://artificialzeng.github.io/KineTape/results/swivel.html?lang=en)

**The arm can move forever without learning which rotor will turn the box.** Six concentric drives share a center. An ideal selector determines which surface transmits force to the cargo. Changing only this contact assignment leaves every empty observation unchanged. Once the box arrives, the robot can use the weight it must carry to find the transmission it must control.

In [six simulated worlds](twins.json) all 9,482 motor steps before loading matched exactly. After loading the controller identified ports **1, 6, 0, 4, 11 and 5** respectively. The first two gears had positive signs and the others negative. Each transfer requested the same 32.29° turn relative to the flange. Maximum angular error across these six runs was about 0.59°. Switch worlds in the viewer. This is a separate intervention on one arm, outside the 35-case study.

## What the robot does

1. **Learn a carrier from a reach.** Generate motor waypoints from the task targets, noisy encoders, applied effort and a single XYZ point. No high-frequency torque injection in this study. If a candidate chain leaves an unexplained marker residual, test which unused motor could explain it after projecting away the current model's adjustable parameters. Refit the chain and estimate effective dynamics. The known mechanism family puts the remaining drives together on the flange. The controller has no arm description, number of carrier joints, port labels, clutch selection or signed gains.
2. **Use a load as an angular observation.** Close vision before pickup. Tare, catch and weigh a free eccentric box. Its displacement from the common axis produces a moment. As the flange translates, use the carrier equations to estimate how that displacement turns. Rotor feedback is used locally for tracking. The high-level decoder uses commanded displacements and the cargo angle inferred from the carrier. It has no direct view of the box, yaw sensor, rotor torque input or contact readout.
3. **Generate an informative action.** At 0.72 s a common rotor command constrains the sign and magnitude of the transmission under a scalar model. All ports remain possible. Given the measured gain interval and task angle, compute separate motions whose predicted angular readings do not overlap. Minimize a nominal sum of squared movements to reach those positions and then finish the job. At 1.44 s use the observed angle to identify the port. Return every other drive to its initial position.
4. **Decide whether to measure again.** Compute the command that minimizes the largest terminal error across the remaining gain interval. If its predicted radius exceeds 0.025 rad, use the requested turn itself to take a third reading at 2.64 s and adjust. The carrier continues toward the destination throughout. A unique port can still leave too much uncertainty for delivery.

The [derivation](THEORY.md) gives an empty-history impossibility result, sharp one-reading amplitude requirements under bounded scalar error, an exact conditional motion design using at most $n+1$ projections onto intervals and a minimax stopping criterion. The scalar observation envelope is a design assumption. A centered object, slipping contact or poor carrier model can defeat the observation.

## Frozen 35-body comparison

[Implementation and criteria before evaluation](https://github.com/ArtificialZeng/KineTape/commit/58a2af2ae2eef17c0ba6c0fdf17dbf30e83908fe). Seven modified MuJoCo Menagerie designs, five fresh draws each, 9–13 shuffled motors. The arm must raise the center 30 mm, catch an unknown load, move 60–100 mm horizontally, rotate the load by 0.38–0.62 rad in either direction relative to the flange and park all other rotors. The evaluator uses high friction and an offset of 60–95 mm. No external shove. Every attempt counts.

| Second motion | Correct output / 35 | Full success / 35 | Successful with just two readings | Total readings on loaded runs |
|---|---:|---:|---:|---:|
| Adaptive from first reading | 32 | 30 | 4 | 91 |
| Optimized before first reading | 32 | 30 | 3 | 92 |
| Equal spacing | 31 | 30 | 13 | 82 |

The three methods share the actual approach, pickup and first loaded movement, and the same decoding and correction rules. **Success tied.** Equal spacing needed fewer readings. The adaptive rule economized on motion.

| Across the same 30 successful cases | Adaptive | Fixed optimized | Equal spacing |
|---|---:|---:|---:|
| Sum of squared command increments | 33.04 | 34.99 | 56.84 |
| Integral of squared observed rotor effort | 535.94 | 546.17 | 872.20 |
| Total measured rotor travel, sampled every 10 ms | 100.08 | 101.81 | 128.21 |

Adaptive reduced the squared command cost in **30/30** pairs against each control. The aggregate savings were **5.56%** and **41.87%**. For the measured squared effort integral, savings were **1.87%** and **38.55%**, with only 17/30 individual improvements against fixed. Neither metric is energy. The design proof applies to a conditional nominal objective. It gives no optimality guarantee on any measured total.

On 32 completed adaptive transfers, the median peak turn error was **0.097°**, maximum **2.29°**. Median center error was 0.59 mm. Median relative error of the inferred signed gain was 0.365%. Five stopped after two angle readings and 27 used the third. The task requires exact carrier order, pickup within 2 mm, mass and selected gain within 5%, correct drive and sign. At every tick through 200 ms at the goal it also requires center error ≤3 mm, angular error ≤0.030 rad, rotated offset error ≤4 mm and other rotor errors ≤0.01 port unit.

### Where it breaks

- In **115010** and **115017** the estimated carrier included an extra motor and failed the fit gate. In **115014** level-pose solving failed. No loaded readings were taken on those bodies.
- **115033** and **115034** selected the right drive but missed the gain and angle tolerances. Across active runs **4/91** readings, in three cases, exceeded the assumed 0.016 rad angular envelope. The 115034 model stopped after two readings with predicted radius 0.0132 rad and missed by 0.0400 rad. The stop is conditional and can be wrong.
- The omitted-motor test can repair weak markers. On the archived [Ripple](../ripple/README.md) 114032 reach it added port 0 to the end of the correct path and reduced XYZ RMS from 116 to 48 µm. This retrospective fit does not demonstrate delivery on that earlier task. In the new study the final reach check included at least one support addition on 12 bodies, ten of which returned the correct carrier order. The score field `repaired` records an attempted addition at **any** check, including unsuccessful attempts.

## What remains programmed

The model class is a fixed-base serial chain with concentric terminal yaw drives, one selected contact and an initially level support. Contact selection is implemented by collision eligibility on coincident surfaces with matched mass properties. The mechanism is an abstraction. It has no backlash, actuator latency or engagement transient. The only robot contact modeled is with the free box. The initial pose is conditioned. The controller knows gravity, units, clock, total port count, actuator interface, signed gain magnitude bounds and goal. Servo gains, task phases, time limits, angle error assumptions and query opportunities are specified. There is no training set, real-robot trial or general unknown-mechanism guarantee.

[Continuous robot self-modeling](https://pubmed.ncbi.nlm.nih.gov/17110570/), [interactive perception](https://arxiv.org/abs/1604.03670) and [morphology discovery from proprioception](https://pubmed.ncbi.nlm.nih.gov/38091427/) are prior work. Here we isolate a hidden contact assignment with provably identical unloaded histories and test conditional action design during the same transfer. No priority or head-to-head performance claim.

## Reproduce

Extract the source ZIP, then extract the measurement ZIP into `packets` at the project root. The HTML also works offline. The measurement audit starts at the stored carrier fit, refits its effective dynamics and reconstructs 32 loaded prefixes, 201 distinct angular readings counting the shared prefix once, and 96 continuations. It verifies the high-level commands and decisions, without replaying the full contact simulation. The last four commands fetch pinned models, run the six-world test and regenerate and score the 35 primary records.

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_swivel.py
python -m swivel.score
python -m swivel.view
python -m swivel.audit packets
python -m nameless.models models
python -m swivel.twins models
python -m swivel.bench models fresh
python -m swivel.score fresh
```
