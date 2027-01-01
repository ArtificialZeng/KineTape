# Unfold · When can a robot trust its body model?

[Replay the decisions](https://artificialzeng.github.io/KineTape/results/unfold.html?lang=en) · [中文](../docs/unfold.zh-CN.md) · [Controller](contest.py) · [Derivation](THEORY.md) · [Source and measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/unfold-1)

[![One additional measurement changed the decision on 901662](../docs/unfold.png)](https://artificialzeng.github.io/KineTape/results/unfold.html?lang=en#901662)

A robot takes on a rigid load during its first movement. Six drives carry it. At some configurations they can produce just five independent velocities. The robot must discover the carrying chain, infer a model and deliver to a requested pose. In the follow-up, **33/36** machines with a singular reference and **34/36** unmodified machines passed. The robot stopped to measure in motion nine times. One commitment missed. These are paired simulations from two known generators.

**The clearest gain comes from fitting multiple explanations of the same motor data.** The hardest open question is whether another movement teaches the robot anything it needs to change the action. A simple retrospective decision threshold matched the active policy on all 72 cases.

## What the robot receives

`unfold.contest.perform(ports, read, delta, turn)` receives a port count, a callback, a requested translation in meters and a rotation matrix. It emits motor references and reads noisy positions and velocities at 1 kHz. No effort sensor, joint order, axis labels, servo gains, cargo parameters, pose sensor, simulator queries, resets, seed or training examples enter the controller. It uses a prescribed empty sweep, detects a pickup, bridges for 90 ms and measures while loaded for 1770 ms. Computation pauses the simulation. A second world applies the same static pull without payload inertia. An alarm there fails the pair.

The body family is known. These are fixed-base trees of one-parameter rigid screws, 6 carrying drives and 2–4 other ports, with unknown signs, scales, directions, offsets, inertias and diagonal servo gains. The servo law, gravity magnitude, timing, excitation waveforms, thresholds and family of planning choices are programmed. The command is specified in a frame defined by vertical and two horizontal approach chords 19 ms apart. The earlier chord fixes the transverse sign. A vertical or straight approach can leave this convention undefined. We provide the **goal** in this frame. The controller must infer the frame from motion. [Task code](task.py) · [Servo assumptions](../tare/TWO.md) · [Carrying order](../order/THEORY.md)

A hidden displacement sampled uniformly within ±0.15 per port from pickup produces a feasible pose. Only the relative pose is sent. **Every one of the last 200 samples** of a 1500 ms transfer must be within 1 mm and 0.5°. Refusals, missing fits and incorrect commitments fail. The scorer can fork an encounter to compare actions or force a rejected plan. A policy has one history and never receives scores. The task does not address world-coordinate navigation, contacts beyond pickup or arbitrary hardware.

## 1 · The sixth direction

The load changes the motor inertia by $G$ and the holding effort divided by gravity by $h$. At a rank-five reference let $c=G^+h$ and let $V$ span the motor null space with orthonormal columns. In direction $u$, evaluate

$$
w(u)=V^T\big(h'[u]-G'[u]c\big).
$$

If $h^Tc<m$, the sixth largest eigenvalue after a small movement $tu$ grows to leading order as $t^2\|w(u)\|^2/(m-h^Tc)$. One can choose a direction at fixed motor travel and fixed first-order vertical work without knowing the missing mass or spatial Jacobian. The rule is local. In the lift study it is applied to noisy estimates at a nonzero step. [Proof, degeneracies and prior methods](THEORY.md)

**Conditional mass recovery.** At rank five, one additional scalar second derivative of the same load inertia along an opening motion can recover the mass in the common effort unit. An [ideal check](oracle.py) uses separate empty and loaded dynamics at matching postures. It has more information than the controller. Of 60 singular references, 51 gave a signal above $10^{-9}$ and all 51 gave positive curvature estimates. Nine remained unresolved. For centered difference steps 0.01 and 0.0004 the median relative errors were $1.25\times10^{-6}$ and $2.79\times10^{-9}$, with maxima $6.38\times10^{-5}$ and $1.03\times10^{-7}$. [All 60 rows](oracle.json)

## 2 · First 80 encounters

[Code frozen before testing](https://github.com/ArtificialZeng/KineTape/commit/754d4bee02a6253329a6309afb9ab3f59871a536) · [Protocol](PROTOCOL.md) · [All scores](scores.json) · [Paired comparisons](report.json)

The aligned bodies have rank five at zero by construction. The moving pickup can have a different rank. Three of the 20 natural machines also had rank five at zero. The policies identified all 80 pickup samples and carrying orders with zero pull alarms. Both tasks use the same 80 histories up to the branch point.

| Task and policy | Aligned passes / 60 | Natural passes / 20 | Wrong commitments, aligned / natural |
|---|---:|---:|---:|
| Pose supplied, six directions required | 16 | 16 | 1 / 0 |
| Pose supplied, switch by measured rank | 39 | 12 | 1 / 0 |
| Lift then correct, gravity residual | 27 | 14 | 0 / 2 |
| Lift then correct, random | 24 | 12 | 0 / 2 |
| Lift then correct, near-null | 20 | 13 | 0 / 3 |
| Lift then correct, volume gradient | 23 | 13 | 0 / 2 |

**Supplied pose.** The old fit required a sixth eigenvalue of at least 0.000004 after trace normalization. The switch uses a zero column when that value falls below 0.00008. Both share a three-start inverse solver and the same acceptance checks. The aligned group gained 28 and lost five deliveries ($p=0.0000662$). The natural group lost four with no gains ($p=0.125$). Hard truncation can remove real motion. This regression motivated the follow-up.

**Late request.** [The controller](agent.py) must lift 8 ± 3 mm before learning a new relative translation of 3 mm and rotation of 2° around independently sampled directions. All four lifts used reference norm 0.22 and the same waveform. All passed the height test. The final hold must also stay within 0.28 motor units of the anchor. The gate addresses the correction only. On aligned bodies the gravity residual beat random on the mechanical endpoint 37 times, lost 20 and tied three ($p=0.033$). Median smallest inertia eigenvalues were **lower** for the residual, $1.72\times10^{-6}$ versus $1.84\times10^{-6}$. The volume gradient reached $3.12\times10^{-6}$. The complete task gained eight and lost five against random ($p=0.581$). The strong pilot win rate did not carry over. A local identity does not ensure better finite delivery.

## 3 · A choice between models and one more movement

[Follow-up code frozen before testing](https://github.com/ArtificialZeng/KineTape/commit/d2aec725d9a6a67247694699e03d141bf342d72b) · [Follow-up protocol](DUEL.md) · [72 rows](duel.json) · [Aggregate](followup.json)

The controller retains up to three fits. The first two are the earlier five- and six-direction models. A [third fit](soft.py) lets a signed sixth coordinate move through zero while penalizing violations of inertia geometry. It is initialized from the reduced fit. Rank, screw axes, vertical, payload parameters and motor commands are estimated on this encounter. A task score combines predicted error and three times a local sensitivity estimate, divided by the requested tolerances. Physical plausibility is checked separately. Neither check is a safety certificate.

If the best accepted command also satisfies all other accepted models, send it. Agreement can be vacuous when only one model passes. Otherwise move once for 720 ms, choosing from ten waypoints by predicted coupling disagreement and a smaller opening signal. Measure actual motor coupling, refit and penalize unexpected observations. Reject an innovation above four or final risk above one. [Decision logic](contest.py)

| Supplied pose, fresh draws | Aligned passes / 36 | Natural passes / 36 | Wrong commitments, aligned / natural |
|---|---:|---:|---:|
| Require six | 9 | 29 | 1 / 0 |
| Switch by measured rank | 27 | 14 | 0 / 0 |
| Choose between the two | 27 | 29 | 1 / 0 |
| Include the signed fit, send or decline | 32 | 31 | 1 / 0 |
| Include the signed fit, allow one movement | **33** | **34** | **1 / 0** |

All pickup samples were identified, with no pull alarms. Exact carrier orders were 36/36 and 35/36. Each family had two final refusals. The signed fit gained five and two deliveries over the two-model choice ($p=0.0625$ and $0.50$). Allowing an extra movement gained one and three over the three-model choice ($p=1$ and $0.25$). Neither contrast lost a delivery. All tests are exploratory two-sided paired sign tests without multiplicity adjustment. Keep the families separate. The second study was designed after seeing the first.

**An important counterexample to the interpretation.** Four visits on aligned and five on natural machines cost 6.48 simulated seconds. Five visits ended in a pass. Forcing the home command in the scorer showed that all nine original actions would also have passed. Without changing the chosen home command, a post hoc risk limit of 1.25 reproduced every active send or decline. At 2.0 the same shortcut gained another aligned delivery. These thresholds saw the answers. The evidence supports a change in willingness to act. It does not show that remeasurement was necessary. [Audit](audit.json)

## 4 · Does the inferred body predict new configurations?

A retrospective audit reconstructs the selected model from saved sensors, including the last proposal on declines. For each body it samples 12 new motor configurations within ±0.18. It compares relative poses in the estimated and actual approach frames with no additional alignment. The scale anchor for the following ratios is the lowest-numbered carrying motor, known to the evaluator. Kilograms cannot be inferred from these observations alone.

| Diagnostic | Aligned | Natural |
|---|---:|---:|
| All 12 poses within 1 mm and 0.5° | 29/36 | 33/36 |
| All 12 and a successful delivery | 28/36 | 32/36 |
| Individual poses within both tolerances | 394/432 | 419/432 |
| Drive types correct | 214/216 | 215/216 |
| Median relative error of mass / stiffness | 0.099% | 0.111% |
| Median relative error of principal moments / stiffness | 4.35% | 6.61% |
| Worst relative error of principal moments / stiffness | 53.42% | 45.96% |

[901642](https://artificialzeng.github.io/KineTape/results/unfold.html?lang=en#901642) accepted the sole qualifying model at risk 0.610. Its last helical joint was classified as a hinge in the audit. It missed by 0.923° and passed only one of 12 queries. [901641](https://artificialzeng.github.io/KineTape/results/unfold.html?lang=en#901641) reversed two consecutive slides, delivered within 0.029 mm and 0.093° and passed all 12 queries. The discrete type labels are diagnostics of continuous fits. [Model records](models.json) · [Scoring code](inspect_fit.py)

## Reproduction

From the repository root with the [tested environment](../requirements-tested.txt), rebuild summaries and the offline viewer without simulating any trajectories.

```sh
python -m unfold.report
python -m unfold.followup
python -m unfold.audit
python -m unfold.view
python -m pytest -q tests/test_unfold.py
```

[Download](https://github.com/ArtificialZeng/KineTape/releases/tag/unfold-1) and extract the three `measurements-901*.zip` files into the same directory. Each contains `measurements/SEED.npz`. Run `python -m unfold.replay measurements` to check commands on an incorrect commitment, a refusal, a successful visit and a pull. Run `python -m unfold.inspect_fit measurements > models.json` to score new configurations from the archived follow-up. The four `measurements-840*.zip` files contain the earlier encounters.

`a,u` are observed sweeps and their commands. `b,v` hold the loaded window. `pull,pull_ref` are the matched negative control. `visit_obs,visit_ref` record optional movement. `*_states` and `qstar` are evaluator data. `source` in the score points to a shared identical command. The viewer plots center positions from recorded configurations every 20 ms, including the last sample. The visit uses noisy encoder configurations, the transfer uses scorer configurations. Displaying a declined trajectory uses its scoring fork only.

To regenerate both studies use fresh output directories. Each script resumes completed rows. Timing, optimizer choices and results can vary with numerical libraries. The separate ideal calculation uses exact simulator fields.

```sh
python -m unfold.study /tmp/unfold-first --jobs 4
python -m unfold.duel /tmp/unfold-next --jobs 4
python -m unfold.oracle > ideal.json
```
