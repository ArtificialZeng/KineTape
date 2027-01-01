# Order · How much of an unfamiliar robot must be known to deliver?

[Interactive records](https://artificialzeng.github.io/KineTape/results/order.html?lang=en) · [中文](../docs/order.zh-CN.md) · [Controller](agent.py) · [Order proof](THEORY.md) · [Reach calculation](REACH.md) · [Downloads](https://github.com/ArtificialZeng/KineTape/releases/tag/order-1)

[![Three compatible orders and two motor commands for the same pickup](../docs/order.png)](https://artificialzeng.github.io/KineTape/results/order.html?lang=en#480614)

An object attaches to a moving robot. The controller sees its commands, motor positions and velocities. It has no camera, torque readings, link diagram, gain calibration, simulator state, reset or training examples. It infers which drives carry the object, how they are ordered and which motions could work. A separate pull applies the same static gravity field at every posture without adding inertia. The controller must stay quiet on that twin.

The two prospective studies used different tasks. **27 of 30** pairs passed in the primary study. On longer six-axis requests, the controller skipped **13 of 17** extra measurements while retaining **18 of 36** deliveries. Refusals count as failures. No claim of general body discovery follows from these simulations.

## What is specified

`order.agent.perform(ports, height, read)` runs the follow-up policy. The callback consumes a T × ports array of position references and returns a T × 2 × ports array of noisy position and velocity at 1 kHz. It never receives a seed or ground truth. A status of `sent` means a command was issued. Physical success is evaluated separately. [Replay checks](replay.py) compare it to saved commands for a pull, a direct transfer, an excluded goal, a weak fit and both outcomes after an extra movement.

The controller assumes fixed-base screw trees, independent implicit diagonal servos with unknown constant gains, known sample timing and gravity magnitude, an unloaded start and one rigid pickup. The goal is defined relative to pickup. Translate by the requested height along vertical plus 85 ms of the incoming velocity. Rotate by the vector $0.65\,\hat z\times v$. There is no arbitrary world-coordinate target or obstacle avoidance. The initial motion, excitation windows, model family, thresholds and stop options are programmed. Computation consumes no simulation time.

The event is detected from motion. An unloaded window and a 1770 ms loaded window allow relative gain calibration and two sets of local motor coefficients. A 90 ms transition precedes the loaded window. The learned motion model supplies a destination and empirical uncertainty gate. One optional 720 ms movement combines reaching and further measurement. All last 200 samples of a 1500 ms transfer must be within 1 mm and 0.5°. [Servo assumptions](../tare/TWO.md) · [Geometry and extra measurement](../keel/THEORY.md)

## 1 · Discover the carrier path

A payload adds positive diagonal inertia to every drive that carries it. On the remaining chain, the true next drive cannot change inertia coefficients internal to the suffix. Repeatedly remove the drive whose worst such derivative is smallest. This minimizes the largest violation. We can also compute the smallest violation required to reverse **each** pair. Two slides may be geometrically interchangeable. Under a nonzero gravity projection, divide a slide's unloaded holding effort by the increment to measure its downstream mass in payload units. This can sort successive slides. [Derivation and a pair of permanently indistinguishable robots](THEORY.md)

[Primary freeze](https://github.com/ArtificialZeng/KineTape/commit/48b5c89ca340958b92859a8f583424ccf018695a) · [Paired runner](https://github.com/ArtificialZeng/KineTape/commit/231d2d59a9dbfc5e27e08b0962021ffbd606e8fe) · [Protocol](PROTOCOL.md) · [Scores](scores.json) · [Extra controls](controls.json)

| How the carrying path is ordered | Old 20, exploratory exact order | New 30, exact order | New 30, committed delivery |
|---|---:|---:|---:|
| Previous full-tree solver | 10 | 15 | 16 |
| Change its edge threshold from 0.00001 to 0.0001 | 19 | 27 | 26 |
| Previous squared-loss solver on the carrier set only | 19 | 27 | 26 |
| Minimize the worst violation on that set | 19 | 30 | 27 |
| Also use the slide weight rule | 20 | 30 | 27 |

The old 20 informed development. The new 30 balance 6–10 carrying drives plus 2–4 other drives. The old and new policies share the same simulated state, readings, measurement noise and acceptance rules. The intermediate methods' delivery counts are retrospective. Only three additional simulations of the final stage were necessary. Identical commands reuse existing results. All 30 pickup times and carrier sets were exact with zero pull alarms. The minimax optimum was unique on 25 machines. No slide reordering was needed on this new sample. Of 43 carrying slides, 41 were recognized with no false positives. Among those 41 the median relative error in inferred subtree-to-payload mass ratio was 0.0214%, worst 1.61%. Absolute force scale remains unobserved.

The new policy gained 11 deliveries and lost none against the original, two-sided paired sign test $p=0.00098$. Against either stronger control it gained just one, $p=1$. Exact order versus the threshold-only control gave three gains and no losses, $p=0.25$. These exploratory tests are unadjusted. Most improvement is already available from a threshold change. [Aggregate](report.json) · [Control counts](summary.json)

There were 25 immediate commitments and four extra movements. Two extra movements ended in deliveries. No accepted action missed. In 480610 and 480630 even the local solver with exact geometry hit a command limit and missed. In 480615 the sixth eigenvalue was too small to form a model, although the exact-geometry solver found a passing endpoint. [Diagnostics](limits.json)

## 2 · Plan through ambiguity

[Secondary protocol](ROBUST.md) · [All alternative decisions](robust.json) · [Pairwise sensitivity](audit.json)

For fixed port twists and one command, all orders admitted by the suffix test give the **same full endpoint pose exactly when every reversible pair of finite transforms commutes**. One way to achieve this is to set at least one endpoint travel in every ambiguous pair to zero. The pickup-dependent target can still differ and must be checked separately.

This stress test on the same 30 recordings deliberately admits an alternative order, holding estimated geometry fixed. It uses a separate acceptance rule. Twenty-one first destinations worked for all retained hypotheses and passed physically. Two more passed after replanning, six declined and one had no fit. No more than six orders survived per fitted case. Both replanned cases also passed the primary policy on the actual body. The comparison addresses model ambiguity.

[480614](https://artificialzeng.github.io/KineTape/results/order.html?lang=en#480614) retained three alternatives. Setting ports 12 and 6 to zero at the destination reduced the worst predicted position error from 1.849 to 0.018 mm. The physical hold reached 0.167 mm and 0.357°. [480621](https://artificialzeng.github.io/KineTape/results/order.html?lang=en#480621) used one zeroed port. Its alternative reached 0.286 mm and 0.127°. These are simulated holds. The alternative bodies were algebraic hypotheses.

## 3 · Decide whether to measure again

[Follow-up freeze](https://github.com/ArtificialZeng/KineTape/commit/a831f8a320b427c80d30abce971a0978df9807ad) · [Protocol](BOUNDARY.md) · [Results](boundary.json) · [Post hoc shortcuts](shortcut.json)

The controller uses its first geometry estimate to ask whether any destination within ±0.5 motor units could satisfy the tolerances. It can exclude the box, leave the answer open and move again, deliver immediately, or report insufficient information. Exclusion is conditional on the fit and floating-point arithmetic. [Numerical method](REACH.md)

In 36 fresh six-axis pairs requesting 32–80 mm of lift, all orders and event times were recovered, with zero pull alarms. Fifteen delivered directly. Thirteen were excluded and four had weak fits. Of the four extra measurements, three led to delivery and one to refusal. No wrong commitments. Running every skipped visit in scoring forks yielded zero additional successes. All 13 exclusions agreed with the same search using true geometry. The saved simulated motion was 9.36 s across the cohort. Computation cost is excluded.

Two retrospective shortcuts show the limits of this evidence. Refusing every initially unresolved task with a saturated command would have left two visits and lost the delivery on 520306. Refusing when the nominal fitted first endpoint alone missed tolerance would have left three visits and retained all 18 deliveries. Forcing immediate transfer on the four retained visits passed two. On 520305 the extra movement changed actual angular error from 0.760° to 0.243°. The global search supplies a model-based reason for stopping. Its practical superiority over simple local tests remains unproven.

A missing optional eigenvalue in the follow-up scorer interrupted aggregation. [The repair](https://github.com/ArtificialZeng/KineTape/commit/f4ef664c853319f5f2f4b93efa254b5ff82dd13b) finished seeds 520301, 520308 and 520312 from saved arrays, checking command identity. The controller and thresholds did not change.

## Reproduction

Use the [tested environment](../requirements-tested.txt) and run from the repository root. Both JSON summaries and the page can be rebuilt without physics.

```sh
python -m order.report
python -m order.summary
python -m order.view
python -m pytest -q tests/test_order.py
```

The [release](https://github.com/ArtificialZeng/KineTape/releases/tag/order-1) includes the offline page and two measurement archives. Each file is a NumPy archive, readable with `allow_pickle=False`. The first ZIP has `run/` for all 30 prefixes and policy branches, `controls/` for three additional order forks and `stress/` for two replans. The second contains `boundary/` for 36 new pairs and `shortcut/` for four immediate controls. `a,u` are pre-alarm observations and commands, `b,v` the loaded window and references, `pull,pull_ref` the twin. Fields for states, switch coordinates and velocities are evaluator-only. The 20 exploratory cases use the [earlier Keel recordings](https://github.com/ArtificialZeng/KineTape/releases/tag/keel-1).

For new simulations use empty directories. With the archives unpacked into `/tmp/order`, skip the study and boundary commands and choose new output directories for any additional forks. Existing per-seed records may be reused only with identical code and inputs.

```sh
python -m order.study /tmp/order/run --jobs 4
python -m order.fork /tmp/order/run /tmp/order/stress
python -m order.diagnose /tmp/order/run /tmp/order/controls
python -m order.limits /tmp/order/run --oracle
python -m order.traces /tmp/order/run /tmp/order/stress /tmp/order/traces
python -m order.boundary /tmp/order/boundary --jobs 4
python -m order.replay /tmp/order/boundary
python -m order.shortcut /tmp/order/boundary /tmp/order/shortcut
python -m order.archive /path/to/keel-measurements.zip
```

The simulation drivers write per-seed JSON and NumPy files. Aggregators use the published JSON in this package. The archival order check and short-cut comparison print JSON. The computational tests cover the combinatorics and physical identities and do not establish external replication.
