# KineTape · Learning the body in motion

[中文说明](README.zh-CN.md) · [Explore 63 studies](https://artificialzeng.github.io/KineTape/?lang=en) · [Latest research data](https://github.com/ArtificialZeng/KineTape/releases/tag/tempo-1) · [Simulator and installation](#engine)

This editorial ranking weighs scientific contribution to first action with an unfamiliar body, testable theory, strength of controls and scope of evidence. Success rates across tasks and sensors are not directly comparable. Results are simulations or mathematical analyses except where offline hardware records are identified.

<details>
<summary>Full ranking and study index</summary>

| Rank | Study | Contribution |
|---:|---|---|
| 01 | [Tempo](#r01) | Use one motor and passive rotors to turn in 3D and return every rotor home |
| 02 | [Blink](#r02) | Determine when enough working motors are known to act after mid-motion failures |
| 03 | [Chorus](#r03) | Plan through hidden faults and bound the error on a balanced rotor model |
| 04 | [Drift](#r04) | Recover from an unannounced fault by moving toward the goal |
| 05 | [Chord](#r05) | Build a simulator from intact motion and plan the first move after power loss |
| 06 | [Orbital](#r06) | Recover a hidden 3D trajectory from recoil and test which motion reveals distance |
| 07 | [Skate](#r07) | Choose a one-direction support and recover hidden load changes in transit |
| 08 | [Pivot](#r08) | Prove a free-flight ambiguity and recover hinge lines with one pivot |
| 09 | [Weave](#r09) | Infer the moving body and choose a grip that reveals the load |
| 10 | [Recoil](#r10) | Read the joint tree and hidden cargo motion from 3D recoil |
| 11 | [Regrasp](#r11) | Use one handoff to infer the body and predict new load locations |
| 12 | [Preload](#r12) | Learn the body and move the target with one early helper |
| 13 | [Ballast](#r13) | Cancel scale uncertainty for two bodies with one command tape |
| 14 | [Overlap](#r14) | Recover scale and hidden mass loss during handover |
| 15 | [Prism](#r15) | Determine how much to measure from the task tolerance |
| 16 | [Wake](#r16) | Choose the missing sensor from the mechanical response to pickup |
| 17 | [Beam](#r17) | Make the delivery motion determine when an onboard switch trips |
| 18 | [Keystone](#r18) | Revise the body model and correct the payload after the switch closes |
| 19 | [Sounding](#r19) | Learning when and how to measure on the first pickup |
| 20 | [Cove](#r20) | Learning the body in transit and bounding what a single range can buy |
| 21 | [Moor](#r21) | Which tasks survive an unobservable change of mass? |
| 22 | [Catfall](#r22) | Identifying a body from positions and steering with idle branches |
| 23 | [Spindle](#r23) | Reconstructing a slide tree from a single torque signal |
| 24 | [Echo](#r24) | Matching motion across pickup to isolate load dynamics |
| 25 | [Crossdrive](#r25) | Calibrating the last drive during simultaneous motion |
| 26 | [Odometer](#r26) | Measuring nonlinear transmissions in motion |
| 27 | [Screw](#r27) | Spatial joint discovery from load reactions |
| 28 | [Warrant](#r28) | When a task requires another observation |
| 29 | [Tare](#r29) | Pickup or pull from motor readings |
| 30 | [Unfold](#r30) | Model recovery at a singular configuration |
| 31 | [Turn](#r31) | Reorientation with incomplete inertia |
| 32 | [Prefix](#r32) | Early mass inference on recorded hardware |
| 33 | [Transfer](#r33) | Learning support mechanics during handoff |
| 34 | [Horizon](#r34) | Identical local predictions and unequal fleet risk |
| 35 | [KineTape](#r35) | Exact multi-robot counterfactuals and dispatch |
| 36 | [Budget](#r36) | Travel limits and the need to measure |
| 37 | [Plumb](#r37) | Recovering spatial motion from motor inertia |
| 38 | [Relay](#r38) | Stable grid identification and damage localization |
| 39 | [Ripple](#r39) | Parallel action from torque-driven discovery |
| 40 | [Glide](#r40) | Committing to open-loop motion in flight |
| 41 | [Ask](#r41) | Adaptive sensor selection |
| 42 | [Tray](#r42) | Tracking slip without vision |
| 43 | [Order](#r43) | Ordering a carrying chain |
| 44 | [Carried](#r44) | Identification under sustained load |
| 45 | [Transport](#r45) | One feasible path for multiple loads |
| 46 | [Keel](#r46) | Estimating angular gain in one turn |
| 47 | [Bitlab](#r47) | Robust decisions from binary observations |
| 48 | [Orbit](#r48) | Goal-dependent stopping |
| 49 | [Lift](#r49) | From point clouds to a first lift |
| 50 | [Stranger](#r50) | Learning a joint tree from permuted markers |
| 51 | [Nameless](#r51) | Reconstruction with three partial views |
| 52 | [Bough](#r52) | Concurrent tasks from inferred branches |
| 53 | [Fulcrum](#r53) | Choosing informative tilts |
| 54 | [Compass](#r54) | Replanning after a slip |
| 55 | [Swivel](#r55) | Revealing hidden transmissions with a pickup |
| 56 | [Wrist](#r56) | Inferring wrist axis order |
| 57 | [Choice](#r57) | Selecting supports after handoff |
| 58 | [Moment](#r58) | Holding forces under changing gravity |
| 59 | [Probe](#r59) | Localizing a speed cap with aggregate sensors |
| 60 | [Snapshot](#r60) | Local braking decisions from a single range |
| 61 | [Arbor](#r61) | Diagnosing coaxial structure from logs |
| 62 | [Fingertip](#r62) | Ordering joints from a single point |
| 63 | [Reach](#r63) | Shortening the first identification path |

</details>

<a id="r01"></a>

## 01 · Tempo · One motor left. Can it still turn in 3D?

**All 48 unfamiliar simulated bodies turned in 3D and returned all six rotors home.** Each used 6–11 attitude readings. With just two rotors, the same 90° turn took 95 s at a 45° shaft angle and 1,562 s at 89°. At 90° it was impossible.

[Replay](https://artificialzeng.github.io/KineTape/results/tempo.html?lang=en) · [Study](tempo/README.md) · [Derivation](tempo/THEORY.md) · [Controller](tempo/solo.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/tempo-1) · [中文](docs/tempo.zh-CN.md)

[![Use one motor and passive rotors to turn in 3D and return every rotor home](docs/tempo.png)](https://artificialzeng.github.io/KineTape/results/tempo.html?lang=en)

<a id="r02"></a>

## 02 · Blink · When is it enough to act?

**47 of 48 unfamiliar simulated bodies passed both outage tests.** Repeating corrections passed both on one body under the same cap of five extra observations. In 60 successful turns several explanations remained, but every one included the chosen motor pair.

[Replay](https://artificialzeng.github.io/KineTape/results/blink.html?lang=en) · [Study](blink/README.md) · [Derivation](blink/THEORY.md) · [Controller](blink/select.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/blink-1) · [中文](docs/blink.zh-CN.md)

[![Determine when enough working motors are known to act after mid-motion failures](docs/blink.png)](https://artificialzeng.github.io/KineTape/results/blink.html?lang=en)

<a id="r03"></a>

## 03 · Chorus · One sequence for 57 motor configurations

One sequence turns a balanced rotor model 37° and resets its rotors with any two or more motors working. **The final error is bounded by 0.130° for fixed gain errors up to ±1%.** In a separate simulation, 76 of 96 unfamiliar bodies passed all seven conditions with one plan per body.

[Replay](https://artificialzeng.github.io/KineTape/results/chorus.html?lang=en) · [Study](chorus/README.md) · [Derivation](chorus/THEORY.md) · [Controller](chorus/words.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/chorus-1) · [中文](docs/chorus.zh-CN.md)

[![Plan through hidden faults and bound the error on a balanced rotor model](docs/chorus.png)](https://artificialzeng.github.io/KineTape/results/chorus.html?lang=en)

<a id="r04"></a>

## 04 · Drift · One move toward the goal reveals a hidden failure

**87 of 96 unfamiliar simulated robots reached all four targets in every one of seven conditions.** No support or fault label. Waiting, optimizing one three-waypoint tape and ignoring the diagnosis each gave zero all-condition passes. Always moving also gave 87.

[Replay](https://artificialzeng.github.io/KineTape/results/drift.html?lang=en) · [Study](drift/README.md) · [Derivation](drift/THEORY.md) · [Controller](drift/control.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/drift-1) · [中文](docs/drift.zh-CN.md)

[![Recover from an unannounced fault by moving toward the goal](docs/drift.png)](https://artificialzeng.github.io/KineTape/results/drift.html?lang=en)

<a id="r05"></a>

## 05 · Chord · One motor loses power. The robot gets one try.

**126 of 144 simulated robots completed a turn after one motor lost power.** Each knew the port ID and received no feedback during execution. Leaving power on in the model gave 45 successes. On a separate delivery task, virtual trials passed 109/128 versus 90/128 for the previous random policy.

[Replay](https://artificialzeng.github.io/KineTape/results/chord.html?lang=en) · [Study](chord/README.md) · [Derivation](chord/THEORY.md) · [Controller](chord/outage.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/chord-1) · [中文](docs/chord.zh-CN.md)

[![Build a simulator from intact motion and plan the first move after power loss](docs/chord.png)](https://artificialzeng.github.io/KineTape/results/chord.html?lang=en)

<a id="r06"></a>

## 06 · Orbital · Which way should a robot move to locate an unseen load?

**Moving across the estimated radius improved localization in 91 of 96 simulated bodies.** At matched command amplitude, median radial error fell from 4.434 to 0.695 mm. In a separate serial delivery trial, model-selected directions passed 89/128 and random directions passed 102/128.

[Replay](https://artificialzeng.github.io/KineTape/results/orbital.html?lang=en) · [Study](orbital/README.md) · [Derivation](orbital/THEORY.md) · [Controller](orbital/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/orbital-1) · [中文](docs/orbital.zh-CN.md)

[![Recover a hidden 3D trajectory from recoil and test which motion reveals distance](docs/orbital.png)](https://artificialzeng.github.io/KineTape/results/orbital.html?lang=en)

<a id="r07"></a>

## 07 · Skate · Can a robot correct for motion it cannot see?

**Sixfold acceleration noise and two hidden changes.** In simulation, 89 of 96 unfamiliar chains delivered and held within 1 mm, versus 25 with Pivot. Gradual changes proved harder. A multiscale update passed 42 of 64 with 13 false stops.

[Replay](https://artificialzeng.github.io/KineTape/results/skate.html?lang=en) · [Study](skate/README.md) · [Derivation](skate/THEORY.md) · [Controller](skate/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/skate-1) · [中文](docs/skate.zh-CN.md)

[![Choose a one-direction support and recover hidden load changes in transit](docs/skate.png)](https://artificialzeng.github.io/KineTape/results/skate.html?lang=en)

<a id="r08"></a>

## 08 · Pivot · Identical sensor histories, different cargo positions

**Two simulated robots can produce identical sensor histories while their cargo moves different distances.** A freely rotating support distinguished both members in 59 of 64 pairs. In separate tip deliveries, 94 of 96 finished within 1 mm. Sixfold noise cut this to 14 of 32.

[Replay](https://artificialzeng.github.io/KineTape/results/pivot.html?lang=en) · [Study](pivot/README.md) · [Derivation](pivot/THEORY.md) · [Controller](pivot/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/pivot-1) · [中文](docs/pivot.zh-CN.md)

[![Prove a free-flight ambiguity and recover hinge lines with one pivot](docs/pivot.png)](https://artificialzeng.github.io/KineTape/results/pivot.html?lang=en)

<a id="r09"></a>

## 09 · Weave · Can a different grip reveal the load?

**64 simulated chains received matched commands for 0.91 s.** None passed identification at the tip, 23 passed one joint inward and 53 near the base. Of the 64, 43 delivered near the base. A separate 200-body study tests single pickup and slip.

[Replay](https://artificialzeng.github.io/KineTape/results/weave.html?lang=en) · [Study](weave/README.md) · [Derivation](weave/THEORY.md) · [Controller](weave/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/weave-1) · [中文](docs/weave.zh-CN.md)

[![Infer the moving body and choose a grip that reveals the load](docs/weave.png)](https://artificialzeng.github.io/KineTape/results/weave.html?lang=en)

<a id="r10"></a>

## 10 · Recoil · Can a robot feel an unseen load slip?

**All 96 simulated robots recovered their trees and load paths.** After a hidden 9 mm shift, 56 delivered within 1 mm and correctly stopped, versus zero with rigid estimates. On 80 new bodies, closed-path compensation cut median first observation error from 0.539 to 0.139 mm.

[Replay](https://artificialzeng.github.io/KineTape/results/recoil.html?lang=en) · [Study](recoil/README.md) · [Derivation](recoil/THEORY.md) · [Controller](recoil/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/recoil-1) · [中文](docs/recoil.zh-CN.md)

[![Read the joint tree and hidden cargo motion from 3D recoil](docs/recoil.png)](https://artificialzeng.github.io/KineTape/results/recoil.html?lang=en)

<a id="r11"></a>

## 11 · Regrasp · Can one handoff reveal the body?

One object and at most one handoff. **39 of 40 regular chain quartets** passed the first delivery, pivot and every open-loop test at unused supports. Exported models passed 198/200 changed-load forecasts in planar simulation.

[Replay](https://artificialzeng.github.io/KineTape/results/regrasp.html?lang=en) · [Study](regrasp/README.md) · [Derivation](regrasp/THEORY.md) · [Controller](regrasp/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/regrasp-1) · [中文](docs/regrasp.zh-CN.md)

[![Use one handoff to infer the body and predict new load locations](docs/regrasp.png)](https://artificialzeng.github.io/KineTape/results/regrasp.html?lang=en)

<a id="r12"></a>

## 12 · Preload · How much work can one early load save?

The most exchange-intensive simulated receiver went from 49 cycles to one. The median across 48 fell from two to one. **All five machines passed in 29 of 32 fresh regular draws.** Earlier access to an external station adds a measurement opportunity.

[Replay](https://artificialzeng.github.io/KineTape/results/preload.html?lang=en) · [Study](preload/README.md) · [Derivation](preload/THEORY.md) · [Controller](preload/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/preload-1) · [中文](docs/preload.zh-CN.md)

[![Learn the body and move the target with one early helper](docs/preload.png)](https://artificialzeng.github.io/KineTape/results/preload.html?lang=en)

<a id="r13"></a>

## 13 · Ballast · Two different bodies. One command tape.

Under matched changes in load fraction, **46 of 48 silent partners completed the full simulated task**. Using the source helper mass in kilograms gave 0/48 with the original commands. Local replanning with a larger exchange budget recovered 46/48.

[Replay](https://artificialzeng.github.io/KineTape/results/ballast.html?lang=en) · [Study](ballast/README.md) · [Derivation](ballast/THEORY.md) · [Controller](ballast/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/ballast-1) · [中文](docs/ballast.zh-CN.md)

[![Cancel scale uncertainty for two bodies with one command tape](docs/ballast.png)](https://artificialzeng.github.io/KineTape/results/ballast.html?lang=en)

<a id="r14"></a>

## 14 · Overlap · Can a handover reveal a hidden mass change?

Acceleration closes before pickup. The combined center of two loads reveals hidden loss during release. **94/96 regular machines completed the task** with hidden loss. All 32 coincident mounts led to a refusal.

[Replay](https://artificialzeng.github.io/KineTape/results/overlap.html?lang=en) · [Study](overlap/README.md) · [Derivation](overlap/THEORY.md) · [Controller](overlap/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/ballast-1) · [中文](docs/overlap.zh-CN.md)

[![Recover scale and hidden mass loss during handover](docs/overlap.png)](https://artificialzeng.github.io/KineTape/results/overlap.html?lang=en)

<a id="r15"></a>

## 15 · Prism · How many bits does a shorter trip save?

Under regular noise, 64 same-end simulated machines each requested three bits from an auxiliary accelerometer for a 20 mm move and skipped it at 2 mm. **All 64 completed both tasks.** Opposite-end replies fell from five to two bits. Each query uses 2,798 local frames on a different link. Only return bits are counted.

[Switch the target distance](https://artificialzeng.github.io/KineTape/results/prism.html?lang=en) · [Study](prism/README.md) · [Derivation](prism/THEORY.md) · [Controller](prism/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/prism-1) · [中文](docs/prism.zh-CN.md)

[![Determine how much to measure from the task tolerance](docs/prism.png)](https://artificialzeng.github.io/KineTape/results/prism.html?lang=en)

<a id="r16"></a>

## 16 · Wake · Four machines. One empty history.

Four simulated machines share the same empty readings. Only one sensor can reopen after pickup. An analytic bound shows that preselecting it leaves at least one machine outside 1 mm in each constructed quartet. **Wake chooses after sensing the mechanical response. All four completed the task in 31/32 regular and 12/20 stress quartets.**

[Try the sensor choice](https://artificialzeng.github.io/KineTape/results/wake.html?lang=en) · [Study](wake/README.md) · [Derivation](wake/THEORY.md) · [Controller](wake/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/wake-1) · [中文](docs/wake.zh-CN.md)

[![Choose the missing sensor from the mechanical response to pickup](docs/wake.png)](https://artificialzeng.github.io/KineTape/results/wake.html?lang=en)

<a id="r17"></a>

## 17 · Beam · A switch that trips on arrival

Two machines with nearly identical internal readings follow one movement until a switch trips. Each possible mass ratio maps to a different arrival time. **All 64 regular far-end bodies were within 1 mm at the trigger. 30/32 pairs completed the full task.** Median switch reads fell from 187.5 to 25.5 compared with 100 Hz polling. Under stress 11/20 pairs passed.

[Inspect the switch](https://artificialzeng.github.io/KineTape/results/beam.html?lang=en) · [Study](beam/README.md) · [Derivation](beam/THEORY.md) · [Controller](beam/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/beam-1) · [中文](docs/beam.zh-CN.md)

[![Make the delivery motion determine when an onboard switch trips](docs/beam.png)](https://artificialzeng.github.io/KineTape/results/beam.html?lang=en)

<a id="r18"></a>

## 18 · Keystone · The last 0.90 seconds. Move or wait?

With acceleration and the switch off, the robot keeps learning from heading and slide readings. **Under stress, full-task success rose from 36/60 draws with Beam to 45/60.** Across 75 executions, pivot cycles fell from 237 to 171. The position-only variant passed 46 draws using 234 cycles. All five methods passed 92/96 regular draws.

[Compare trajectories](https://artificialzeng.github.io/KineTape/results/keystone.html?lang=en) · [Study](keystone/README.md) · [Derivation](keystone/THEORY.md) · [Controller](keystone/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/keystone-1) · [中文](docs/keystone.zh-CN.md)

[![Revise the body model and correct the payload after the switch closes](docs/keystone.png)](https://artificialzeng.github.io/KineTape/results/keystone.html?lang=en)

<a id="r19"></a>

## 19 · Sounding · When does a robot need one more measurement?

A robot infers its slide tree, sensor link and mass relationships during pickup. Where the accelerometer sits determines if it must take a range. **With the sensor at the far end, an active pose completed 61/64 simulated pairs and a random pose 44/64.** Relocating the sensor allowed 63/64 pairs to finish without ranging.

[Compare sensor locations](https://artificialzeng.github.io/KineTape/results/sounding.html?lang=en) · [Study](sounding/README.md) · [Derivation](sounding/THEORY.md) · [Controller](sounding/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/sounding-1) · [中文](docs/sounding.zh-CN.md)

[![Learning when and how to measure on the first pickup](docs/sounding.png)](https://artificialzeng.github.io/KineTape/results/sounding.html?lang=en)

<a id="r20"></a>

## 20 · Cove · Learning in a tight corridor

From the instant of pickup, the load must stay within 20 mm of the route. The robot infers its body in transit and takes at most one range. **Under regular noise, 18/32 far-end pairs passed, versus 0/32 with the old pose rule.** A centerline waypoint also passed 18 pairs. Under stress the primary method passed just 5/20.

[Compare trajectories](https://artificialzeng.github.io/KineTape/results/cove.html?lang=en) · [Study](cove/README.md) · [Derivation](cove/THEORY.md) · [Controller](cove/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/cove-1) · [中文](docs/cove.zh-CN.md)

[![Learning the body in transit and bounding what a single range can buy](docs/cove.png)](https://artificialzeng.github.io/KineTape/results/cove.html?lang=en)

<a id="r21"></a>

## 21 · Moor · Turning around a stationary load

Even adaptive probing can leave two bodies with different masses indistinguishable. A shared motion law lets both deliver a load and turn while keeping it within 1% of the capture radius in world space. **The path model completed 90 of 96 regular tasks, smooth interpolation 2 and live yaw feedback 89.** At 10× noise it completed 27/64.

[Replay the turns](https://artificialzeng.github.io/KineTape/results/moor.html?lang=en) · [Study](moor/README.md) · [Derivation](moor/THEORY.md) · [Controller](moor/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/moor-1) · [中文](docs/moor.zh-CN.md)

[![Which tasks survive an unobservable change of mass?](docs/moor.png)](https://artificialzeng.github.io/KineTape/results/moor.html?lang=en)

<a id="r22"></a>

## 22 · Catfall · Turning without a steering motor

The bearing has no motor. A robot senses a moving pickup from positions alone, discovers its load path and turns using other branches. **All 128 regular simulations recovered the capture time, port and tree. 126 completed the task within a 5 mm cargo guard**, versus 104 with nominal cancellation. At 10× noise, 33/64 passed.

[Replay the turns](https://artificialzeng.github.io/KineTape/results/catfall.html?lang=en) · [Study](catfall/README.md) · [Derivation](catfall/THEORY.md) · [Controller](catfall/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/catfall-1) · [中文](docs/catfall.zh-CN.md) · [Free-translation appendix](catfall/AFLOAT.md)

[![Identifying a body from positions and steering with idle branches](docs/catfall.png)](https://artificialzeng.github.io/KineTape/results/catfall.html?lang=en)

<a id="r23"></a>

## 23 · Spindle · Discovering the body in a single turn

One yaw effort signal before and after pickup reveals branches, slide vectors and relative masses. **All 256 low-noise simulations recovered the tree and delivered**. Acting at the first resolved tree would miss on 21. At 40× noise the original rule declined every trial. A local approximation delivered on 121 of 128 fresh bodies. This assumes a planar slide tree with a common trunk and exact tracking.

[Explore the tree](https://artificialzeng.github.io/KineTape/results/spindle.html?lang=en) · [Study](spindle/README.md) · [Derivation](spindle/THEORY.md) · [Controller](spindle/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/spindle-1) · [中文](docs/spindle.zh-CN.md)

[![Reconstructing a slide tree from a single torque signal](docs/spindle.png)](https://artificialzeng.github.io/KineTape/results/spindle.html?lang=en)

<a id="r24"></a>

## 24 · Echo · Match the motion to isolate the load

The robot actively reproduces its unloaded motion to reduce the effect of hidden forces on body identification. **30/32 new simulated bodies delivered under coupled disturbances**, versus 0 with command replay and 0 with an additive polynomial fit at equal measurement duration. Active and replay tied at 15/16 on clean bodies. Across 80 new trials, two commitments missed and four were declined.

[Explore the pairs](https://artificialzeng.github.io/KineTape/results/echo.html?lang=en) · [Study](echo/README.md) · [Derivation](echo/THEORY.md) · [Controller](echo/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/echo-1) · [中文](docs/echo.zh-CN.md)

[![Matching motion across pickup to isolate load dynamics](docs/echo.png)](https://artificialzeng.github.io/KineTape/results/echo.html?lang=en)

<a id="r25"></a>

## 25 · Crossdrive · How can the last drive calibrate itself?

All carrying drives have unknown nonlinear transmissions. Coupling between moving axes reveals ratios and lets the robot revise the command. **Both twins delivered in 22/36 three-spin pairs and 20/24 varied pairs**, versus 0 and 3 with the previous serial policy. A common tip endpoint is excluded for 35 pairs in the first cohort. Eight individual commitments missed.

[Explore the pairs](https://artificialzeng.github.io/KineTape/results/crossdrive.html?lang=en) · [Study](crossdrive/README.md) · [Derivation](crossdrive/THEORY.md) · [Controller](crossdrive/policy.py) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/crossdrive-1) · [中文](docs/crossdrive.zh-CN.md)

[![Calibrating the last drive during simultaneous motion](docs/crossdrive.png)](https://artificialzeng.github.io/KineTape/results/crossdrive.html?lang=en)

<a id="r26"></a>

## 26 · Odometer · When the same command must fail

Two simulated robots share their entire pickup record and goal. A lower bound rules out every common motor endpoint in all 48 three-spin pairs. **41/48 pairs succeeded on both robots** after estimating their variable transmissions in motion. Replaying the same movement and retaining the initial endpoint passed 0/48. A second group with 6–8 carrying axes passed 22/24 pairs. The bound applies only to the first group.

[Try a common command](https://artificialzeng.github.io/KineTape/results/odometer.html?lang=en) · [Study](odometer/README.md) · [Derivation](odometer/THEORY.md) · [Code](odometer/policy.py) · [Raw records](https://github.com/ArtificialZeng/KineTape/releases/tag/odometer-1) · [中文](docs/odometer.zh-CN.md)

[![Two different motor endpoints for the same goal](docs/odometer.png)](https://artificialzeng.github.io/KineTape/results/odometer.html?lang=en)

<a id="r27"></a>

## 27 · Screw · One move reveals the order of an unfamiliar body

Two simulated machines have identical locked readings and disjoint goal commands. One shared first move lets each deliver. In a separate frozen study, the robot recognized 662 sliding, rotating and helical joints across 120 bodies and delivered on all 120. Directly fitting every order to the goal delivered on 108. See the noise failures and two follow-ups.

[Swap commands and inspect 372 trials](https://artificialzeng.github.io/KineTape/results/screw.html?lang=en) · [Study](screw/README.md) · [Proofs](screw/THEORY.md) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/screw-1) · [中文](docs/screw.zh-CN.md)

[![One first move separates two hidden orders](docs/screw.png)](https://artificialzeng.github.io/KineTape/results/screw.html?lang=en)

<a id="r28"></a>

## 28 · Warrant · Same body, different stopping point

With the same initial readings, 71 of 72 simulated robots could certify a near goal with several joint orders still possible and took one measurement during the move for the far goal. Inspect 132 paired machines, the cost of overconservative error bounds and a case in which extra information is provably needed.

[Change the tolerance](https://artificialzeng.github.io/KineTape/results/warrant.html?lang=en) · [Study](warrant/README.md) · [Proof](warrant/THEORY.md) · [Data and checker](https://github.com/ArtificialZeng/KineTape/releases/tag/warrant-1) · [中文](docs/warrant.zh-CN.md)

[![Joint orders retained for two goals](docs/warrant.png)](https://artificialzeng.github.io/KineTape/results/warrant.html?lang=en)

<a id="r29"></a>

## 29 · Tare · Can a robot tell a pickup from an equally heavy pull?

Every static posture feels identical. Motion reveals the extra inertia. With unknown drive gains and only their commands, motor positions and velocities, 48 of 60 simulated robots delivered within 1 mm and 0.5°. All 60 pull trials stayed quiet. See the three mistaken commitments and nine declines alongside the successes.

[Compare 160 pairs](https://artificialzeng.github.io/KineTape/results/tare.html?lang=en) · [Study](tare/README.md) · [Derivation](tare/THEORY.md) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/tare-1) · [中文](docs/tare.zh-CN.md)

[![Compare paired motor histories and scrub a transfer](docs/tare.png)](https://artificialzeng.github.io/KineTape/results/tare.html?lang=en)

<a id="r30"></a>

## 30 · Unfold · When can a robot trust its body model?

On their first pickup, **33 of 36** simulated machines with a singular reference and **34 of 36** unmodified machines delivered within 1 mm and 0.5°. Watch nine decisions to measure again and one costly misjudgment. A retrospective threshold matched every decision without the extra movement.

[Replay the decisions](https://artificialzeng.github.io/KineTape/results/unfold.html?lang=en) · [Study](unfold/README.md) · [Controller](unfold/contest.py) · [Derivation](unfold/THEORY.md) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/unfold-1) · [中文](docs/unfold.zh-CN.md)

[![A simulated robot takes an extra measurement before sending a command](docs/unfold.png)](https://artificialzeng.github.io/KineTape/results/unfold.html?lang=en)

<a id="r31"></a>

## 31 · Turn · Any pose before complete identification

A fully actuated free body can reach any pose after measuring the action of its inertia on a plane. One inertia entry remains unknown. On 36 paired turning tasks, the constructed motion passed both objects in 36 cases and a direct shortest turn in two. The new path uses more angular travel.

[Replay both objects](https://artificialzeng.github.io/KineTape/results/turn.html?lang=en) · [Study](turn/README.md) · [Derivation](turn/THEORY.md) · [14-page research note](turn/action-and-prediction.pdf) · [中文](docs/turn.zh-CN.md)

[![Any pose before complete identification](docs/turn.png)](https://artificialzeng.github.io/KineTape/results/turn.html?lang=en)

<a id="r32"></a>

## 32 · Prefix · How early can the arm tell?

Two calibration lifts and 32 distinct Franka recordings. At 55% progress the mass estimate averaged 26.25 g absolute error. Inspect an early mistake and a later correct decision from the same signals. Offline replay of physical measurements.

[Replay the lifts](https://artificialzeng.github.io/KineTape/results/prefix.html?lang=en) · [Study](prefix/README.md) · [Derivation](prefix/METHOD.md) · [Data audit](prefix/sensitivity.json) · [中文](docs/prefix.zh-CN.md)

[![An early mistake on a 300 g lift](docs/prefix.png)](https://artificialzeng.github.io/KineTape/results/prefix.html?lang=en)

<a id="r33"></a>

## 33 · Transfer · What can a robot learn in one handoff?

A loaded array completes one required exchange with no additional sensing stroke. Reassigning the same three motion profiles preserves each row and column's command histogram. Aligned, shuffled and separated timings all passed the first exchange on 48 simulated layouts. On the subsequent open-loop lift they passed **0, 28 and 48**. In a new task-aware study the next goal stayed achievable on 48/48 layouts with a 2.81% reduction in aggregate positive mechanical work relative to full identification.

[Paired replay](https://artificialzeng.github.io/KineTape/results/transfer.html?lang=en) · [Six-page paper](transfer/one-transfer.pdf) · [Theory](transfer/STUDY.md) · [Source and data](transfer/README.md) · [中文](docs/transfer.zh-CN.md)

[![Matched handoff trajectories and the next lift](docs/transfer.png)](https://artificialzeng.github.io/KineTape/results/transfer.html?lang=en)

<a id="r34"></a>

## 34 · Horizon · When local predictions agree and fleet risks diverge

Two constructed laws give identical joint delay distributions at every eight-cart window of a single 64-cart line. The probability of any contact is **1/9 versus 9/9**. We give a sharp diameter theorem, a two-flow algorithm for identified bounds and minimax regret results for limited interventions.

[Interactive example](results/local-risk.html) · [Research draft PDF](horizon/local-risk.pdf) · [Algorithms and scope](horizon/README.md) · [中文](docs/local-risk.zh-CN.md)

[![Two response laws with the same local predictions](docs/local-risk.png)](results/local-risk.html)

<a id="r35"></a>

## 35 · KineTape · Exact counterfactual rollouts for interacting robots

A deterministic simulator can share local trajectories across different command combinations. For one fixed 64-cart scenario, a 4,016-byte table supports new dispatch decisions. The dynamics, initial state, available actions and horizon must stay fixed.

[Dispatch](https://artificialzeng.github.io/KineTape/results/dispatch.html) · [Rust and WebAssembly](https://artificialzeng.github.io/KineTape/results/lab.html) · [MuJoCo replay](https://artificialzeng.github.io/KineTape/results/replay.html) · [What is exact?](docs/contract.md) · [Installation and evidence](#engine)

[![Edited dispatch goals](docs/dispatch.png)](results/dispatch.html)

<a id="r36"></a>

## 36 · Budget · When does the robot need another measurement?

A 30° turn about an unmeasured inertia axis needs 143.875° of total travel for an exact shared motion, rounded. A 150° cap permits a detour. A 90° cap forces another reading in this continuous free-rotation model.

[Change the travel cap](https://artificialzeng.github.io/KineTape/results/budget.html?lang=en) · [Study](budget/README.md) · [Derivation](budget/THEORY.md) · [19-page note](budget/knowledge-and-motion.pdf) · [中文](docs/budget.zh-CN.md)

[![When does the robot need another measurement?](docs/budget.png)](https://artificialzeng.github.io/KineTape/results/budget.html?lang=en)

<a id="r37"></a>

## 37 · Plumb · What can a robot learn from one pickup?

With only motor readings, 82 of 100 simulated robots chose to lift and delivered within 1 mm and 0.5°. Separately, 72 predicted all 12 unseen poses. In the noisy group only 6 of 40 delivered. Explore the exact six-axis example, the cost of slow motion and the limits of the stopping rule.

[Move the inferred axes](https://artificialzeng.github.io/KineTape/results/plumb.html?lang=en) · [Study](plumb/README.md) · [Derivation](plumb/THEORY.md) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/plumb-1) · [中文](docs/plumb.zh-CN.md)

[![Adjust the inferred load path and compare with the hidden model](docs/plumb.png)](https://artificialzeng.github.io/KineTape/results/plumb.html?lang=en)

<a id="r38"></a>

## 38 · Relay · How many times must a machine probe its own body?

On a grounded grid of vertical actuators, three full-field poses identify a planar model without noise. Four are necessary and sufficient for a worst-case stability bound independent of grid size. After a restricted class of changes, two more poses localized all 544 weakened links across 24 simulated platforms. The updated controller passed 24/24 transfers with three handoffs each. The stale controller passed 0/24.

[Offline paired replay](https://artificialzeng.github.io/KineTape/results/relay.html) · [Research draft PDF](relay/relay.pdf) · [Proof and counterexamples](relay/PROOF.md) · [Methods and data](relay/README.md) · [中文](docs/relay.zh-CN.md)

[![KineTape Relay paired platform replay](docs/relay.png)](https://artificialzeng.github.io/KineTape/results/relay.html)

<a id="r39"></a>

## 39 · Ripple · Can a robot learn its body on its first reach?

All motors run under torque control from the first tick. One tracked point and noisy motor readings guided simultaneous delivery and side jobs on 31 of 35 simulated bodies. Compare with 21 for the weakest couplings and 9 for a random subset. Explore why one wrong tree worked and a correct tree led to refusal.

[Try the experiment](https://artificialzeng.github.io/KineTape/results/ripple.html?lang=en) · [Study](ripple/README.md) · [When is a decision determined?](ripple/THEORY.md) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/ripple-1) · [中文](docs/ripple.zh-CN.md)

[![Torque control and side tasks](docs/ripple.png)](https://artificialzeng.github.io/KineTape/results/ripple.html?lang=en)

<a id="r40"></a>

## 40 · Glide · Finish with feedback switched off

An unfamiliar body gets a point goal. During its first motion the controller locks every motor command for the final 950 ms. All 48 main simulations passed, while velocity jitter led to 6 passes and 10 refusals in a separate cohort. A separate derivation gives a sharp ten-vector query bound for exact inverse dynamics in a specified model class.

[View paths](https://artificialzeng.github.io/KineTape/results/glide.html?lang=en) · [Study](glide/README.md) · [Proof and exact witness](glide/THEORY.md) · [中文](docs/glide.zh-CN.md)

[Position-only follow-up](sweep/README.md) · [Compare estimators](https://artificialzeng.github.io/KineTape/results/sweep.html?lang=en) · 31/32 complete passes without a velocity channel. In a harder group, one launch met the force limit and missed the goal by 11.7 mm.

[![Finish with feedback switched off](docs/glide.png)](https://artificialzeng.github.io/KineTape/results/glide.html?lang=en)

<a id="r41"></a>

## 41 · Ask · Which spring should move next?

One reading changes the next move in a loaded handoff. On a designed family with eight stations, choosing a support takes at most **two** individual measurements, while every fixed order needs **nine** in the worst case. Remove the calibrated alternatives and a third measurement can be necessary to compute the chosen forces. On 48 separate randomized MuJoCo worlds, adapting the measurement order saved 13.50% of pair splits over fixed priority with the same early stopping rule. Both passed all 48 lifts.

[Try the sliders](https://artificialzeng.github.io/KineTape/results/ask.html?lang=en) · [When a third read is necessary](https://artificialzeng.github.io/KineTape/results/ask.html?lang=en#third) · [Experiments](ask/README.md) · [Proofs](ask/THEORY.md) · [中文](docs/ask.zh-CN.md)

[![One measurement routes the next during a loaded transfer](docs/ask.png)](https://artificialzeng.github.io/KineTape/results/ask.html?lang=en)

<a id="r42"></a>

## 42 · Tray · A slip out of sight

An unfamiliar arm carries a free box with only noisy joint measurements after loading. The monitor passed 62/63 simulated continuations. A retrospective last-clock correction passed 63/63. Inspect the measured paths, the one missed event and a short certificate of model failure.

[Replay the 63 outcomes](https://artificialzeng.github.io/KineTape/results/tray.html?lang=en) · [Study](tray/README.md) · [Three-page note](tray/blind-transport.pdf) · [Derivation](tray/METHOD.md) · [Matched data](tray/watch_data/with_last.json) · [中文](docs/tray.zh-CN.md)

[![A slip out of sight](docs/tray.png)](https://artificialzeng.github.io/KineTape/results/tray.html?lang=en)

<a id="r43"></a>

## 43 · Order · Can a robot deliver before it knows its joint order?

Thirty simulated machines found every load-bearing joint in order. **27 of 30 delivered** within 1 mm and 0.5°. The original solver passed 16 and a simple threshold change already reached 26. In a separate 36-pair study, the robot skipped 13 extra measurements and retained all 18 successful transfers. Explore which commands tolerate several possible bodies.

[Explore the trials](https://artificialzeng.github.io/KineTape/results/order.html?lang=en) · [Study](order/README.md) · [Controller](order/agent.py) · [Raw records](https://github.com/ArtificialZeng/KineTape/releases/tag/order-1) · [中文](docs/order.zh-CN.md)

[![Compatible orders and alternative motion for a single pickup](docs/order.png)](https://artificialzeng.github.io/KineTape/results/order.html?lang=en)

<a id="r44"></a>

## 44 · Carried · Can a machine learn its mechanics without setting the load down?

Each pad takes a turn supporting a rigid plate. Its effort reading is discarded while it carries. Four full-field poses and three heights suffice for stable static identification on an open square spring grid. A signed variant passed 48/48 gradual-change trials in MuJoCo. Sudden changes exposed support loss and motivated two paired standby experiments.

[Interactive study](https://artificialzeng.github.io/KineTape/results/carried.html?lang=en) · [Six-page PDF](carried/loaded.pdf) · [Proof](carried/THEORY.md) · [Data and source](carried/README.md) · [中文](docs/carried.zh-CN.md)

[![Loaded identification and paired standby experiments](docs/carried.png)](https://artificialzeng.github.io/KineTape/results/carried.html?lang=en)

<a id="r45"></a>

## 45 · Transport · Two loads, one motor program

A newly discovered serial arm takes one loaded step. Two different objects give the same readings. Changing the whole path made all 28 plans admissible, up from 21 with a final orientation constraint. Both methods passed on the original 28 pairs. Two endpoint-only paths fail the subsequent worst-case effort test.

[Compare motions](https://artificialzeng.github.io/KineTape/results/transport.html?lang=en) · [Methods](transport/README.md) · [Proof](transport/THEORY.md) · [11-page note](transport/unknown-loads.pdf) · [中文](docs/transport.zh-CN.md)

[![Two loads, one motor program](docs/transport.png)](https://artificialzeng.github.io/KineTape/results/transport.html?lang=en)

<a id="r46"></a>

## 46 · Keel · When has a turn told us enough?

An unfamiliar robot chose a load-bearing motor and learned its angular gain during one forward turn. Under prescribed motion with bounded current error, 93/100 steady-speed and 37/40 variable-speed machines finished within 0.5°. A separate encoder-only spatial transfer passed 9/20 pairs. Explore every refusal and the corrections that made a delivery worse.

[Scrub the readings](https://artificialzeng.github.io/KineTape/results/keel.html?lang=en) · [Study](keel/README.md) · [Angular bound](keel/ANGLE.md) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/keel-1) · [中文](docs/keel.zh-CN.md)

[![One turn shrinks the range of possible motor gains](docs/keel.png)](https://artificialzeng.github.io/KineTape/results/keel.html?lang=en)

<a id="r47"></a>

## 47 · Bitlab · A contact intervention in 16 adaptive bits

A dispatcher can give just one follower extra headway. In the fixed simulator and binary sensing model, the exact worst-case cost is **16 adaptive answers with three arbitrary flips**. No fixed comparator schedule works even with all 24 slots.

**Each follower can instead decide locally from one gap reading.** Conditioning on its current command bit increases the optimal readout error radius by a factor of 5.11 on the 27-layout grid. This changes the sensing interface and the decision site.

[Local control demo](results/one-snapshot.html) · [Dispatcher demo](results/one-bit.html) · [Proof and limitations](bitlab/README.md) · [Ten related studies](studies/README.md)

![Adaptive questions and headway intervention](docs/one-bit.png)

<a id="r48"></a>

## 48 · Orbit · One unfamiliar body, three decisions

The same first motion supplies the same measurements. Change which point has to move and the controller commits after 5, 8 or 10 observations. All 16 simulated fixed-base bodies gave this pattern. Explore the point matches, remaining ambiguity and 1,900-command continuation.

[Change target](https://artificialzeng.github.io/KineTape/results/orbit.html?lang=en) · [Study and data](orbit/README.md) · [Count theorem](orbit/COUNT.md) · [Eight-page note](orbit/first-contact.pdf) · [中文](docs/orbit.zh-CN.md)

[![One unfamiliar body, three decisions](docs/orbit.png)](https://artificialzeng.github.io/KineTape/results/orbit.html?lang=en)

[Research note · PDF](handoff/ten-measurements.pdf) · [When is the model good enough?](handoff/README.md) · A new sensitivity check eliminated two failed launches in 48 paired trials. Passes held at 27 and refusals rose from 19 to 21.

<a id="r49"></a>

## 49 · Lift · The first lift with an unfamiliar arm

Three shuffled point clouds, an unknown load and a decision to measure again. Seven modified arms carried both physical alternatives to a requested pose in all 28 latest simulated tasks. Disabling the added pose check also passed 28. The first two cohorts include four misses and three refusals.

[Replay 28 tasks](https://artificialzeng.github.io/KineTape/results/lift.html?lang=en) · [Study](lift/README.md) · [16-page note](lift/first-lift.pdf) · [Protocol](lift/protocol.md) · [All data](lift/data) · [中文](docs/lift.zh-CN.md)

[![The first lift with an unfamiliar arm](docs/lift.png)](https://artificialzeng.github.io/KineTape/results/lift.html?lang=en)

<a id="r50"></a>

## 50 · Stranger · A body it has never seen

On 36 new simulated robots the controller recovered the joint tree, types and motor assignments from two moving observations, then decided whether it had enough information to reach and hold. Only 12 could commit at that point. All 36 completed the task with active feedback disabled for the final 400 ms. A separate tenfold-noise experiment triggered eight refusals in 12 bodies. The model assumes precise encoders and tracked centers of mass.

[Rotate and replay](https://artificialzeng.github.io/KineTape/results/stranger.html?lang=en) · [Study and data](stranger/README.md) · [What two transitions can identify](stranger/THEORY.md) · [中文](docs/stranger.zh-CN.md)

[![Reconstruction from a moving ten-joint body](docs/stranger.png)](https://artificialzeng.github.io/KineTape/results/stranger.html?lang=en)

<a id="r51"></a>

## 51 · Nameless · Three incomplete views of an unfamiliar robot

Each pair of views shares only two points per link. Combining three reveals all 15 distances. On eight modified MuJoCo Menagerie mechanisms, the solver recovered the correspondences, motor tree and holding law to task tolerance in 32/32 exact cases. With 5 µm point error there were 17 complete passes, 12 refusals and three excess force errors. Static placement precedes the simulated hold.

[Explore three views](https://artificialzeng.github.io/KineTape/results/nameless.html?lang=en) · [Experiments](nameless/README.md) · [Geometric proof](nameless/THEORY.md) · [中文](docs/nameless.zh-CN.md)

[![Discovering moving links in shuffled point clouds](docs/nameless.png)](https://artificialzeng.github.io/KineTape/results/nameless.html?lang=en)

<a id="r52"></a>

## 52 · Bough · Which invisible limbs can keep moving?

One tracked point and motor readings recovered the task path in 35/35 simulated first encounters and the entire tree in 34. Allocating concurrent side motions by inferred attachment completed both tasks on 32 bodies, compared with 20 by coupling strength and 12 at random. Discovery begins with an ideal position drive.

[Try the allocation](https://artificialzeng.github.io/KineTape/results/bough.html?lang=en) · [Study](bough/README.md) · [Theory](bough/THEORY.md) · [Packets](https://github.com/ArtificialZeng/KineTape/releases/tag/bough-1) · [中文](docs/bough.zh-CN.md)

[![Hidden branches and competing tasks](docs/bough.png)](https://artificialzeng.github.io/KineTape/results/bough.html?lang=en)

<a id="r53"></a>

## 53 · Fulcrum · Let gravity reveal the drives before turning

An arm inclines the load it must carry to identify several hidden transmission gains at once. On 35 simulated first encounters, load-directed tilt passed 34 cases including all 15 multi-drive cases. A fixed direction passed 29. Committing after one aligned tilt delivered all 35 loads with one incorrect carrier order.

[Change the target angle](https://artificialzeng.github.io/KineTape/results/fulcrum.html?lang=en) · [Study](fulcrum/README.md) · [Proof](fulcrum/THEORY.md) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/fulcrum-1) · [中文](docs/fulcrum.zh-CN.md)

[![A load reveals five working drives](docs/fulcrum.png)](https://artificialzeng.github.io/KineTape/results/fulcrum.html?lang=en)

<a id="r54"></a>

## 54 · Compass · When is it time to correct course?

A robot uses the joint responses learned during its first reach to bound the position of a box after a hidden push. With an additional drive bias, Adaptive passed 35/42 simulations, fixed trimming 34/42 and the previous method 13/42. Explore the conditional decisions and a separate sharp five-heading result.

[Inspect decisions](https://artificialzeng.github.io/KineTape/results/compass.html?lang=en) · [Study](compass/README.md) · [Proof](compass/THEORY.md) · [Packets](https://github.com/ArtificialZeng/KineTape/releases/tag/compass-1) · [中文](docs/compass.zh-CN.md)

[![Joint readings and a load correction](docs/compass.png)](https://artificialzeng.github.io/KineTape/results/compass.html?lang=en)

<a id="r55"></a>

## 55 · Swivel · Which motor turns the load?

Six simulations had identical empty readings for 9,482 steps. After pickup the same controller identified a different working drive in each. Compare action designs during a blind transfer. On a separate 35-body study all three strategies passed 30 times.

[Switch worlds](https://artificialzeng.github.io/KineTape/results/swivel.html?lang=en) · [Study](swivel/README.md) · [Proof](swivel/THEORY.md) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/swivel-1) · [中文](docs/swivel.zh-CN.md)

[![Cargo angle and possible transmissions](docs/swivel.png)](https://artificialzeng.github.io/KineTape/results/swivel.html?lang=en)

<a id="r56"></a>

## 56 · Wrist · Which way will the box turn?

The robot inferred a hidden spatial wrist order during its first transfer. It passed 24/28 spatial cases, compared with 22 using raw inertia rank and 2 by averaging over all permutations. On 35 fresh bodies, using wrist reactions to calibrate the carrier increased strict passes from 27 to 31. Simulation only.

[Compare 70 encounters](https://artificialzeng.github.io/KineTape/results/wrist.html?lang=en) · [Study](wrist/README.md) · [Proof](wrist/THEORY.md) · [Measurements](https://github.com/ArtificialZeng/KineTape/releases/tag/wrist-1) · [中文](docs/wrist.zh-CN.md)

[![Paired comparison of relative payload orientation](docs/wrist.png)](https://artificialzeng.github.io/KineTape/results/wrist.html?lang=en)

<a id="r57"></a>

## 57 · Choice · Which three pads should lift?

After one loaded exchange the robot gets a new list of eligible pads. It chooses a triangle using two response windows per pad. In 32 paired MuJoCo layouts it changed the choice in 31 pairs and matched the screened static optimum in 63 of 64 worlds. An old-model selector matched it twice. Both passed all 64 lifts with identical feedback. Mean maximum effort during the final hold fell 14.70%, while the mean peak over the entire delivery fell 0.66%.

[Explore all pairs](https://artificialzeng.github.io/KineTape/results/choice.html?lang=en) · [Evidence and limitations](choice/README.md) · [Proof and counterexample](choice/THEORY.md) · [中文](docs/choice.zh-CN.md)

[![Two different support triangles after a loaded exchange](docs/choice.png)](https://artificialzeng.github.io/KineTape/results/choice.html?lang=en)

<a id="r58"></a>

## 58 · Moment · Turn gravity. Will it hold?

The robot learns with markers mounted away from the centers of mass. A scoring program picks the worst direction of gravity after the controller has committed to a holding law. In 24 noisy simulations, upright-only sensing certified four transfers. Fixed cycling and adaptive changes of direction each completed all 24 in 77 readings. The latter two arms have an extra intervention. All 24 also passed the easier upright-only task.

[Change gravity](https://artificialzeng.github.io/KineTape/results/gravity.html?lang=en) · [Experiments](moment/README.md) · [Three-pose theorem and limits](moment/THEORY.md) · [中文](docs/gravity.zh-CN.md)

[![Predicted and true motor efforts for a new gravity direction](docs/gravity.png)](https://artificialzeng.github.io/KineTape/results/gravity.html?lang=en)

<a id="r59"></a>

## 59 · Probe · Research preview · Which robot has a speed cap?

![64 robots sharing eight speed patterns](docs/probe-en.png)

Eight carts receive each of eight forward-speed sequences. With range feedback off, 64 single-cap locations give only eight distinct traces. A designed lane order and following responses separate all 64 using 24 fleet counts. For this fixed simulation, even three arbitrary wrong counts are correctable. The [technical report](docs/probes.md) gives a checkable optimality bound for the sampler and shows where that guarantee weakens.

[Open the offline demo after download](results/probe.html) · [Check the certificates](benchmarks/check_probes.py) · [Rebuild the Blender renders](visuals/README.md)

<a id="r60"></a>

## 60 · Snapshot · Can a single range reading tell a follower when to leave more room?

[![Local decisions for multiple simultaneous stops](docs/one-snapshot.png)](results/one-snapshot.html)

At 1.28 s after warm-up, a follower uses one gap reading and its own command bit to decide on extra headway. Continuous driving feedback remains active. Under nominal parameters the training-free selector matches every capped-to-uncapped boundary on 2,048 lane inputs. With independent lanes these compose into 2⁶⁴ assignments. On 2,340 additional healthy and single-cap cases every action was correctly selected, yet one rear contact still occurred.

<a id="r61"></a>

## 61 · Arbor · Which shaft comes first?

Combine inertial coupling during the reach with holding effort after contact. In a retrospective analysis all 15 multi-drive paths matched, while only 14 of 35 complete shaft forests were uniquely resolved. Try two reversed mechanisms with matching unloaded dynamics.

[Explore the trees](https://artificialzeng.github.io/KineTape/results/arbor.html?lang=en) · [Study](arbor/README.md) · [Proof and contact count](arbor/THEORY.md) · [中文](docs/arbor.zh-CN.md)

[![Unloaded and loaded reconstruction](docs/arbor.png)](https://artificialzeng.github.io/KineTape/results/arbor.html?lang=en)

<a id="r62"></a>

## 62 · Fingertip · Can one moving point reveal the arm?

One tracked XYZ point plus joint measurements recovered the port order in all 21 simulated first encounters. Active passed 17 with four refusals. The time-matched control passed 19. Explore a sharp fourth-order case for position-only identification.

[Rotate and replay](https://artificialzeng.github.io/KineTape/results/fingertip.html?lang=en) · [Study](fingertip/README.md) · [Proof and examples](fingertip/THEORY.md) · [Packets](https://github.com/ArtificialZeng/KineTape/releases/tag/fingertip-1) · [中文](docs/fingertip.zh-CN.md)

[![One moving point, one hidden chain](docs/fingertip.png)](https://artificialzeng.github.io/KineTape/results/fingertip.html?lang=en)

<a id="r63"></a>

## 63 · Reach · Learning the arm during a reach

With no fixed opening waveform, all 28 simulated encounters recovered the motor order. Median tray travel while sensing fell from 4.22 m to 0.83 m. The new policy passed 20 times and the multisine control passed 24. Examine the refusals and a separate minimax bound on the price of a sideways detour.

[Replay and calculator](https://artificialzeng.github.io/KineTape/results/reach.html?lang=en) · [Study](reach/README.md) · [Derivation](reach/THEORY.md) · [Packets](https://github.com/ArtificialZeng/KineTape/releases/tag/reach-1) · [中文](docs/reach.zh-CN.md)

[![Learning during the reach](docs/reach.png)](https://artificialzeng.github.io/KineTape/results/reach.html?lang=en)

<a id="engine"></a>

## Simulator and reproduction

[Interactive experiments](https://artificialzeng.github.io/KineTape/) · [Download v0.1.0](https://github.com/ArtificialZeng/KineTape/releases/tag/v0.1.0)

[Validation record](docs/validation.md) · [Check the release offline](benchmarks/check_release.py)

Run `python -m benchmarks.check_release` in an extracted checkout to recompute all 101 dispatch decisions with only the Python standard library.

A robot changes lanes. The car behind it speeds up. A driver in another lane brakes. Which of these reactions would survive if several commands changed at once?

KineTape takes a deterministic local simulator, a recorded control sequence and up to 64 groups of alternative actions. It builds conditional trajectories for every subset of the alternatives. It can recover an individual trajectory, find a joint plan that maximizes an additive integer score, and assign exact Shapley credit to each intervention. Its cost depends on how many choices interact locally and how those interactions couple during planning.

![The self-contained crossing experiment](docs/lab.png)

**Open the downloaded [lab.html](results/lab.html) offline.** Select 64 vehicles, switch from independent choices to joint optimization, then change any route. A Rust kernel compiled to WebAssembly runs the kinematic crossing experiment inside the page. It checks the chosen optimal plan by rerunning the full fleet. The second file, [replay.html](results/replay.html), plays measured MuJoCo trajectories and single-intervention replays.

## Dispatch without a simulator on the device

The [offline dispatch lab](results/dispatch.html) is the shortest path from a MuJoCo experiment to a new decision. Select a robot and move its target. The browser reoptimizes the entire platoon using a **4,016-byte table and a 657-byte C-to-Wasm solver**. No physics calls are made when only these goals change.

![Goal editing and offline dispatch](docs/dispatch.png)

The table contains just the terminal displacement and spacing cost for 502 local choices. It covers one fixed initial state, controller, speed menu and horizon. It cannot replace a general physics engine. The [same C source](edge/dispatch.h) produced identical masks and integer losses on the host and in instruction emulators for Cortex-M4 and RISC-V RV32IM across 100 profiles. See the [format, proof, and reproduction instructions](edge/README.md).

## The smallest counterexample

Two robots start at −2 m and +2 m. Each can step 1.5 m toward the center for a reward of 1. Each pays 3 for detecting a neighbor within 1 m. Neither move in isolation reveals the encounter. A simulator that freezes the original neighbor graph will get the joint plan wrong.

| Moves | None | Left robot | Right robot | Both |
|---|---:|---:|---:|---:|
| Score | 0 | 1 | 1 | −4 |

The [12-call local check](examples/meeting.py) recovers this table, a best score of 1 and Shapley credits of −2 for each switch. The larger tests include interactions involving six choices simultaneously.

## Use your own simulator

Install a recent stable Rust toolchain, Python 3.12 and uv. From a source checkout on macOS or Linux, create an environment and build the extension in place. Pinned dependencies document the author's tested macOS environment. The MuJoCo package is optional for the core.

~~~sh
uv venv --python 3.12
source .venv/bin/activate
uv pip install -r requirements-tested.txt
maturin develop --release --locked
python -m examples.meeting
python -m pytest -q
cargo test --release --locked
~~~

~~~python
import numpy as np
from kinetape import Tape, Edit
from kinetape.verify import verify
from examples.meeting import Corridor, reward

tape = Tape(Corridor(), [[-2., 0.], [2., 0.]], np.zeros((2, 2, 1)))
switches = [[Edit(0, 0, [1.5])], [Edit(0, 1, [-1.5])]]
family = tape.compile(switches, reward)
mask, value, peak_width = family.optimize()
trajectory = family.states(mask)
assert family.score(3) == -4 and value == 1
assert sum(family.shapley()) == family.score(3) - family.score(0)
verify(tape, switches, reward, family.program)
~~~

For a single edited run, use tape.fork(edits). The full baseline is tape.rerun(edits). Implement model.step(t,i,state,action,ids,neighbors) and model.radius, or implement the [Rust Local trait](src/lib.rs). States must include all private memory and start with planar coordinates. Neighbors are sorted by ID. Rewards and dynamics must use only declared inputs. Read the [precise contract, proof, and failure cases](docs/contract.md) before adapting a controller.

## Evidence

| Experiment | Finding | Evidence |
|---|---|---|
| A connected 64-cart MuJoCo platoon | 8,300 cart steps to record and compile. A separate verifier evaluated 9,776 local inputs. Eleven continuous runs matched all 21,824 snapshots byte for byte. | [Task](docs/mujoco-64.md) · [Data](results/mujoco64.json) |
| 100 changes to delivery targets on the same physics | Mean loss decreased 20.59% versus independent decisions and 3.49% versus the best of three single-flip searches. The latter tied twice. Retargeting required zero additional physics calls, excluding verification. | [Protocol](docs/dispatch.md) · [All profiles](results/dispatch.json) |
| 64 binary route choices in the planar crossing | 25,386 local transitions. A separately coded Python controller checked 149,112 local inputs and 412 full trajectories. Seven nonzero sixth-order interactions survived direct mixed-difference checks. | [Audit code](benchmarks/audit_crossing.py) · [Data](results/audit_crossing.json) |
| Native planning, 16 simultaneous route choices | 11.00 ms median for compilation plus optimization versus 2,608.94 ms for a specialized exhaustive runner. Exhaustive search wins at four choices. | [Timing method](docs/measurements.md) · [Samples](results/native.json) |
| Four MuJoCo brake commands | All 16 combinations and all 9,088 complete snapshots matched continuous physics. The compiler used 1,648 cart steps. A hand-partitioned prefix tree used 1,772. | [Protocol](docs/mujoco.md) · [Data](results/family.json) |
| [50 crossing variants](results/route_sweep.json) | A bespoke left/right split rule **tied the optimum in all 50**. The task has exploitable geometric structure. | [Strong baseline](docs/measurements.md) |
| One lane change | The new cross-lane sensor edge first appears at frame 69. The next lane's three carts lose roughly 19, 13 and 7 cm of progress. | [Data](results/merge.json) |
| Browser portability | The embedded module has no host imports. Plans and five queried cases per configuration matched the native binary across eight settings. | [Node harness](benchmarks/wasm.mjs) · [Data](results/wasm.json) |

![Recorded wheel-contact simulation](docs/replay.png)

### Reproduce

~~~sh
python -m examples.mujoco_fleet
python -m examples.mujoco_fleet --merge
python -m examples.mujoco_family
python -m examples.mujoco_64
python -m examples.dispatch_sweep
cargo build --locked --release --bin crossing
cargo run --locked --release --bin measure
python -m benchmarks.audit_crossing
python -m examples.dense_limit
~~~

The [measurement guide](docs/measurements.md) covers rebuilding the standalone HTML, independent checks and which timings can be compared. All reported tests are author-run. No third-party certification is implied.

## What scales, and what fails

For every tick KineTape indexes all possible positions. It intersects compatible branch conditions and preserves the cases where a neighbor is absent. Bitwise identical sibling outputs are folded. The [independent checker](kinetape/verify.py) works from the opposite direction. It scans all potentially interacting pairs and enumerates the support of local inputs, then compares every compatible output row. This verifies coverage by induction without enumerating every global assignment.

A binary menu of 64 choices has 18,446,744,073,709,551,616 assignments. That number describes the domain. There was no exhaustive run of that size. A dense [negative control](results/dense_limit.json) uses every bit at every actor and hits the configured 256-row cap at ten switches. Both local compilation and variable elimination can require exponential work. The program raises a limit error when its configured budget is exhausted.

The MuJoCo examples run one rigid-body system per cart with wheel–ground contact. Carts interact through local range feedback. The 64-cart test uses a short 0.48 s decision window, synthetic objectives and no inter-cart impact solver. The crossing controller is a separate kinematic model. Results do not establish real-world driving performance or accelerate arbitrary MuJoCo scenes.

## Research context

[World Labs](https://worldlabs.ai/blog/real-to-sim-to-real) describes grounding robot simulators in real interactions. [V-JEPA 2](https://ai.meta.com/research/vjepa) explores action-conditioned prediction and planning. KineTape addresses a complementary systems question once a local transition model is available. How can many action choices share simulation while keeping the resulting decisions auditable?

There is substantial prior work on differential simulation, conditional execution, graphical models, variable elimination and Shapley credit. The [prior-art review](docs/prior-art.md) narrows the contribution to an implementation that derives conditions from changing spatial encounters, preserves both presence and absence, and lets an independent checker reconstruct the transitions. No priority or general performance claim is made.
