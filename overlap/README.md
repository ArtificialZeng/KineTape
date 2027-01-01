# Overlap · A handover can reveal hidden mass loss

[Interactive replay](https://artificialzeng.github.io/KineTape/results/overlap.html?lang=en) · [中文](../docs/overlap.zh-CN.md) · [Proof](THEORY.md) · [Frozen protocol](https://github.com/ArtificialZeng/KineTape/tree/b33c5d97568907f96b9c4e17b032a38d6754ecab/overlap) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/ballast-1)

The machine takes A. It can either let A go before receiving B or briefly hold both together. As A leaves, B can silently shed some centered mass. In 96 regular loss trials on ambiguous chains **94 completed the full delivery and pivot**. Median absolute error in the retained fraction was **0.0694 percentage points**. The accelerometer had closed before either cargo arrived.

[![Hidden loss and estimated mass fraction](../docs/overlap.png)](https://artificialzeng.github.io/KineTape/results/overlap.html?lang=en)

## How a second contact changes what can be known

The simulation uses the [Wake](../wake/README.md) free planar mechanisms. The controller knows the slide and drive family, port conventions, initial sensing contract and that two unknown attachment points belong to one unknown link. It knows when its own exchange actions occur. The first pickup time, topology, offsets and masses are hidden. There is a fixed initial survey, no policy pretraining and no feedback from world translation. Only commands, heading and normalized slide readings continue after the initial four seconds of acceleration.

The [controller](policy.py) chooses overlap when the fitted mechanics leave a scalar ambiguity. A pair of internal directions preserves ideal heading and cargo location for arbitrary masses on the link. A smaller motion excites the measurable response. The [fitter](fit.py) estimates a coefficient, home point and spin for each mode independently within a shared body model. If the two points are distinct, their recovered combined center gives a barycentric fraction. Ratios between points survive the unknown scale. Together with the coefficient changes, that fraction fixes the scale, including when the final mass of B differs from its incoming mass. A must keep its mass and B must keep its location. The identifiable quantities are strokes, mass ratios and retained fraction. Absolute kilograms remain unconstrained.

When the initial package and latch path already determine scale, the machine can exchange directly, with no opportunity to observe B before its final condition. No retention score is assigned in that case. When the two locations coincide, the center relation degenerates. The controller refuses. [Ballast](../ballast/README.md) asks a different question about task control with repeatable external masses.

## Results

| Condition | Complete quartets, 95% exact interval | Individuals | Additional trees |
|---|---|---|---|
| Hidden loss, regular | **22/24** [73.0%, 99.0%] | 94/96 | 18/24 |
| Sealed, regular | 11/12 [61.5%, 99.8%] | 47/48 | 11/12 |
| Hidden loss, stress | 10/16 [35.4%, 84.8%] | 55/64 | 14/16 |
| Coincident attachments | 0/8 | 32 refusals | — |

All 96 primary machines identified the tree and initial site and chose overlap. All 24 primary trees chose direct exchange. The 20 mm delivery and signed pivot were scored at 400 Hz. Both phases had to settle within 1 mm and 0.006 rad for 250 ms. The guard during rotation was 2 mm and the overall corridor was 20 mm. One primary turn and one pivot guard failed. The six primary tree failures were four range refusals and two turn errors. Primary median times were 49 s with overlap and 39 s for direct tree exchange. Residual center speed at transfers stayed below $2.11\times10^{-7}$ m/s on primary quartets. The measured gap during the matched coincident trials was below $3\times10^{-10}$ in heading and slide coordinates.

## Diagnostic controls

In the primary cohort the decoded ideal displacement was within 1 mm in **96/96** cases. Assuming unchanged B mass on exactly the same fit gave **0/96**, including 18 infeasible solutions. When B was actually sealed both methods reached 48/48. These calculations isolate the last mode's gain. They are not additional full-task scores.

Removing the large internal motion while retaining the small probe gave 96/96 regular hidden-loss decodes within 1 mm and 57/64 stress, equal to the designed motion on this measure. The median absolute retention error was 0.0983 versus 0.0694 percentage points under regular noise and 0.744 versus 0.775 under stress, conditional on a returned estimate. One quiet stress fit refused. There was one stress probe corridor failure under the designed motion and none under the quiet alternative. These draws do not establish that the larger motion improves task success.

[All scores](scores.json) · [Statistics](report.json) · [Reproduction instructions](../ballast/README.md#reproduction). The frozen runs used the original Overlap fitter. The later optional shared-point constraint defaults to off. The records include controller inputs, command and world traces where available, and observations from the quiet fork. The source code assumes calibrated timing and ideal instantaneous latching. Dynamic slosh, shifting centers, arbitrary joint types and physical hardware have not been tested.
