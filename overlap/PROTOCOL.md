# Overlap · Frozen before the fresh handover study

Test whether choosing to carry two loads together can replace post-pickup auxiliary sensing. Development used seeds below 650. Each attempt starts without training. Use the [Wake](../wake/PROTOCOL.md) empty mechanisms, servo conventions, matched histories and noise. The only acceleration available is the initial 4 s on an unknown link. Thereafter the policy has only its own commands, 400 Hz heading and normalized encoders. It can request two instantaneous mechanical actions with no return values. A and B attach at unknown planar points on the same unidentified link. A maintains its mass until released. B keeps its position on that link and can lose an unknown centered mass on release of A. This is a different physical interaction budget from [Prism](../prism/PROTOCOL.md).

## Dynamics and decisions

A arrives stationary at an unknown time between 4.6 and 6.6 s. The fitted support path and frame must agree on two adjacent prefixes. Share the four empty inputs and each pair's initial A-mode readings after comparing raw integrated results as in Wake. The policy sees no seed, regime or layout. It uses a public nominal gauge for the first fit, without restricting A to that nominal mass interval. When the fitted mechanics leave a free scale, request B first, excite the body and then release A. Otherwise release A first and request B in the same tick. B docks from rest. For each addition update the mass matrix and conserve generalized momentum. Release by retaining position and velocity, including drift. No state reset to rest.

Fit empty, A, combined if present, and final B separately within one shared mechanical least-squares problem. In the ambiguous case resolve the physical scale by the barycentric ratio of the three recovered home vectors. Reject a lever less than 7.5% of the larger home radius or an inadmissible mass solution. Keep updating the estimate during delivery. No true parameters enter feedback. Score B from its initial capture, including any joint-support phase. Require 20 mm translation and restored heading followed by a signed 0.19–0.31 rad turn. Check the complete 20 mm corridor, both endpoints for 250 ms at 1 mm and 0.006 rad, and the 2 mm pivot guard using all 400 Hz samples. Count refusals as failures.

## Fresh draws

| Regime | Quartet seeds | Independent trees | Noise multiplier |
|---|---|---|---|
| Hidden loss, primary | 2251000–2251023 | 2251500–2251523 | 1 |
| No loss | 2252000–2252011 | 2252500–2252511 | 1 |
| Hidden loss, stress | 2253000–2253015 | 2253500–2253515 | 10 |
| Coincident attachments | 2254000–2254007 | None | 1 |

Inherit final B fractions from Wake. Set the A fraction to 0.82–1.08 times that of B. Home offsets differ by 22–58% of the B radius in a random direction, except in the coincident control. For loss, the incoming B mass is 1.38–2.00 times its final mass. The removed material is idealized as point ballast centered on B. In the coincident control choose the joint fraction as 1.92 times the final B fraction to preserve matched reduced histories. The policy does not receive these ratios. In direct handover the incoming B is already in its final condition. The counterfactual loss during overlap is then unobserved and unscored.

Primary outcome is the number of regular hidden-loss quartets in which all four pass. Give 95% exact binomial intervals by independent quartet. Report individual results, single trees, structural identification, mode decisions, refusals, drift, endpoint and parameter errors separately. On coincident pairs report the observed history gap through the common prefix. Failed identification need not imply impossibility of all control strategies.

## Two diagnostic controls

* On the same pre-delivery fit, assume B never changes mass. Use scalar mass addition alone to infer the scale. Count invalid solutions and ideal endpoint errors within 1 mm for both decoders.
* For noncoincident runs choosing overlap, fork the same A-mode prefix. Keep the small probing wave and its duration, remove the large internal motion in the fitted plane. Report paired ideal endpoint errors, refusals and corridor violations. Effort is not matched.

The diagnostic error is $|G|\,|f_\mathrm{true}/f_\mathrm{decoded}-1|$ for the final B-mode gain, excluding planning, previous motion and drift. No diagnostic enters the policy. These controls do not execute a second delivery. Store full primary observations, commands and scored path where available, quiet continuation observations, decisions and metrics. Archive paths, commands and quiet observations as float32 after scoring in double precision. Cache only completed groups.
