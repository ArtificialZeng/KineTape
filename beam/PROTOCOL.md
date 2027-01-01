# Beam · Prospective evaluation

Freeze this controller, plant interface, draw list, outcomes and comparisons together before evaluating these seeds. Development used seeds below 300 and older published geometry. Resume from complete per-body records only. Retain all refusals. No training, ground-truth feedback or reset inside an attempt.

## Physical task

Retain [Cove's free planar slide family, clipped acceleration, world-coordinate scoring and noise settings](../cove/PROTOCOL.md). Six to nine unknown stages, no translation or yaw motors, rest start, unknown stationary inelastic capture at 4.6–6.6 s. The policy knows the family, port conventions, timing window, yaw reference, co-oriented sensor axes, body-to-load mass ratio interval [1.4, 6.5] and requested motion. No XY, model, event flag or mass ratio. No occlusion model, gravity, joint stops, other contacts or mechanism search.

Displace 20 mm along a random world bearing, restore capture heading, then turn by a signed 0.19–0.31 rad. From pickup including identification, stay within 20 mm of the closed route segment. End each phase within 1 mm and 0.006 rad throughout 250 ms. Hold within 2 mm of the target throughout the turn including the placement window. Check all 400 Hz simulator frames. Retain the eight-loop limit per heading correction. Separately measure actual miss at the last optical reading, before correction and without applying the final heading or dwell test to that instant.

## Changed sensor contract

Replace the single range on ambiguous bodies by a gated half-plane comparator on the accelerometer link. Pick one body-fixed normal from 48 equally spaced directions before arming. At each requested tick the switch reports whether the projection of the vector from the package to the latch along that normal plus an error is nonnegative. A positive reading disarms it. Only requested signs are passed to the policy. No information from skipped ticks. Count every negative. Maximum rate 100 Hz. This is a new interface with repeated binary observations. It is not a single bit of information or an ordinary range. A common signed spatial offset is uniform over ±0.15 mm and an independent per-tick jitter over ±0.05 mm. The controller uses a 0.20 mm bound. The geometry and pose estimates themselves have unbounded noise.

## Stopping rules

1. Fixed empty survey for four seconds, then low amplitude. From 8 s onward, fit once per second. Compare two fits that agree on topology using predicted cargo disagreement along nominal anchors for all turn headings. With agreement within 0.24 mm, proceed. An otherwise valid fit at 12 s exceeding that threshold proceeds as a **budget exit**. Refuse without a valid repeated topology. Report these states separately.
2. If the learned path does not contain every slide, use the inferred scale directly. Otherwise lift a descending threshold scan together with the cargo reference. Choose the shortest exposure list on the forecast grid whose every possible stopping branch meets a ratio-error allocation of 42% of the endpoint tolerance in the ideal model. If no list exists, sample the full grid. Stop at the first positive sign or the end of the selected list. Refit the body using the motion so far. Intersect the observed constraints, refuse inconsistent or over-tolerance estimates, then execute the residual move and both heading controls. Report empirical containment of the true ratio separately. The fitted interval has no statistical coverage guarantee.

## Draws and contrasts

| Noise | Far pairs | Side singles | Branched singles |
|---|---|---|---|
| Regular | 2211000–2211031 | 2211500–2211531 | 2212000–2212031 |
| Stress | 2213000–2213019 | 2213500–2213519 | 2214000–2214019 |

Far pairs have matched normalized dynamics, clipped sensor histories and noise, different cargo displacements and an accelerometer opposite the latch. Both members must pass. Side chains and branched trees are independent singles with separate seeds. There are 156 independent draw units and 208 bodies. Separate the two noise levels. For matched decisions report paired wins and losses. Count unsuccessful planning, identification and execution in all denominators. For continuous quantities give conditional sample sizes. Do not pool twins as independent observations.

From the accepted prefix, compare the following on inferred ambiguous mechanisms.

* `task` is the primary moving scan.
* `fine` keeps the same body estimate, tightens the optical and placement task to 0.5 mm at both endpoints and retains the 2 mm turn guard. Measure how often this changes exposure count and stop tick. Score the primary path again at this tighter threshold for a fixed-schedule comparison.
* `dense` reads every 10 ms on the same motion until the first positive or scan end.
* `stationary` designs a scan to keep the load at capture, then delivers using the inferred ratio. Compare pre-correction miss and full success.
* `range` uses the previous guided single range with 4 mm Gaussian SD. `precise` uses that same procedure with the switch's spatial offset and jitter at query. These sensor channels have different observation costs. Neither is a claim of matched hardware cost.
* `force9` uses the same controller from the 9 s checkpoint without extending discovery for disagreement. Reuse identical decisions. Without an eligible fit at 9 s, score a refusal. Compare all three layouts.

Save the sensor inputs, optical ticks, evaluator-only signed levels and offsets, heading callbacks, sampled primary commands and 400 Hz motion. Archive each digital exposure including every negative. Report the distribution of prefix and measurement stopping times, performance under noise and the frequency of caps or fallback. All tests are simulations.
