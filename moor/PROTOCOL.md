# Moor · Prospective author-run study

One continuous first attempt per body. The robot begins at rest with no planar external forces or moments. It can translate and spin freely. No actuation is available on these three coordinates. Six to nine labeled internal slide drives have unknown geometry, stiffness, damping, rotor inertia and delay. A stationary payload is welded at an unknown time on the 400 Hz grid from 4.6 to just before 6.6 seconds. The impulse conserves generalized momentum. MuJoCo advances four RK4 substeps per output. This is an ideal capture without a grasp search, contact solver or collision checking.

The policy knows the planar translation family, count and range of drives, yaw channel, clock and rest condition. It gets a complex displacement fraction and a subsequent signed yaw change. The sole observations during discovery are noisy yaw and internal motor positions. No absolute translation, actuator forces, payload sensing, event flag, noise level, link list or object radius is available. The reference waveform is fixed by port count. A position discontinuity in slope suggests pickup. Starting at six seconds a gate compares adjacent one-second-prefix fits through second 13. The threshold is a local sensitivity diagnostic, without a statistical guarantee. A missing decision counts as incomplete.

## Task

Let $X_c$ and $O$ be the actual world cargo location and the combined center of mass at capture. Set $R=|X_c-O|$. The controller never sees these values. A complex input $g$, magnitude 0.09–0.15, specifies the world target $X_c+g(X_c-O)$. Deliver there at the original pickup heading, then turn another ±0.19–0.31 rad about the stationary cargo. At each checkpoint use all 100 frames of the last 250 ms. Require world position error at most 0.008 R and yaw error at most 0.006 rad. Across the final maneuver, including the placement checkpoint, the world excursion from the target must never exceed 0.01 R at sampled frames. The raw world position is scored from the integrated base coordinates and the body-fixed payload offset.

## Cohort

| Seeds | Noise σ | Count |
|---|---:|---:|
| 2181000–2181047 | 0.00001 | 48 matched pairs |
| 2182000–2182047 | 0.00001 | 48 separate branched trees |
| 2183000–2183031 | 0.0001 | 32 matched pairs |
| 2184000–2184031 | 0.0001 | 32 separate branched trees |

Gaussian noise uses radians and normalized motor units. Each pair has distinct masses, stroke gains and link centers, with cargo fractions 0.14 and 0.45. Within pairs the generalized actuator laws, tasks, pickup times and noise draws are shared. Each controller runs independently and never sees the paired run. Score the maximum difference of their commands, observations and true yaw and slide histories at 400 Hz, accounting for unequal lengths. Report counts below $10^{-7}$ for each and both-member successes. Never pool twins as independent samples. The branched trees have independently drawn fractions and no matched partner. Small development seeds informed the protocol.

## Matched continuations

The two stages allow up to eight 7.25-second loops each after the initial blend and settling. Compare the following continuations from identical post-placement states and matched noise streams. All use the same fitted law, actuator range, loop selection and feedback at the end of each loop.

* `lift` integrates the heading change along the shape path and compensates the predicted rotation and estimated drive lag. It reads one heading per loop after discovery and one after the initial blend.
* `blend` interpolates the predicted net turn smoothly between the same nominal endpoints using the same null-space loop and lag lead.
* `servo` instead updates compensation from measured heading and filtered angular rate at 400 Hz. Its loop selection still uses the model.
* `lag` uses the integrated trajectory without reference lead.

Count all decisions, exact event indices, paired and branched completions, peak excursions, terminal performance, maximum cargo coefficient error and feedback reads. Keep all failed cases. Report behavior at both noise levels and distinguish finite-frame checks from continuum statements. Archive survey observations, scoring trajectories and turn feedback. No manual retries or draw replacement. Existing complete rows can be reused after interruption.
