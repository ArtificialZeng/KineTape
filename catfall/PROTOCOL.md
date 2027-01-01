# Catfall · Protocol before the cohort

All trials use MuJoCo forward dynamics. A robot pivots on an unpowered vertical bearing. Its only actuators are delayed spring-damper drives on horizontal slides. The simulator reuses the empty and loaded model generator from Spindle. No positions, speeds or accelerations are prescribed. A stationary cargo rigidly attaches to a moving leaf. An ideal inelastic impulse conserves generalized momentum at the transition. The instant is hidden, uniformly selected on the sample grid in [4.7, 6.7) seconds. The controller receives only the port count, a signed two-component task, a desired absolute bearing angle, and noisy sampled yaw and motor positions. It knows the family, yaw channel, zero initial angle and rest state, clock, and normalized command limit. It receives no velocities, forces, noise level, body parameters, pickup time, contact flag or task-space feedback.

Each bearing sits on a planar tree of 7–12 shuffled slides, one common slide ancestor, 2–4 leaves and two nonparallel exclusive slides per tip. Alternate arbitrary axes with randomly rotated orthogonal grids. Commands are limited to ±1. Real travel is recorded and can overshoot. Drives have hidden per-port delays of 0–7 frames, stiffness 1900–4200 N/m and damping 68–124 Ns/m. Integrate four RK4 substeps per 400 Hz output. Task time excludes computation.

The goal uses the cargo's actual radial vector at attachment in the bearing frame. From those capture positions move the loaded tip by the requested complex fraction of this vector and all idle tips by its negative. Steer to a signed absolute heading of magnitude 0.32–0.61 rad. Score all of the following.

* Every tip stays within 0.8% of pickup radius and absolute heading error stays within 0.006 rad throughout the final 250 ms.
* During steering from the last 250 ms of approach settling onward, cargo deviation from its desired position in the bearing frame never exceeds 5 mm. This does not constrain the earlier survey or transfer.
* Separately score exact capture sample, parent array and carrying tip, per-link mass ratios and slide vectors. Correct task completion does not erase structure errors.
* Compare two continuations of the identical post-approach state. Both use the same inferred geometry, clearance-normalized curvature optimizer, geometric phase calculation, feedback and budget of eight turns. The main rule freezes every carrying reference. The alternative permits cancellations in the learned two-row cargo Jacobian null space. Also score heading before turning. Report the paired split, endpoint-only performance, excursions, number of turns and duration. Count all abstentions as incomplete on free bearings.
* The heuristic gate checks once per second at 6–13 s. It requires a detectable impulse, two matching consecutive event and tree estimates, plausible decay, an in-range action and a combined local uncertainty and past-policy discrepancy of at most 0.008. The gate has no finite-noise coverage theorem.

| Group | Seeds | Sensor standard deviation | Test |
|---|---|---:|---|
| Main | 2061000–2061127 | 0.00001 | Free bearing |
| Noise | 2062000–2062063 | 0.0001 | Free bearing |
| Drag | 2063000–2063031 | 0.00001 | Hidden viscous bearing damping sampled uniformly in [0.00045, 0.001] N m s/rad |
| Shock | 2064000–2064023 | 0.00001 | An internal slide impulse of 0.45 N s instead of a pickup |

Noise values apply independently in radians and normalized motor units. For drag, the terminal rest requirement is incompatible with the continuum dynamics. Count positive drag classifications, abstentions and commitments. Separately force the declined steering plan where one exists and measure heading drift over 18 seconds with references held. For shocks count false authorizations. No retry of a difficult draw. Only resume missing rows after interruption. The score files, position tapes and diagnostics will be published. Development used small seeds. This is an author-run comparison.
