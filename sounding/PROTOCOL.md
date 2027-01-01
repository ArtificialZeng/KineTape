# Sounding · Prospective matched evaluation

One unknown planar free body, one unlabelled inertial sensor, one first pickup. The task is to place a stationary load 20 mm away from its initial world position along a random compass bearing, recover the pickup yaw, then turn in place by a signed 0.19–0.31 rad. World XY is never observed. Yaw has a known world reference. The simulation starts from rest, with one ideal inelastic weld at an undisclosed 400 Hz tick from 4.6 to just before 6.6 s. No planar external force or torque, grasp search, collisions, hard travel stops or contact solver. The latch is a fixed point on the cargo-bearing body.

## Sensor contract

The policy knows the planar sliding tree family, number of labeled motor channels (6–9), timebase, dimensionless command bounds and sensor units. It receives the goal, signed turn, noisy yaw and normalized motor positions. A co-oriented two-axis inertial package is rigidly attached at an unknown offset to an unknown link. Readings model triangularly averaged world acceleration in the center sample's body axes, computed by second differencing the simulated world trajectory of that material point. The most recent reading is centered one sample back. This is an ideal bandwidth model with known gain and axes, unknown constant body bias, white noise and no clipping. It differs from a raw hardware IMU. There is no direct velocity, translation, cargo pose, topology, event flag, noise level or mass input.

The policy can request **at most one** noisy scalar distance from the package to the latch. It decides from the inferred geometry whether to make this request and can first move its slides. No second measurement, external tracking or reset. All methods use the same initial multisine excitation through pickup. Starting at 6 s, check adjacent one-second prefixes until 13 s. Require repeat event, sensor link and tree decisions and a task sensitivity check. There is no confidence guarantee. Count all gate refusals and all ambiguous ranges as incomplete.

## Cohort and scoring

| Seeds | Draws | Noise |
|---|---|---|
| 2191000–2191039 | 40 serial pairs, two sensor locations | Regular |
| 2192000–2192039 | 40 independent trees | Regular |
| 2193000–2193023 | 24 serial pairs, two sensor locations | Stress |
| 2194000–2194023 | 24 independent trees | Stress |

Regular Gaussian noise has standard deviations of 0.00001 radians and normalized slide units, 0.12 m/s² per acceleration channel and 4 mm in the range. Stress multiplies position and yaw noise by 10 and acceleration noise by √10. Range noise stays fixed. The random constant accelerometer bias has standard deviation 0.3 m/s² per component. Development runs used other seeds.

Each serial draw generates two distinct bodies with fractions in [0.16,0.22] and [0.31,0.40], matched drive dynamics and the same tasks and noise draws. In the far placement the sensor is on the link opposite the latch. In the side placement it is on a uniformly chosen other link, including the latch body. Repeat independently for each placement using identical mechanical specimens. Only the instrumentation changes. The independent trees have arbitrary sensor links. The 320 runs correspond to 192 distinct bodies and **128 independent draws**. Report the two serial placements separately. Do not pool repeated specimens or count twins independently.

Score both checkpoints at every frame over the last 250 ms. Position error must be ≤1 mm and yaw error ≤0.006 rad. During the final turn, including the placement checkpoint, the cargo must remain within 2 mm of the target at all 400 Hz samples. Use the integrated world position in the simulator. Each checkpoint allows eight steering loops. The transition into a measurement or delivery pose takes 3 s. No path constraint applies before placement. An individual pass requires both checkpoints and the guard. A serial pair passes only if both members pass.

## Comparisons

For each inferred need for a range, fork the same discovery state, with identical scalar range noise, and compare four one-read continuations.

* `active` selects the largest worst-case range derivative over the origin and all sign corners of the ±0.38 reference box. It checks the measured position again before requesting the range.
* `random` uses a random sign corner of that same box with identical timing and transition law.
* `home` settles at the zero reference with the same timing.
* `instant` reads immediately at the end of discovery, saving 3 s.

A direct decision without ranging is shared by all policies. Compare overall pair success, active-only and control-only successes, and reasons for failure. Report exact sensor link, tree and event recovery, requests and metric parameter errors separately from motion success. Include no-range lower bounds for far pairs from their hidden fractions. Compare full discovery histories of far twins, with position and IMU gaps, length mismatches and differences at the chosen read pose. Numerical agreement is distinct from the analytical claim about arbitrary feedback. Save the full noisy discovery records, measurement data, 20 Hz primary references and motion, the final 100 placement frames and 400 Hz turn trajectories. No draw replacement or tuning after the freeze. Reuse complete per-seed files on resume.
