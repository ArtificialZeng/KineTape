# Recoil · Finite rotations and a hidden load shift

Freeze the controller, generator and following outcomes in Git before evaluating these seeds. Development used small seeds below 100. The freeze is local, with the commit included in the public PR history. No hardware, previous training, retry or exclusion by reachability.

| Family | First seed | Count | Payload after handoff | Acceleration noise SD per sample |
|---|---:|---:|---|---:|
| shift, primary | 2311000 | 96 | Hidden slider, 9 mm rest shift | 0.001 m/s² |
| fixed | 2312000 | 48 | Rigid | 0.001 |
| noise | 2313000 | 24 | Same shift | 0.006 |
| flat | 2314000 | 8 | Planar degeneracy test | 0.001 |

## What can be seen

One free base, six permuted position servos and an unknown rooted tree of revolute joints. Random physical link parameters, noncoplanar axes in the first three groups, zero gravity, no contacts, no external wrench in each phase. Simulate filtered PD drives with RK4 in MuJoCo. The policy gets the port count, an action callback, two ideal latching events it requests and a random 20 mm goal vector in the base axes at the second latch. It knows the joint class, clock, command units, home, matched-pose ability and initial root attachment. The second attachment is hidden. No link measurements, torque, calibrated object geometry, mass matrix or world translation are supplied.

Each command runs for 1.32 seconds, including settling time. Read the final encoders and 500 Hz exact attitude plus simulated interval-average specific force expressed in the interval's initial axes, with constant unknown bias (SD 0.13 per axis) and independent Gaussian noise. The evaluator forms interval averages from differences of true velocities. This is an ideal inertial readout, with no attitude drift, sampling jitter or clipping. The policy removes bias using the rest condition. Preserve the simulator state through pickup and transfer, adding a passive slider coordinate at rest where relevant. Record residual speeds, endpoint mismatches and the pose discontinuity at transfer. No approach, contact transient or grasp acquisition task.

## Single first use

1. Measure both signs of six single-port excursions and eight mixed poses empty. Request attachment A at the base. Revisit the mixed endpoints via a different path. Stop if the seven-column design has numerical rank seven, 0.04 < estimated mass fraction < 0.70 and smallest singular value above 0.009 in SI units. At the eighth pose relax the latter cutoff to 0.0005. Otherwise withhold. Report the first three-pose estimate separately. Conditioning is a heuristic.
2. Infer the empty center, load center and mass fraction. Infer signed hinge axes and select the best of 16,807 labeled trees by empty mixed-pose center residual. Switch to B at home. Use two signs per port to estimate the active path and the displacement Jacobian. The controller has no separate signal for slip. Count every excursion and return. The task includes substantial prescribed calibration and has no transit corridor.
3. Branch the identical physical and sensor state once. In both branches the hidden spring target, where present, moves by 9 mm at the start of delivery, in a random local direction. The spring creates internal forces. The first command is the same. The main policy uses the balance equation to observe cargo motion. The paired control uses the learned rigid attachment geometry. Both use the same bounded incremental control, skip the first secant update, stop at estimated error below 0.55 mm and have at most ten moves. Only the observer used for control changes.

## Outcomes

Primary outcome is **declared completion with actual final 3D error at most 1 mm** on shift, against the paired rigid estimator. Report successes over all independent bodies, exact 95% binomial intervals and two-sided exact paired discordance test. Budget exhaustion and withholding count as failures. False completion means a stop outside tolerance. The goal is relative to the actual cargo center at transfer. No orientation or trajectory requirement. Show fixed and high-noise performance separately. Count refusal on flat.

Secondary diagnostics include exact parent map, exact carrying path and holder, estimated mass fraction within 0.01 absolute, sign-sensitive axis angles, the conjunction of tree, path, holder, mass and delivery, first-action observation error and estimated shift vector error, visit count, delivery steps and sampled travel. Continuous diagnostics are conditional on availability, with no filtering by success. The 9 mm internal shift and the world displacement of the payload are different quantities. Do not claim global identifiability or extrapolate to arbitrary hardware.
