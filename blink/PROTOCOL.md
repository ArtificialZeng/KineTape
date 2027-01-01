# Blink · Four interruptions during a single unobserved turn

Freeze these simulations, policy and plan together in Git before opening any of seeds 2411000–2411063. This is internal versioning. Development used small seeds under 100. Previous Chorus scores are known. The unit is one generated mechanism and its target, with eight paired interventions. No training across mechanisms or queries of the physical plant during planning.

Use MuJoCo RK4 at 1 ms. Six concentric spherical rotors (spin inertia 0.0002 kg m² apiece) on a spherical free base with spin inertia 2–5 times that value. The axes are two random orthonormal triads, accepting a largest absolute pairwise dot product below 0.88, then shuffled and independently signed. Viscous drag is 0.012–0.016 N m s and independent torque multipliers are 0.7–1.3. Zero initial rates, identity initial attitude, no external torque, no angle limits. A random 25–165° turn with uniform direction. The controller knows the type, bounds, initial attitude, port count and desired rotation. It sees no axes, individual inertias, damping, gains, rates, joint angles, cut times, fault labels or trajectory observations besides explicitly requested attitude snapshots.

Play one port at a time. Each command lasts 0.2 s, then all applied torques are zero for 0.4 s. Passive damping remains on after power loss. Commands stay below 5 in magnitude. A cut permanently removes only the motor torque, even within a pulse. Time continues without any reset across all stages. The controller probes a new port with a 0.4 command and reads attitude. It restores the signed impulse during the same block. It takes one further reading after each nonfinal block, stopping when the measured gap is at most 0.15°. No reading after the last block. Sensor noise is an independent random direction of magnitude 1 microradian per snapshot unless specified. No external signal tells it when to read.

## Primary comparison

Use four prescheduled permanent torque cuts. For each of the three disjoint pair blocks, choose one of two conjugating pulses uniformly and cut that port 10–90% of the way into the pulse. Do this again during the pair linking the surviving members of the first two blocks. Determine times from the nominal gate lengths and hidden geometry before executing any policy. Round to the nearest integration tick. Use the identical physical cut schedule across paired policies. Report the number of cuts that actually interrupted a nonzero command. The selector is deliberately adversarial, aware of the algorithm and independent of the sensor noise and outcome.

- **Four** uses the latest measured residual rotation and the entire cross product of the two groups.
- **Ignore** uses the same sensing, stopping rule and gate lengths. It estimates fresh columns by the actual attitude increments, but when synthesizing a correction it assumes the preceding unsuccessful blocks had no net rotation.
- **Single** uses the actual residual but tries only the first pair between the two groups. This changes length, so cuts scheduled later may not occur.

Require all last 51 samples over the final 50 ms to satisfy all three conditions. Attitude error ≤0.25°, every live rotor within 0.001 rad of its own starting coordinate and every base and joint velocity component ≤0.001 in SI units. Failed rotors may stop at another angle. Count invalid outputs as failures. Report success counts, exact binomial intervals and two-sided paired discordant-body tests of Four against Ignore then Single, in order at 0.05. State the limitations of the generator and internal controls.

## Secondary measurements

Report cost, worst errors, terminal rate and shape deviations, calibration count, check count and interruption count. Also run the full controller on five stress or reference conditions with the same bodies and goals.

- Random chooses four distinct ports and independent failure times uniform over the first 35 slots. A stopped controller may finish before a scheduled cut.
- Prefix schedules four distinct cuts during the first 200 ms of the first calibration command. A cut on an idle port need not cause motion.
- Clean has no cuts.
- Noisy uses the four main cut times with 0.0002 rad measurement noise.
- Unequal applies those cuts with alternating ±3% deviations in per-port damping. This breaks the common time-constant model.

Report every body, no selective replacement. A separate ideal observation-count theorem counts exact rotation snapshots for known generators. Unknown generators cost additional measurements. Numerical simulation and a continuous-mechanics error estimate do not establish a hardware result.
