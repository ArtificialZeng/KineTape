# Tempo · Hidden failures during sensing and control

Freeze this plan, generator, policy and evaluator in Git before opening the fresh cases. Development used seeds below 100. This is internal version control. No cross-body training. No geometry or failure message is passed to the controller.

## Bodies and observations

Use 72 bodies, 24 each with 4, 6 and 8 ports. Seeds 2424000–2424023, 2426000–2426023 and 2428000–2428023. Each has a free asymmetric hull, independently placed axisymmetric rotors with arbitrary axes, independent drive gains and passive bearing damping. See [airframe.py](airframe.py) for the exact distributions. Rejection sampling conditions on a reduced inertia minimum above 0.00004, coupling norm below 0.4, nominal angular speeds within [6.5,27.1] rad/s and maximum absolute effective axis correlation ≤0.90. Bodies are mathematical inertial systems without collision geometry, travel stops, gravity, external torques or bearing changes. They start at rest at identity with a 25–165° goal about a random axis.

Allow a total of $4n-2$ requested attitude readings, including identification and stopping. The controller gets the port count, initial pose, goal, command interface and family bounds. No angular rates, encoders, inertias, axis labels, delivered torques, cut times or outcome fields. Each reading is perturbed by a random rotation of 0.0002 rad in an independent uniform direction. Paired runs share the noise stream by observation index. A stroke drives one motor at +1.8 for 0.85+x seconds, then −1.8 for 0.85 seconds and coasts for 0.4 seconds. |x| ≤0.51 seconds. MuJoCo RK4 takes 1 ms steps with shorter steps exactly at torque changes and failures. No physical reset within a trial. Failure permanently removes the motor torque and retains passive damping.

## Policies

**Infer** measures two endpoint changes per newly needed port at x = −0.05 and +0.05 s. Estimate a shifted rotation curve. Solve a bounded sequence of 8, 12 or 16 alternating strokes to cancel the remaining target error and all outstanding signed inputs. Accept a measured final error ≤0.23°. If prediction disagrees with the observation beyond the model envelope, reject that pair. Test the lower numbered member with one of its previous inputs chosen toward the goal. Discard the partner if motion proves the tested port had still been available. Discard the tested member if the response rules out its survival. Both exclusions can occur on one observation. Otherwise carry the test impulse into the next plan.

**Pairs** uses the same curve, solver and budget, excludes inconsistent pairs without the extra test and tries the least overlapping remaining pair. **Scale** keeps the estimated generator but drops the rotation offset only for planning. The full curve still informs the consistency test, so failure sensing is not deliberately degraded.

## Interventions

- **Late** interrupts one torque stroke on each proposed turn using two currently live ports, until n−2 failures. Randomly choose the stroke and 8–92% of its powered interval. For the last failure always interrupt the final stroke, 1–30 ms before the end of reverse torque. Run Infer, Pairs and Scale. Use a common challenge rule and seed, allowing commands, affected ports and absolute times to differ by policy. No guaranteed fault-free correction window before the loss budget is spent.
- **Cross** removes the higher numbered port during a randomly selected stroke on that port in a live-pair turn. If the controller requests a witness on a live port, interrupt that input too. Repeat to n−2 failures. Run Infer. This challenges the diagnosis itself.
- **Clock** chooses all outages before the controller runs. Cut port 0 in [0.05,1.58] s during initial identification. Select n−3 more distinct ports and independent times in [0.5,45] s. Use identical absolute schedules for Infer and Pairs. Count actual cutoffs before termination. An idle motor need not be moving at loss time.
- **Clean** makes no cuts. Run Infer.

## Endpoints

Primary outcome is Late task success per body. Require the controller to declare arrival within the reading budget and the physical state to meet **all** criteria for each of the last 51 samples over 50 ms. Geodesic attitude error ≤0.25°, every live rotor within 0.001 rad of home, every base and rotor velocity component within 0.001 in SI units. Failed rotors may stop at other angles. No-plan, invalid, unresolved and exhausted runs count against the denominator. Also report physical passes without requiring the declaration.

Report exact binomial intervals descriptively for the fixed mixture and two-sided exact paired tests of discordant outcomes for Late Infer versus Pairs then Scale at 0.05 in fixed order. Separately report family splits, Cross, Clock, Clean, outcomes passing all four Infer challenges, count of still-live ports wrongly eliminated, wrongly rejected intact pairs, intact-pair endpoint discrepancy versus bound, reads, strokes, time, peak rates and torque interruption counts by stage. No claim of identical wall-clock costs or a hardware test. Keep the numerical planner's convergence separate from any conditional inference proof.
