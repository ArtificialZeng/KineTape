# Regrasp · Frozen design for a single object, two hands and unseen supports

Use one [Wake](../wake/PROTOCOL.md) simulated planar free flyer and one rigid payload. No auxiliary mass, external helper station, extra sensor, optical channel, second acceleration window or training. Keep the original idealized stationary payload pickup at a uniformly hidden tick between 4.6 and 6.6 seconds. Available signals are four empty seconds of biased clipped acceleration from an unknown link, normalized noisy encoders and noisy yaw throughout. Port conventions, 400 Hz clock, perfect rigid capture, the mechanism class, a target fraction between 1/7.5 and 1/2.4 and the approach envelope are known. The policy receives port count, goal, signed pivot and callbacks. It has no access to the plant.

## First task and stopping

Keep the 20 mm displacement, heading restoration and signed pivot. Use the original 20 mm tube from pickup, 1 mm and 0.006 rad over both final 250 ms windows, and 2 mm pivot guard. A requested transfer changes support at the current pose. The new gripper is on a hidden link, its open center displaced 0.5–3 mm from the initial one at home. It can close around the same payload if within 12 mm. Clamps and the switch are ideal. The evaluator projects velocities onto the receiving constraint, checking pose, linear and angular momentum and nonincreasing kinetic energy. Preserve all actual drift. No settling reset.

Infer timing and topology from two successive consistent prefixes. If the minimax endpoint spread in the estimated family is below 0.5 mm, use its midpoint. Otherwise seek a pose with predicted separation below 7.5 mm for every candidate link and scale endpoint. Switch at most once. The controller receives no mount identity. Compare weak drive residuals for every possible new path and no change. Test prefixes with additional 1, 1.5, 2 and 3 seconds of excitation. Require two adjacent agreeing link estimates, mass fraction change below 0.004 and squared residual ratio below 0.45. A strongly preferred no-change model can reject early. Refit all three intervals jointly and freeze the inferred parameters before the first goal-directed transport. Further feedback and revisions can help the primary delivery only. Report all refusals, planning failures and threshold violations as failures.

## Intervention test on the frozen body

On independent copies reset to zero yaw, home and rest, attach the same payload at the same home position to **each link never used as a holder**. Give its port index relative to the first grip to the frozen model. Draw a separate direction per seed. Require tracking of a prescribed minimum-jerk 20 mm stroke, following 25 ms lead, in 280 ms, then hold 150 ms. Predict the body's yaw in advance. Every 400 Hz sample must be within 1 mm of the timed position and 0.006 rad of predicted yaw. These are new interventions with specified sites, without sensor readings, adaptation or fitting in those copies. Record slide prediction error as a diagnostic.

Compare four policies on every such link. The main inverse dynamics planner predicts natural rotation and compensates drive dynamics. A control uses the same predicted positions and estimated delays without spring, damping and inertia compensation. Another keeps the original support model. A more restrictive task requires identically zero yaw using a straight joint path, with full feedforward. Count inability to plan as a loss. A missing committed body fails every remaining link. Store active commands, forecasts and intervention outputs. The challenge concerns new load locations on the same body, not unseen robots without first interaction.

## Population and units

Freeze before the following seeds. Development used seeds 2280000–2280109. Each chain quartet shares the Wake matched construction. Run one controller per machine. No restarts after a scored failure.

| Group | First seed | Seeds | Cases per seed |
|---|---:|---:|---|
| Uniform hidden nonroot link, regular noise | 2281000 | 40 | quartet and one random tree |
| Same, 10× encoder/yaw noise, √10× acceleration noise | 2282000 | 20 | quartet and one random tree |
| Adjacent gripper | 2283000 | 12 | quartet |
| Opposite tip | 2284000 | 12 | quartet |
| Sham, same link, no information | 2285000 | 12 | quartet |
| 2 mm goal on earlier regular chains | 2281000 | 16 | quartet |

Primary outcome is the number of regular seeds in which **all four matched chains complete the first task and pass every unseen-support intervention** with the main planner. Also report first deliveries, unseen attachments and full five-body conjunction separately. Exact binomial 95% intervals use seed groups. The short test is paired and the sham test measures withholding. Neither runs the intervention task. Individual attachment counts are descriptive because they share a body. No score for an unsuccessful trial is recovered from a later trial.
