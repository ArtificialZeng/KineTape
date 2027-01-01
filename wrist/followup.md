# Preregistered within-repository follow-up on carrier calibration

Freeze code and this plan before generating 118000 + 5i + j, for the same i and j as [study A](protocol.md). These are 35 fresh instances of the same generator. Keep all attempts. This second experiment is reported separately. It was designed after seeing the first study and its failures on 117013 and 117019.

## Development evidence

On the 34 loaded study A packets we retrospectively modified the fitted axes, recomputed the effective dynamics using only the later approach, and replayed decisions on existing measurements. In early development we inspected the two misses and several other cases while comparing fit windows, projection models and weights. The joint fit with an effort scale of 0.0005 lowered the maximum active direction error in 30 of 34 records and ideal command error in 25. This did not run a new physical motion. See [all exploratory outcomes](calibration.json). The separate [order-free bound](bounds.json) is also a post-hoc ideal kinematics analysis on study A.

## New experiment

Keep the original controller through the first loaded hold. Share that entire physical prefix before branching, with no controller access to other branches. Every policy uses the original gate, active tilt design, ordered rotation solver and physical hold checks. Each recomputes its own subsequent inclinations, stopping time and action. Only the calibration differs.

* Original uses the frozen carrier fit, whole-approach dynamics and initial lever estimate.
* Recent keeps the same geometry but estimates carrier dynamics from approach tick 680 onward, then re-estimates tare and lever from the shared pickup.
* Joint also refits the carrier geometry on the marker plus a variable-projection loss on unseen motor effort. For any geometry project out the linear angular coupling, armature, damping and constant term. Combine marker residuals scaled by 0.00003 m and projected efforts scaled by 0.0005. Use 168-tick windows every 60 ticks after tick 680 and at most eight Levenberg–Marquardt function evaluations. Then apply the same dynamics and lever estimation as Recent.

Primary outcome is strict pass under the unchanged study A criteria. Report paired wins and losses versus Original and Recent. Secondary outcomes include physical delivery, spatial strict passes, exact active order, extra tilts, observed errors exceeding the predicted radius, hold orientation errors on completed transfers, and the maximum unit-direction chord error per body across its true active axes before gravity correction. Calculate the latter whenever all those ports are present among the wrist candidates. Report shared counts and the number with lower error. No change to study A scores and no independent replication claim.
