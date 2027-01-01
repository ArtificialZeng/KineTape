# Spindle · Evaluation plan

This is an author-run simulation. The public branch fixes the controller, generator, seeds and scoring before running the cohort. Pilots used seeds 0–11 and unit tests use small seeds. Pilots informed noise levels and tolerances. No third party holds a test set.

One run comprises two six-second half turns, empty then loaded. The prescribed dock happens at rest at the boundary. The policy receives the number of slide ports, one complex target, the noise specification and a callable that returns one base effort sample per commanded position, velocity and acceleration triple. It knows the family, the yaw port, motor range, clock, dock time and ideal tracking assumption. It has no joint ordering, gains, geometry, inertial parameters, payload size, destination port, endpoint feedback, seed, dynamics queries outside the executed trace or training. The probe waveform is shared by all bodies of a size. The terminal command and decision time are adaptive.

Each run should simultaneously move the carrying tip by the target and all idle tips by its negative, in the frame of the pickup radius attached to the rotating base. The error metric is the maximum Euclidean endpoint miss across all tips divided by the pickup radius. Score exact parent vector and carrying tip, continuous slide vectors and link-to-cargo mass ratios, count of authorized deliveries, errors above 0.008, and abstentions separately. Declines count as incomplete. Report bounds at decision, sample counts and any bound violations. Also score two readouts on the same already-observed prefixes.

* Bypass the width test at the first fully resolved in-range plan and measure its ideal endpoint error. This is a diagnostic of the stopping decision.
* Use 0.35 times the target and report the earliest prefix that would authorize it. The solution, its error disk and commanded amplitude scale linearly with target magnitude. This counterfactual needs no additional dynamics.

For regular trees use 256 seeds from 1941300, alternating unrestricted axis frames and a randomly rotated orthogonal grid, with Gaussian effort noise σ = 0.0001. For high noise use 64 fresh seeds from 1942300 with σ = 0.004. Each has 7–12 shuffled slides and 2–4 tips, with two nonparallel exclusive slides per tip for reachability. The estimator gets none of these sampling ranges. Express noise relative to observed effort variation as well. There are six opportunities to commit after pickup. Simultaneous nominal confidence is 99% **per machine**, conditional on the signal and noise model.

For 32 fresh seeds from 1943300 use two balanced four-slide worlds per seed, the same target and noise sequence within each pair, σ = 0.0001. Move just the attachment of the idle slide. Count pairs with both deliveries, evaluate swapped actions, and compare the tolerance with the analytic worst-case error floor |Re(goal)|/3 for any shared command. Pair members are dependent.

The simulator prescribes motion and computes inverse dynamics. It has neither tracking dynamics nor contacts. These tests do not establish a hardware failure probability. Archive every effort series, including declines, and every decision. No resampling failed cases.

