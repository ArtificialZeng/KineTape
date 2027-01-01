# Echo · forward evaluation plan

Freeze source and comparisons on a public branch before generating fresh bodies. The 60 Crossdrive records and seeds 69100–69111 were available for development. We examined earlier failures, tried a second loaded replay, removed the extra motion, and developed on individual motor ripple including magnitudes 0.08, 0.15 and 0.30. Seed 69104 served as an end-to-end smoke test. The development replay below is separate from forward evaluation.

## Question and cohorts

Can actively matching the motion before and after pickup recover an unfamiliar body's motion law in the presence of hidden position forces at the same measurement duration?

- Individual ripple, all 32 seeds from 1823200. Each port has a fixed sinusoidal effort of its own position.
- Coupled ripple, all 32 seeds from 1831400. Apply the same class of potential in a random orthogonal basis unknown to the controller. No development on this basis.
- Clean reference, all 16 seeds from 1851100. Set the extra effort to zero.

Within each group cycle through 6, 7 and 8 carrying axes plus 2–4 additional motors. No axis-type, rank or condition screen. Use Crossdrive's two-stage nonlinear laws on every carrying drive and alternate the terminal law between bodies. Draw one six-dimensional goal as in its varied group. A trial here is **one** robot per seed, shared by policies. There are no terminal-axis twins in the fresh groups.

Write the hidden torque as the negative gradient of a sum of periodic potentials. Each component has a random phase, spatial frequency 115–220 per motor unit, and amplitude 0.075–0.15 in effort units in both disturbed groups. Include that field during detection, the equal static pull, measurement, transfer and hold. Keep all rows. Count a failure if the actual prefix leaves the common identity range ±0.045 for either measurement policy or the pull.

## Equal-duration comparison

Each policy receives its command history, 1 kHz noisy positions and velocities, port count and translation and rotation in the incoming motion frame. Neither the disturbance nor any body metadata are exposed. The free approach, event, bridge and observation noise stream are shared across alternatives. The loaded measurement is 1770 ms for every method. The adaptive version updates its feedforward command every 24 samples. Include the full loaded stroke even if a fit declines. Only the evaluator forks states.

- Echo fits the incremental wrench from differences between nearly matched trajectories and refines the inferred twists against the finite rigid equations.
- Passive uses exactly that estimator, with simple command replay in place of online compensation.
- Polynomial uses passive records and augments the free inverse dynamics with additive powers 2 through 8 of all motor positions for each output. It can model individual smooth forces but omits position interactions.
- Previous uses the published Crossdrive pose fit on the passive stroke. All approaches use the same downstream graph algorithm and empirical commit criteria, with their respective uncertainty estimates.

Require no pull alarm, commitment, and the final 200 samples of the 1500 ms servo response all within 1 mm and 0.5°, motor box ±0.5 and 0.0004 per motor of the endpoint. Rejecting, missing or timing out counts as failure. Also score every available in-box endpoint in a separate continuation even on declines. The primary comparisons are Echo against passive and polynomial by seed within each disturbed group. Use two-sided exact sign tests on discordant outcomes, exploratory and unadjusted. Report the clean group separately, without a claim that matching should win there.

Report successful deliveries, wrong commitments and noncommits, forced physical successes, pickup time, pull alarms, inferred carrying order exactly and up to runs of commuting slides, and post-400 ms RMS position and velocity mismatches. On fitted models report mass divided by reference stiffness, maximum absolute angular scale error and ideal pose success under perfect transmission correction. Score against simulator truth only after inference. Compare medians of per-body RMS gaps. Report time in simulation excluding computation.

## Development replay

Revisit the eight previous wrong commitments only with Echo. Use seeds 1571753, 1572364, 1590703 and 1590715 with both original terminal laws, no extra torque. The goal, approach, pickup and random streams are from Crossdrive. Confirm against archived targets. The loaded commands are deliberately different. Never pool these results with the forward cohorts.

This is an author-run simulation. Claims concern this pickup interface, assumed kinematic family and specified force fields. No physical hardware or safety claim.
