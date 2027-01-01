# Crossdrive · forward protocol

Freeze the code, population and primary comparisons on a public branch before generating the two evaluation cohorts. Development used single continuations on seeds 69100–69111 and paired smoke tests on 69104 and 70691. Two development windows ran out before the goal. We added a bounded inverse kinematics search for redundant or long moves and extended the window budget for long moves. These changes precede evaluation.

## Populations

1. Take the first 36 eligible bodies from 1570800. Require six carrying axes, three spins including helices with the last drive a spin, and three slides. Absolute determinants of unit direction triples must reach 0.4 and 0.18 for spins and slides respectively. Keep every result regardless of the angular lower bound.
2. Take all 24 consecutive seeds from 1590700 with 6, 7 or 8 carrying axes cyclically. No axis conditioning or tip-type screen. Change the law on every carrying drive to two transitions in opposing directions.

Each body has 2–4 more ports. All carrying drives have unknown nonlinear maps. A matched pair differs only in the **last** map, which slows or speeds up. Draw a hidden effective goal of magnitude 0.092–0.19 on every carrying coordinate except the last, 0.19–0.224 on the last, with random signs. Give both worlds the same translation and rotation in the incoming gravity and two-chord frame. An alternative plan may choose a different solution.

Use Unfold's noisy position and velocity interface at 1 kHz and unknown independent diagonal servos. Run each identical pickup prefix once. If the loaded or static pull histories reach 0.045 in absolute motor position before the transfer, count a failed pair. Save every failure. Only the evaluator knows the true event, order, target coordinates, geometry and maps.

## Action and decision

Fit the carrying order and motion model from the pickup sequence. Try shorter feasible solutions within ±0.25 on redundant or long plans. Drive the ports concurrently with superimposed low-amplitude commands. On 101 samples every 24 ms, regress coupling, update the estimated physical coordinates and revise each motor endpoint until its scaled worst remaining travel ambiguity falls to 0.15. This threshold uses Odometer's scalar model. Require the integration allowance plus tail scaled per port at most 1, geometry risk at most 2, plausible inertia, endpoint inside ±0.5 and minimum weighted singular value at least 0.001 on every fitted window. The allowance of 0.003 per ratio estimate is empirical. Report its violations and the count of endpoint errors outside the estimated budgets.

## Scoring

Both worlds must pass, including rejection of the pull. A decline counts as a failure. All final 200 samples of the 1500 ms finish must satisfy 1 mm, 0.5°, motor box ±0.5 and distance at most 0.0004 per motor from the commanded endpoint. Report pairs and individual successes separately by cohort. Also report incorrect commitments, event and order accuracy, normalized mass, ratio and tip travel errors, time spent obtaining the revision, coverage of intervals with no reference ratio and the primary cohort's common-endpoint bound allowing the tracking tolerance. Score a perfect transmission correction at the fitted rigid endpoint separately to expose pose model error.

Primary comparisons are against the previous serial policy and against exchanging the two final commands. Report exploratory two-sided paired sign tests on discordant pairs without multiplicity adjustment. Secondary controls share the active windows and stops, giving them access to the stopping information. All comparisons force feasible endpoints through the same final servo even on model declines.

* Serial uses Odometer's proximal-to-distal measurements, including its linear tip assumption, from the same fitted plan and pickup state.
* Swapped exchanges motor endpoints across twins. Frozen executes the common fitted plan. Use each receiving body's own post-measurement state or the pickup state on measurement failure.
* Single independently regresses each port against its neighbors as if their ratios were one. Diagonal takes the square root of the measured to modeled self-inertia ratio including rotor contributions.
* Home and linear use the joint graph solve with a constant or first-order rigid coupling model. All four window ablations integrate their own estimates, extrapolating backward locally on overshoot.

This is an author-run simulation study. Time excludes computation. No physical safety guarantee or prior-art priority claim.
