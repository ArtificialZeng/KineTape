# Weave · First delivery with one unknown grip

Freeze this local protocol, policy, evaluator and seed ranges before scoring. Development used small seeds under 200. Use the exact dynamics of [Recoil](../recoil/PROTOCOL.md) with **one direct pickup on an unknown link**, continuous encoders and no initial load on the root. No receipt at a known point, paired poses, second grip, object sensing, drive forces, measured base position or inertia matrices. One prescribed empty multisine, one pickup, one continuous loaded record through to completion. The 500 Hz input includes encoders at every sample with 1 microradian SD, exact base attitude and the same biased simulated interval-average specific force as Recoil. Setting the command stream to home at the end of the empty sweep and perfect attachment at that pose are available primitives. The policy knows the free-floating revolute class, port count, clock and a 20 mm displacement goal in pickup-frame axes. There is no external impulse during either motion.

| Family | Start | Bodies | Hinge count | Physical difference |
|---|---:|---:|---:|---|
| primary | 2331000 | 96 | 6 | Hidden spring shift in the first 0.39 s |
| noise | 2332000 | 40 | 6 | Sixfold accelerometer noise |
| fixed | 2333000 | 24 | 6 | Fixed load without slider or shift |
| nine | 2334000 | 24 | 9 | Larger trees, same estimator |
| serial | 2335000 | 16 | 6 | Load on the terminal joint of a pure chain |

Use acceleration noise SD 0.001 m/s² except on noise. For every sliding case change the slider's spring rest coordinate by a uniform 6–12 mm once at a hidden tick between 70 and 195 after pickup. Spring, damping and inertia govern the resulting motion. Slider direction is random in the unknown link frame. The controller gets neither the time nor the direction, amplitude or dynamics of the change. Do not select cases by reachability.

## Measurement and action schedule

Measure one simultaneous empty stroke over max(1700, 48 n²) ticks plus 450 ticks to settle. Use a quadratic expansion for ancestor selection then refine at most five nearby consistent trees by fitting the full rotations. Reject empty residuals above 6 micrometres under the temporal filter. The load estimator works in each candidate mount's moving frame. Compute the mass coefficient strength by residualizing against the fitted nuisance columns. Inspect prefixes ending at 300, 455, 580, 695 and 835 ticks. A valid fit has fraction in (0.04, 0.65), projected residual below 8 micrometres and strength above 10⁻⁵ m. Commit on adjacent valid fits with the same path and mass fraction difference below 0.004. Otherwise withhold.

Share the first 600 ms of loaded data and the entire empty run. The **early** arm adds a bounded displacement toward the goal to its ongoing mixed command as soon as a fit is valid, while still testing the next prefix. The **late** arm waits for commitment. Both then use the same geometric updates, inertial feedback and at most nine 910 ms command/settle intervals. Both stop at estimated 3D error below 0.48 mm. Count every branch from the actual pickup pose. The comparison changes the early command and can change the fit, stopping time and all subsequent states. No action resets.

## Endpoints

Primary outcome is early-arm **declared completion within 1 mm actual 3D error** over all 96 primary bodies. Count every refusal, exhausted budget and false stop as a failure. Report exact binomial 95% intervals and paired early/late delivery discordances with an exact two-sided binomial test. Predefine distance to goal at 910 ms, before any post-commit stroke, for the temporal comparison. Report paired differences and number closer, with ties identified. A gain in early progress alone cannot establish better final accuracy.

Separately report full parent map, exact ordered load path, mass fraction error within 0.01, folded slider-axis angle and the conjunction of tree, path, fraction and delivery. At 910 ms on the same early-arm record compare projected inference with ordinary rigid regression, using path and fraction jointly. These prefix estimates are diagnostics regardless of commitment. Include fit availability and report medians conditional on availability, never on success alone. Compare false stops with a diagnostic veto that adds three times an estimated accelerometer contribution to the estimated error and requires their sum at most 1 mm. Estimate noise from the last 80 empty samples. The veto does not certify arbitrary model errors.

For the serial group specifically count refusal, distinguishing empty failure from rejection after loading. A zero coefficient strength under this observation equation is a reason to withhold the mass estimate. The experiment does not test general impossibility using other sensors. Publish all groups, raw data, failures, analytic assumptions and sample-time costs. Simulation time excludes solver wall time.
