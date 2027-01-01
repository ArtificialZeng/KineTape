# Keystone · Frozen test

Can the motion after the last measurement of scale teach the robot how to correct its cargo pose? Freeze this code and protocol before evaluating these draws. Development used earlier public cases and seeds below 400. No training, controller retries, world-coordinate feedback or deletion of refusals.

## Interface and score

Use the [Beam protocol](../beam/PROTOCOL.md), including its inelastic capture, planar 6–9 slide family, 400 Hz heading and encoder noise, unknown inertial package, clipped acceleration and gated internal switch. Reuse its discovery, stopping and scan. At commitment, **end both acceleration and optical input**. Thereafter the new controllers receive all noisy heading and encoder samples. The original Beam controller uses one heading per completed motion. All start from the same state and noise stream. Simulation time excludes computation.

Move the payload 20 mm in a requested world direction, restore pickup heading, then rotate by a signed 0.19–0.31 radians. At each endpoint hold 1 mm and 0.006 rad throughout 250 ms. Stay within 2 mm from the placement window through the entire turn and within 20 mm of the closed delivery segment from pickup, including identification. All 400 Hz frames count. Limit each pivot phase to eight cycles.

| Noise | Far pairs | Side singles | Tree singles |
|---|---|---|---|
| Regular | 2221000–2221031 | 2221500–2221531 | 2222000–2222031 |
| Stress | 2223000–2223019 | 2223500–2223519 | 2224000–2224019 |

A far draw succeeds only if both matched bodies succeed. Report wins and losses by independent draw within each noise level. Count all 156 draws including refusals. Show each stratum separately. Primary contrast is full-task success under stress against Beam. Use a two-sided exact paired sign test over discordant draws. Report other comparisons descriptively, including regressions. Individual bodies and repeated shots are dependent. Use those for diagnostics only.

## Arms

* `beam` reuses Beam travel, fixed model and original pivot controller.
* `chord` is primary. Refit the fixed tree jointly using all yaw integrals and only the original acceleration records. Reinterpret stored signs. Keep the last accepted fit on rejection. Reserve the last 0.90 s of each existing dwell to attempt a finite straight shape displacement that corrects position and heading together. Use the last nominal slide reference and mean of 25 yaw samples. Below 0.12 rad try the joint shot, otherwise or on failure try a zero-yaw displacement. Hold on failure. Limit each normalized change to 0.38. A subsequent steering loop starts at the new shape.
* `frozen` uses the same shot and continuation with the commitment model held fixed.
* `neutral` refits but requests only zero-yaw slides. `pinv` refits and corrects position using a two-row pseudoinverse ignoring angular recoil. Both retain the ordinary heading controller.

At each primary decision also simulate a local counterfactual holding the last command for 0.90 s from an identical state. Discard this branch after recording it. No feedback to any controller. At the last decision on each completed primary path compare predicted XY error (original and updated) to actual XY error before action. Compare final miss against passive holding. Report durations, cycle counts, physical estimates, fallbacks and failures. Archive primary sensor records, switch exposures, sampled commands, passive branches and all 400 Hz scoring paths. Derive diagnostics from double precision before archiving world traces as float32. Allow resume from completed cases only.
