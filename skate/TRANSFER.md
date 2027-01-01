# Follow-up · Can a step detector survive a gradual change?

This is a separate experiment designed after the main [protocol](PROTOCOL.md) and its results. Development used small seeds below 300. Initial pilots exposed failure of a single-step fit on distributed changes, including failures of a short-window nonnegative fit. Freeze the revised controller and these seed ranges in a separate commit before the new test. Leave the earlier 256 records unchanged.

Use 128 new six-hinge tip bodies with seeds 2365000 through 2365127 under the same sixfold noise, initial spring change, guide decision, stopping and sampled hold criteria. Assign conditions by a shuffled list with RNG seed 23591. The controller receives no condition indicator, timing or duration. On each body compare two controllers sharing one prefix and the entire first corrective motion. Keep the original detector fixed in the step arm. Give the other arm a choice between the same single-step response and a signed sum of positive increments, conditional on the measured trajectory. The sum may only have one sign in each correction. Both arms may revise again in later corrections. A withheld prefix counts as two failures.

| Condition | Bodies | Subsequent spring reference |
|---|---:|---|
| slow | 64 | 12–49 monotone increments at 10 ms spacing with gamma-distributed weights, random sign and total 4–13 mm |
| jump | 32 | One abrupt signed change as before |
| steady | 32 | No subsequent change |

The second perturbation, when present, is inside the first corrective motion. For slow it starts at a random tick from 45 through 425 minus five times the increment count. The fit uses a different grid (6 ms) and does not know this interval or distribution. The first change during identification remains sharp in every case. The slide itself follows second-order dynamics in all conditions.

Primary follow-up endpoint is declared success within 1 mm throughout the sampled hold in slow, including a two-sided exact binomial comparison over discordant pairs. Report jump and steady results separately. Among applicable records report vector RMS error over the 455-tick commanded reference-change profile and final net vector error, including missed changes. The estimates use data through the end of that correction. They reconstruct the hidden reference history retrospectively for subsequent control. Count any accepted revision in steady as a false alarm. Retain all cases. This follow-up cannot establish generalization to arbitrary dynamics, non-monotone force, sensor drift or unannounced changes after stopping.
