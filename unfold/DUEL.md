# When is there enough evidence to act?

After seeing the first 80 outcomes, freeze this follow-up on 901600–901671 before running them. Use the same supplied-pose task and scoring as [the first protocol](PROTOCOL.md), alternating aligned (even) and natural (odd) with 36 each. 704118 was a development smoke test. These are fresh simulation draws from known generators. No hardware or independence of authorship is implied.

Compare these five policies on identical first encounters, sharing identical fits and rollouts.

* `legacy` uses the six-direction cutoff.
* `switch` attempts a five-direction fit below 8e-5 and falls back to six if unavailable.
* `simple` prefers accepted fits, then physical fits, then lower empirical task risk across those two alternatives.
* `home` adds a third fit when a reduced proposal is available. It allows a signed sixth factor to move away from zero while penalizing inertia mismatch and implausible principal moments.
* `active` sends the home choice if accepted and the other accepted models predict that command within task tolerance. Otherwise, given at least one proposal, take a single 720 ms waypoint. Score ten candidate offsets near halfway to the preferred command by model disagreement in predicted coupling plus 0.1 times the linear opening signal. Project offsets perpendicular to the preferred reference and gravity gradient. Refit each proposal with the actual new coupling and penalize normalized innovation by multiplying risk by 1 + half the innovation. Require innovation at most four, risk at most one and physical plausibility. Decline if no surviving fit. Count all missing results as failures.

Report both families separately, unfiltered. Primary contrasts are committed successes for active against home (value of the extra motion) and home against simple (value of the additional fit). Also show the switch and legacy controls, incorrect commitments, declines, event and order errors, visit counts and net gains and losses. Use two-sided exact sign tests on discordant pairs as descriptive, unadjusted comparisons. The extra motion costs time and samples. Test whether it buys successful delivery. Do not interpret a small risk estimate or agreement as a guarantee. Counterfactual commands for declined decisions belong only to the scorer.
