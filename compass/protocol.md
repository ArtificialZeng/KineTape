# What can the arm still be carrying?

Freeze before running seeds 112000 + 6i + j for i in (0,1,2,3,4,6,7), j = 0…5. Development used saved Reach data and checks on 8112 and 8114. The latter two preceded a change requiring evidence of displacement before correcting. Development cases do not count.

## Encounters and interventions

Use the [Direct first encounter](../reach/protocol.md) without changing its actions or gate. Odd j uses an oblique pickup, even j a vertical one. Use one common prefix per seed through deposit and the first mass and position estimate. Keep every seed, including exceptions and refusals. The evaluator also continues refused models for a separately labeled diagnostic. No reset or sensor privileged by a method. A shared command can be simulated once.

After pickup, compare two physical continuations, each with a free box on the tray. Both receive the same 20 ms lateral push at a uniform time between 0.28 and 1.23 s. In Bias, one uniformly chosen drive additionally develops a constant unreported signed effort of magnitude 0.06–0.18 in port units, sampled uniformly and applied to the plant at the onset of the push through the hold. The actuator readout remains the noisy command. The controller knows the plate support square, permits one arbitrary bad row and receives neither the perturbation schedule nor the true cargo position. The plate is 360 mm across. Centers outside its square are excluded by the estimator. The effort change affects motion. It is not a guarantee that the other equations are accurate.

## Decision

At 260, 310, …, 1510 ms in nominal transit take the last 160 ms of noisy joint positions and efforts. Subtract estimated empty dynamics and the estimated mass times the zeroth load column. Use the last two of the five [weighted summaries](../tray/moving.py), averaged. Retain only the two horizontal moment columns multiplied by the first mass estimate. Per-port tolerance is 0.002 plus three times that port's RMS empty prediction residual during first sensing. These widths are heuristics and no Gaussian or coverage guarantee is assumed.

Compute the smallest enclosing disk of every supported center satisfying all but at most one strip. Empty set means model conflict. If all candidates lie within 4 mm of the original estimated local center, keep the plan for now. Otherwise correct once if the estimated center has moved by more than its radius plus 1 mm and the larger of the last two radii plus the distance between centers is at most 4 mm. Wait otherwise. Only two consecutive nonempty windows can trigger a correction. The remaining 1 mm is a heuristic reserve for execution. No claims of robustness to future motion after a decision.

- **Strict** uses the first such correction. At 1510 ms accept a keep decision, otherwise decline if still waiting.
- **Adaptive** is identical until a decline. Then use Trim. This fallback does not certify sufficiency.
- **Late** uses the final window and its immediate predecessor, with the same fallback, regardless of earlier decisions.
- **Trim** at 1510 ms minimizes weighted squared residuals after deleting the best single port. **All** retains every port. Both use the same planar data, weights and a 1 mm shift trigger.
- **Legacy** uses the original constrained ten-parameter fit and 5 mm trigger at 1510 ms.

Same single correction budget and terminal time of 1.84 s for all. Sensing and controls use simulation time and ignore computational latency. Record the nominal stream even after a policy has committed. Future observations on that stream cannot affect a committed policy.

## Outcomes

Primary comparison is Adaptive vs Trim and Legacy for each condition. Count complete successes out of 42 in each, including earlier gate refusals as failures. Require exact order, pickup at most 2 mm, relative mass error at most 5% and peak combined cargo XY and plate height error at most 5 mm from arrival throughout the 200 ms hold, sampled every 0.5 ms. Report both-condition success per seed, gate-forced scores, delivery errors on available continuations, decisions before the last clock, Strict outcomes and fallback counts. Audit the true local coordinate against the strips at Strict acceptance. Report model violations even if delivery succeeds. The two branches for one seed are paired, not independent trials. No external replication, tuning on the primary trials or claim that one drive step models all physical faults.

