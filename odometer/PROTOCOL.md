# Odometer · paired protocol before evaluation

Freeze the implementation and endpoints before generating either cohort. Single-axis development used four mechanisms from 33090. Whole-transfer development used the first 12 eligible draws from 33090 plus smoke tests 33342 and 34055. We adjusted transmission strength and target distance after the single-axis tests to make shared solutions harder. We also replaced an extrapolation heuristic by a scalar minimax rule and removed unnecessary short sweeps. No development cases enter the tables.

## Bodies

The primary sample comprises the first 48 eligible six-carrier mechanisms from seed 1208300 upward. Require exactly three spins including helices, and three slides. Absolute determinants of unit axis triples must be at least 0.4 for spins and 0.18 for slides. This selection gives a tractable orientation lower bound and avoids nearly coplanar sets. Keep all chosen cases regardless of the bound or outcome. Generate matched twins whose middle spin has an unknown ratio that slows or speeds up. Each other nonterminal carrying drive independently has 48% probability of a variable transmission shared by the two. Ratios start at one and change smoothly outside a random core, with unknown amplitude, location and width. The final carrying drive is linear.

Use a second group of 24 consecutive seeds 1254200–1254223 with 6, 7 or 8 carrying axes cyclically. No type or conditioning screen. Change a random nonterminal carrying drive. Use a different two-stage ratio law with a partial reversal in each variable transmission. No three-axis certificate is claimed for this group.

Use Unfold's hidden servo, pickup and static pull. Require the actual motor history through both calibration windows and the pull control to stay inside ±0.045. If violated, score a failed pair. Inside this interval both transmissions and derivatives are identical, so simulate the common prefix once. Attach nonlinear coordinates through the position Jacobian in kinetic and bias forces, including the quadratic velocity correction. Share the reference target across twins. Draw a hidden effective position of magnitude 0.193–0.235 for the changed coordinate and ±0.124 for the others. Only its translation and rotation are supplied in the approach frame.

## Policy

Reuse the three competing pose fits, with no previous optional visit. Use the inferred order and target to choose drives for measurement and act from proximal to distal. Overlay independent commands on the ramp. Infer local ratios from the coupling to remaining carrying drives. Integrate them and stop each measured stroke when the worst future travel ambiguity in the scalar model, scaled by the estimated pose sensitivity, is at most 0.15. The initial decision can skip a stroke. Add the running integration allowance for the decision to send. It uses a nominal 0.003 ratio error allowance, a 500 curvature cap on the ratio, slope cap 10 and ratio range 0.5–1.5. Require each measured stroke's scaled sum at most 1, the geometry score at most 2, plausibility and an endpoint in ±0.5. These checks are empirical. Report violations of the assumed sample allowance and the final integral interval. The controller receives no gear parameters, candidate pair, axis identity, simulator state, seed or target motor vector.

## Comparisons

Require the entire last 200 ms of each 1500 ms finish to be within 1 mm, 0.5°, ±0.5 motor coordinates and 0.0004 of the committed endpoint on every motor. Include refusals, missing plans and pull alarms as failures. Use paired success, **both twins**, as primary. Report single successes, wrong commitments, missing outcomes, time, event and order accuracy. For the first cohort also count pairs with a numerical orientation lower bound strictly above 0.5°, after allowing 0.0004 tracking deviations. Cross-tabulate this subset with paired success. Report exploratory two-sided sign tests at pair level without multiplicity correction. Do not pool cohorts.

* Direct executes the nominal plan immediately, even if the previous risk check would decline. Also report the 1.25 rule from Unfold.
* Frozen uses the same measured trajectory, discards the revision and executes the original endpoint.
* Swapped hands each body the endpoint chosen for its twin, keeping the body's own pre-finish motion.
* Diagonal uses square roots of self-inertia ratios on the active windows with local extrapolation at the active stop. This ablation inherits the stopping information.
* Quiet disables the injected excitation and reruns the decision, including when to stop.

Primary contrasts are active versus frozen and active versus swapped. Force all feasible comparison endpoints in scoring forks. Quiet uses its own gate. Save proposed outcomes on declines separately. The orientation argument concerns a common motor endpoint, not every feedback policy or open-loop torque history. This is an author-run simulation. Compute time is excluded.
