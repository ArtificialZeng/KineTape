# Spindle · Second experiment

The first policy abstained on all 64 high-noise machines. Their recorded prefixes informed a second method. Those machines now count as development cases for the second method. The frozen original scores stand.

The point estimator in [refit.py](refit.py) proposes one discrete graph and fits both sweeps jointly subject to the exact mass and kinematic identities. It compares ordinary minimum command norm with a plan that minimizes propagated linearized tip variance. Discard candidates outside the command range. Choose the smaller maximum over tips of predicted residual plus three times the largest local standard deviation. Commit if that number is at most 0.008. This diagnostic **does not** have the finite-record guarantee. It assumes the proposed graph is correct and ignores model curvature and selection.

The decision uses only 1680 loaded samples following the original empty record, a fixed horizon. Keep the same dynamics, tasks, waveforms and tolerances. Compare with the original confidence test on the identical prefix at that horizon. Retain both in-range candidate endpoints for paired comparisons.

* Report retrospective proposals for the 64 development histories separately.
* Execute 128 fresh trials from seed 1951300 at σ = 0.004.
* Execute 64 more from 1952300 at σ = 0.012.
* Alternate random and orthogonal frames within each cohort. Include all misses, incorrect structures, abstentions and risk underestimates. Count deliveries and measure maximum tip error. Compare both plans only on cases where both are available.

This follow-up is frozen on the public branch before generating the new trials. It is an author-run test.

