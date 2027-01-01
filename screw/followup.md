# Follow-up · Estimate the noise level from the reach

The original 40 high-noise encounters exposed a failure of fixed singular-value thresholds. Those records were available during development of this estimator. Commit and push this protocol and the follow-up implementation before observing seeds 130000–130079 (10× noise) or 130080–130119 (30×). All attempts count. No second drive on the same seed.

Use the identical plant, prefix stopping policy, observations, order design, effort and action gates, motor dynamics and strict criteria from [the primary protocol](protocol.md). The prefix rule retains its nominal scale so that estimators see exactly the same data. This study tests reconstruction under a miscalibrated stopping rule.

1. Compare exact all-port identification on that shared prefix. Test the frozen fixed threshold, one threshold rescaled by the pooled unloaded residual standard deviation and the covariance-weighted distance to a lower rank. Report exact bodies and individual ports. Fit rank 1 then rank 2 by factorization with a local solver. Accept the lower model for squared costs below 33 and 24, respectively. No guarantee of nominal coverage.
2. Compare maximum relative twist errors for the original and adaptive estimates. The new method compensates for correlated tare error and applies the physical symmetry constraint on the reconstructed moment softly. Report median, maximum and ≤3% count. Sliders are constrained to zero angular velocity.
3. Only the adaptive estimates enter the live controller. Report strict passes, dynamic deliveries, decisions and order matches on both groups separately. Direct paired comparisons concern estimation only. Retain all 40 stress results from the previous study.
