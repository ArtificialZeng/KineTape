## 5. An intervention on a free payload

We changed the mechanics while the plate remained on the apparatus. No trial calls inverse dynamics for calibration. The MuJoCo 4.2.0 plant has a free six-degree-of-freedom rigid plate on vertical sliders, 40 mm pitch, 34 g per slider, and viscous damping 8 N s/m. Candidate tendons are absent independently with probability 0.13. Initial grounds span 125–275 N/m and nonzero links 60–245 N/m. The controller starts from the old stiffness, known masses, damping, geometry, payload mass (0.70–1.15 kg) and center of mass within 18 mm per axis of center.

After 180 ms, independent factors in [0.63, 1.37] change all grounds. Independent factors in [0.20, 1.80] change all existing links. Changes can share endpoints and have either sign. The main batch ramps these factors over 90 ms. A separate stress batch applies them instantly. No further changes occur during the four windows. The experiment supplies a scheduled measurement cycle, without autonomous change detection.

A local position servo with integral action and the old model holds and switches the groups. The estimator receives four 64 ms windows, using one common weighted mean per window. We inject independent uniform position errors within 2 micrometers for estimation and equivalent effort errors within 10 mN per retained channel and window. Servo observations are ideal. During identification, contact IDs and normal forces are scored separately. No contact forces enter the inverse.

### Test after the four windows

From copies of the same loaded state, each model precomputes the next 3.12 seconds of forces. Four support groups each take the load, with four specified contact IDs per group. Every transfer closes the next support, transfers pressure, then withdraws the previous support, followed by a final hold. The command sequence receives no further state feedback. This test measures generalization to new support patterns on the same plant. It is not a comparison against all feedback policies.

Every millisecond, including the warm-up, we require absolute height error at most 0.1 mm at a 12 mm lift, tilt at most 0.1 degree, positive total normal force, and command magnitude at most 45 N. Check all four target contact sets at transfer ends. During sensing every assigned carrier must touch at least once in its window and no retained row may have a contact. The force condition checks sampled total support, not continuous-time support at every individual tip.

### Results on the 48 ramps

The 24, 16 and 8 grids of side 8, 12 and 16 contain 5,888 sites and 9,373 existing links. There were no contaminated retained rows and no missed carrier roles. The worst normalized pose deviation was 0.000684, giving a contraction bound below 0.073. The largest individual stiffness entry error was 5.78 N/m. The numbers below use each run's post-survey peak.

| Model | Whole pass | Median height (mm) | Max height (mm) | Median tilt (deg) |
|---|---:|---:|---:|---:|
| Old model | 0/48 | 2.84461 | 6.56760 | 1.18970 |
| True links, old grounds | 0/48 | 1.16992 | 2.29301 | 0.57735 |
| Loaded estimate | 48/48 | 0.03781 | 0.08070 | 0.02348 |
| True model | 48/48 | 0.00780 | 0.01145 | 0.00183 |

On 12 abrupt changes, the updated model passed all 12 subsequent tasks, yet only eight complete trials passed. Four lost support before identification. Even the true-model continuation shares this earlier failure. Height alone would have hidden the problem.

## 6. Two prospective tests of standby geometry

After observing those losses we changed standby geometry in two successive, separately frozen studies. Each paired study uses 40 fresh platforms with identical physics, servo gains, timing and noise within each pair. Changes occur at a random tick from 120 through 300 during a 360 ms hold. The servo gets no jump notification. Each arm has another 140 ms to reach the first codeword before the common four-window cycle. The first 32 pairs have independent step changes. The last eight pair random link changes with a simultaneous 37% increase of all grounds.

The first alternative put every pad level, eliminating link strain in the ideal pose. It performed worse. The second used the four corners, leaving all other tips 0.10 mm below the plane and initializing pressure with bilinear corner weights. It includes a 40 ms closing phase and a 100 ms release. Each row below reports complete trials. Compare within each pair of rows only.

| Cohort and standby | Independent jumps | Common ground jump | Total |
|---|---:|---:|---:|
| A · first group | 21/32 | 8/8 | 29/40 |
| A · all level | 12/32 | 0/8 | 12/40 |
| B · first group | 21/32 | 7/8 | 28/40 |
| B · four corners | 32/32 | 8/8 | 40/40 |

The minimum sampled total normal force under corner standby and subsequent control was 4.639 N. These results do not cover jumps during the handoff or prove a worst-case safety guarantee. The different standby and changeover policies are compared as units. The second design followed the first failure and used new seeds. Neither study is an external preregistration.

### Position and limits

Body adaptation after damage has a long history, including [Bongard, Zykov and Lipson](https://pubmed.ncbi.nlm.nih.gov/17110570/). [Online identification during operation](https://roahmlab.github.io/OnlineSafeSysID/) and [graph coloring for sparse Hessians](https://www.cs.purdue.edu/homes/apothen/Papers/hessian-coloring-joc.pdf) are related research directions. The specific claims for review are the joint budget of poses, heights and retained scalars under contact erasures, the quantitative obstruction for nearly binary designs, and the standby counterexample. Priority, external replication and hardware performance remain open.

The study assumes known nearest-neighbor structure, independent grounds, a known zero reference and nominally calibrated actuators. It uses a position servo during sensing and known payload properties for control. No camera, neural training or external force measurement enters the estimator. The unmodeled cases include actuator lags, slip, sensor drift, hidden couplings, insufficient stroke and time-varying stiffness inside the sensing windows. A hardware comparison should include a matched high-bandwidth feedback controller and actual identification latency.
