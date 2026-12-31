# Protocol for the gravity transfer study

Internal freeze. Development seeds 400–405, one per family. With upright-only learning one of these six could certify every direction in the budget. The other five refused. With selectable gravity all six completed the task. Score fresh seeds 87000–87023, in six families as in Stranger, 5, 7, 9 and 11 ports per family. No redrawing failures.

One pose marker per moving rigid body, 22–64 mm in a random direction from its unknown center of mass. The controller knows the offset norm is at most 65 mm. Individually randomized armature, damping and isotropic rotational inertias are unavailable to the policy. Use the previous exact encoder and noisy marker interface, settled readings and 2 mm hold test. The controller only knows a class of rigid trees with independent hinge or slide joints, linear motor springs, gravity, servo interface and bounds. Active feedback is disabled for 400 ms following a single reach.

## Paired design

Each controller shares the first two upright measurements. Each new pose is selected using a working covariance estimate of target effort uncertainty over the spring and three spatial coefficients. A bounded-error linear program decides whether the controller can commit. Count all acquisition stops, with a maximum of nine including the first two. Compare upright throughout, a fixed X/Y/Z cycle starting after the first two, and joint selection of motor coordinates and gravity direction among sampled candidates. The latter two have an extra actuator in the experiment, modeled by changing the direction of a uniform gravity field. This is a simulated intervention. It omits physical tilting dynamics and their time and energy costs.

Also branch once from the upright trajectory if ordinary vertical holding alone can be certified. This is a simpler task, with no new orientation. Score hold success under known upright gravity for this branch.

## Scoring

Before the final approach require a target pose error bound at most 2 mm and, for every unit direction, maximum nominal generalized motor error at most 0.045. Freeze an affine command per motor. The scoring code computes true coefficients with a separate MuJoCo state, finds the exact maximizer of absolute nominal motor error over the unit sphere, and sets this direction when feedback is removed. The policy gets only the direction to evaluate its frozen command. Validate the bound across the sphere, the achieved worst-direction error, all training residuals, labeled graph, prior static and motion limits, and the observed dynamic hold. This is one dynamic direction per body. Compare against retaining the vertical force and using prior midpoint parameters at the same reached state. Neither comparator gets corrective feedback. Count cases with at least one feasible outer mass interval at least 0.20 kg wide. A wide outer interval alone cannot prove intrinsic non-identifiability.

## Three upright snapshots

Separate ideal-observation follow-up. Development on 530–534. Freeze 88000–88035, sizes 4, 6, 8, 12, 16, 24 per family. With no added error, obtain the home geometry and three independent simultaneous motor configurations in [−0.63,0.63] under upright gravity. The home effort is withheld. Infer the tree from the pose frames and fit local gravitational moments and springs without a mass prior. At an unseen configuration independently sampled in [−0.59,0.59], predict the nominal motor forces for the full sphere of gravity. Check the maximum absolute error analytically against the affine coefficients from static MuJoCo evaluations. Log rank failures. This measures numerical conditioning in double precision, with no motion or task execution.
