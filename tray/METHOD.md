# A checkable reason to reopen a load estimate

## What is observable?

With a known arm and a static free load supported only by its tray, the resultant transmitted wrench balances gravity. Let J be the translational Jacobian of the marker, W its angular Jacobian in world coordinates, g the positive gravity magnitude and x,y the horizontal center offsets from the marker. The additional joint effort is

```text
g [ J_z, −W_y, W_x ] [ m, mx, my ]ᵀ .
```

Three independent columns suffice at rest. This follows by summing all external forces and moments on the object. It does not require a single point of contact. The pressure distribution, height, inertia and friction generally cannot be identified from these three numbers. [Support estimation](policy.py) uses a weighted settled interval and a fitted arm, so even the mass is approximate.

During transport a rigidly comoving object would add ten coefficients to the terminal link. The [moment transform](../transport/motion.py) maps these to the fitted regressor basis. Define Z and y as the five stacks of weighted payload rows and residual motor efforts after subtracting unloaded inverse dynamics. The [implementation](moving.py) uses 320 time steps with exact commanded timing but noisy measurements. The weights are positive normalized sine-fourth windows. Each window has 191 rows in time with stride 32 between starts. Form the nonlinear rows before summing. The weighting reduces sensitivity to the noisy second differences.

Use the outer approximation

```text
P = { z = m [1, w] : 0.2 ≤ m ≤ 2, w in B }.
```

The first three entries of w are the local center in metres, x and y in ±0.18 and height in [0,0.05]. The other six are normalized inertia entries in ±0.08 m² with off-diagonals scaled by √2. Independent intervals admit nonphysical objects. This is a modeling assumption about acceptable loads. It is not a bound on a falling box. For inverse mass b = 1/m, the constraints |y − Z z| ≤ ε become

```text
| b y − Z₀ − Z₁:₉ w | ≤ ε b .
```

All variables enter linearly. Four linear programs give the coordinate bounds of the possible center. The first cohort uses their enclosing rectangle. The second cohort uses bounded least squares of the left side without absolute values, and converts the result back to an unscaled peak residual before making the timing decision. This point estimate is not generally minimax.

## Separating a bad fit from a model that cannot fit

A failed least-squares test alone says little about all alternatives. For the stored arrays the sharp peak residual satisfies

```text
r* = min over z ∈ P of ‖y − Z z‖∞
   = max over ‖a‖₁ ≤ 1 of aᵀ y − h_P(Zᵀ a).
```

Here h_P(v) is the maximum of vᵀz. To see this, P is a convex compact truncated cone since the bounds on each unnormalized moment are linear in mass. The infinity norm is the maximum of the signed dot product over the unit 1-norm ball. Linear programming duality exchanges the min and max. For any a in that ball, its displayed value is a lower bound, without solving the equality. For any feasible z its residual is an upper bound. Compute the support function by selecting each interval endpoint of B according to the corresponding sign of v, adding the mass coefficient and multiplying by the more favorable endpoint of the mass interval.

**A small certificate exists even for long records.** If the tolerance strips in ten dimensions have empty intersection with P, some at most 11 strips already suffice. Apply the finite Helly theorem to the convex sets obtained by intersecting each strip with P. The lower-bound weights can then be supported on those rows. The existence statement uses exact data and LP duality. The code stores whatever weights the numerical solver finds. The checker then treats the serialized matrix entries and weights as exact decimal rationals. It divides by the larger of one and the actual sum of absolute weights. It clips the proposed primal moments into the admissible box before calculating the upper bound.

## A witness on the late 109000 trajectory

The 20 ms push begins at 1201 ms, rounded. Every window through 1150 ms admits a fit in the relaxation. The next three exclude all its members at tolerance 0.009. At 1510 ms a candidate again fits. Four signed rows suffice at 1240 ms.

| Time | Lower and upper bounds coincide to shown precision | Nonzero weights |
|---|---:|---:|
| 1150 ms | 0.000413 | 7 |
| 1240 ms | 0.185155 | 4 |
| 1330 ms | 0.669497 | 5 |
| 1420 ms | 0.215135 | 4 |
| 1510 ms | 0.001035 | 7 |

Run `python -m tray.verify` to check the [stored witness](watch_data/witness.json) with Python rational arithmetic. [Construction](witness.py) uses the archived [sensor packet](watch_data/packets/109000.npz) and a numerical LP solver. The verifier is independent of that solver. It does not certify the measurements, floating-point extraction of the arm and matrices, the chosen tolerance, or the physical model. This audit was performed after the experiment. It never changes the executed decision.

## Context

[Research on contact localization](https://arxiv.org/abs/2011.03142) includes approaches to estimating contacts from arm motion. [Joint-based payload estimation](https://www.diag.uniroma1.it/~labrob/pub/papers/IROS17_PayloadEstimation_2199.pdf) already exploits the linear inertial regressor. [Model predictive non-sliding transport](https://ieeexplore.ieee.org/abstract/document/10169079) plans to keep objects on a tray without sliding. The question here concerns whether a newly identified arm can use only its joint observations to redirect the remainder of a carry after a slide. The experiments do not benchmark those entire systems. The linear programming and convex geometry tools are standard. No priority claim is made.
