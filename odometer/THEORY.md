# A drive can measure its travel using another drive

[Results](README.md) · [Policy](policy.py) · [Scalar stopping rule](stop.py) · [Evaluator](rig.py)

## 1 · A readout that ignores the unknown rotor inertia

Let $x$ be motor coordinates and let $s_i=f_i(x_i)$ be effective screw coordinates. The transmission maps are increasing in these coordinates. Direction reversals, fixed pitches and nominal gear ratios belong to the unknown screw generators. Take $f_i(0)=0$ and $f_i'=1$ in a known core. If $M(s)$ is the rigid mechanism's inertia including payload, $D$ is diagonal with entries $f_i'(x_i)$, and $A$ is an unknown constant diagonal rotor inertia, the measured kinetic matrix is

$$
H(x)=A+D M(f(x)) D .
$$

On a rigid tree, let $i$ precede $j$ on the path carrying the payload. Motion of $i$ or any ancestor is a common rigid change of coordinates for all terms contributing to $M_{ij}$. Indeed a link contributes only if it descends from $j$. Its two velocity fields, center of mass and inertia are then transformed by the same rigid motion. The linear and angular kinetic inner products are unchanged. This also follows by expressing both twists in the link's moving frame. Side branches outside this subtree contribute zero.

Hold all descendants at their reference posture. Ancestors may already have moved. Put $J$ equal to the remaining carrying drives distal to $i$ and write $b=H_{iJ}(0)$. If $b\ne0$, then

$$
H_{iJ}(x)=f_i'(x_i)b,\qquad
f_i'(x_i)=\frac{H_{iJ}(x)b^T}{bb^T},\qquad
f_i(x_i)=\int_0^{x_i}f_i'(u)\,du .
$$

This recovers a travel coordinate for a continuum of possible maps. It does not need a known payload, link model, rotor inertia or common force scale. Even a fixed unknown scaling of the entire observed row cancels. Self-inertia alone has the extra term $A_{ii}$ under the same conditions. A zero cross row supplies no ratio, and the last carrying drive has no downstream witness. This study assumes a linear last drive.

**Implementation gap.** In the simulation the other drives move a little. Every 24 ms the controller regresses a motor equation in a trailing 101 ms window. It uses the estimated relative servo gains, commanded position minus next observed position, velocity, finite-difference acceleration, a local cubic trend and acceleration terms linear in time. It symmetrizes the fitted row and applies a first-order correction for off-center drives. Center time lags the latest sample. The injected ripple aids excitation throughout the transfer. These finite noisy regressions approximate the identity above.

## 2 · How to know when to stop reading one drive

Orient the scalar coordinate along the commanded stroke. At the last measured position suppose effective travel lies in $[y-E,y+E]$ and the speed ratio in $[d_-,d_+]$. Assume the ratio is between $l>0$ and $h$, and is $L$-Lipschitz. For additional motor travel $z\ge0$ the smallest and largest possible increments are

$$
a(z)=\int_0^z \max(l,d_--Lt)\,dt,\qquad
b(z)=\int_0^z \min(h,d_++Lt)\,dt .
$$

The bounds follow pointwise. They are attained by the clipped ramps if the starting uncertainties form a Cartesian product and these are the only continuation constraints. If past measurements couple the starting states, or a smoother class is imposed, they remain outer bounds. For a target $g\ge y$, the maximum endpoint error over this relaxed class is

$$
E+\max\{g-y-a(z),b(z)-(g-y)\}.
$$

One term strictly decreases and the other strictly increases. The unique minimax continuation satisfies $a(z)+b(z)=2(g-y)$ and has worst error $E+(b(z)-a(z))/2$. Thus comparison with tolerance is a necessary and sufficient test for a common remaining displacement in this scalar class with no motor limit. A box restriction can be handled by projecting the minimizer into the box. The policy declines commands outside the box.

For increasing knots a trapezoidal integral accumulates an error of at most $\epsilon\Delta x+C\Delta x^3/12$ per interval if each measured ratio is accurate to $\epsilon$ and the derivative of the ratio is $C$-Lipschitz. This follows by integrating the linear interpolation remainder and adding the measurement error. We use $l=0.5,h=1.5,L=10,C=500,\epsilon=0.003$. The smoothstep gear profiles satisfy the derivative limits by construction. **The measured ratios sometimes violate the assumed error allowance.** A good integrated result can still arise through cancellation.

Each estimated screw has translation $p_i$ and spin $\omega_i$ at the reference cargo center. At fixed downstream travel, a bound on the center speed per effective unit is $\|p_i\|+\|\omega_i\|\sum_{j>i}\|p_j\| |s_j|$. A single screw's center displacement from its own reference is bounded by $\|p_j\| |s_j|$, and rotations preserve length. Angular speed is $\|\omega_i\|$. The policy converts these to tolerance units using the fitted geometry and a nominal downstream travel allowance. It ends measurement at the first window whose **future** ambiguity is at most 0.15 in these units. It also checks the accumulated allowance, geometry score, plausibility and command limits. These are individual checks, not a joint guarantee for the fitted body or its trajectory.

## 3 · When no common motor endpoint works

For the three-spin cohort, let $u,v,w$ be the ordered unit spin axes at reference, including signed gains in their directions. Slides and the axial part of helices do not affect orientation. Write $k$ for the norm of the middle spin and $x$ for its absolute motor coordinate with sign. Each twin has orientation

$$
R=R_u(\alpha)R_v(k f(x))R_w(\gamma).
$$

The other drives may take arbitrary values, even different values on each twin. For any orientation define $\phi(R)=\angle(u,Rw)$. Invariance under rotations about the outer axes gives $\phi(R)=\angle(u,R_v(k f(x))w)$. The reverse triangle inequality on the unit sphere gives

$$
|\phi(R)-\phi(R_*)|\le\angle(Rw,R_*w)\le d_{SO(3)}(R,R_*).
$$

Here $R_*$ is the actual requested orientation. In fact the first quantity is the best possible orientation error if the outer rotations are unrestricted. The first spin can align the azimuths of the two images of $w$. The geodesic taking one image to the other then has length equal to the polar gap. After applying that rotation, any remaining discrepancy fixes $w$ on the right and can be canceled by choosing the last spin. This includes a polar image by continuity. We only need the lower bound.

For transmission alternatives $f_1,f_2$ let $F(x)$ be the larger of the two polar gaps. It is $K$-Lipschitz with $K=k\max_i\sup |f_i'|$. On $[-0.5,0.5]$, a uniform grid with spacing $h$ and per-motor tracking error $\tau$ gives the following lower bound on the larger error for every common planned endpoint.

$$
\min_{x\in\mathrm{grid}} F(x)-K h/2-1.5 k \tau .
$$

Each point is within half a grid interval of a sample. Each actual endpoint is within $\tau$ of the common reference and the ratio is at most 1.5. The evaluator uses 8192 intervals, the actual maximum ratio for the grid correction, $\tau=0.0004$, and a small numerical cushion. It uses ordinary floating point, without directed rounding. We test all 48 pairs including any unresolved bounds.

Within the core both transmissions have exactly the same position, velocity and acceleration map. Common commands and common noise therefore yield identical histories by induction through the discrete dynamics. A positive bound above tolerance rules out choosing a single successful endpoint from that prefix. For equiprobable twins even a randomized prefix-only choice succeeds in at most half of the individual worlds, conditional on a common history and the tracking rule. Randomization mixes deterministic choices. This does not rule out other feedback policies, passive mechanisms that diverge beyond the tracking tolerance, or earlier informative exploration.

## 4 · Physical dynamics used for scoring

The full MuJoCo coordinates are $q=B f(x)$ for the hidden fixed screw map $B$. With $J=BD$, the kinetic term in motor coordinates is $A+J^T M_q J$ and the bias is

$$
J^T\left(b_q+M_q B(f''(x)\odot\dot x^2)\right)+D_v\dot x .
$$

The quadratic term is necessary for energy consistency. [Tests](../tests/test_odometer.py) check the bias via finite differences of kinetic and potential energy, independently of the explicit transformation formula, and compare the linear core against the earlier drive.
