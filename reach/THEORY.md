# How much of a reach must reveal the frame?

A robot lifts vertically, loses sight of its tool and must transfer an object horizontally. An unknown mounting yaw about the start point leaves gravity and joint measurements unchanged in a rotationally symmetric setting. Purely vertical sightings cannot reveal that angle. How far sideways must the tool travel before losing sight?

This note treats a **reduced problem** with known local motion and an unknown planar similarity. It gives a worst-case obstruction even if a controller is handed the local kinematics. The full arm controller has to infer those kinematics too. Its gate has no such guarantee.

## Model

Use complex numbers for horizontal vectors. The local positions $x_i$ and observation times are known exactly. Measurements satisfy

$$y_i=z x_i + (A b)_i + e_i,\qquad |e_i|\le\epsilon.$$

The same nonzero complex gain $z$ maps local displacements to world displacements. It can encode yaw alone or yaw and unknown positive scale, with $|z|\ge s_0>0$. The full circle at radius $s_0$ is admissible. The columns of a known complex matrix $A$ span the allowed additive sensor errors, with arbitrary fixed complex coefficients $b$. Examples include no offset, a constant offset, or a constant plus velocity drift. The errors $e_i$ are individually bounded, with no statistical assumptions. The unobserved gain has no other side channel. The desired world displacement $d$ is specified independently of the tracker, with $L=|d|>0$. After sensing the robot can execute any local displacement $u$ up to length $L/s_0$. Score $|zu-d|$. Command length may be shortened. Noise is positive in the path-budget examples.

Define the distance of the local observations from the nuisance space in the maximum norm,

$$\rho=\min_c \max_i |x_i-(A c)_i|.$$

**Theorem 1.** For a fixed design $(x,A)$ the smallest possible worst-case terminal error over all decision rules is

$$E^*=L\min\{1,\epsilon/(s_0\rho)\}.$$

Use $E^*=L$ at $\rho=0$. The minimax guarantee depends on how far the observed motion departs from a possible sensor drift. It is independent of how many copies of the same rows are collected. This is a uniform guarantee before observing $y$. A particular set of readings can contain more information.

### Lower bound, including nonlinear decisions

Let $c$ attain the minimum, $h=\min(s_0,\epsilon/\rho)$ and $a=\sqrt{s_0^2-h^2}$. At zero radius take $h=s_0$. Present the shared transcript $y=ax$. Both gains $z_\pm=a\pm ih$ can produce it, using nuisance coefficients $b_\pm=\mp ihc$ and errors $e_\pm=\mp ih(x-Ac)$. The two ideal local commands $d/z_\pm$ differ by $2Lh/s_0^2$. A single chosen action must miss at least one by $Lh/s_0^2$ in local units. Both gains multiply this error by $s_0$.

**Adaptive designs.** Suppose a deterministic policy chooses each local motion and sampling time from the past and every completed path obeys $\rho\le R$. Use $h=\min(s_0,\epsilon/R)$ and give the answer $y_i=a x_i$ online. At termination choose the best approximant on that actual path. Two fixed physical hypotheses and two admissible noise sequences then reproduce the entire causal experiment. This argument applies to a hard movement budget and a controller defined on these prefixes. Equivalently impose the cap on every prefix. It gives a lower bound for adaptive sensing, including early stopping. It does not address expected loss under random observation noise.

### Upper bound using one complex contrast

For $\rho>0$ write $r_i=(x_i-(Ac)_i)/\rho$ on the active rows where $|r_i|=1$. There exist nonnegative weights $\lambda_i$ summing to one on these rows with

$$\sum_i \lambda_i\overline{r_i} A_{ij}=0\quad\text{for every column }j.$$

Indeed, if zero were outside the convex hull of the real gradients of the active distances with respect to the real and imaginary coefficients, strict separation would give a direction decreasing every active distance. Finitely many other rows have strict slack. That contradicts optimality. Taking real and imaginary variations gives the displayed complex identity. Conversely these weights certify optimality by applying the contrast to the residual of **any** approximant and taking the triangle inequality.

This is a standard complex best-approximation argument. See [the Kolmogorov criterion and the finite-support characterization](https://pages.cs.wisc.edu/~deboor/sat/papers/12/12.pdf#page=68) and [Saff's discussion of uniform approximation](https://www.math.vanderbilt.edu/saffeb/texts/86.pdf#page=10). The decision problem adds the unknown inverse gain and the cost of generating the observations.

The scalar $g=\sum_i\lambda_i\overline{r_i}y_i/\rho$ satisfies $|g-z|\le\delta=\epsilon/\rho$. If $\delta\ge s_0$ or $\rho=0$, choose zero. Otherwise set

$$D=|g|^2+\delta^2,\qquad u_0=\frac{\overline{g}}{D}d.$$

For $s=|z|$, expanding and using $2\operatorname{Re}(z\overline g)\ge s^2+|g|^2-\delta^2$ gives

$$\frac{|zu_0-d|^2}{L^2}\le \frac{2\delta^2}{D}-\frac{\delta^2s^2}{D^2}
=\frac{\delta^2}{s^2}\left[1-\left(1-\frac{s^2}{D}\right)^2\right]
\le \frac{\delta^2}{s_0^2}.$$

Project $u_0$ onto the command disk if necessary. That cannot increase distance to the admissible ideal $d/z$. This proves the upper bound without recovering $b$ or uniquely identifying $z$. The exact worst-case pair above attains it. [Implementation](yaw.py) includes the inverse rule and the constant-bias case.

### How many samples can matter?

If $A$ has complex rank $k$, the convex hull lives in at most $2k$ real dimensions. Carathéodory's theorem gives a certificate on at most $2k+1$ rows. This is a support bound after seeing the design. It gives no permission to discard other measurements online before knowing the supporting rows.

**Sharp family for polynomial drift.** For $k\ge1$, take times $t=0,\ldots,2k$ and the first $k$ monomials $1,t,\ldots,t^{k-1}$. Set

$$w_t=(-1)^t\binom{2k}{t}(1+i t^k),\qquad x_t=w_t/|w_t|.$$

The zero approximant has radius one. Weights proportional to $|w_t|$ certify this value because the alternating binomial sum annihilates polynomials of degree below $2k$. Any other certifying weights for zero must, after division by $|w_t|$ and multiplication by the signed binomial coefficients, annihilate all monomials of degrees $0,\ldots,2k-1$ by the real and imaginary equations. That Vandermonde matrix has a one-dimensional nullspace. Normalization makes all weights unique and strictly positive. Remove any row and the zero approximant can be strictly improved, reducing $\rho$. Thus all $2k+1$ rows can be necessary for the original guarantee in the nonsaturated regime. These positions illustrate information support, with no constraints on speed or endpoint.

[An exact rational checker](certificate.py) also exhibits a five-point case with constant and linear drift, a unique positive certificate, two indistinguishable unit gains and worst-case error exactly 3 at target length 5. Run `python -m reach.certificate` from the repository root. It needs only the standard library.

## Theorem 2. Price of a vertical lift

Here fix $|z|=s_0=1$. A rectifiable path begins at horizontal zero, rises by $H$ and ends at horizontal zero. Horizontal observations are possible at chosen points. Let $0<\tau<L$ be the required delivery tolerance. Take $r=\epsilon L/\tau$. Without speed or acceleration limits, the minimum three-dimensional arc length is

| Sensor model | Minimum length |
|---|---:|
| No additive offset | $\sqrt{H^2+4r^2}$ |
| Unknown fixed offset | $\sqrt{H^2+16r^2}$ |
| Unknown fixed offset and constant rate of drift | $\sqrt{H^2+16r^2}$ |

With no offset $\rho=\max_i|x_i|$. The closed horizontal projection needs at least $2\rho$ length. With constant offset $\rho$ is the radius of the smallest enclosing disk. Its center lies in the convex hull of its active boundary points. A supporting diameter forces at least $4\rho$ projected travel. Otherwise three supporting points form an acute triangle of circumradius $\rho$. Any closed curve through them has length at least its perimeter $2\rho(\sin A+\sin B+\sin C)$. The sum of sines is at least two because $\sin A\ge 2A/\pi$ on $[0,\pi/2]$ and the angles sum to $\pi$. Including drift can only reduce $\rho$ for a given motion, so the same lower bound applies. Combining horizontal length and vertical rise by the triangle inequality gives the table. Apply the adaptive lower bound to the resulting cap on $\rho$.

To attain the bound use two straight segments and observe at the start, middle and end. At half-height and half-time move sideways to $r$ without bias, or to $2r$ with bias or linear drift. The three horizontal values in the latter case are $0,2r,0$. A constant approximant of $r$ attains radius $r$. The signed contrast $(-1,2,-1)/4$ kills every affine drift at these times and gives $r$, proving optimality. The minimax control completes the task. With smooth corners and bounded accelerations these lengths need not be attainable. This is a geometric cost in an idealized model.

**Example.** Let $H=30$ mm, $L=80$ mm, $\tau=5$ mm, $\epsilon=0.5$ mm. Then $r=8$ mm. A centered tracker needs a minimum path of 34 mm. Bias or affine drift needs $\sqrt{1924}$ mm, about 43.86 mm. With constant bias any number of samples on the straight vertical line leaves an 80 mm minimax miss. This noise level is illustrative. It is different from the independent coordinate jitter used in the MuJoCo study.

## Scope and related work

[Target registration uncertainty](https://tsapps.nist.gov/publication/get_pdf.cfm?pub_id=921211#page=2), [observability-aware motion planning](https://cglwn.com/articles/2017-08-observability-aware-trajectories/) and [straight-line rotational calibration](https://arxiv.org/abs/2503.00027) address related questions. This derivation concerns a deterministic, bounded-error inverse action in the plane. We make no claim of priority for standard approximation, observability or registration arguments. It assumes a locally executable displacement with no unmodeled slip and a common gain between sensing and action. The simulation also has uncertain internal geometry, inertia, physical contacts and a hidden perturbation. A lower bound for the reduced ambiguity does not provide an upper bound for that harder problem.
