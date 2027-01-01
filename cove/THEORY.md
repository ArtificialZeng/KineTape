# Information available along a delivery path

[Experiment](README.md) · [Exact calculations](bound.py) · [Tests](../tests/test_cove.py) · [Earlier indistinguishable family](../sounding/THEORY.md)

One can ask how much room a robot needs to learn its mass ratio with one noisy internal distance. Here is a sharp answer in a relaxed experiment, a lower bound for more restricted machines and a way to attempt the required motion on a free base.

## 1. A tree before the load arrives

Use complex planar vectors, measured yaw $\phi$ and normalized slide positions $q$. Orient the tree away from the body holding the accelerometer. Let $F_i$ be the empty mass fraction beyond edge $i$, $t_i$ its directed metric stroke, $M$ total empty mass, $C_0$ the centered home yaw inertia, $\alpha=M/C_0$. Relative to the empty center of mass, the sensor is at

$$
e^{\mathrm i\phi}(c+w^\top q),\qquad w_i=-F_i t_i .
$$

Its world acceleration, after rotating measured axes back into the world, is linear in $c,w$ and the constant body bias. See the [discrete sensor regression](identify.py). A clipped sample invalidates every fitted acceleration window containing it. The angular momentum one-form has a normalized Hermitian shape matrix $Z_0$. Centering the subtree indicators gives

$$
(Z_0)_{ij}=\alpha\,\bar t_i t_j
\left(F_{i\cap j}-F_iF_j\right).
$$

Here $F_{i\cap j}$ measures the mass in both subtrees. Thus $D_{ij}=(Z_0)_{ij}/(\bar w_i w_j)$ is real. Its diagonal is $d_i=\alpha(1-F_i)/F_i$. Off diagonal, $D_{ij}=\min(d_i,d_j)$ for nested edges and $-\alpha$ for disjoint edges. Positive masses make the nested ordering strict. Each edge's parent is the ancestor with largest smaller diagonal or the root if none exists. The tree is identified even if all subtrees nest and $\alpha$ remains unknown. This argument assumes nonzero strokes, sufficient excitation for the normalized angular and sensor regressions and exact data.

Now let a stationary cargo of mass $m$ attach to one link. Put $\theta=m/(m+M)$, $\beta=\theta/\alpha$, $p$ the empty home latch vector, $\delta=\theta p$. On the path $P$ from sensor link to attachment link the latch gains one directed stroke relative to the sensor. Off it the two have the same slope. The shift in the center of mass in body axes is $\delta+g^\top q$ where

$$
g_i=\begin{cases}
\theta(w_i+t_i)=-\beta d_i w_i & i\in P,\\
\theta w_i & i\notin P .
\end{cases}
$$

The post-capture sensor coefficients are $c-\delta,w-g$. In units of $C_0$ the angular matrix increment is $\bar g g^\top/\beta$, the linear increment is $\bar\delta g/\beta$ and the constant increment is $|\delta|^2/\beta+J_m/C_0$ for payload yaw inertia $J_m$. These follow by expanding the added reduced-mass term $\mu |p+(g/\theta)^\top q|^2$ with $\mu=M\theta$.

This reduces the loaded estimation problem. Given the empty fit, try the finite set of paths and fit the complex shift and two real scales. A positive $g_i/w_i$ gives $\theta$. A negative ratio tags a path edge. One can then reroot at the latch, recover strokes and local mass fractions and refine all coefficients jointly. The [implementation](refine.py) uses QR elimination of linear nuisance terms. Absolute mass in kilograms is unavailable without a force or mass standard.

## 2. One measurement with a corridor constraint

When $P$ contains every edge, a family with identical internal motion and accelerometer history exists for every mass ratio $h=M/m$ in an interval $[\ell,H]$, $0<\ell<H$. Use the [matched family and its assumptions](../sounding/THEORY.md#2-why-the-far-end-is-a-genuine-blind-spot). Clipping preserves identity of readings. This section assumes a continuum of such alternatives, exact knowledge of the common coefficients and $\delta\ne0$. The two sampled twins in a draw do not constitute that continuum.

Define $b=g/\delta$, $U=\delta(1+b^\top q)$, $Q=e^{\mathrm i\phi}U$, $Q_c$ its value at capture, and $V=c-\delta+(w-g)^\top q$. The cargo displacement and the scalar range are

$$
X-X_c=h(Q-Q_c),\qquad r(h)=|hU-V|.
$$

For world goal $G$, $d=|G|$, allow a common sensing waypoint with $H(Q-Q_c)$ within $\rho$ of the segment $[\lambda G,G]$, $0\le\lambda\le1$. Every smaller $h$ then stays in the full capsule about $[0,G]$ at the waypoint by convexity. For $\lambda=0$ this is equivalent to requiring the full capsule for every ratio. The planner uses $\lambda=1/2$ and $\rho=12$ mm. Its extra margin and forward reference are design choices. A nonzero allowance can permit backwards motion. The experimental limit is 20 mm along the entire trajectory.

The largest possible normalized radius at this waypoint is

$$
L=L_0+\rho/H,\qquad
L_0=\max\{|Q_c+\lambda G/H|,\ |Q_c+G/H|\}.
$$

Indeed a convex norm on a segment is maximal at an endpoint. The additional disk can extend that endpoint radially by its radius. This optimizes $|U|=|Q|$ in the waypoint geometry alone.

### Sharp worst-case error

Allow one distance with adversarial additive error bounded by $\eta$. No other observation separates the ratios, even after the read given identical controls. The endpoint is $hz$ in world displacement for a command with normalized endpoint $z$. Minimize the worst Euclidean miss over sensing poses, measurements and endpoint policies. With arbitrary sensor alignment at the maximal waypoint and free endpoint choice, the optimum is

$$
\boxed{E^*=d\frac{\Delta}{2\ell+\Delta},\qquad
\Delta=\min\{H-\ell,2\eta/L\}.}
$$

Use $\Delta=H-\ell$ at $L=0$. For a more restrictive system obeying the same waypoint constraint, this is a lower bound. No claim of mechanical reachability is required for the bound.

**Lower bound.** Prior to the read every adaptive policy sees the same history within the family, so it uses a common query pose. At $h_1=\ell$ and $h_2=\ell+\Delta$, the reverse triangle inequality gives $|r(h_2)-r(h_1)|\le\Delta|U|\le 2\eta$. Choose a common reading in the overlapping error intervals. The controller must use a common $z$. Subtract the two endpoint errors after multiplying by the other ratio. The triangle inequality gives $(h_1+h_2)\max_j|h_jz-G|\ge d(h_2-h_1)$. Skipping the read gives the same argument with the full prior width.

**Attainment in the relaxation.** Choose the maximizing waypoint and align $V/U=a$ real with $a\le\ell$. Then $r(h)=L(h-a)$. Intersect the prior with the interval of consistent ratios given the read. Its endpoints $x,y$ satisfy $y-x\le\Delta$. Command $z=2G/(x+y)$. The worst miss over that interval is $d(y-x)/(x+y)\le E^*$. At $L=0$ use the prior midpoint rule directly.

If the prior alone misses a tolerance $\tau>0$, the minimum allowance for this ideal guarantee is

$$
\rho_{\min}=H\max\left(0,\frac{\eta(d-\tau)}{\ell\tau}-L_0\right).
$$

For a 20 mm task, 1 mm tolerance, $\ell=1.4$ and a hypothetical 4 mm bounded error, $L$ must reach 54.29 mm. This radius is relative to the loaded center of mass in normalized coordinates. It is different from excursion from the path.

### A fixed misaligned pose

For $a=V/U$ with $A=\operatorname{Re}a\le\ell$, $B=\operatorname{Im}a$ and $R=|U|>0$, the response $R\sqrt{(h-A)^2+B^2}$ is increasing and convex. For a fixed ratio gap, the range separation is smallest at the left endpoint, where the relative endpoint error is also largest. The maximum indistinguishable gap starts at $\ell$ and ends at

$$
y=\min\left(H,\ A+\sqrt{(\ell-A)^2+s(2\sqrt{(\ell-A)^2+B^2}+s)}\right),\qquad s=2\eta/R .
$$

The same lower bound and interval decision give exact risk $d(y-\ell)/(y+\ell)$. [Post-study profiles](profile.json) use one fitted light member per matched draw and a hypothetical bounded error. The actual experiments use Gaussian noise, estimated poses, an inverse clipped to the prior and real actuator limits. They have no worst-case certificate.

## 3. An internal shape motion that carries the load

Let $W=Q/\delta$, write $b^\top$ in two real rows and take a right inverse $P_b$. For any null-space motion $y$ and desired world path $W$ set

$$
q=y+P_b[e^{-\mathrm i\phi}W-1],\qquad
v=P_b[-\mathrm i e^{-\mathrm i\phi}W].
$$

Brackets mean real and imaginary components. The loaded zero-momentum equation is $I(q)d\phi+B(q)^\top dq=0$. Substitution gives

$$
(I+B^\top v)d\phi=-B^\top\left(dy+P_b[e^{-\mathrm i\phi}dW]\right).
$$

Thus a moving cargo reference leaves internal directions available for excitation or sensor alignment. With full row rank, a nonsingular denominator and a feasible shape path this is a local kinematic construction. [Numerical lifting](paths.py) integrates the equation, iterates the sensor projection at estimated final yaw, bounds the internal correction and compensates estimated lag. The null-space oscillation lasts eight seconds. Its nominal world reference advances during the first 1.6 seconds and then holds. The measured world trace can deviate from the reference. No part of this derivation certifies the noisy transient, convergence of the discrete estimator or safe operation on hardware.
