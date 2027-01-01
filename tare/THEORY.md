# A payload, a pull, and an unknown force unit

These claims concern an ideal rigid mechanism, exact local coefficients and a specified servo law. The finite-record estimator is a separate approximation. The controller assumes a fixed-base tree of independent scalar screw drives and an initially empty interval. Coupling is ideal with matching velocities. We use a constant gravitational magnitude $g_0$ and denote world up by $z$.

## 1. Why a static experiment cannot resolve the pair

Let $p(q)$ be the location of the hidden load center, rigidly attached to one link, and let $R(q)$ be its orientation. In the load world, the extra holding effort is

$$
g_0 m (\partial_q p)^\top z.
$$

In the pull world apply the external force $-m g_0 z$ at that same body-fixed point on the empty robot. Virtual work gives precisely the same extra holding effort. This holds for **every** configuration, including gravity stiffness and all higher static derivatives. Equal sensor offsets and coupled observation noise preserve equality. Thus even an adaptive policy with unlimited exact equilibrium queries receives identically distributed histories in the two worlds. Its probability of identifying the world under a balanced prior is at most one half. The restriction to equilibrium observations matters. A controller that records motion between poses can acquire information.

At the same posture with zero velocity and imposed acceleration $a$, the extra inverse-dynamics effort difference is $G(q)a$, where

$$
G=mP^\top P+W^\top I W.
$$

Here $P,W$ are the body linear and angular Jacobians at the load center and $I$ is its central inertia. A positive definite $I$ makes $\ker G=\ker [P^\top,W^\top]^\top$. Exciting a direction outside this kernel gives a distinguishing dynamic query. Neither world is an impact or grasping simulation.

## 2. Event evidence, reset timing and a limitation

At each sample, estimate acceleration by the forward difference of measured velocity. The empty motor regressor uses a constant, position, velocity, acceleration, acceleration-position products and quadratic velocity terms. Fit once on the first 1760 samples. An alarm requires persistent changes of the motor residual, specifically a run window of 12 differences whose first value exceeds the threshold and with at least seven exceedances. The threshold is 1.8 times the empty 99th percentile, with a small floor in the effort experiment. The estimator then searches a short retrospective buffer for a jump above twice that threshold. The timestamp can precede the alarm.

Suppose the effort trace is shifted by **any one constant vector** from sample $s$ onward, with the same physical trajectory. Up to the original alarm the excitation is prescribed. The empty regression is unchanged if $s$ is after its training interval. Differencing the residual cancels the shift everywhere except the difference assigned to $s$. Both alarm and backdating use only threshold comparisons, so **three cases** exhaust every possible constant vector in exact arithmetic. The magnitude at $s$ can be at most the threshold, above it through twice the threshold, or larger. [audit.py](audit.py) evaluates these three cases on the recorded prefixes. The test covers offsets in observation only, up to the recorded horizon. It does not rerun the policy after a changed decision.

Fixed-segment regression includes an intercept. The complete-equation Gaussian average preserves constants and the design has full column rank in the intended regime. Adding a constant output offset changes only that intercept. The derivative and curvature estimates are therefore invariant given a fixed segmentation. The event timestamp need not be. In particular the original exact sample results do not extend to arbitrary sensor resets.

## 3. What survives losing the holding effort

Subtract the identified empty motor equations from the loaded equations at a common reference. Observe $G$, its first derivative $D$ and the change $K$ in gravity stiffness divided by $g_0$. Assume the carrying order is correct and the load Jacobian has rank six. The [Plumb inverse](../plumb/THEORY.md) gives sufficient algebraic conditions on $G,D$ to recover a spatial Lie bracket up to a change of energy coordinates. Its first derivative equations and Jacobi completion do not use the holding effort. The translation ideal is the kernel of the Killing form. The action on this ideal gives the angular vectors $w_i$. The translational projection now yields only $u_i=\sqrt m\,p_i$, where $p_i$ is the center velocity per motor unit. Use the common translation frame at the reference.

For ordered indices $i\le j$ the upstream twist transports the downstream velocity. Differentiation of the product of exponentials gives $\partial_i\partial_j p=w_i\times p_j$ at the reference, including the diagonal. Define

$$
b=\sqrt m\,z,\qquad H_{(i,j),:}=(w_i\times u_j)^\top,\qquad k_{(i,j)}=K_{ij}.
$$

Then $Hb=k$. If $H$ has column rank three, the vertical and mass follow from $z=b/\|b\|$ and $m=b^\top b$. The center Jacobian follows by dividing the translational projection by $\|b\|$. Inertia follows from the remaining angular metric. Hence the static offset is unnecessary **given the order, the recoverable bracket and this additional rank condition**. A simple sufficient condition is that the translational columns from the second onward span three dimensions and the first two angular vectors are nonparallel. A null vector of $H$ would have to be parallel to both.

Full twist rank alone does not suffice. Put three independent translation stages before a spherical wrist whose center equals the load center. The six twists span six dimensions, while $H=0$. The added gravity effort is constant for every posture. This example limits identification from the tared motor coefficients. Other channels, including calibrated tracking errors, may supply extra information.

### Practical fit

The implementation fits a physical bracket directly. Write $XX^\top=G$ and split $X$ in an orthogonal chart into translational rows $u_i$ and rotational energy rows $t_i$. The chart has nine plane coordinates. An invertible three by three map $Y$ yields angular rows $w_i=t_iY$. Minimize the derivative residual from Plumb and the weighted upper triangle of $Hb-k$ jointly over the plane, $Y$ and $b$. The angular part of the bracket, expressed in $t$ coordinates, uses

$$
(w_i\times w_j)Y^{-1}=(t_i\times t_j)\det(Y)Y^{-\top}Y^{-1}.
$$

The matrix on the right is symmetric. On an initial plane this gives a linear initializer with nine entries of $Y$ and six auxiliary symmetric entries. The nonlinear fit enforces their relation. When fitting motor dynamics, a first derivative estimate also fixes the coefficients of the quadratic velocity terms via the Christoffel formula. The code then resolves the remaining coefficients. Rank checks, alternate initializations and a successful optimizer exit do not establish global uniqueness in measured data.

## 4. Removing all effort readings

Suppose the servo is diagonal and has constant unknown positive stiffness $k_i$ and damping $d_i$. It takes reference $r_t$ and applies the implicit law

$$
\tau_t=K_p(r_t-q_{t+1})-K_d v_{t+1},
\qquad v_{t+1}=v_t+\Delta t\,a_t.
$$

Here $K_p,K_d$ are diagonal. Put $y_t=r_t-q_{t+1}$. Substitution into $M(q)a+c(q,v)=\tau$ gives

$$
y_t=K_p^{-1}(M(q)+\Delta t K_d)a_t+
K_p^{-1}(c(q,v)+K_d v_t).
$$

This equation uses only the commanded reference and the two encoders. In particular the tracking-error coefficient $A$ of acceleration satisfies $k_i A_{ij}=k_j A_{ji}$ for $i\ne j$. In either regime each nonzero mutual entry gives

$$
\log k_i-\log k_j=\log |A_{ji}/A_{ij}|.
$$

Form the union graph from both regimes. If positive solutions exist, all solutions differ by a constant multiplicative factor **per connected component**. Subtract two log solutions and propagate equality along each edge. Conversely any component shift preserves all constraints. The noisy fit uses weighted least squares and excludes inconsistent signs and very small entries. The load path needs to lie in one connected component for a single common scale. An unrelated branch may have its own scale.

Multiplying $y$ by the estimated relative stiffness restores symmetric kinetic coefficients up to scale. The extra $\Delta t K_d$ and velocity damping are fixed and cancel in the pickup difference. This channel also retains a gravity intercept because the actual actuators keep their calibration. The second experiment uses it as an extra constraint. This is why losing a force sensor need not lose the entire gravity signal. It would fail with arbitrary actuator recalibration, saturations or a different unmodeled servo law.

### A constructive ambiguity

Multiply the masses, inertias, armature, all damping and drive stiffnesses by $\lambda>0$. Scale the external weight consistently. Both sides of the update equation are multiplied by $\lambda$. Starting from the same state, all positions and velocities match under every reference. Any deterministic adaptive controller reading only these channels then issues identical commands by induction. Common random numbers give the same conclusion for a stochastic controller. The mass in kilograms is therefore unidentifiable under an unrestricted common physical scale. This is a structural statement about the family, without a known scale prior.

Under this scaling, $G,D,K$ scale by $\lambda$, $u,b$ by $\sqrt\lambda$, and $w$ is unchanged. Both $p_i=u_i/\|b\|$ and up are unchanged. Thus the **metric pose map** survives. Given one calibrated stiffness on the carrying component, the physical unit could be restored. The experiments report mass per anchor stiffness. The anchor is used only after decisions for scoring.

## 5. A target with no external compass

At pickup use velocity $v$ of the center. The relative target displacement is $h z+\tau v$ and its relative rotation vector is $\alpha(z\times v)$, for $h$ the lift request, $\tau=0.085$ s and $\alpha=0.65$ rad s/m. These definitions are equivariant under every orthogonal coordinate change. Displacement is polar and the cross product is axial. Consequently even the remaining reflection ambiguity does not matter. The controller estimates $v$ by differentiating its own inferred forward kinematics along the measured switch velocity. The evaluator uses the simulator Jacobian at the actual switch instead. The controller has seconds to measure before delivering. There is no interception deadline.

## 6. A task-shaped sufficiency condition

Hold the energy geometry, pickup state and candidate command fixed. Their scaled center displacement $d$ and incoming scaled velocity $u$ are independent of $b$. Consider any ball $\|b-x\|\le \rho$ avoiding zero. Position error at most $\varepsilon$ is equivalent to

$$
\|d-\tau u-hb\|\le\varepsilon\|b\|.
$$

For $h>\varepsilon$ complete the square. With $a=d-\tau u$, all admissible $b$ satisfy the position tolerance **if and only if**

$$
\left\|x-\frac{ha}{h^2-\varepsilon^2}\right\|+\rho
\le \frac{\varepsilon\|a\|}{h^2-\varepsilon^2}.
$$

The desired rotation vector is $\alpha(b\times u)/\|b\|^2$. Inversion $b\mapsto b/\|b\|^2$ takes the ball to a ball of center $x/s$ and radius $\rho/s$, with $s=\|x\|^2-\rho^2$. Substituting the inverse map into the ball inequality proves this identity. Crossing with $u$ maps the ball into a disk. Its angular radius is at most $\alpha\rho\|u\|/s$. The exponential map for rotation vectors is 1-Lipschitz into rotation angle distance. Its differential is an average of rotated tangent vectors and hence a contraction, which can be integrated along the line segment. The angular distance to the central rotation plus the disk radius is therefore a sufficient bound.

A large positional or angular bound may trigger a second movement. For the weakest right singular vector $v_*$ of the curvature design, form the symmetric stiffness change $C(v_*)$ and project away first-order vertical motion using $P_0$. The leading right singular direction of $C(v_*)P_0$ maximizes local sensitivity at a fixed displacement norm in that subspace, when the maximum is positive. This is a local design criterion. It does not guarantee an improved delivery, as the paired extension illustrates.

**What is conditional.** The ball containment result is exact for fixed geometry and a supplied radius. The estimated radius uses a residual scale and singular value, multiplied by 2.4. The tracking variant may tighten it with the tracking intercept. The additional local sensitivity check propagates linearized residual scales with factor 2.6. Neither estimates a proven confidence region. Geometry, extraction, event and control errors remain. The observed false commitments directly rule out treating this policy as a safety certificate.
