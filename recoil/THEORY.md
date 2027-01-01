# Finite recoil as a measurement of the robot and its load

## Three matched poses can identify seven numbers

Use a sensor fixed on a freely moving base with a calibrated length scale. Assume zero total linear momentum and zero external impulse throughout each stroke. Let $R$ rotate the sensor's final axes into its initial axes and let $d$ be displacement of its origin in the initial axes. Write $c(q)$ for the empty body's center of mass in current sensor axes and $c=c(0)$. Conservation gives

$$d+R c(q)=c.$$

For each trial use $y=R^\top d$ and $H=R^\top-I$. Then $y=Hc-[c(q)-c]$. Each trial has its own starting frame. Absolute starting position and orientation can vary.

Attach one load rigidly to the base, with unknown center $p$ in sensor coordinates and unknown mass fraction $\theta=m/(M+m)$, where $M$ is empty mass. Write $a=1-\theta$. The combined center is $c_A(q)=a c(q)+\theta p$. Match only the final joint angles between empty trial 0 and loaded trial A. Both must start at home. Subtraction eliminates the entire unknown function evaluated at that endpoint.

$$y_A=a\,y_0+H_A c_A(0)-H_0(ac).$$

Stack $L=[y_0 \ \ H_A \ \ -H_0]$ vertically. If $L$ has rank seven, solving for $(a,c_A(0),ac)$ uniquely gives $\theta,c,p$ for $0<a<1$. The joint count drops out. Three matches are the first opportunity for full column rank in this linear system. A rank check is essential. This says nothing about a universal minimum with other physics or sensors. In particular, if $N$ stacks the last six columns and $v$ is the first, the scalar alone is unique exactly when $(I-NN^\dagger)v\ne 0$ in this unconstrained regression. Planar base motion leaves at least two center coordinates unconstrained. Scaling both masses leaves this balance unchanged.

Rank and accuracy are distinct. With design perturbation $E$ and response error $e$, a full-rank measured design gives

$$\|\hat x-x\|_2 \le (\|e\|_2+\|E\|_2\|x\|_2)/\sigma_{\min}(L+E).$$

The policy uses fixed SI units and a heuristic cutoff. There is noise on both sides, so ordinary least squares need not be unbiased. The first three matches reached rank seven in all 96 primary cases, yet the worst absolute fraction error at that point was 0.05794. More matches reduced it to 0.00478. Three matched poses alone do not reconstruct the tree or deliver the load.

## The empty body supplies its own kinematic measurements

Recover $c(q)-c=H_0c-y_0$. For a single revolute port $j$ turned through $t$, let $r_j$ be the empty-mass-normalized first moment of its downstream bodies about the hinge at home. With signed home unit axis $w_j$, the displacement contribution is

$$h_j(t)=(R_j(t)-I)r_j=\sin(t)u_j+(1-\cos t)v_j,\quad u_j=w_j\times r_j,\quad v_j=w_j\times u_j.$$

The two signs of a finite angle separate $u_j,v_j$. Their normalized cross product recovers the signed axis if the transverse moment is nonzero. This does not locate the axis line or separate subtree mass from lever arm.

For several ports the center displacement is

$$\Delta c(q)=\sum_j \left(\prod_{i\prec j} R_i(q_i)\right) h_j(q_j),$$

where the product is over strict ancestors in base-to-tip order. To see this, move joints from the root outward. All descendants are still at home relative to their parent when it turns. Prior rotations rotate each increment, and prior translations cancel in that increment. This proof also applies to one point on a selected branch, with zero contributions elsewhere.

The algorithm evaluates the 7⁵ labeled rooted trees on the six ports and fixed root. A unique exact match identifies the tree within this class. In noisy data the loss margin is only a diagnostic. Symmetric, coaxial or vanishing moments can defeat topology recovery. Search grows exponentially. The solver needs more informative interactions or a different algorithm at larger scale.

## The cargo center can move relative to its grip

At the second attachment B take the starting sensor frame as reference. Let $z$ be the world displacement of the cargo center in those axes, including any hidden relative motion. The empty center moves by $d+R(c+\Delta c(q))-c$. The combined center stays fixed. Consequently

$$\boxed{z=\frac{1-\theta}{\theta}\left[c-d-R(c+\Delta c(q))\right].}$$

The cargo may translate, rotate, or change its support through **internal forces**. There is no mount index, cargo offset, or rotation estimate for the object in this equation. It observes only the combined center of the unmodeled load. Two independently moving objects of known masses can change individual positions with equal and opposite mass-weighted increments. This measurement cannot separate them. An unknown external impulse also breaks the inference. A combined-center displacement $b$ would bias the inferred cargo displacement by $-b/\theta$.

During single-port probes recover the relative point displacement $R^\top(z-d+p)-p$. Its odd component identifies the active hinges except on-axis or very small lever arms. The paired control composes that learned rigid geometry with observed base motion. Their difference is a 3D estimate of unmodeled slip. The main policy directly uses $z$. Both initialize the same action Jacobian from opposite-sign measured global displacements. Secant feedback is local and can stall near singularities or actuator limits.

## Drifting integration and an exact correction at home

Let $U_t$ rotate sample axes to world axes. The simulated readout is $f_t=U_t^\top \Delta v_t/\Delta t+b+\epsilon_t$. A known zero endpoint velocity change gives a bias estimate by solving $(\sum U_t)\hat b=\sum U_tf_t$. Midpoint-weighted double integration gives translation. This needs well-conditioned rotations and nearly stationary endpoints. The simulator constructs interval averages from velocities. Hardware verification would require a real IMU, attitude estimation and a clock model.

After probe excursions bring the joints back to home with no lasting change in grip coordinates, a residual attitude $R_*$ can remain. At that one instant conservation gives an exact anchor

$$d_*=(I-R_*)[a c+\theta p].$$

The follow-up replaces the sum of 24 translations with this expression. It preserves simulated state and all subsequent motion. A persistent slip **before** this anchor would invalidate it. Subsequent slip remains observable. The optional noise veto uses the variance of centered discrete time weights, $\Delta t^4 N(N^2-1)/12$, for independent samples at constant attitude. It cannot certify reliability under general motion or model error.

## Related evidence

[Momentum model identification for space robots](https://arxiv.org/abs/1809.00367) investigates minimal inertial parameters and excitation design. [Proprioceptive information graphs](https://pubmed.ncbi.nlm.nih.gov/38091427/) infer mechanical topology and kinematic descriptions. [The preceding KineTape experiment](../regrasp/SPATIAL.md) used exact reduced kinetic matrices and angular columns for its spatial identity. Here the test concerns finite matched endpoint elimination, recovery of the empty center map and control under hidden relative cargo motion using onboard signals. These references establish neighboring ideas. This limited comparison establishes no priority claim.
