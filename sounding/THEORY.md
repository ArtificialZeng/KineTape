# When moving an accelerometer changes what a robot can know

[Experiment](README.md) · [Construction](plant.py) · [Inverse](inverse.py) · [Policy](policy.py) · [Numerical checks](../tests/test_sounding.py)

## Claim and scope

Consider a free, planar tree of at least two labeled prismatic joints. The robot starts at rest. A stationary cargo attaches inelastically to one body. Internal reference control has unknown physical gains, reflected inertias and delays. There is no external planar wrench. An accelerometer with known scale and axes is fixed at an **unknown point on an unknown link**. Its constant body-frame bias is unknown. Yaw relative to the world and dimensionless slide positions are available. There is no gravity component in this plane.

Assume the event is located, the pre- and post-capture angular momentum regressions identify their normalized laws exactly, and the linear acceleration regression below has full column rank. These are excitation hypotheses. They are stronger than having many samples.

* The two laws and inertial record identify the cargo-rooted tree and accelerometer link. If some edge lies outside the path from the latch body to the sensor, they also identify the payload fraction, metric strokes and individual masses in payload units.
* When every edge lies on that path, the robot is a chain with the sensor and latch at opposite ends. In this class there are continuous families indistinguishable under every admissible adaptive reference, even with perfect acceleration measurements. A nonzero metric cargo displacement is unidentifiable in general.
* A single internal range at an appropriate pose suffices to remove this ambiguity. A badly chosen pose can give two exact answers. We derive a pose criterion and a cost of taking a noise-robust measurement.

These statements concern identifiability and a measurement interface. Actuator saturation, steering reachability and success of the noisy estimator are separate questions.

## 1. Recovering the sensor path

Use a complex number for a planar vector, and orient all edges away from the cargo-bearing link. Let $p$ be the home latch vector relative to the empty center of mass, $v_i$ the metric stroke per unit of port $i$, $f_i$ the empty subtree mass fraction and $\theta=m/(M+m)$ the payload fraction of total mass. Assume positive link masses and nonzero $p,v_i$. Write

$$
b_i=-f_i v_i/p,\qquad s_i=\theta f_i/(1-f_i),\qquad
\delta=\theta p,\qquad h=(1-\theta)/\theta.
$$

The [centered angular momentum inverse](../catfall/AFLOAT.md) recovers $b,s$ and the edge tree. Briefly, align the two normalized Hermitian shape matrices $A,E$ by $\lambda=\max_{z\ne0}z^*Az/(z^*Ez)$. Their increment $D=\lambda E-A=k\bar b b^\top$ is positive rank one and the corresponding linear increment is $a=kb$. Hence $b_i=D_{ii}/\bar a_i$. The real ratio $A_{ij}/D_{ij}$ equals $1/s_i$ on the diagonal. It equals the smaller of the two diagonal values for nested edges and $-1/\theta$ for disjoint edges. Sort larger subtrees first by decreasing $s_i$ and take the closest ancestor. In the noisy implementation each port is assigned the previously built ancestor path with the smallest weighted coefficient residual.

Let $P_i$ indicate membership in the path to the inertial package. Its empty home position relative to the empty center is $c$. For yaw $\phi$, positions $q_i$, $R=e^{\mathrm i\phi}$ and fixed centers $O_0,O_1$, the actual package point has world coordinates

$$
Y_0=O_0+R(c+w^\top q),\qquad w_i=p b_i+P_i v_i,
$$
$$
Y_1=O_1+R\left[c+w^\top q-\delta(1+b^\top q)\right].
$$

The subtracted term is the shift of the center of mass toward the latch. It is independent of sensor placement. The new coefficients after pickup are $c_+=c-\delta$, $w_+=w-\delta b$.

For a continuous sensor multiply its reading by $R$ to obtain $\ddot Y+R\beta$ with unknown complex bias $\beta$. Regress against $\ddot R$, all $\ddot{(Rq_i)}$, $R$ and the extra column $-\ddot{[R(1+b^\top q)]}$ on the loaded intervals only. The coefficients are $c,w,\beta,\delta$. Differentiate only inside each constant-load segment. The impact itself is excluded. In the simulated observation model centered second differences replace derivatives on both sides. This is exact for the chosen noiseless discrete sensor. All columns and the response receive the same smoothing window.

Now divide the estimated slopes by the change coefficients.

$$
\frac{w_i}{\delta b_i}=
\begin{cases}
1/\theta & P_i=0,\\
-1/s_i & P_i=1.
\end{cases}
$$

The sign pattern identifies a unique sensor link, including the empty path at the root. A single positive entry gives $\theta$. Then $p=\delta/\theta$, $f_i=s_i/(\theta+s_i)$ and $v_i=-p b_i/f_i$. Subtract child fractions from each subtree fraction and use one at the root. Multiplying these local fractions by $h$ gives link masses in cargo units. Absolute kilograms remain free under a common inertial and effort rescaling.

## 2. Why the far end is a genuine blind spot

Suppose every sign is negative. All edges are on one path. There is no disjoint pair. To rule out clever active probes we must match the actual actuators and capture transient as well as the regression coefficients.

Start with the [matched chain construction](../moor/THEORY.md). It changes $\theta$ while preserving the absolute reduced kinetic energy before and after capture and the normalized actuator law. In that construction the home latch vector is held fixed. Now multiply **all lengths** of each constructed member by $\theta_{\rm ref}/\theta$, divide its masses by the square of that factor and leave its central yaw inertias unchanged. This similarity preserves the reduced kinetic energy. Realize the same drive law in normalized coordinates by rescaling joint stiffness, damping and armature inversely with squared stroke and the reference effort inversely with stroke. In our generator $\theta_{\rm ref}=0.24$.

In this second family $\delta,b,s$ are fixed and $p=(1+h)\delta$ varies. Choose the same home sensor vector $c$ across members, which is allowed because the package offset is unknown. Every $w_i=-\delta b_i/s_i$ is now invariant. Both package paths and their derivatives agree up to a constant translation. Indeed the change of center at capture is $R_c\delta(1+b^\top q_c)$ and is the same for every member. Impact preserves generalized momentum and the reduced reset, so even the package velocity jump agrees. Couple the noise and any randomized controller. Equality of the observations implies equality of the next reference, and hence of the next reduced state and observations by induction. Independent draws from the common noise law yield equal history distributions.

The hidden cargo instead obeys

$$
X-O_1=h R\delta(1+b^\top q).
$$

Under any common stopping rule its world displacement from capture is $h z$ for a shared complex $z$. Given a fixed compass displacement $G$ of magnitude $d$, the triangle inequality yields

$$
\max_{j=a,b}|h_jz-G|\ \ge\
d\frac{|h_a-h_b|}{h_a+h_b}.
$$

This bound is tight among unconstrained endpoints at $z=2G/(h_a+h_b)$. It does not assume that the controller knows the two possible bodies. The hypothesis includes an exogenous pickup at each machine's own latch. An externally known fixed pickup coordinate, calibrated stroke length or a measured physical force could change the information available.

## 3. A pose for one range

At a pose define $U=\delta(1+b^\top q)$ and $V=c_++w_+^\top q$. The latch-to-package distance is

$$
r(h)=|hU-V|,\qquad h>0.
$$

Translation and yaw disappear. For $U\ne0$ put $a=V/U$. The two algebraic candidates are

$$
h=\operatorname{Re}a\ \pm\
\sqrt{(r/|U|)^2-(\operatorname{Im}a)^2}.
$$

A positive projection $\operatorname{Re}a$ folds the curve inside the admissible domain. For some readings two positive solutions exist. If $\operatorname{Re}a\le0$, the map is strictly increasing on positive $h$. Its derivative is nondecreasing by convexity of the norm, with infimum

$$
\gamma(q)=\frac{-\operatorname{Re}(\bar U V)}{|V|}\quad(V\ne0),\qquad
\gamma(q)=|U|\quad(V=0).
$$

For $\gamma>0$ the inverse has Lipschitz constant at most $1/\gamma$ on its image. The implemented controller maximizes this signed lower slope on a **finite menu** of the origin and all corners of a local command box. It rechecks the slope at the achieved pose. It requests one scalar only on the blind path. A positive candidate need not exist under arbitrary motion constraints. The procedure rejects nonpositive, ambiguous or infeasible readings. It does not certify a global optimum or account rigorously for errors in $U,V$.

## 4. An information cost in millimetres

This post-study consequence explains why a good sensing pose can take the cargo far off course. It uses **bounded** range error $|\epsilon|\le\eta$ in the exact model. The experiment uses Gaussian noise and therefore does not assert this guarantee.

At a shared query pose let two admissible masses $h>h'$ require different actions for tolerance $\tau$, namely $d(h-h')/(h+h')>\tau$. Their measurement intervals must be disjoint for any worst-case guarantee. By the reverse triangle inequality this requires

$$
2\eta < |r(h)-r(h')|\le(h-h')|U|.
$$

If a continuum of alternative members is admissible up to $h'=h(d-\tau)/(d+\tau)$ from below, take the limit to obtain a necessary **cargo radius at measurement**

$$
|X-O_1|=h|U|\ \ge\ \eta(d+\tau)/\tau.
$$

The family with coincident empty home centers and positive central moments admits all positive $h$ under the stated ideal assumptions. For $d=20$ mm, $\tau=1$ mm and a hypothetical error bound $\eta=4$ mm, this radius is at least **84 mm**. This radius is measured about the combined center. From a capture radius $R_c$ the required displacement from pickup is at least $\max(0,84\ \mathrm{mm}-R_c)$ by the triangle inequality. A large starting radius may already suffice. The lower bound is necessary only. It does not explain every detour made by the specific algorithm.

## 5. From a metric command to internal motion

The controller solves for the rotating-frame goal $1+b^\top q_c+G e^{-\mathrm i\phi_c}/(h\delta)$. It uses a right inverse for the two real coordinates and internal shape loops to reach the capture heading. It then uses the [world hold differential equation](../moor/THEORY.md#3-lifting-an-internal-motion-to-a-world-hold) to predict compensation during the turn. Excitation, stopping, motion limits, discretization and noisy accuracy are tested in the [study](README.md).
