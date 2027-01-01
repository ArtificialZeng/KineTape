# When a single command covers an unidentified mechanism

[Results](README.md) · [Model and order identities](../screw/THEORY.md) · [Numerical checker](check.py) · [中文](../docs/warrant.zh-CN.md)

## Claim and boundaries

Take all rigid trees in the [specified class](protocol.md) that explain the observations within the declared error cap. Assume at least one exists. One load attaches rigidly to one branch at neutral, with no other changes. Assume exact kinematics, time alignment and encoder positions, ideal brakes, stable offsets and a full-column-rank empty design. Active angular drives have gain at least 0.65 and sliders at least 0.05 m per port unit. A drive acts through one fixed screw. The task asks for the loaded center and full orientation relative to the platform, with identity orientation at pickup.

**Sufficient condition.** Suppose all tests below succeed. If each working coordinate stays within $\tau$ of the desired terminal coordinates, the pose error of *every compatible tree* stays below the reported positional and angular upper bounds at those samples. The proof uses no probability model for noise under a valid cap. The [calibrated variant](followup.md) derives a cap from a distributional assumption and has an additional failure probability.

This is a real-arithmetic argument. [The implementation](check.py) evaluates inequalities numerically with small cushions. It is not a directed-rounding proof. Tracking is an explicit condition, checked separately on the observed 101 hold samples. There is no claim of achieving the tube on every possible plant, of continuous-time bounds between ticks, or of safety along the path.

## 1. Compute scalar enclosures with arbitrary witnesses

A locked channel has observations $y=Xb+e$, with $|e|\le\epsilon$ componentwise. Use the 13 base features derived [previously](../screw/THEORY.md), including a constant. Choose any center $\hat b$ and set $z=(y-X\hat b)/\epsilon$. For $u=(b-\hat b)/\epsilon$,

$$\lVert Xu-z\rVert_\infty\le1,\qquad \lVert u\rVert_2\le M=(\lVert z\rVert_2+\sqrt n)/\sigma_{\min}(X).$$

For any direction $d$ and any vector $a$ of observation weights,

$$d^\top b\le d^\top\hat b+\epsilon\big(a^\top z+\lVert a\rVert_1+M\lVert d-X^\top a\rVert_2\big).$$

Expand $d^\top u$ by adding and subtracting $a^\top Xu$ and apply the two norm inequalities. Use a second witness at $-d$ for the lower endpoint. This remains valid for directions picked after seeing the data. [slabs.py](slabs.py) uses twice $M$, a padded cap and a small outward numerical allowance. A linear program searches for useful weights on up to 155 near-active rows. Dropping constraints weakens the bound. A bad dual vector can be detected through its residual term or give a useless interval. The checker consumes the archived weights, never the optimizer's claimed optimum. It still relies on the same model equations and floating-point arithmetic.

## 2. Use all six wrench channels to constrain the load

Write the specific acceleration as $a$, angular velocity as $\Omega$ and angular acceleration as $\alpha$. In the neutral frame a rigid mass distribution has mass $m$, first moment $h$ and rotational inertia $I$ **about the base origin**. Its wrench is

$$F=ma+([\alpha]_\times+[\Omega]_\times^2)h,\qquad T=h\times a+I\alpha+\Omega\times I\Omega.$$

These equations give a single matrix linear in ten mass parameters and six offsets. Apply `enclose` to the stacked readings before and after attachment. Subtract intervals to obtain $\theta\pm\delta$ for the added ten parameters. For positive lower mass $m-\delta_m$, the center estimate $r=h/m$ has Euclidean radius

$$d_r=\lVert \delta_h+|r|\delta_m\rVert_2/(m-\delta_m).$$

For any active joint with field $v+w\times x$, virtual power gives the extra effort $F^\top v+T^\top w$. Let $p_0=v+w\times r$ use the **estimated** load center. Express the load-only response coefficients as $H(\theta)t$ with $t=(p_0,w)$ using $v=p_0+[r]_\times w$. For idle channels the load response has the same expression with an effective zero twist. The [basis](load.py) makes $H$ linear in the ten parameters for this fixed choice of origin.

Choose six test directions $D$ by a weighted left inverse at the center estimate. Project each motor's locked coefficient intervals along those directions and subtract empty from loaded, obtaining $b\pm e$. By linearity $A=DH(\theta)$ has componentwise radius $E=\sum_k |DH(e_k)|\delta_k$ for parameter basis vectors $e_k$. Each possible twist thus satisfies $(A+\Delta)t=b+\eta$ for $|\Delta|\le E$ and $|\eta|\le e$. With $\hat t=A^{-1}b$,

$$|t-\hat t|\le (I-|A^{-1}|E)^{-1}|A^{-1}|\big(e+E|\hat t|\big).$$

The code requires the infinity norm of $|A^{-1}|E$ below 0.85, ensuring a nonnegative inverse by a convergent geometric series. No independence of matrix and right-hand-side errors is assumed. Take Euclidean radii $d_w,d_{p_0}$ of the two interval blocks. Moving to the unknown true center adds at most $(\lVert\hat w\rVert+d_w)d_r$ to $d_{p_0}$, giving $d_p$.

A drive is active when zero is excluded. It is idle when the enclosing angular and slide norms are both below the specified gain floors. Ambiguous support halts the proof. Below the angular floor the angular component is exactly zero, so a working drive there is a slider. Uncertain rotational pitch and idle geometry need never be resolved. We group adjacent proven sliders because both the endpoint and the measured first-moment derivatives are unchanged by their exchange. Other orders start as an outer set, including orders that additional constraints might independently exclude.

## 3. Reject an order only when the measured reaction is impossible

For a proposed order use the [loaded first-moment recursion](../screw/THEORY.md). Let $l_i$ be the loaded translation slope, a vector with radius $d_{l_i}$. Let $b_i$ be the loaded offset with radius $d_{b_i}$. Both come directly from the sensor slabs. At the measured positions $q$, let $\gamma_i=|q_i|d_{w_i}$. The operator norm of the rotation difference is bounded by geodesic angle, itself at most $\gamma_i$ by integrating along the straight line between angular generators. The same argument integrated over joint travel gives a difference at most $|q_i|\gamma_i/2$ for the integral of rotations.

For a suffix, let $S$ bound the norm of its estimated first-moment shift and $E_s$ its error. Initialize $S=0$ and

$$E_s=\sum_{k\ \mathrm{idle}} |q_k|(\lVert l_k\rVert+d_{l_k}).$$

An idle drive cannot be an ancestor of a working drive. Its exact contribution to any working subtree is either absent or a rotated integral with norm at most the term above. This bound allows arbitrary idle geometry and measured nonzero idle offsets. Process the working order backwards. Before inserting joint $i$, bound its predicted derivative error by

$$d_{l_i}+d_{w_i}S+(\lVert w_i\rVert+d_{w_i})E_s+
\left(\sum_{j\le i}\gamma_j\right)(\lVert l_i\rVert+\lVert w_i\rVert S).$$

Indeed the derivative is the prefix rotation through $i$ applied to $l_i+w_i\times s_{i+1}$. Multiply the bound by gravity magnitude and add the bias radius and brake sensor cap. Only an observation outside this interval excludes the order. Then update

$$E_s\leftarrow E_s+\gamma_i S+|q_i|(d_{l_i}+\gamma_i\lVert l_i\rVert/2),\qquad S\leftarrow S+|q_i|\lVert l_i\rVert.$$

By induction every compatible order survives. The gap heuristic used to choose a motion never deletes candidates.

## 4. Certify one coordinate target over every survivor

For a desired vector $q$, define $\beta_i=|q_i|d_{w_i}+\tau(\lVert w_i\rVert+d_{w_i})$. All unmarked quantities here are central estimates. The orientation radius is $\sum_i\beta_i$ by the bi-invariant rotation distance. From the telescoping center-shift formula the position radius is

$$d_r+\sum_i |q_i|\left[d_{p_i}+\lVert p_i\rVert\left(\sum_{j<i}\beta_j+\tfrac12 |q_i|d_{w_i}\right)\right]
+\tau\sum_i(\lVert p_i\rVert+d_{p_i}).$$

The inner sum pays for earlier rotations, the half term for integration along this drive and the final sum for the extra length of each integration interval. Add the estimated pose's distance to the goal separately for position and rotation. Maximize each sum over every surviving order. This proves the claim for the measured motor tube. The PD setpoint includes gravity preload and may differ from $q$. Only actual encoder positions relative to $q$ discharge the tracking condition.

## 5. A separating example

The [two swapped-axis mechanisms](../screw/THEORY.md) give identical locked data on every trajectory. The [current example](twins.json) supplies the same bytes on four branches. For a target 27.44 mm from neutral the computed common desired coordinates fit all 24 retained orders, with upper bounds 1.780 mm and 0.003241 rad. Both physical models passed the hold. At a target 131.64 mm from neutral the same two bodies require last angles in disjoint outer intervals, independent of the motion planner. No fixed terminal coordinate vector can meet that task for both. A single extra settled effort reading after a shared goal move sufficed on each realized branch. This is a necessity statement about information for a fixed common terminal coordinate choice. A feedback law could obtain that information in other ways.

## Connections

[Van Waarde et al.](https://arxiv.org/abs/1908.00468) already formalized how data can support a control decision without uniquely identifying a system. [Set-membership experiment design](https://arxiv.org/abs/2607.00844) studies finite-data acquisition for linear systems. [Body morphology learning](https://pubmed.ncbi.nlm.nih.gov/38091427/) supplies a related robotics context. This experiment asks how to exhibit a specific common command or a need for additional information with unknown ordering, bounded reaction errors and nonlinear rigid transformations. We claim neither priority for the general principle nor external validation of this implementation.
