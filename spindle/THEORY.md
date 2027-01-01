# What a single torque history determines

[Study](README.md) · [Signal basis](signal.py) · [Decoder](policy.py) · [中文](../docs/spindle.zh-CN.md)

**Claim.** In the family below, two full-rank excitation records of a single scalar yaw effort, separated by one rigid pickup, uniquely determine the labeled slide tree, the docked leaf, every link mass in units of payload mass, and every slide vector in units and coordinates of the pickup radius. The interval decoder can also certify these discrete decisions and bound the error of an adaptively selected terminal command under stated noise assumptions. The continuous estimates themselves have uncertainty. A separate nonlinear estimator has a weaker stopping rule.

## Mechanical assumptions

There is one calibrated vertical yaw coordinate $\phi$ and a finite rooted tree of horizontal translations below it. An unknown slide is ancestral to every slide. Motor labels are arbitrary. Slide $i$ contributes a constant nonzero planar vector $v_i$ times normalized position $q_i$. Include polarity and gain in $v_i$. Use complex coordinates, with $+i$ counterclockwise. Every slide carries its own strictly positive mass. Fix any rigid home offsets and inertias. The inertial parameters and yaw transducer are constant through two turns, except for one payload attached at rest to a leaf. Its mass $m_L>0$, nonzero home COM $p$, and central inertia are unknown.

Motion is prescribed exactly. Position, velocity and acceleration jets and the pickup instant are known. The scalar output is yaw effort times an unknown positive gain $\lambda$, plus constant bias, viscous drag and independent measurement error. No other external yaw moment is allowed. The task specifies terminal displacements relative to a pure yaw turn, in the rotating frame with complex unit vector and length set by $p$. The two endpoint coordinates are signed radial and tangential fractions. Predicting absolute coordinates would require more information.

## Coefficients from angular momentum

Write $i\preceq b$ when slide $i$ carries body $b$, inclusively. Its rotating-frame COM is $r_b=p_b+\sum_{i\preceq b}q_i v_i$. World positions rotate by $e^{i\phi}$. For $w=\dot\phi$ and $d=\ddot\phi$, body $b$ contributes the following angular momentum about the axis.

$$
J_b w + m_b\left(w|r_b|^2+\operatorname{Im}(\bar r_b\dot r_b)\right).
$$

Differentiate and use $\operatorname{Im}(\overline{\dot r_b}\dot r_b)=0$. Let $M_i$ be the free mass of subtree $i$ and $M_{ij}$ the intersection mass of two subtrees. Define, within either record,

$$
L_i=\lambda\sum_{b\succeq i}m_b\bar p_b v_i,\qquad
Z_{ij}=H_{ij}+iS_{ij}=\lambda M_{ij}\bar v_i v_j.
$$

Here $H$ is symmetric and $S$ skew symmetric. The output follows

$$
y=a+bw+Cd+2\operatorname{Re}(L)^\top(dq+w\dot q)
+\operatorname{Im}(L)^\top\ddot q
+d q^\top H q+2w q^\top H\dot q+q^\top S\ddot q+\eta .
$$

The base rotor, home radii and central inertias enter $C$. Its change cannot give the pickup radius in isolation. The signed area term survives for orthogonal axes when their dot product vanishes. The real and imaginary parts here are separately estimated coefficients of **one real waveform**. There are $n^2+2n+3$ independent regression columns. Require full column rank in each used window. The implementation rejects numerically weak prefixes.

## Exact reconstruction

Use unsubscripted coefficients for the free record and $\Delta$ for loaded minus free. Set $h_i=H_{ii}$, $D_i=\Delta H_{ii}$ and $A_i=\Delta L_i$.

1. $D_i=\lambda m_L |v_i|^2$ and $A_i=\lambda m_L\bar p v_i$ on the carrying path. Both vanish elsewhere. On that path $D_i/h_i=m_L/M_i$ increases strictly from trunk $r$ to docked leaf $t$ because each intervening link has positive mass. This fixes both ends, including for a single chain.
2. Since $M_{ri}=M_i$, every port, including one on an unloaded branch, obeys

$$
u_r=\frac{v_r}{p}=\frac{D_r}{\overline{A_r}},\qquad
w_i^*=\frac{v_i}{v_r}=\frac{h_i}{\overline{Z_{ri}}},\qquad
u_i=u_r w_i^* .
$$

The star labels a ratio here. Conjugation is shown with a bar.

3. Two ports are comparable by ancestry exactly when $Z_{ij}\ne0$. For comparable ports,

$$
\rho_{ij}=\frac{|Z_{ij}|}{\sqrt{h_i h_j}}
=\sqrt{\frac{\min(M_i,M_j)}{\max(M_i,M_j)}} ,\qquad
\frac{M_i}{m_L}=\frac{|Z_{ri}|^2}{h_i D_r}.
$$

Orient each comparable pair from larger to smaller subtree. The smallest strict ancestor is the parent. Equal masses on separate branches cause no ambiguity. Subtract the immediate child subtree masses to obtain each local mass. This proves uniqueness.

4. For each inferred leaf stack the real and imaginary parts of the row of $u_i$ masked by its ancestors. Solve for the minimum-norm real motor vector giving $+g$ on the docked leaf and $-g$ on every idle leaf. The check below includes the nominal solve residual and rejects out-of-range commands. Reconstruction alone does not imply reachability.

**Limits.** Rotate the whole mechanism freely. A common length rescaling with inverse-square mass rescaling and consistent central inertias also preserves the effort, as does trading mass scale for sensor gain. Therefore absolute length, orientation and kg are generally unavailable. If the yaw rotor has two independent slide trees, rotate the entire unloaded tree including its home offsets around the axis. Its angular momentum stays identical for every trajectory. Its displacement relative to the loaded tree changes. The common slide assumption supplies a physical reference where that ambiguity would remain.

## Conditional stopping guarantee for the original decoder

Fix all probe windows before sampling. Let $P$ be the least-squares inverse for one such window, and $K=(n^2+2n+3)(1+6)$ count the scalar coefficient coordinates over all looks. Suppose samples are independent mean-zero sub-Gaussian with noise proxy $\sigma$. For each fitted coordinate take radius

$$
\epsilon_j=\sigma \|P_{j,:}\|_2\sqrt{2\log(2K/\alpha)}.
$$

In exact arithmetic a union bound gives simultaneous coverage at least $1-\alpha$ per run. Skipped rank-deficient looks require no estimate. Nested looks can be dependent. Couple all looks to a full prewritten noise sequence, since motion follows the fixed waveform up to commitment. Combine component widths by Euclidean norm for complex disks and add radii for differences. The code adds a small numerical cushion. There is no proof for floating-point roundoff.

On this coverage event the true coefficients remain inside all intervals. A positive lower bound proves a nonzero entry. To certify zeros without a minimum link mass, bound each $\rho$ by interval arithmetic and use the following implications.

* If $i,j$ are comparable, $\rho_{ij}\ge \rho_{ik}\rho_{jk}$ for any $k$. The right side vanishes unless both are comparable with $k$. Otherwise use the triangle inequality in $\frac12\log M$. An upper bound below a product of lower bounds proves separation. The trunk gives a positive witness for every incomparable pair in the noiseless limit.
* If $i$ is known on the load path and $j$ is also on it, they are comparable and $D_j/h_j\ge \rho_{ij}^2 D_i/h_i$. A violated inequality or certified separation excludes $j$. The decoder waits on unresolved entries.
* Require disjoint extrema for the trunk on the carrying path. Require strict interval order for $\rho_{ri}$ versus $\rho_{rj}$ on every comparable pair. Check the resulting ancestral closure, docked leaf and whole path. With a correct model and simultaneous coverage, every accepted discrete choice is forced.

For a ratio $z=N/B$ with disk radii $e_N,e_B$, require $|\hat B|>e_B$. Subtract $\hat z B$ from $N$ to obtain the radius $(e_N+|\hat z|e_B)/(|\hat B|-e_B)$. Apply this to the trunk scale and each relative vector. The trunk ratio is exactly one. For the chosen real command $q$, leaf path $P_t$, target $g_t$ and $s_t=\sum_{i\in P_t}\hat w_i^*q_i$, the triangle inequality gives

$$
E_t \le |\hat u_r s_t-g_t| + e_{u_r}|s_t|
+(|\hat u_r|+e_{u_r})\sum_{i\in P_t}e_{w_i^*}|q_i|.
$$

Commit only if all these bounds are at most 0.008 and all commands are in range. The probability of a wrong discrete decision or out-of-tolerance commitment is at most $\alpha=0.01$ **unconditionally per run under the assumptions**. This does not bound the conditional error rate among accepted trials, guarantee acceptance, cover actuator error or protect the approach trajectory. The second experiment uses none of this guarantee.

## Two indistinguishable first-order worlds

Take $A$ along $y$ as trunk, $B$ along $x$ below it, $C$ along $y$ below $B$ carrying cargo. Let empty $D$ point along $x$. Attach $D$ to $A$ in one world and $B$ in the other. All free link COMs are on the yaw axis at home. Gains, masses, inertia tensors, pickup and port labels match. The pickup radius defines positive $x$.

For every yaw trajectory substitute $\epsilon q$ for slide motion. The constant and linear coefficients in $\epsilon$ match for every slide history before and after pickup. The additional link changes the quadratic term, including $H_{BB}$ and $H_{BD}$. Static observations at home and the entire first-order expansion cannot select a world.

Let $b,d$ denote normalized radial contributions from the two horizontal drives. A common command with worst-case error $e$ must satisfy $|b-g_x|\le e$, $|d+g_x|\le e$, $|b+d+g_x|\le e$. Subtracting the last two gives $|b|\le2e$, hence $e\ge |g_x|/3$. Equality is attained by $b=2g_x/3$, $d=-4g_x/3$ with $A,C$ supplying $-g_y,2g_y$. These commands are feasible in the paired generator. The lower bound holds for each shared endpoint, including each fixed realization of a randomized common command.

## Follow-up at higher noise

[The point estimator](refit.py) proposes the path from $\Delta L$ and orders its endpoints by $|A_i|^2/h_i$. It thresholds the free overlaps and estimates subtree order. Conditional on this graph, define the matrix $P$ of inclusive path indicators with one row per link and $u_i=v_i/p$. Unknown positive coefficients are $k_b=\lambda m_b|p|^2$ and $k_L=\lambda m_L|p|^2$. Fit both records with

$$
Z_{ij}=\bar u_i u_j\sum_b k_b P_{bi}P_{bj},\qquad
\Delta Z_{ij}=k_L\bar u_i u_j P_{ti}P_{tj},\qquad
\Delta L_i=k_L u_i P_{ti}.
$$

QR eliminates common linear nuisance terms and separate yaw inertias. Constrained least squares fits all remaining coefficients in the sample metric. With local residual Jacobian $J$, use the axis rows of $\sigma J^\dagger$ as a covariance factor. Split it into real and imaginary blocks $A,B$. If $F$ selects the leaf rows of $P$, the summed linearized squared tip uncertainty is

$$
q^\top \big[(AA^\top+BB^\top)\odot(F^\top F)\big]q .
$$

A Cholesky change of coordinates with a small ridge minimizes this cost under nominal endpoint constraints. Compare its worst local three-standard-deviation estimate with that of the ordinary minimum-norm plan. Curvature, graph errors and selection can invalidate local uncertainty. See [the second protocol](FOLLOWUP.md) for the exact decision rule.
