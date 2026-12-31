# One stroke with unknown inertia and damping

Assume exact tracking, known height and timing, and noiseless continuous effort in a fixed signed coordinate. On each open free interval, let

$$
y_i=m_i\ddot x_i+c_i\dot x_i+d_i x_i+\eta_i,
\qquad \eta_i=b_i-Hr_i,\qquad r_i=\sum_j w_{ij}.
$$

Coefficients are constant, inertia and damping are diagonal, and the opposite group stays at $H>0$. Ground stiffnesses are unknown.

For normalized time $s=t/T$, prescribe $q(s)=10s^3-15s^4+6s^5$. Use $x_i=Hq$ on ascent and $H(1-q)$ on descent. Since $q'=30s^2(1-s)^2$, each stroke is strictly monotone inside, with velocity and acceleration zero at both ends.

Let $Y_0,Y_H$ denote one-sided **free** effort limits indexed by height, not chronology. Then $\eta_i=Y_0$ and $d_i=(Y_H-Y_0)/H$. No held sample is needed. Set $R_i=y_i-d_ix_i-\eta_i$. In the time inner product over the stroke,

$$
\langle\dot x_i,\ddot x_i\rangle=[\dot x_i^2/2]_0^T=0.
$$

Both regressors have positive squared norm. Thus projection of $R_i$ onto velocity and acceleration gives $c_i$ and $m_i$, respectively, each inner product divided by its regressor's squared norm. This works for any nonconstant twice continuously differentiable stroke with those endpoint conditions. A constant-speed ramp instead hides inertia and confounds damping with the intercept.

**Bias limit.** Known bias gives $r_i=(b_i-\eta_i)/H$. With independent unknown offsets, increase one edge by small $\epsilon>0$, decrease both endpoint grounds by $\epsilon$, and increase both endpoint offsets by $H\epsilon$. All traces agree for every profile, yet both sums change.

For one common bias $b$, each edge contributes once to each color total, so

$$
\sum_{i\in A}\eta_i-\sum_{i\in B}\eta_i=(|A|-|B|)b.
$$

Odd side length therefore identifies the bias and all sums. For even side length, pair consecutive columns horizontally in every row. Apply the edge perturbation to every pair. Each vertex changes once, preserving a common offset and positive grounds for sufficiently small $\epsilon$. Thus even a shared bias is not identifiable there.
