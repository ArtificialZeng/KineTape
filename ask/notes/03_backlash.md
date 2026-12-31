# What synchrony hides

Compare two bodies differing only by $\Delta w$ on an unqueried pair. At a common load and sample time, write the observed efforts as $F^a(x)=K^a x+P^a(x)$, including fixed holder heights in $x$ and all sensed pressures in $P^a$. With $d=e_i-e_j$, the spring law gives $K^1-K^0=\Delta w\,dd^\top$.

**Matched actual motion.** Replay the same realized path in both models. The contrast is exactly
$$
\Delta F_k=d_k\Delta w(x_i-x_j)+P^1_k(x)-P^0_k(x).
$$
Exact synchrony hides the spring. Body-dependent pressure responses can remain visible. Check pressure equality on every observed row, including opposite-side neighbors. Conversely, with known pressure and baseline, even a tiny measured nonzero gap identifies $w$ from one noiseless endpoint effort.

**Matched commands.** Let $u_i=u_j$, $\|x^a-u\|_\infty\le\delta$. Suppose $P^0_k$ is $L_k$-Lipschitz in sup norm and the same-position pressure contrast is bounded by $\rho_k$ throughout the tracking tube. Adding and subtracting $F^0_k(x^1)$ gives
$$
|\Delta F_k|\le 2\delta |d_k\Delta w|+
(\|K^0_{k,:}\|_1+L_k)\|x^1-x^0\|_\infty+\rho_k.
$$
The middle displacement is at most $2\delta$. Neighbors lose only the first term. Without pressure bounds, tracking tolerance alone cannot certify concealment.

**Observation test.** For feasible paired histories with independent bounded errors $\pm\eta_k$ per reading, a common transcript exists iff every sample contrast is at most $2\eta_k$, including position telemetry with its own tolerance. The bound supplies a sufficient test only. Overlap is not equality of observation laws. Repeated noisy readings may resolve small differences.
