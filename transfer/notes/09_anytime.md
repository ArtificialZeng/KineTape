# Can we trust the next command yet?

At elapsed time $t$, retain only past free samples of row $i$. Stack measured local positions $(x_i,(-x_j)_{j\sim i})$ as rows of $D$ and measured forces in $y$. The fixed coefficient vector $\theta=(K_{ii},(w_{ij})_{j\sim i})$ is nonnegative. Assume quasi-static response, entrywise position error at most $\delta$, and force error at most $\epsilon$, simultaneously throughout the exchange. Thus
$$
\|y-D\theta\|_\infty\le\epsilon+\delta\|\theta\|_1.
$$

Reuse the retained regression pseudoinverse. Set $u=(D^\dagger)^T\mathbf1$ and
$$
\gamma=\min_k(D^Tu)_k-\delta\|u\|_1.
$$
If $\gamma>0$, nonnegativity gives $\gamma\|\theta\|_1\le u^Ty+\epsilon\|u\|_1$, so take the right side divided by $\gamma$ as $M$. Otherwise use an independently justified upper bound on $\|\theta\|_1$, or $M=\infty$. Reject inconsistent negative bounds.

For the proposed target, form the same signed position vector $z$, with entrywise tracking uncertainty $\eta$. Set $v=(D^\dagger)^Tz$. Predict $\hat f_i=v^Ty$ and compute
$$
R_i=\epsilon\|v\|_1+
M\big(\|z-D^Tv\|_\infty+\delta\|v\|_1+\eta\big).
$$
Indeed, subtract $v^Ty$ from the true target force, then bound the feature mismatch, regression error and tracking error separately. The mismatch term retains unseen directions even before full rank. With no samples use zero witnesses; an infinite bound contributes zero only for an exactly zero multiplier.

**Go** only if every required $R_i$ meets its force tolerance and every prescribed support inequality $c^Tf\ge b$ satisfies
$$
c^T\hat f-b\ge\sum_i |c_i|R_i.
$$
Include required holding rows, even if never observed. Otherwise withhold certification; failure need not imply danger. These deterministic bounds permit repeated checks without a stopping-time penalty. They certify the target only, not the intervening motion.
