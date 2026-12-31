# Paying for successive splits

Assume known base terms, quasistatic readings and fixed stiffnesses. Each serial query begins with the pair level. One partner rises by $d>0$ at speed $v$, holds for $\tau>0$ to sample, then waits while its mate catches up. Relative to simultaneous ascent, this costs $a(d)=d/v+\tau$ extra time and consumes $d$ of remaining stroke, without extra travel. Charge every split, even on a previously sampled pair.

After subtracting the base effort, $y=dw_i+e$, $|e|\le\eta$. Intersect the current stiffness interval with $[(y-\eta)/d,(y+\eta)/d]$ and map back to costs. Retain all intersections. Adversarial errors need not average out.

Let $S$ contain the intervals and remaining strokes, and $R(S)$ be the static minimax regret. For extra-time budget $B$ and a finite query menu, the best guaranteed terminal regret is

$$
V(S,B)=\min\left\{R(S),\min_{q=(i,d)}\sup_y V(S_{q,y},B-a(d))\right\}.
$$

Allow only stroke-feasible, affordable queries and consistent readings. An empty minimum is infinite. The alternatives are stopping now or paying before observing. Positive dwell bounds depth. Stop with a certificate only when $R(S)\le\epsilon$, not merely when $V(S,B)\le\epsilon$.

**Example.** Two triangle peaks reduce to $3+w$ versus $5$, with $w\in[0,4]$. Set $v=1$, remaining stroke $1$, $\tau=0.05$, $\eta=0.02$, $\epsilon=0.1$. At $d=0.1$, $y=0.2$ leaves $[4.8,5.2]$ for the first peak. Neither choice qualifies. At $d=0.2$, $y=0.39$ narrows it to $[4.85,5.05]$. Choosing the first risks at most $0.05$. Indeed, any second reading leaves width at most $0.2$, so choosing by midpoint guarantees $0.1$. Both splits cost $0.40$ together, versus $1.05$ for one full split from the outset.
