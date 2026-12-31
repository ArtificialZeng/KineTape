# Selecting supports after a lost slope

Write $b_i=\sum_j w_{ij}=d_i-a_i$. Assume $H,h>0$, exact surviving rows, and no independent ground constraints unless stated. A lost slope need not mean a lost row. With known $a_i$, any surviving sample at $x_i\ne H$ gives $d_i=(y_i-Ha_i)/(x_i-H)$. At $H$ it reveals only $a_i$.

## One erased row

Give the two colors signs $\sigma_i=\pm1$. Each edge contributes once to each color, so

$$\sum_i\sigma_i b_i=0,\qquad b_r=-\sigma_r\sum_{i\ne r}\sigma_i b_i.$$

Thus even with unknown grounds the missing spring sum is recoverable. Add the known $a_r$ to repair $d_r$. Alternatively, knowing just the signed ground total suffices since $\sum_i\sigma_i d_i=\sum_i\sigma_i a_i$. If one sample survives at $x_r>0$, use $d_r=(y_r+Hb_r)/x_r$. A zero-position sample alone cannot help because varying $a_r>0$ leaves it and all other rows unchanged.

**Sharp boundary for known grounds.** Keep edges positive in at least one completion consistent with surviving rows. All erased diagonals are identifiable iff each resulting component contains at most one erasure. Sufficiency follows by color balance per component, including isolated vertices. For necessity, average witness completions to make every retained edge positive simultaneously. Between two erasures, perturb successive path weights alternately by $+\epsilon,-\epsilon$. Both perturbation directions are feasible for small $\epsilon$. Only endpoint sums change, even for same-color endpoints.

## Safe selection with one unknown ground

Assume distance-three supports and fixed nonnegative tip pressures. Avoiding $r$ protects a support's score, not necessarily its optimality. Let $A$ be the best peak excluding $r$, and $B$ the best peak over remaining tips among supports **including** $r$ (empty maximum zero, infeasible minimum infinity). The optimum is

$$\min\{A,\max(B,h b_r+p_r+h a_r)\}.$$

If $r$ is compulsory, minimizing $B$ is always safe despite the unknown peak. Otherwise an $A$-minimizer is universally optimal iff $A\le\max(B,h b_r+p_r)$. If this fails, small and large positive grounds strictly favor opposite choices.
