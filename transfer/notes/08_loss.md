# One missing free-force trace

Let pad $p$ lose its entire force trace, not its position. Assume noiseless data, $H>0$, and full column rank at each surviving free row for the constant, own displacement and same-group neighbor displacements. Smooth monotonicity alone does not guarantee rank.

Each surviving row gives $d_i=K_{ii}$, same-group weights and cross sum $s_i$ (constant term $-Hs_i$). Symmetry recovers even the same-group edges touching $p$ from their other ends. In its cross component $C$, let $S$ be the group containing $p$. Counting each cross weight once per side gives

$$s_p=\sum_{i\in C\setminus S}s_i-\sum_{i\in (C\cap S)\setminus\{p\}}s_i.$$

Thus no additional cross ambiguity appears. All grounds except $a_p$ are known.

**AABB.** Cross edges form a matching: locally copy the opposite endpoint's sum, or use zero if isolated. Only $d_p$ remains unknown. At any prescribed configuration, every other actuator force is determined, including holding reactions. The missing force is

$$F_p=a_px_p+\sum_{j\sim p}w_{pj}(x_p-x_j).$$

It is determined exactly when $x_p=0$; changes at fixed $x_p$ are also known. A calibrated $a_p$ restores the whole row by addition. No other single ground or cross weight suffices: increasing $a_p$ by $\epsilon>0$ preserves every surviving observation and every edge but shifts $F_p$ by $\epsilon x_p$.

**Other cuts.** A known cross weight can repair a cycle, not the missing ground. Subtract it from both endpoint sums and remove that edge. If the remainder is acyclic, repeatedly assign a leaf's residual sum to its sole edge and subtract it at the neighbor. On an unresolved alternating-group square with positive weights, alternating small $\pm\epsilon$ preserves all sums and grounds but changes a corner's holding force when its two opposite-group neighbors have unequal heights. With strictly positive weights, a surviving force is unique iff the two neighbors flanking it on every unresolved cycle have equal heights.

**Blind AABB schedule.** Identical same-group horizontal motions hide their weights even with intact sensors. Those springs contribute zero throughout this transfer. With full rank after combining identical traces, the same force predictions hold on this transfer, not at arbitrary configurations.
