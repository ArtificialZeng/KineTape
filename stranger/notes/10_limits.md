# The cost of unknown polarity

Consider one prismatic axis starting at a known zero. Let $u$ be cumulative signed motor displacement scaled by a known gain magnitude, so $x=\sigma u$ with fixed unknown $\sigma\in\{-1,+1\}$. Moves are exact, reversible and piecewise linear. At each endpoint the only polarity information is $y=x+e$, with adversarial $|e|\le\varepsilon$. Cost is total travel $\sum|\Delta u|$. The goal is $x\ge D>0$.

Both signs allow identical initial observations. The same first nonzero move therefore increases the shortfall $(D-x)_+$ in one world. Waiting gives no strict progress. Fixing the random seed gives the same obstruction to a pathwise guarantee.

**Guaranteed stop at the goal.** The infimum worst-case cost is
$$
D+2\varepsilon.
$$
Answer zero whenever $|u|\le\varepsilon$. Both signs remain possible, and no common stopping position succeeds. Any guaranteed finite policy must therefore sample at some first $|u|=a>\varepsilon$. Choose the consistent fixed sign giving $x=-a$ there. Travel already costs at least $a$, with at least $D+a$ remaining.

Conversely, probe $u=a=\varepsilon+\delta$ for any $\delta>0$. Now $\operatorname{sign}(y)=\sigma$. Stop if successful, otherwise move directly to $u=\sigma D$. Worst-case travel is $D+2a$. The strict threshold makes the infimum unattained.

**First crossing only.** If travel counts only until first reaching $D$, put $r=\min(D,\varepsilon)$. Under zero replies, follow the common path until $|u|=r$ and choose the sign giving $x=-r$. Neither world reached $D$ earlier. Travel costs at least $r+(D+r)$. For $D\le\varepsilon$, sweeping $0\to D\to-D$ attains $3D$. Otherwise the probes above approach the infimum $D+2r$. A crossing can go unobserved.

Without a positive lower bound on gain magnitude, even direct travel to $D$ is unbounded in raw motor units across instances.
