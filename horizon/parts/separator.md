# One additional scalar for fleet risk

Let $N$ count failed edges, $u=P(N>0)$, $p_1\ge\cdots\ge p_m$ their sorted marginal probabilities, $\mu=\sum p_i$, and $b=E[N(N-1)]$. Thus `factorial2` is **twice** the sum of unordered pair-intersection probabilities. No independence is assumed. For $m=0,1$, $u=\mu$ and $b=0$.

For $m\ge2$, the sharp **count-only** interval is

$$
L_0=\max_{1\le j\le m}\frac{2j\mu-b}{j(j+1)},\qquad U_0=\min(1,\mu-b/m).
$$

The Dawson–Sankoff lower bound follows from $(N-j)(N-j-1)\ge0$ on hits. For positive mean a maximizing index is $1+\lfloor b/\mu\rfloor$ for feasible moments. The upper bound uses $N(N-1)\le m(N-\mathbf1_{N>0})$.

**Keeping every marginal** gives the sharp interval

$$
L=\max(p_1,L_0),\quad U=\min\left(1,\min_{2\le j\le m}\left[\mu+\frac{T_j-b}{j}\right]\right),\quad
T_j=\sum_{i>j}(2i-2-j)p_i.
$$

No-hit lies in $[1-U,1-L]$. Indeed, on a hit, $(N-j)(N-1)$ is bounded above by the sum of weights $2i-2-j$ over failed indices $i>j$: when $N>j$, even the cheapest $N-j$ such weights sum to that product. Taking expectations on hits gives the upper inequalities.

**Attainment.** Fix any candidate $u$ in the interval; zero is trivial. On a probability space reserve mass $u$ for hits.

- Minimum $b$: lay consecutive intervals of lengths $p_i$ around a circle of circumference $u$, wrapping as necessary. Each covers its own length since $p_i\le u$. Multiplicity is $\lfloor\mu/u\rfloor$ or $\lceil\mu/u\rceil$, attaining a lower inequality with equality.
- Maximum $b$: choose $0\le c\le p_2$ with $\sum_{i\ge2}\min(p_i,c)=\mu-u$. Nest events of sizes $\min(p_i,c)$ on a common interval, then assign each residual $p_i-\min(p_i,c)$ its own disjoint singleton-only region. Total hit mass is $u$. For $p_j\ge c\ge p_{j+1}$ (set $p_{m+1}=0$), every nonsingleton contains the first $j$ indices and a prefix of the rest, attaining the corresponding upper inequality.

Mix these laws to obtain the specified $b$. Equal marginals $\mu/m$ recover count-only sharpness ($j=m$ suffices).

**Isolated bits.** Every constructed subset is realizable by activating exactly those sites. With $p_i=1/m$, all sites firing together with probability $1/m$ gives $b=m-1$ and no-hit $1-1/m$; exactly one uniformly staggered site gives $b=0$ and no-hit zero. All permitted windows agree. General profile constraints can exclude subsets, so the bounds remain valid but need not be sharp there. The statistic must apply to the decision law being evaluated.
