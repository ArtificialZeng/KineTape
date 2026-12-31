# Arbitrary car subsets

Assume a fixed action, one varying binary profile per isolated site, all other profiles fixed, and safety exactly when the active count $S=0$. Under exchangeability draw $S$ with weights $w_s$, then a uniform $s$-subset of the $m$ sites. Unlike a window, arbitrary $k$ cars can reveal $h=\min(k,m)$ bits.

Write $(s)_j$ for falling factorials and $p_j$ for the probability that any specified $j$ bits are all active ($p_0=1$). Marginalization gives these numbers; conversely a specified pattern of $a$ ones and $b$ zeros has probability $\sum_{i=0}^b(-1)^i\binom bi p_{a+i}$. Thus the sharp no-hit endpoints are

$$\min/\max\ w_0:\quad w_s\ge0,\qquad \sum_{s=0}^m(s)_j w_s=(m)_j p_j\quad(0\le j\le h).$$

Every feasible vector lifts by uniform sampling. Degree-$h$ polynomial minorants/majorants of $1_{s=0}$ on this integer grid certify bounds. At $h=m$ the law is determined.

## Fixed pair law

Let $\mu=mp_1,\ \nu=m(m-1)p_2$ be feasible, $m\ge2$. If $\mu=0$ safety is certain. Otherwise set $j=\min(m-1,\lfloor1+\nu/\mu\rfloor)$. On the grid,

$$\frac{(s-1)(s-m)}m\le 1_{s=0}\le\frac{(s-j)(s-j-1)}{j(j+1)}.$$

The upper bound is attained on $0,j,j+1$ with $w_j=\mu-\nu/j$, $w_{j+1}=(\nu-(j-1)\mu)/(j+1)$ and remaining mass at zero. The pivot ensures nonnegative positive-count weights; the remainder equals the majorant expectation.

The minimum is $\max(0,L)$, $L=1-\mu+\nu/m$. For $L\ge0$ take masses $(L,\mu-mp_2,p_2)$ on $(0,1,m)$. Otherwise $\mu>1$: mix the adjacent-integer distribution bracketing $\mu$ with the distribution on $1,m$, both of mean $\mu$. By convexity the former minimizes the second factorial moment; the latter gives $m(\mu-1)>\nu$. Interpolation therefore attains zero.

## Exact witnesses (count:mass)

Each row fixes every pair cell to $1/4$. The minimum witnesses reflect the maxima under $S\mapsto m-S$.

| $m$ | Minimum | Maximum |
|---|---|---|
| 8 | 3:2/5, 4:1/2, 8:1/10 | 0:1/10, 4:1/2, 5:2/5 |
| 16 | 7:4/9, 8:1/2, 16:1/18 | 0:1/18, 8:1/2, 9:4/9 |

For the **largest possible gap** over pair laws, put $m=2r$ and use the same majorant with $j=r$. Off zero it lies between zero and $(r-1)/(r+1)$ by convexity and endpoint evaluation. Its expectation agrees across witnesses, so their safety gap cannot exceed this value. These rows attain it:

| $m$ | $(p_1,p_2)$ | Minimum | Maximum |
|---|---|---|---|
| 8 | (1/5, 3/35) | 1:32/35, 8:3/35 | 0:3/5, 4:2/5 |
| 16 | (1/9, 7/135) | 1:128/135, 16:7/135 | 0:7/9, 8:2/9 |

These are conditional laws, not a physical isolation test or a coupling across actions.
