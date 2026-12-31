# Static correction for measured pose errors

Let $\theta$ list the diagonal entries $K_{ii}$ and one weight $w_{ij}$ per undirected edge. Define
$$
(A_Z\theta)_{it}=K_{ii}Z_{it}-\sum_{j\sim i}w_{ij}Z_{jt}.
$$
Write $X+E$ for the measured poses and $X+E+D$ for the true poses, with $\max_{it}|D_{it}|\le\delta$ (zero for exact tracking measurements). Each true pose must be feasible and supported. Select only confirmed reaction-free rows with $R$; for example, retain $(i,t)$ if $(X+E)_{it}+\delta<h$. Discarding a reading does **not** discard that site's displacement from neighboring equations. Arbitrarily large reactions on erased rows vanish under selection. Require $BRA_X=I$ for this actual mask, not merely the planned mask.

Use vector and induced matrix infinity norms. With $M=RA_{X+E}$, the selected data satisfy
$$
y=M\theta+RA_D\theta+\eta,\qquad \|\eta\|_\infty\le\epsilon.
$$
Each row has at most five coefficients, so $\|RA_D\|_\infty\le5\delta$.

## Correction and certificate

Set $b=By$, $T=BR A_E$, $q=\|T\|_\infty$, $\beta=\|B\|_\infty$, and $u=5\beta\delta$. Starting at $z_0=b$, iterate
$$
z_{k+1}=b-Tz_k.
$$
Since $BM=I+T$, for any iterate $z$ the computable residual $r=b-(I+T)z$ satisfies
$$
r=(I+T+BRA_D)(\theta-z)+BRA_Dz+B\eta.
$$
The reverse triangle inequality therefore gives, when $q+u<1$,
$$
\|z-\theta\|_\infty\le
\frac{\|r\|_\infty+\beta\epsilon+u\|z\|_\infty}{1-q-u}.
$$
Return $z_k$ when this bound meets the requested total tolerance. Alternatively, stop when $\|z_{k+1}-z_k\|_\infty\le(1-q)\tau$: the update contracts by $q$, so summing the geometric tail bounds the distance from $z_k$ to the measured-data fixed point by $\tau$. Report the total bound even then; further iteration need not remove measurement bias. Recovering $a_i=K_{ii}-\sum_{j\sim i}w_{ij}$ amplifies the bound by at most $1+\deg(i)$.

## Large measured errors

No pattern restriction on $E$ is needed. If contraction fails, seek a left inverse $C$ of $M$ directly. The same certificate holds with $B=C$, $T=0$, and $b=Cy$ because $CM=I$; require $5\|C\|_\infty\delta<1$. Failed norm tests are inconclusive. Rank loss precludes uniform linear recovery; an unmasked arbitrary reaction invalidates the noise guarantee.
