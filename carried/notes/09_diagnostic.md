# Fifth loaded pose: testing for one extra spring

Assume exact, bias-free readings, fixed linear stiffness, and at most one extra spring of stiffness $s>0$ between nonneighbors. Freeze the four poses and masks. Let $T(M)$ stack their retained readings for matrix $M$. Assume $T$ is injective on the **linear space** of symmetric grid-supported matrices (including arbitrary diagonals). Reject the grid model immediately if no physically admissible grid fit exists; otherwise freeze its unique fit $\widehat K$.

## Account for absorption by the fit

For each nonedge $uv$, put $S=(e_u-e_v)(e_u-e_v)^T$. Solve $T(B)=T(S)$ in the grid space, ignoring sign constraints. Inconsistency rules out this candidate because a passing fit would require $B=(\widehat K-K_{\rm grid})/s$. Otherwise the true discrepancy is $sD$, where $D=S-B$ is known and $D_{uv}=-1$.

## Choose contacts and bounded commands

Choose a nonempty valid support $C$ spanning the projected COM; discard its readings. Write $F=C^c$, $m=|F|>0$. Set $x_C=h\mathbf1$ and allow each free command in $[a,b]$, $a<b<h$. For each surviving candidate check

$$D_{FF}\ne0\quad\text{or}\quad D_{FC}\mathbf1\ne0.$$

This is exactly when the retained residual $s(D_{FF}x_F+hD_{FC}\mathbf1)$ is not identically zero. If it fails, change support: randomization cannot reveal that discrepancy here.

A sufficient support rule: for every vertex $i$, the four-pose command columns of $C$ restricted to poses retaining $i$ have full column rank. Indeed, if $D_{FF}=0$, each free row is supported on $C$, so $T(D)=0$ forces it to vanish. By symmetry all remaining rows are also supported on $C$, hence vanish likewise, contradicting $D_{uv}=-1$. For example, a COM-spanning pair with distinct unmodified Walsh columns passes if each vertex loses at most one reading: two columns agree twice and differ twice.

## One physical holdout

Number free sites $1,\ldots,m$ and prescribe $x_j=a+(b-a)t^j$. Each visible candidate has a nonzero residual polynomial component of degree at most $m$. For $N$ candidates, among $Nm+1$ distinct rational values in $(0,1)$ at least one avoids every root. Select it algebraically **before** probing. Then a zero residual excludes every positive single extra spring under these assumptions.

Alternatively, draw free commands independently and uniformly from $q$ distinct allowed levels. For a fixed visible discrepancy, fix all commands except one with nonzero coefficient. At most one value cancels that component; a nonzero constant never cancels. Thus the miss probability is at most $1/q$, or zero for independent continuous draws. A random pass alone is not a certificate. Neither design guarantees a positive noise margin for arbitrarily small $s$ or rules out cancellation among multiple links.
