# Checkerboard exchange with roll

Use unit grid spacing, centered coordinates and fixed horizontal contact locations. Holding pads follow the rigid plane; only free strokes must be monotone. Let \(T_A,T_B\) span the sampled slope vectors \((\alpha,\beta)\) while A, B respectively are free.

For a formerly invisible edge perturbation, write \(R,W,U,D\) for its right, west, up and down values (missing edges zero). Their sum vanishes, canceling the plane height at the row’s own location. The readout change is

\[
\delta y_i=-\alpha(R-W)-\beta(U-D).
\]

Thus a circulation survives **exactly when** \((R-L,U-D)\perp T_{\mathrm{side}(i)}\) everywhere. Heave alone lifts nothing.

If both spans are nonzero, all cycles lift except in one configuration. Sweep vertices in increasing \(x+y\). With left and down known, the incident sum and one slope \((p,q)\) determine right and up whenever \(p\ne q\). Sweeping by \(x-y\) instead requires \(p\ne -q\). The open boundary initializes either sweep. Both sweeps fail only when the two spans are opposite diagonal lines. For A along \((1,1)\), B along \((1,-1)\), A pairs right with up and left with down; B pairs left with up and right with down. Each pair sums to zero. Following pairs traces exactly the unit squares with A southwest; incomplete boundary pairs force zero. Independent alternating weights on these squares survive. Swapping slopes swaps the square color.

With tilt in only one phase, one slope direction leaves at least \((L-1)^2-L^2/2\) dimensions by constraint counting. Two independent directions suffice: at the leftmost nonzero column, constrained vertices have left and hence right zero, then both vertical values zero. Unconstrained vertices therefore have only right available, also zero.

## One-axis design

Keep \(H(t)=H\), \(\beta=0\), and use \(\alpha=\varepsilon f(t)\) with a smooth unit-peak bump inside each phase. Sample each peak and two distinct free heights outside its bump. This separates tilt from the diagonal and incident sum without changing strokes or the flat handoff. For minimum nominal free-tip clearance \(g>0\) on the bump supports, require \(|\varepsilon|(L-1)/2<g\) and equivalent holder travel margin. Cycle signals scale as \(|\varepsilon|\), so noise amplification grows as \(1/|\varepsilon|\) at fixed grid and sampling. Strictly stationary holders would forbid this design.
