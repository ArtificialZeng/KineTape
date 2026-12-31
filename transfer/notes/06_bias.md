# Constant motor offsets and a required lift

Assume quasistatic readings with an unknown additive constant $b_i$ per free channel, unchanged stiffness, and a common known height $h$ for the masked carriers. For free side $S$, let $X_i$ contain sampled positions of $i$ and its same-side neighbors, and $k_i$ their stiffness coefficients. With cross sum $s_i$,
\[
y_i=X_i k_i+b_i\mathbf1-hs_i.
\]
Assume $[\mathbf1,X_i]$ has full column rank on the fixed-height records used to learn each local block.

**Fixed-height ambiguity.** Let $M$ be the unsigned vertex-edge incidence matrix of the cut. At $h=H\mathbf1$, the exact ambiguity is
\[
(w_{\rm cut},a,b)\mapsto
(w_{\rm cut}+d,\ a-Md,\ b+H Md),
\]
for every $d$ preserving feasibility. Indeed the data fix precisely $k_i$ and $b_i-Hs_i$; keeping the diagonal fixed forces the ground adjustment. Thus even a single isolated cross edge is locally invisible at interior parameters.

**Overlap, not a calibration stroke.** If delivery already requires lifting the load from $H$ to $H+\Delta$ ($\Delta>0$), let B begin that lift during A’s ordinary descent, after a sufficiently rich initial portion at $H$. B remains masked; A moves strictly below the load. No unloaded stroke changes. Compared with fixed-height transfer, summed absolute pad travel increases by $|B|\Delta$, exactly the required carrier travel; compared with lifting afterward, extra travel is zero. This requires safe concurrent motion and valid quasistatics; neither extra time nor energy is guaranteed zero.

On each descending row project orthogonally off $[\mathbf1,X_i]$ using all free samples. Require $\|P_i h\|\ge\gamma>0$. Then
\[
\hat s_i=-\langle P_i h,P_i y_i\rangle/\|P_i h\|^2,
\qquad |\hat s_i-s_i|\le\|e_i\|/\gamma
\]
for additive reading error $e_i$ and exact positions. A rich flat prefix followed by any sampled rise ensures nonzero projection, not necessarily good conditioning.

Only A’s sums are recovered directly. They suffice for AABB because every cut edge has a degree-one A endpoint. The original intercepts then give both sides’ offsets, and the diagonals give the grounds. Generally the surviving ambiguity is $M_A d=0$ (A rows only): two edges sharing an A endpoint can trade weight. If the task mandates constant height throughout free readings, the impossibility stands.
