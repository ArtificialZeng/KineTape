# Speed headroom in one traversal

Let \(s=t/T\) on each moving phase, \(0<r\le1\). Assume absolutely continuous commands, fixed command-dependent masks, and readout whenever moving. Use Euclidean stiffness coordinates (grounds and edge weights) and joint time-\(L^2\) output. For Fisher information assume independent \(dY_i=y_i\,dt+\sigma\,dW_i\) on observed intervals.

## Necessary headroom

Normalized progress \(p=x/H\) upward or \(1-x/H\) downward satisfies \(0\le p'\le1+r\). The deficit \(d(s)=(1+r)s-p(s)\) increases from zero to \(r\). Thus any two same-phase commands differ in height by at most \(Hr\).

Vary one internal edge \(ij\) with grounds fixed (equivalently, increase its weight and both independent diagonals equally). Its entire response derivative is \(\pm(x_i-x_j)\) at the two endpoints, zero elsewhere. Masking only reduces its norm. Hence for the observation Jacobian \(J\),

\[
s_{\min}(J)\le Hr\sqrt{2T},\qquad
I_{ij}^{\rm eff}\le 2H^2Tr^2/\sigma^2,
\]

even with all other parameters known. Locally unbiased estimation therefore requires standard deviation at least \(\sigma/(Hr\sqrt{2T})\). Meanwhile a ground column has squared norm at least \(\int x_i^2|\dot x_i|\,dt/v=H^2T/[3(1+r)]\). Thus \(\kappa(J)\le C\) requires \(r\sqrt{6(1+r)}\ge1/C\). At zero headroom all internal edge responses vanish.

## Matching construction

For colors \(k=1,\ldots,4\), set

\[
q_k(u)=\cos(2\pi ku)-\cos(2\pi(9-k)u),\qquad
p_k=u+\frac{r}{36\pi}q_k(u).
\]

These perturbations vanish at both ends and \(|q_k'|\le18\pi\). For smooth joins to holds, take a smooth clock \(u:0\to1\) flat at both ends with \(0<u'\le(1+r)/(1+r/2)\) inside (normalize a smooth unit plateau with sufficiently narrow end tapers). This preserves monotonicity and the speed cap.

The \(q_k\) are orthonormal in \(du\) and orthogonal to affine functions. With distinct local colors, each coefficient of a moving position in a row is therefore

\[
\pm\frac{36\pi}{Hr}\int_0^1 q_k(u)y_i(t(u))\,du
\]

(plus upward, minus downward). Subtract moving terms, average and divide by \(-H\) for the incident cross-weight sum. Since \(u'\) is uniformly bounded, these local inverse norms are \(O(1/(Hr\sqrt T))\). Thus the local speed penalty is sharp; this does not bound subsequent graph inversion uniformly in grid size.
