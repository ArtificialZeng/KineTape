# Full rotation by a three-row bias

Index poses modulo four. At grid site \(i=(m,n)\), set
\(c=m+2n\pmod4\), and cycle \(t_n=1/4,1/2,3/4\) with increasing row number. Write \(t=t_n\). Prescribe the four heights by
\[
x_i(c-k)=h t^k,\qquad k=0,1,2,3.
\]
This \(4\times6\) periodic design carries exactly once per site. All free heights are positive with gap at least \(h/4\).

For a centered COM and \(L\ge4\), each pose spans the center. In any four-by-four block its support columns (local coordinates starting at zero) alternate \(p,q,p,q\), with \(|p-q|=2\). Both vertical support segments cross the middle horizontal line, bracketing the center. For odd sizes average the centers of the four nearest such blocks. Off-center COM requires checking the four hulls.

Let \(z_i(s)=-(Kx(s))_i/h\) on free poses, and \(v_n\) denote the edge weight from row \(n\) to \(n+1\) in a fixed column. Missing edges are zero. Form
\[
z_i(c-2)-t z_i(c-1)
=(1-t_nt_{n+1}^3)v_n+(1-t_nt_{n-1}^3)v_{n-1}.
\]
Indeed the contrast annihilates the diagonal and both horizontal neighbors; vertical neighbors carry at \(c-2\). Starting with zero above the top row, solve downward for \(v_{n-1}\). Divisors are uniformly positive. The absolute propagation factor over any three steps is
\[
\prod_{n=0}^2\frac{1-t_nt_{n+1}^3}{1-t_nt_{n-1}^3}
=\frac{31\cdot101\cdot253}{127\cdot29\cdot229}<1.
\]
Thus errors propagate with a summable geometric envelope, independent of column length.

Subtract the recovered vertical contributions \(w_{ij}x_j/h\) from \(z_i\), obtaining \(r_i\). Then
\[
r_i(c-3)-t^2r_i(c-1)=(1-t^4)w_{i,\mathrm{east}},
\]
since the west neighbor and diagonal cancel. Recover every horizontal edge, then obtain \(K_{ii}\) from pose \(c-1\) (coefficient \(-t\)) and subtract incident weights for \(a_i\). All remaining operations are bounded local maps. Hence for fixed known \(h>0\) the linear decoder has size-independent error gain in both maximum and Euclidean norms, assuming exact commanded heights and additive reading noise.
