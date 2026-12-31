# A virtual static probe without settling

Assume calibrated net force commands and known diagonal masses and damping:
\[
m_i\,d\dot x_i+[d_i\dot x_i+(Kx)_i]dt=u_i\,dt-dr_i,
\]
where the downward reaction measure \(dr_i\) may include impulses. Positions are continuous; velocities may jump. Throughout acquisition require \(x\le h\mathbf1\) and actual supports spanning the projected COM.

For rows \(R\) needed together, intersect their certified free-time masks. On any resulting interval \((b,b+\tau)\), use
\[
q(t)=\tau^{-1}p((t-b)/\tau),\qquad p(s)=30s^2(1-s)^2
\]
and zero elsewhere. This nonnegative kernel integrates to one; both \(q,q'\) vanish at the endpoints. Thus even endpoint impacts contribute nothing. Integrating twice by parts gives, for every \(i\in R\),
\[
z=\int qx\,dt,\qquad
y_i=\int [qu_i+(d_i q'-m_i q'')x_i]dt=(Kz)_i.
\]
No velocities or initial rest are needed. Convexly combine interval pairs using identical weights across rows. Do not simply multiply a smooth kernel by a switching mask: internal boundary terms need not vanish. Separate row masks generally produce different poses.

The average respects the ceiling. To realize a supported static probe, keep a COM-spanning carrier set at height \(h\) throughout the weighted times. For a prescribed pose \(v\), enforce the mean \(z=v\), not merely the mean command. Otherwise, if \(\|z-v\|_\infty\le\delta\), the response bias is at most \(B_i\delta\), where \(B_i=a_i+2\sum_j w_{ij}\). Certification needs an upper bound on \(B_i\). A missed interior contact adds bias \(-\int q\,dr_i\).

Let reconstructed force and position have uniform errors \(E_u,E_x\). For nearest samples these can include sensor error plus a signal Lipschitz bound times maximum sampling distance. Since \(\|p'\|_1=15/4\) and \(\|p''\|_1=40/\sqrt3\), exact integration of the reconstructions gives
\[
|\hat y_i-(Kv)_i|\le B_i\delta+E_u+
E_x\left(\frac{15d_i}{4\tau}+\frac{40m_i}{\sqrt3\tau^2}\right)
\]
under correct masking. Include position reconstruction error when certifying \(\delta\) from samples.

For extra error budget \(\epsilon>0\), it suffices that
\[
\tau\ge\max\left\{\frac{15d_i E_x}{2\epsilon},
\sqrt{\frac{80m_i E_x}{\sqrt3\epsilon}}\right\}
\]
for all required rows. If common free time occupies at least \(\rho T\) in at most \(N\) intervals, the longest lasts at least \(\rho T/N\). This guarantees window length, not the desired mean; duty fraction alone cannot control fragmentation.
