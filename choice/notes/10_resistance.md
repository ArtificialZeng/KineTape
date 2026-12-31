# One driven tip, three floating tips

Change only the terminal boundary condition. Prescribe height 1 at the top-left tip of an open 2 × 2 grid. Apply a downward load of magnitude $p\ge 0$ there. The other tips have zero motor effort, no external load, and no contact constraints. Their heights are not prescribed.

Give every tip ground stiffness 1. Let each horizontal spring have stiffness $t$ and each vertical spring stiffness $s$, with $t+s=2$. Both fixtures below therefore have the same diagonal 3 and incident spring sum 2 at every tip. Every measured transfer row reads $3x_i-2H$ in either fixture.

Write the terminal heights as

$$
\begin{pmatrix}1&u\\v&z\end{pmatrix}.
$$

Zero effort at the floating tips imposes

$$
3u=t+sz,\qquad 3v=s+tz,\qquad 3z=su+tv.
$$

Substitution gives $z=2st/(9-s^2-t^2)$. The driven tip's elastic reaction at unit height is the reduced stiffness $k_{\rm eff}=3-tu-sv$.

| Horizontal $t$ | Vertical $s$ | $u$ | $v$ | $z$ | $k_{\rm eff}$ |
|---:|---:|---:|---:|---:|---:|
| 1 | 1 | 3/7 | 3/7 | 2/7 | 15/7 |
| 3/2 | 1/2 | 7/13 | 11/39 | 3/13 | 80/39 |

Thus the same transfer data predict neither a unique passive displacement nor a unique peak effort. The sole motor supplies $p+15/7$ or $p+80/39$. With the other tips clamped at zero, the driven reaction would instead be $p+3$ in both fixtures. The difference comes from motion of the unloaded neighbors. This is a static calculation only. It makes no claim about dynamic stability.
