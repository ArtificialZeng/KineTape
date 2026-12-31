# A posteriori floor and reaction certificate

Use upward reactions: $x\ge l$, $r=Kx-f\ge0$, $(x_i-l_i)r_i=0$. Assume simultaneous closed intervals for anchors $a_i^->0$, nonnegative edge weights $w_{ij}$ and loads $f_i$; floors are exact. For entry intervals take $w=-K_{ij}$ and enclose $a_i=K_{ii}-\sum_jw_{ij}$ by interval subtraction, intersecting with any proven anchor bounds. Noise estimates alone are not enclosures. For joint coverage $1-\delta$, the certificate inherits that coverage.

**Residual to displacement.** Clip any supplied approximation $y$ to the floors. Define

$$b_i=\frac{f_i+\sum_j w_{ij}(y_j-y_i)}{a_i}-y_i
=-\frac{(Ky-f)_i}{a_i},\qquad [b_i^-,b_i^+]=\operatorname{range}(b_i).$$

Take numerator endpoints by coefficient signs, then divide by both anchor endpoints. Set

$$t_+=\max_i[b_i^+]_+,\quad t_-=\max_i\min\{y_i-l_i,[-b_i^-]_+\},\quad
L=\max(l,y-t_-),\quad U=y+t_+.$$

At a positive maximum of $e=x-y$, pad $i$ is free, hence $a_i e_i\le(Ke)_i=a_i b_i$. At a positive maximum of $-e$, $-a_i e_i\le(-Ke)_i=-a_i b_i-r_i$, and $-e_i\le y_i-l_i$. Thus $L\le x\le U$. This M-matrix maximum principle charges no spurious error for positive reaction at a floor. The unit constant is attained on isolated pads; no factor depends on grid size.

**Componentwise refinement.** Write $d_i=a_i+\sum_j w_{ij}$ and $T_i(z)=(f_i+\sum_jw_{ij}z_j)/d_i$. Complementarity gives $x_i=\max(l_i,T_i(x))$. By monotonicity set

$$X_i^-=\max(l_i,\min T_i(L)),\qquad X_i^+=\max(l_i,\max T_i(U)).$$

Extrema over a row box occur at vertices (positive-denominator linear fractions are monotone or constant in each variable). Thus $x_i-y_i\in[X_i^--y_i,X_i^+-y_i]$. For reactions form the signed interval

$$[s_i^-,s_i^+]=\operatorname{range}\left(a_i l_i+\sum_jw_{ij}(l_i-z_j)-f_i\right),\qquad X^-\le z\le X^+.$$

Then $r_i\in[[s_i^-]_+,[s_i^+]_+]$. If $s_i^-\ge0$ contact is certain (strict pressure if positive); $s_i^+<0$ certifies separation. Otherwise contact is unresolved; zero reaction alone does not imply separation.

Row extrema are sharp given independent neighbor boxes, not necessarily globally attainable with shared edges. Cost is linear for degree four. Small anchor lower bounds weaken the shifts. `certificates.py` uses ordinary floating point; rigorous machine certification requires outward rounding throughout, especially near zero.
