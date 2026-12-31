# Canceling linear drift within one stroke

Read candidate row $i$ at four equally spaced times $k=0,1,2,3$. Assume quasistatic readings, known heights, and one additive bias affine across both stages. The resulting equation is

$$
y_k=A+Dk+b_i x_{i,k}+w(x_{i,k}-x_{j,k})+e_k.
$$
Here $A$ absorbs the unknown offset and constant holder force $-Hr_i$.

The four readings use heights in units of $H/20$.

| Pad | 0 | 1 | 2 | 3 |
|---|---:|---:|---:|---:|
| $i$ | 1 | 7 | 8 | 19 |
| $j$ | 1 | 7 | 8 | 9 |

Interpolate from zero through the samples to $H$. Both paths rise strictly. The first three reads are synchronized. Only the last splits the pair. An unqueried pair can stay synchronized.

Write $s_k=y_k-2y_{k+1}+y_{k+2}$. Both differences annihilate the affine bias. For columns $(1,k,x_i/H,(x_i-x_j)/H)$, replacing the last two rows by consecutive second differences leaves the lower-right block
$$
\begin{pmatrix}-1/4&0\\1/2&1/2\end{pmatrix}.
$$
Thus the determinant is $-1/8$, giving rank four. The synchronized stage yields $\hat b_i=-4s_0/H$. The split yields $\hat c_i=2hs_1/H$ and $\hat w=(4s_0+2s_1)/H$.

For arbitrary correlated residuals with $|e_k|\le\delta$, sharp absolute error bounds for $(b_i,w,c_i)$ are $(16,12,8h)\delta/H$. For independent equal-SD residuals, the corresponding standard deviations are $(9.80,7.48,4.90h)\sigma/H$. These use the original read weights, notably $(4,-6,0,2)/H$ for $w$, since the contrasts share reads. Bias curvature or a stage-dependent offset is not canceled.
