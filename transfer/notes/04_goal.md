# When is a target force predictable?

Assume noiseless, sufficiently rich data with exactly the stated cross-cycle ambiguity, strictly positive candidate weights and grounds, and a known static target $z$. Predictability means that **every compatible matrix gives the same full vector $Kz$**, including forces on previously masked rows.

**Criterion.** On every simple cross-edge cycle, $z$ must be constant on its A vertices and constant on its B vertices. The two constants may differ. Apply this test cycle by cycle; vertices off all cycles are unrestricted.

Indeed, perturb the weights around one cycle by alternating $+s,-s$, leaving the diagonal fixed. At a cycle vertex $i$ with cyclic neighbors $p,q$, the force change is

$$
(\Delta K z)_i=\pm s(z_p-z_q).
$$

It vanishes everywhere exactly when heights agree two steps apart. Strict positivity permits a small nonzero perturbation, proving necessity. Conversely, the given ambiguity is spanned by these perturbations, so the test annihilates every compatible difference. Thus any compatible completion computes the force when the test passes. This conclusion need not hold if insufficient excitation leaves additional ambiguities.

## Exact minimax example

On a $4\times4$ grid put only two diagonally opposite corners $b_1,b_2$ of one unit square in B. Call the remaining corners $a_1,a_2$; all other pads are in A. Start with unit grounds and unit weights. The only cross cycle is this square; other cross edges are pendant. The indistinguishable family has square weights, in A-by-B order,

$$
W(s)=\begin{pmatrix}1+s&1-s\\1-s&1+s\end{pmatrix},\qquad -1<s<1.
$$

For $z=H e_{b_1}$, $H>0$, write $f_0=K(0)z$. Then

$$
K(s)z=f_0+sH(e_{a_2}-e_{a_1}).
$$

Any data-based prediction is identical for $s=\pm r$, $0<r<1$. Their forces are $2rH$ apart in maximum norm, so at least one error is $\ge rH$. Taking $r\uparrow1$ and predicting $f_0$ gives the exact minimax worst-case error **$H$** (a supremum, not an attained endpoint).
