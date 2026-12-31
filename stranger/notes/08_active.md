# One probe to distinguish two static models

Assume accurate local kinematics and safe settling for every motor step $\|\delta\|_2\le r$, $r>0$. For stacked marker positions $x(q)$, let
$$
F=\tfrac12\|x(q)-x_\star\|_2^2,\qquad d=-\nabla_q F/\|\nabla_q F\|_2.
$$
Require $d^\top\delta\ge\alpha r$, $0\le\alpha<1$. This retains at least fraction $\alpha$ of the greatest first-order decrease. At zero gradient omit this constraint since strict first-order progress is impossible.

Let the two affine predictions of settled holding effort differ by $b+A\delta$. If $A=0$, no step improves separation. Otherwise choose a unit leading left singular vector $u$ of $A$. Project effort onto $u$, giving prediction gap
$$
G(\delta)=u^\top b+a^\top\delta,\qquad a=A^\top u\ne0.
$$

For each $s=\pm1$, set $v=sa/\|a\|_2$. Take $\delta_s=rv$ if feasible. Otherwise set
$$
w=v-(d^\top v)d,\qquad
\delta_s=r\left(\alpha d+\sqrt{1-\alpha^2}\,\frac{w}{\|w\|_2}\right),
$$
taking the normalized term as zero when $w=0$. Choose the candidate maximizing $|G|$.

Indeed, $rv$ maximizes $sG$ over the ball. If excluded, any point with slack improves by moving slightly toward $rv$. On the binding plane, Cauchy–Schwarz gives the displayed step. Testing both signs therefore maximizes absolute projected separation. It is positive because a nonconstant affine function cannot vanish throughout a set with interior.

When both models fit the current reading exactly ($b=0$) and $\alpha=0$, one feasible sign attains the full vector optimum $r\sigma_{\max}(A)$.

If combined linearization and measurement error in the projection is bounded by $\varepsilon$ under either model, the nearer prediction identifies the true candidate whenever $|G|>2\varepsilon$.
