# Locating a revolute axis from one motion

Let $x'=Rx+t$ map pre-motion points to post-motion points in a common frame. Assume a pure rotation with exact $R\ne I$. Choose a unit axis $u$ and angle $0<\theta\le\pi$ consistent with the right-hand rule. Set $Jv=u\times v$ and $P=I-uu^\top$.

The axis point $c$ nearest the frame origin satisfies $Pc=c$ and
$(I-R)c=t$, since it is fixed. Adding any $\lambda u$ leaves this equation unchanged. The motion determines the line, but cannot select a physical pivot along it.

By Rodrigues' formula,
$$
I-R=(1-\cos\theta)P-\sin\theta\,J,\qquad J^2=-P.
$$
Multiplying by the transpose gives
$(I-R)^\top(I-R)=4\sin^2(\theta/2)P$.
Thus for measured translation $\tilde t$, the perpendicular least-squares estimate is
$$
\boxed{\hat c=\tfrac12\left(P\tilde t+
\cot(\theta/2)\,u\times\tilde t\right).}
$$
At a half-turn this reduces to $P\tilde t/2$ for either axis sign.

For $\tilde t=t+\varepsilon$, axial noise drops out. Since $P\varepsilon$ and $J\varepsilon$ are orthogonal and equally long, the exact error is
$$
\|\hat c-c\|=\frac{\|P\varepsilon\|}{2\sin(\theta/2)}.
$$
The worst-case amplification is attained by transverse noise and grows as $1/\theta$ for small angles in radians. For fixed $c$, the translation shrinks as $t=-\theta Jc+O(\theta^2)$. At identity motion, neither axis direction nor location is observable.
