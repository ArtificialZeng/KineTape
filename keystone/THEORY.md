# Keystone · When one straight slide motion can set a finite pose

[Experiment](README.md) · [Controller](policy.py) · [Finite displacement](chord.py)

## What changes after commitment

At the last exposure or the decision to skip optics the controller has an estimated slide tree, capture frame, inertial package site and angular law. It retains the early clipped acceleration data and signs. It can continue to observe slides $q$ and heading $\phi$. A maneuver that is meant to keep the load still can therefore reveal a problem in the dynamics used to plan it.

For the [planar family](../moor/THEORY.md) at zero angular momentum, use the loaded, normalized coefficients $L,Z$ and $b$ with $Z$ Hermitian. Write $X$ for the world cargo location, $O$ for the fixed system center of mass and $\delta$ for the complex offset parameter identified using acceleration. With $h$ the empty-to-payload mass ratio,

$$
\begin{aligned}
X-O &= h\delta e^{i\phi}(1+b^\top q),\\
I(q)&=1+2q^\top\Re L+q^\top(\Re Z)q,\\
B(q)^\top&=(\Im L)^\top+q^\top\Im Z,\\
0&= I(q)\,d\phi+B(q)^\top dq.
\end{aligned}
$$

Complex products with $q$ here use ordinary transpose. Subtract the value at capture to eliminate $O$. Require positive inertia along the path. Assume a fixed load, a stationary captured object, rest start and no subsequent external wrench.

An instantaneous angular residual is **one scalar**. For example, the orbital angular momentum of a load relative to a fixed point is proportional to $\Im(\overline{X-O}\,dX)$, which vanishes for radial motion. A stationary point also contributes zero orbital momentum even if the body spins. Spin inertia still contributes. Thus a small residual alone cannot certify the payload's XY position.

Instead, [integrate the one-form](../beam/learn.py) along measured curves with different headings and slide directions. Refit continuous parameters of the same tree using both free segments, leaving all new samples out of the accelerometer equations. The early acceleration and switch observations retain the information that breaks scale ambiguities. Re-evaluate earlier sign constraints at the same recorded poses if present. Reuse the previous fit when a refit or the new target check fails. There is no new scale observation. The fit need not be unique or correct. The frozen-model arm isolates the contribution of continuing this procedure.

## Finite recoil along a chord

Fix a start $q_0$ and follow $q(s)=q_0+s d$ for $0\le s\le1$. Set $I_0=I(q_0)$, $B_0=B(q_0)$, $r=(\Re L+(\Re Z)q_0)^\top d$, and $w=d^\top(\Re Z)d$. Skew symmetry gives $d^\top(\Im Z)d=0$. The angular numerator along the entire segment is therefore **constant**. Integration gives

$$
\phi(s)-\phi(0)=-B_0^\top d\, A_s(d),\qquad
A_s(d)=\int_0^s \frac{dt}{I_0+2rt+wt^2}.
$$

For $D=I_0 w-r^2>0$ this is $\operatorname{atan2}(s\sqrt D,I_0+sr)/\sqrt D$. At zero discriminant it is $s/(I_0+sr)$, and for $D<0$ use $\operatorname{atanh}(s\sqrt{-D}/(I_0+sr))/\sqrt{-D}$ on the component containing the start. Differentiate each expression and evaluate at zero. The numerical implementation rejects a nonpositive denominator on the latter branch. The theorem concerns the continuous mechanical model.

**Zero yaw.** Since $A_1>0$, a zero final change of unwrapped heading is equivalent to $B_0^\top d=0$. It also implies zero change at *every* intermediate point. Write $J$ for the two rows $\Re b^\top,\Im b^\top$ and $[z]$ for real and imaginary parts. To move the load by $\eta$ in world coordinates while preserving heading, solve

$$
J d=[u],\qquad B_0^\top d=0,\qquad
u=\frac{\eta e^{-i\phi(0)}}{h\delta}.
$$

If the three rows are independent any requested displacement has an algebraic solution. Stroke limits still apply. With an exact model the load traces the straight line $X(0)+s\eta$, so a convex set containing both endpoints contains the whole cargo path. An uncertain positive $h$ changes metric travel but cannot change the zero-yaw property for a fixed angular law.

## Correcting both heading and position

For a requested heading change $\psi$, write $a=1+b^\top q_0$. The position equation becomes $Jd=[(a+u)e^{-i\psi}-a]$. For full row rank set

$$
d_0=J^+[(a+u)e^{-i\psi}-a],\quad
p=(1-J^+J)B_0,\quad v=p/(B_0^\top p).
$$

When $p\ne0$, all $d=d_0+t v$ satisfy the position equation, and $B_0^\top v=1$. A scalar equation remains,

$$
F(t,u,\psi)=(B_0^\top d_0+t)A_1(d_0+t v)+\psi=0.
$$

At zero arguments, $F=0$ and $\partial_t F=1/I_0>0$. By the implicit function theorem every sufficiently small joint pose request admits a locally unique solution **in this one-parameter family**, whenever the start has stroke margin. This does not establish global reachability. The implementation attempts at most twelve fixed-point steps starting with $A_1=1/I_0$, checks an angular residual of $10^{-10}$ rad and falls back to the zero-yaw solution or holding. The 0.12 rad and 0.38 stroke caps are controller choices.

For $|\psi|\le\pi$, heading along a successful chord is monotone. Relative to $O$, let $z_0,z_1$ be the two true cargo endpoints and $\alpha=\phi(s)-\phi(0)$. The exact curve is

$$
(1-s)e^{i\alpha}z_0+s e^{i(\alpha-\psi)}z_1.
$$

Subtract the straight interpolation and use $|e^{it}-1|=2|\sin(t/2)|$. Deviation is bounded by $2\sin(|\psi|/2)\max(|z_0|,|z_1|)$. This loose bound is a geometric observation. The controller does not enforce it. Actual motor delays, finite tracking, parameter error and posture error can all break ideal predictions. We score the full simulated motion.

## Relation to existing research

[Concurrent identification and control during orbital servicing](https://nereus.mech.ntua.gr/pdf_ps/ICRA20b.pdf) and [parameter identification of free-flying manipulators](https://www.sciencedirect.com/science/article/pii/S0921889022001993) provide relevant precedents. Here the specific question is whether the slide-tree law admits a finite correction inside an existing dwell after scale sensing ends, and what that correction buys relative to simpler controllers. This experiment does not establish historical priority or a general solution for arbitrary articulated bodies.
