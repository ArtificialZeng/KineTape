# Recovering a missing velocity direction from a change in load

[Experiment and limits](README.md) · [Direction](witness.py) · [Conditional mass law](calibration.py) · [Ideal check](oracle.py)

## What changes at a singularity

Let $q$ be motor coordinates. A rigid payload adds kinetic energy $\dot q^T G(q)\dot q/2$ and static effort $g_0 h(q)$. All measurements must be expressed in the same constant effort unit. For a smooth rigid body, use the velocity of its center of mass and its angular velocity to form

$$
X=\begin{bmatrix}\sqrt m J_p\\ I^{1/2}J_\omega\end{bmatrix},
\qquad b=\begin{bmatrix}\sqrt m\,\hat z\\0\end{bmatrix},
\qquad G=X^TX,\qquad h=X^Tb .
$$

Here $I$ is the positive definite center-of-mass inertia in the same spatial coordinates as $J_\omega$. A moving orthogonal change of the six energy coordinates is harmless. It preserves $\|b\|^2=m$. Take the fields to be at least three times continuously differentiable. Write $D[u]=G'[u]$ and $Ku=h'[u]$.

Suppose $X$ has rank five and there are at least six motor coordinates. Define

$$
c=G^+h,\quad a=h^Tc,\quad V^TV=1_{\ker G},\quad \mathrm{im}(V)=\ker G,\quad
w(u)=V^T(Ku-D[u]c).
$$

The matrix $V$ has orthonormal columns. The pseudoinverse is taken at the reference only. Then $Xc$ is the orthogonal projection of $b$ onto the range of $X$. Consequently $a=\|Xc\|^2\le m$. Differentiating the products, using $XV=0$, gives

$$
w(u)=(X'[u]V)^T(b-Xc).
$$

In particular, $b'[u]$ is eliminated. The right side refers to unknown spatial kinematics, while the left side only needs two load fields and their first derivatives. A common positive rescaling of $G,h,D,K$ rescales $w$ by the same factor. No absolute force calibration, joint ordering or choice of orientation of the null basis is needed for the direction that maximizes $\|w\|$.

## A local prediction

If $m>a$, the sixth **largest** eigenvalue obeys

$$
\lambda_6(G(q+tu))=t^2\frac{\|w(u)\|^2}{m-a}+O(|t|^3).
$$

To see this, complete $V$ by five orthonormal columns $U$ spanning the range of $G$. Write $A=X(q+tu)U$ and $B=X(q+tu)V$. The five-dimensional block $A^TA$ stays positive definite. Eliminate its cross terms with a triangular congruence whose off-diagonal block is $-(A^TA)^{-1}A^TB=O(t)$. The lower block becomes

$$
B^T(1-AA^+)B=t^2 V^T X'[u]^T(1-XX^+)X'[u] V+O(|t|^3).
$$

The congruence changes each ordered eigenvalue by a factor between $1-O(|t|)$ and $1+O(|t|)$ by the min-max principle. The projector onto the one-dimensional left null space is $(b-Xc)(b-Xc)^T/(m-a)$. Hence the second-order block is $w(u)w(u)^T/(m-a)$. This also covers extra right null vectors. At most one small eigenvalue can open in a six-row factor.

For six motors, write $w(u)=s^T u$. Fix $\|u\|=L$ and $h^Tu=d$ with $h\ne0$ and $|d|\le L\|h\|$. Put $p=hd/\|h\|^2$ and $P=1-hh^T/\|h\|^2$. When $Ps\ne0$, the maximizing directions have the form

$$
u=p\ \pm\sqrt{L^2-\|p\|^2}\frac{Ps}{\|Ps\|}.
$$

Choose the sign so the two contributions to $s^Tu$ reinforce each other. This follows from Cauchy–Schwarz in the transverse plane. If $Ps=0$, every feasible direction ties. For multiple null columns the affine constrained problem can differ. The implementation uses six carrying motors. It uses $a$ as a proxy for $m$ to translate height into effort work, clips the vertical component and makes three quadratic corrections. Its finite noisy lift has no optimality guarantee.

## How much mass was hidden?

For a unit vector $v$ in $\ker G$, define the scalar

$$
Q=\tfrac12 v^T G''[u,u]v-(D[u]v)^T G^+(D[u]v).
$$

Since $Xv=0$, the first term is $\|X'[u]v\|^2$ and $D[u]v=X^T X'[u]v$. Thus $Q=\|(1-XX^+)X'[u]v\|^2$. At rank five, whenever $Q>0$,

$$
\boxed{m=a+\frac{(v^T(Ku-D[u]c))^2}{Q}} .
$$

Both projected vectors belong to one line, so equality holds even when $m=a$. At lower rank the same expression is a lower bound by Cauchy–Schwarz, with $c,a$ evaluated at that rank. One matched scalar curvature along a useful direction suffices in the rank-five case. A common effort rescaling also rescales the recovered mass. The experiment's unknown servo gains leave only a normalized mass observable.

A nonzero numerator witnesses an opening. A zero numerator does not establish permanent loss. When $b$ lies in the observable range, a missing pure rotation can open without a first-order gravity signal. Conversely a mechanism with four slides and only two rotational drives can never generate six independent velocities. For $Q=0$ the division is undefined. Small $Q$, small spectral gaps and misestimated rank all threaten practical inference.

The [numerical check](oracle.json) uses matched empty and full simulator queries in physical units. This additional measurement is unavailable to the two-channel controller. Its mass estimate instead comes from a geometric fit. The oracle is a test of the identity and its conditioning.

## Relation to earlier methods

[Manipulator singularities](https://homepages.ecs.vuw.ac.nz/~donelan/papers/srm.pdf), [singular-value analysis of manipulability](https://epubs.siam.org/doi/10.1137/0607034) and [differential kinematics using the manipulator Hessian](https://arxiv.org/abs/2207.01794) provide the geometric context. The calculation here expresses a local opening coefficient through **differences in motor inertia and holding effort** when the spatial Jacobian is hidden. The derivation uses ordinary projection and Schur elimination. We make no claim of priority.
