# A free body can hide its mass even during active control

[Experiment](README.md) · [Construction](rig.py) · [Estimator](infer.py) · [Planner](plan.py) · [Tests](../tests/test_moor.py)

A common yaw law alone does not establish indistinguishability. A sufficiently curious controller could try to learn a mass from how quickly the motors respond. We construct different bodies whose **entire controlled dynamics in the observed coordinates** agree, including a capture impulse. We then show how to compute an inertial cargo path without resolving that ambiguity.

## 1. What even adaptive experiments cannot tell apart

Take a finite planar sliding tree with positive link masses and no external planar wrench. Every link shares one unwrapped yaw $\phi$. The labeled actuators have dimensionless positions $q$. Express body-frame vectors as complex numbers. Orient the tree away from the link receiving a rigid load. At home the unloaded center of mass is zero and the cargo location is $p\ne0$. The subtree beyond edge $i$ translates by $v_i q_i$. Let $f_i,f_{ij}$ be unloaded fractions of mass in a subtree and in the intersection of two subtrees. Denote by $h_i$ the subtree first moment at home. Write $M$ for unloaded mass, $m$ for payload mass, $\theta=m/(M+m)$ and $\mu=M\theta$.

**Eliminate translation.** Linear momentum is zero initially and the incoming cargo is stationary. In either load state solve for base velocity at zero linear momentum. Equivalently, center the positions and each shape derivative by its current mass mean. The reduced mass matrix is the Schur complement of the two translation rows and columns. The reduced kinetic energy in yaw and shape is

$$
2T=I(q)\dot\phi^2+2\dot\phi B(q)^\top\dot q+
\dot q^\top(H+D)\dot q,
$$

$$
I=C+2\operatorname{Re}(L)^\top q+q^\top Hq,\qquad
B=\operatorname{Im}(L)+S^\top q,\qquad Z=H+\mathrm iS.
$$

Here $D$ is a constant diagonal rotor inertia in encoder coordinates. $C$ includes central and orbital home moments. Indeed a centered link at $r$ contributes the squared speed $|\mathrm i r\dot\phi+\dot r|^2$. Summing the cross terms and centered inner products gives the unloaded coefficients

$$
L_{0i}=\bar h_i v_i,\qquad
Z_{0ij}=M(f_{ij}-f_if_j)\bar v_i v_j.
$$

Define $b_i=-f_i v_i/p$. Adding the stationary load increases the centered orbital inertia by $\mu |p|^2|1+b^\top q|^2$. The same centering of velocity derivatives gives

$$
C_1-C_0=\mu|p|^2+J_L,\quad
L_1-L_0=\mu|p|^2 b,\quad
Z_1-Z_0=\mu|p|^2\bar b b^\top,
$$

where $J_L$ is the central yaw inertia of the payload.

**A family with the same reduced metric.** Use an end-loaded serial chain. Set $s_i=\theta f_i/(1-f_i)$. Since every two subtrees are nested, $f_{ij}=\min(f_i,f_j)$. Substitution gives

$$
Z_{0ij}=\mu|p|^2\bar b_i b_j/\max(s_i,s_j).
$$

Keep $\mu,p,b,s,C_0,J_L,D$ fixed. For a new fraction $\theta'$ use

$$
M'=\mu/\theta',\quad m'=\mu/(1-\theta'),\quad
f_i'=s_i/(\theta'+s_i),\quad
v_i'=v_i f_i/f_i',\qquad h_i'=h_i f_i'/f_i.
$$

Successive differences give link masses and first moments. Choose the root to make the total first moment zero. Adjust central moments to preserve $C_0$. This construction applies when the remaining central inertia budget is positive. The generator checks positivity. The ordering of the fractions is strict, so all masses stay positive. $L_0$ is unchanged, and thus both reduced energies agree **in absolute units**. The stroke changes depend on the port. Even fixing the same physical $p$ does not remove the ambiguity.

**Matching the actuators and capture.** In normalized coordinates choose identical delayed drive laws $Q_i=K_i(u_i(t-\tau_i)-q_i)-\Gamma_i\dot q_i$. With physical joint travel $|v_i|q_i$ this requires stiffness, damping and reflected inertia divided by $|v_i|^2$ and applied force $K_i u_i/|v_i|$. There is no yaw input. Both systems therefore have the same reduced Euler–Lagrange equations for every admissible reference. At the same exogenous pickup time the incoming payload has zero momentum. The inelastic reset preserves all generalized momenta with continuous coordinates. In the reduced coordinates $x=(\phi,q)$ it satisfies

$$
G_+(q)\dot x^+=G_-(q)\dot x^-,
$$

because translation momentum is zero and the remaining momenta are exactly the Schur-complement momenta. Both reduced matrices $G_\pm$ agree between machines, so the reset agrees.

Start from identical reduced states and input histories. Couple observation noise and controller randomness. At each observation the histories agree, hence the next causal action agrees. Uniqueness of the intervening flow and reset gives the induction step. **No adaptive policy using these channels distinguishes the pair**, even with noiseless high-rate observations. Independent draws with the same noise law give equality in distribution. This excludes measured translation, calibrated physical strokes, forces in newtons, a known drive plant, or any extra externally referenced measurement. Finite integration and numerical branch choices may break exact equality on a computer.

## 2. Which goals survive the ambiguity?

Let $O$ be the fixed combined center of mass after capture, $X$ the world cargo location and subscript $c$ the capture instant. For a nonzero capture radius,

$$
X-O=(1-\theta)p e^{\mathrm i\phi}(1+b^\top q),\qquad
\frac{X-X_c}{X_c-O}=e^{\mathrm i(\phi-\phi_c)}
\frac{1+b^\top q}{1+b^\top q_c}-1.
$$

Thus **all normalized world trajectories after attachment** are shared by the twins under common inputs. For the larger tree family, under sufficient excitation the two normalized yaw laws identify $b$ via the [aligned rank-one increment](../catfall/AFLOAT.md). In brief, write $A=Z_0/C_0$, $E=Z_1/C_1$. The matrix $\lambda E-A$ is positive rank one for $\lambda=C_1/C_0$. For at least two independent slides its null space gives $\lambda=\max_{z\ne0}z^*Az/(z^*Ez)$. Then $b_i=(\lambda E-A)_{ii}/\overline{(L_1-L_0)_i/C_0}$. This uses exact integrated rows of full rank. Noisy finite recovery is empirical.

**A sharp obstruction in meters.** Ask for a fixed distance $d>0$ outward along the capture radius. Let $R_j=|X_{cj}-O_j|$. At a common stopping rule the normalized displacement $z$ is identical under the coupling. Since $R_B(R_A z-d)-R_A(R_B z-d)=d(R_A-R_B)$,

$$
\max_j|R_j z-d|\ \ge\ d\,\frac{|R_A-R_B|}{R_A+R_B}.
$$

The unrestricted minimax endpoint is $z=2d/(R_A+R_B)$. Joint limits or angular goals can make the optimum worse. The expectation version follows from the same weighted triangle inequality. With fractions 0.14 and 0.45, $R_A/R_B=0.86/0.55$. For 20 mm the worst member must miss by at least **4.397 mm**. This is a bound on a different task from the fractional experiments.

One additional scalar suffices to resolve the *task scale* in the exact model. At any pair of post-capture instants with distinct normalized displacements $z_1,z_2$, a measured cargo chord length $\ell$ gives $R=\ell/|z_2-z_1|$. It need not reveal the masses. This suffices for metric commands expressed relative to the capture ray. A command in arbitrary compass coordinates also needs the ray's bearing. Short chords amplify noise. The frozen trials use no such cue.

## 3. Lifting an internal motion to a world hold

Demand $X=X_c+g(X_c-O)$ while the body turns. Put $w_0=(1+g)(1+b^\top q_c)$ and $\psi=\phi-\phi_c$. For complex $a$, write $[a]$ for its real two-vector. Let $V$ be a right inverse of $q\mapsto[b^\top q]$, of real rank two. Choose a curve $y$ in the kernel. A world hold forces

$$
w=w_0 e^{-\mathrm i\psi},\quad q=y+V[w-1],\quad
v=V[-\mathrm i w],\qquad dq=dy+v\,d\psi .
$$

Zero angular momentum now gives a **single scalar differential equation** along that curve,

$$
(I+B^\top v)\,d\psi=-B^\top dy .
$$

Away from zeros of the denominator and inertia, its solution satisfies the cargo constraint and conservation law simultaneously. Interpolating just the final angle generally violates the differential equation even if both endpoints are right.

**Choosing the loop.** Let $\alpha=-B^\top dq/I$ and $F=d\alpha$. On a horizontal displacement obeying $d\psi=\alpha$, $dq=P\,dy$ with $P=1-v B^\top/(I+B^\top v)$ where $1$ denotes identity. Pull back $d\psi-\alpha$ by the cargo constraint. Factoring out $(I+B^\top v)/I$ normalizes the coefficient of $d\psi$ to one. Its derivative on horizontal vectors drops the derivative of that prefactor, since the remaining one-form annihilates both vectors. With orientation given by the yaw change around a positive loop, the resulting local curvature is

$$
F_{\rm hold}=\frac{I}{I+B^\top v}P^\top F P
\quad\text{restricted to }\ker[b^\top].
$$

The largest skew singular plane in the travel-weighted kernel gives the largest leading yaw per small circular area in those coordinates. A nonzero value suffices locally for both yaw signs by reversing orientation. This is a local statement. The code integrates finite loops by midpoint iteration, searches amplitude, fits a clamped spline and leads the reference using estimated actuator lag. Saturation, tracking, finite sampling, settling and parameter errors can violate the ideal constraint. The reported guard tests actual world motion.
