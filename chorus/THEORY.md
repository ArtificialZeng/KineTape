# Chorus · One input for many surviving sets

[Experiments](README.md) · [Torque compiler](words.py) · [Error enclosure](BOUND.md) · [中文](../docs/chorus.zh-CN.md)

The same motion may have to work under several persistent actuator failures. We distinguish three models. A closed path of **prescribed joint angles** admits an exact existence theorem. A special physical system with **torque erasures** admits an explicit finite construction. A separate experiment searches numerically for fast motions on unknown **filtered position servos**. The proofs below do not imply a success rate on that experiment.

## 1. Arbitrary conditional rotations

Let $[n]$ be a set of channels. The surviving set $A$ is fixed throughout an execution and unknown to the controller. Products below are chronological right multiplications of base attitude. A loop starts and ends at the same internal state and can be followed by another loop. A reversed loop gives its inverse under every surviving set. We require a rotation action independent of absolute attitude and a common initial attitude convention.

**Pair hypothesis.** For each pair $P$ and each $U\in SO(3)$, a finite loop using only that pair can realize $U$ when $P\subseteq A$, and identity otherwise.

**Claim.** For every table $\{T_A\in SO(3): |A|\ge2\}$, a single finite sequence of loops realizes the entire table. Zero or one survivor gives identity. The input sequence may depend on the mechanism and table, never on which channels survived.

**Proof.** First build a loop $G_S(U)$ whose rotation is $U$ if $S\subseteq A$ and identity otherwise. The pair hypothesis initializes the construction. Split a larger $S$ into two proper subsets $B,C$ each of size at least two whose union is $S$. For a triple use two overlapping pairs. Factor $U=VWV^{-1}W^{-1}$. To see this explicitly, take a unit axis $a$ of $U$ and angle $\theta$. Choose a perpendicular unit vector $b$. Let $V$ be a half-turn about $b$ and $W$ a half-turn about $\exp(-\theta [a]_\times/4)b$. Each is its own inverse and $(VW)^2=U$. The identity case uses coincident axes. Concatenate

$$
G_B(V)\ G_C(W)\ G_B(V)^{-1}\ G_C(W)^{-1}.
$$

If either subloop disappears, the others cancel. If both survive, their commutator gives $U$. The subloops reset their internal state in every branch. This proves the induction, including when $B,C$ overlap.

Visit the table in increasing cardinality, fixing an order within each size. Write $Y_A$ for the current result in branch $A$. Append $G_S(Y_S^{-1}T_S)$. It corrects branch $S$ and touches only strict supersets besides $S$. No earlier entry changes. Updating the products in order is essential because the rotations need not commute. This proves the claim. A partial table can use the same procedure restricted to its entries. The table has $2^n-n-1$ entries, so the construction should not be interpreted as a cheap method for many ports.

## 2. Why the pair hypothesis holds generically for an ideal hinge tree

Fix any labelled rooted tree of spatial revolutes. Consider free motion at zero spatial momentum, with positive masses and strictly physical inertias, no external forces or contacts, and an open neighborhood of a common starting shape. A surviving channel traces its prescribed shape coordinate. An erased one stays at its initial angle. This is a kinematic idealization with exact tracking. All shape loops in the following argument have zero winding and can be smoothed to rest at segment boundaries by reparametrization.

Eliminate translation about the center of mass. The angular momentum equation gives the mechanical connection

$$
\dot R=R[\sum_i B_i(q)\dot q_i]_\times,\qquad B=-H_\omega^{-1}H_q .
$$

Here $H_\omega,H_q$ are the base and shape columns of the angular momentum map. See [Chord](../chord/THEORY.md) for the kinetic identities. For a given pair, all remaining shape coordinates are fixed. With one survivor the loop retraces a one-dimensional connection on a line, so it has identity holonomy. The same holds when neither works.

For two survivors the following **finite test** is sufficient. Take three small rectangular paths in the pair's coordinate plane, each reached by a fixed path from home and followed by its reverse. In each rectangle fix the first side $h$ and vary the signed width $t$ through zero. Let $L_k(t)$ denote the resulting rotation. At zero width each is identity. If the three vectors corresponding to $L'_k(0)$ in $\mathfrak{so}(3)$ are independent, the inverse function theorem applied to $L_1(t_1)L_2(t_2)L_3(t_3)$ gives an open neighborhood of identity. Concatenating finitely many small rotations about a desired axis then realizes any rotation. This rank condition concerns **two-port loops**, distinct from the data rank for identifying a body.

### A witness for every fixed tree topology

Set home to zero by changing coordinates. Put every joint and center at one common point, give every body positive spherical spin inertia and choose pairwise nonparallel home axes. This is a well-defined inertia witness in a model without collision geometry. Denote by $a_i\in(0,1)$ the sum of the scalar rotational inertias in the subtree of joint $i$ divided by their sum over the entire tree. For incomparable joints with home axes $u,v$, the two columns are the constant vectors $-a_i u,-a_j v$. For an ancestor $i$ of $j$, they are $-a_i u,-a_j\exp(q_i[u]_\times)v$. Replacing $R$ by $Y=R\exp(q_i[u]_\times)$ makes them constant, $(1-a_i)u,-a_j v$, without changing a loop's final rotation at home.

For either pair we now have constant nonparallel columns $X,Z$. A rectangle of first side $h$ has width derivative at zero

$$
b(h)=\exp(h[X]_\times)Z-Z = h(X\times Z)+O(h^2).
$$

Use start paths of length zero, length $d$ along the first axis and length $d$ along the second. Their derivatives are $b(h)$ and its transports by $\exp(d[X]_\times)$ and $\exp(d[Z]_\times)$. Dividing the first column by $h$, and the other two after subtracting the first by $hd$, gives limits $b=X\times Z$, $X\times b$, $Z\times b$. These span three dimensions. Choose finite, sufficiently small $h,d$ so all pair determinants are nonzero.

For these fixed paths the determinants depend real analytically on the body parameters. Forward kinematics is analytic, the locked inertia is positive definite and the linear rotation ODE on each segment has analytic parameter dependence. Their product is nonzero at the witness. Its zero set has empty interior and measure zero in the connected physical parameter family (arbitrary joint locations and axes, positive masses and positive definite central second moments). Hence the pair hypothesis, and thus the table result, holds on an open dense full-measure subset for each such topology. The argument does not extend automatically to a restricted parameter subfamily, collision constraints or finite speed and time limits. It gives no constructive short path for arbitrary geometry.

At least two independent axes are necessary for arbitrary changes under closed shape paths with zero winding. For six generic hinges this makes the 57 surviving sets of size at least two the largest possible full table under these assumptions.

## 3. An explicit torque-driven model

[MuJoCo model](rotors.py) · [Rotation synthesis](words.py) · [Raw angular results](rotors.json)

The free base has rotational inertia $2I$ and six concentric rotors each with spherical inertia $I$ about their common center. No friction, limits or collisions. Let $W$ have the six unit axes as columns, with $\phi=(1+\sqrt 5)/2$. Normalize the vectors $(0,1,\pm\phi),(1,\pm\phi,0),(\phi,0,\pm1)$ by $\sqrt{1+\phi^2}$. Then $WW^\top=2I$. All axes are fixed to the base. The kinetic energy for base spin $\omega$ and relative angles $q$ is

$$
2T=8\|\omega\|^2+2\omega^\top W\dot q+\|\dot q\|^2.
$$

At zero angular momentum, $\omega=-W\dot q/8$. The shape equations for ideal motor torque $\tau$ become

$$
G\ddot q=\tau,\qquad G=I-W^\top W/8,\qquad WG^{-1}=\tfrac43 W .
$$

Torque erasure here means zero applied torque at a missing channel throughout. Its rotor can move. The inertia and matrix $G$ remain unchanged. No servo enforces a locked angle.

Starting from rest, apply $-6\alpha$ N·m at port $j$ for one second and $+6\alpha$ for the next second. The velocities return to zero and $\Delta q=-6\alpha G^{-1}e_j$. During the doublet the spin has a single fixed body axis, giving the right increment $\exp(\alpha[w_j]_\times)$. A constant gain $g_j$ multiplies the angle by $g_j$. Zero gain erases this increment exactly. Finally, zero total signed angle per port implies **all relative angles return to their starting values under every constant gain vector**. Coupling between rotors is already accounted for by $G^{-1}$.

To construct a pair gate from these doublets, write $u,v$ for its axes, with $|u^\top v|=1/\sqrt5$. Choose $\beta$ satisfying $\cos\beta=-(u^\top v)^2/(1-(u^\top v)^2)$. Then $z=\exp(\beta[v]_\times)u$ is perpendicular to $u$. The Euler decomposition about $u,z,u$ uses five single-axis increments after implementing the middle one by conjugation. To obtain $G_P(U)$ concatenate such realizations of $V,W,V^{-1},W^{-1}$ using the half-turn factorization above. Use the literal sign-reversed, time-reversed words for the inverses. If either channel is absent all remaining increments are about one axis and cancel. The signed angles sum to zero on each port. The intermediate Euler products may change rotor angles, but the rotor equations are independent of those angles and velocities reset after each doublet.

The [compiled experiment](rotors.json) evaluates one common 37° goal and separately a table with a different target for each of the 57 subsets. Both require 4,620 doublets. The 140-doublet one-loss example uses just three ports and compiles four outputs on that triple. These constructions use known geometry. They are sensitive to gain errors. [BOUND.md](BOUND.md) describes a shorter approach and a fixed-point enclosure for a **single common goal**.

## 4. Searching for a short path on an inferred mechanism

The blind controller in [plan.py](plan.py) instead knows a hinge-tree and servo family and infers its parameters from motion. The hidden intervention fixes one reference, with the active servo otherwise intact. No feedback arrives during any candidate's physical execution. The controller predicts all seven possibilities using its own fitted parameters. Its objective stacks rotation-vector residuals at three times. It uses nonzero initial trajectories, a damped bounded step, actual virtual rollout acceptance and at most two starts. This larger search differs from [Drift's shared optimizer](../drift/control.py) in several ways. See [the frozen plan](PROTOCOL.md).

For each predicted trajectory linearize the inverse equations $M\delta\dot v+C\delta v+K\delta q=G_d\delta a$. Here $v$ includes base and hinge rates, $a$ is the filtered command, and servo damping and stiffness are incorporated in $C,K$. [The C++ kernel](linear.cpp) evaluates the mass columns and finite differences of inverse forces and momentum. [The tangent pass](tangent.py) advances the variations on a 20 ms grid with an implicit midpoint solve. The shape blocks are embedded in full coordinate columns with zeros for the base. The matrix for the acceleration variation is $M+hC/2+h^2 K/4$. The filter variation follows the exact sampled scalar decay. A separate zero-momentum variation at midpoints supplies the base angular-rate derivative. The spatial orientation perturbation accumulates $R\delta\omega\,dt$. A masked column has zero command derivative. This is an approximate rotation-increment Jacobian, including a local approximation to the log derivative. Every candidate residual uses the finer 2 ms nonlinear forward model. A sample directional derivative is tested against perturbing the full trajectory.

## 5. Position relative to earlier work

- [Kelly and Murray](https://www.cds.caltech.edu/~murray/papers/1994h_km94-cds.html) develop geometric phase as a way to describe locomotion. [Two-wheel spacecraft control](https://www.sciencedirect.com/science/article/pii/S0094576513000787) has substantial prior work.
- [Agrachev, Baryshnikov and Sarychev](https://arxiv.org/abs/1603.07133) study generic finite-ensemble controllability. [Simultaneous control on compact Lie groups](https://who.rocq.inria.fr/Julien.Salomon/docs/belhadj2015.pdf) and [ensemble control on Lie groups](https://doi.org/10.1137/20M1357354) place common inputs in a broader context. The masks here are strongly dependent projections of one body. Genericity over independently varied systems alone would not prove the restricted result.
- The commutator as a logical conjunction has a precedent in [Barrington's group programs](https://www.sciencedirect.com/science/article/pii/0022000089900378). [Composite pulse sequences](https://doi.org/10.1103/PhysRevA.70.052318) address systematic rotation errors.

The specific claims are the pair-to-table construction under the stated erasures, the mechanical witness, a finite robust tape and the measured outcomes on fitted bodies. These are not claims of historical priority, general physical intelligence or independent replication.
