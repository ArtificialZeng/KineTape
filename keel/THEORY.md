# Can a proposed body predict the next motor coupling?

Consider the fixed-base tree and implicit drives of [Tare](../tare/THEORY.md). The load follows one unknown path. Use its recovered joint order and home twists, allowing translation, rotation and screws. This note uses standard spatial inertia and the composite rigid body construction. The inverse problem here is to check a **candidate kinematic model** against a new posture, while allowing the unknown mass distribution of the entire robot to vary.

## 1. Eliminating the mass distribution

Put the origin at the load center at home. Stack screw coordinates as linear then angular, $s_i=(p_i,w_i)$, and write $z$ for world up. Use column vectors in the formulas. Let $C_k$ be the composite spatial inertia at home of all bodies downstream of and including joint $k$ on the active path, expressed at that origin. Inactive branches can be included if held at their home coordinates. Each composite has ten scalar entries in the linear representation

$$
C_k=\begin{pmatrix}m_k1_3 & -[b_k]_\times\\ [b_k]_\times & J_k\end{pmatrix},
$$

where $b_k$ is a first mass moment and $J_k$ is the symmetric inertia about the origin. In the online fit these are nuisance coefficients. The fit does not enforce positivity or guarantee that a set of individually identifiable physical inertias exists. Let $h$ denote the vector of holding efforts divided by gravitational acceleration, $K$ its derivative, $M$ the motor inertia and $D_{ij,k}=\partial_k M_{ij}$.

At home, off-diagonal entries for $i<k$ and the gravity entries satisfy

$$
M_{ik}=s_i^\top C_k s_k,\qquad h_k=(z,0)^\top C_k s_k,\qquad
K_{ik}=(z\times w_i,0)^\top C_k s_k\quad(i\le k).
$$

A constant diagonal armature is arbitrary. The same is true of the extra diagonal damping term of the implicit drive. The local mass entries on the diagonal are therefore excluded. The gravity formula follows by differentiating the velocity of each downstream center with respect to an upstream joint. The derivative is an angular cross product, also for $i=k$.

Define $B_{ik}=[s_i,s_k]=(w_i\times p_k-w_k\times p_i,w_i\times w_k)$ for $i<k$, and zero for $i=k$. Differentiating a body twist with respect to a downstream joint gives this bracket. There are two cases after sorting the row and column so $i\le j$.

$$
D_{ij,k}=
\begin{cases}
 B_{ik}^\top C_k s_j+s_i^\top C_k B_{jk}, & i\le j\le k,\\
 B_{ik}^\top C_j s_j, & i<k<j,\\
 0, & k\le i,\ k<j .
\end{cases}
$$

For the first line only bodies in the subtree at $k$ move when varying $k$. In the second, only bodies at or below $j$ contribute to the coupling. The downstream twist of $j$ is unchanged in that subtree's frame. This leaves the bracket acting on the upstream twist. The equality $k=i<j$ belongs to the zero case. These equations give a linear system $A(x)c=y$ for the stacked coefficients $c$ at any hypothesized geometry $x$.

## 2. A new posture

Freeze all side branches. In coordinates moving with the $k$th path link, let $U_k$ contain the first $k$ motor twists as columns, then zero columns for the remaining motors, then the column $(z_k,0)$ for local up. Start with the home up column and no motors. Add $s_k$ at index $k$ and apply $\operatorname{Ad}_{\exp(-s_k q_k)}$ to all columns. This gives $U_k$ recursively. The spatial inertia carried rigidly by this segment and its fixed side branches at home is $C_k-C_{k+1}$, with $C_{n+1}=0$.

With the first $n$ rows retained, the difference of

$$
\sum_{k=1}^n U_k^\top(C_k-C_{k+1})U_k
$$

between posture $q$ and home has first $n$ columns $M(q)-M(0)$ and last column $h(q)-h(0)$. This follows by summing kinetic energy and the linear momentum along up. It also shows why an expression tracking only changes internal to each prefix misses the downstream reactions. [transport.py](transport.py) implements the identity in row notation. The experiment uses only the upper triangle of the inertia change, denoted $F_q(x)c$.

In exact linear algebra, for a fixed geometry with at least one solution to $Ac=y$, this new reading is unique exactly when $\ker A\subseteq\ker F_q$. More generally each left-null vector of $F_q N$, for columns $N$ spanning $\ker A$, yields a prediction independent of the unknown part of $c$. This follows by substituting $c=c_0+N\lambda$. It gives an explicit test for a body hypothesis without needing the masses to be unique. In the numerical controller this ambiguity is handled through a regularized least-squares fit and its local sensitivity. The exact null-space test is a statement about unrestricted linear coefficients.

**An obstruction.** Take two horizontal revolute joints with vertical axes, unit first link and a unit distal mass at distance $l$. Let $a=1.25-l$ be the distal inertia about its joint, including $l^2$. Set its motor armature to $1.5-a$ and the base contribution to $4.5-(1+a+2l)$. Both $l=0.25$ and $l=0.5$ admit positive inertias. The upper triangle of the mass matrix as a function of the second angle $s$ is

$$
(4.5+2l(\cos s-1),\quad 1.25+l(\cos s-1),\quad 1.5).
$$

Gravity is zero in these joint equations. At zero both mechanisms have identical local mass and first derivatives. Moving only the first joint never separates them. A nonzero second-joint displacement smaller than a full turn separates them. The physical example rules out universal finite predictions from the home coefficients alone.

## 3. Choosing a motion for this particular target

The first frame and order come from [Tare](../tare/recover.py). Its fit provides a local map $x\mapsto (P,W,I,m,z)$ and residual Jacobian $P_0$ near $x_0$. The observed motor inertia is in a common relative unit recovered by reciprocity of drive couplings. For each candidate $x$, fit $c$ by linear least squares with a small diagonal penalty $R$. The residual contains the weighted home equations and, after a visit, the measured change at the waypoint. Local updates additionally penalize $P_0(x-x_0)$. The original home observations enter both fits. These residuals are correlated.

Write $U$ for the weighted design for $c$, $J$ for the derivative of $U(x)c$ with $c$ fixed, $G=U^\top U+R^\top R$, and $B=-G^{-1}U^\top J$. The Schur complement gives the local shape matrix

$$
L^{-1}=(J+UB)^\top(J+UB)+B^\top R^\top R B + P_0^\top P_0+\eta 1.
$$

In this quadratic model a change in geometry $\delta x$ corresponds to $B\delta x$ in the nuisance parameters plus a remaining independent component with shape $G^{-1}$. For a proposed waypoint, let $H=\partial_x(F_q c)+F_qB$ and $V=F_q G^{-1} F_q^\top$. With $E$ the derivative of the final six-dimensional task error at the current command, normalized by tolerance, the predicted remaining trace is

$$
\operatorname{tr}\left(E L E^\top - C^\top S^{-1} C\right),
\quad C=H L E^\top,\quad S=V+H L H^\top+0.05^2 1 .
$$

The reduction is nonnegative for a positive definite model and vanishes exactly when the predicted observation and the task have zero cross-covariance. The policy minimizes this trace over twelve candidates of equal nominal motor path length. This is a local design criterion. Discrete order errors, systematic bias and the eventual arm trajectory are outside it.

## 4. What the sensor actually measures

The controller sees reference commands, positions and velocities. [measure.py](measure.py) uses a small simultaneous excitation during 320 ms near the intermediate posture. It subtracts first-order mass and gravity variation and a Christoffel velocity term estimated at home, then regresses the smoothed relative effort on a constant, velocity and acceleration. The symmetric acceleration coefficient minus its home value estimates the change in coupling. Side drives are neither commanded to move during the reach nor locked by constraints. Their mean displacement is corrected to first order. The model check evaluates both the finite formula and a first-order extrapolation at the same measured mean carrier coordinates. Neither predictor uses the new measured coupling as input before scoring.

This procedure shares some home error with the tangent comparator. [audit.py](audit.py) therefore also compares both to MuJoCo mass matrices at those coordinates with side branches fixed at zero, scaled and symmetrized using the actual and estimated drive gains. It independently scores the stored end states. The branch-dependent endpoints are scored even when declined. The three-scale pose gate, the innovation threshold and the local covariance shapes have no calibrated probability interpretation. Only the separate [one-stroke result](ANGLE.md) gives a worst-case angular bound under its specific assumptions.
