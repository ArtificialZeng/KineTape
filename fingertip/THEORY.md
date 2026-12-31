# What can one tracked point reveal about a hidden chain?

**Claim for review.** For an independently actuated, fixed-base serial chain of ideal rotary joints, a single metric point fixed to the tool identifies the entire *position map*, including the signed joint axes and their order up to commuting swaps, if the terminal rotation moves that point. Derivatives through order four at any one posture suffice. This order is sharp. At an ordinary posture where each port moves the point individually, order three suffices and is sharp. Generically order two suffices. There is also a finite upper bound of **2n + 2** exact position queries with a known angular gain bound and free choice of configurations.

These are statements about position observations. A force channel can break an ambiguity that no position measurement resolves. Neither the algebraic oracle nor the finite experiment is the numerical controller in this study.

## Coordinates and unavoidable ambiguities

There are $n$ independent ports with known scalar coordinates and unknown nonzero constant scales. A port index labels an input, not a rank in the chain. Around any reference configuration, translate the observed point to zero. In homogeneous coordinates the position is

$$F(q)=\exp(q_{\pi_1}X_{\pi_1})\cdots\exp(q_{\pi_n}X_{\pi_n})e,\qquad
e=(0,0,0,1)^\top,\qquad
X_i=\begin{pmatrix}\Omega_i&J_i\\0&0\end{pmatrix}.$$

Here $\Omega_i v=\omega_i\times v$ with $\omega_i\ne0$ and $\omega_i^\top J_i=0$. The norm of $\omega_i$ is the angle per port unit. A point on the home axis is $\omega_i\times J_i/\|\omega_i\|^2$ relative to the observed point. Its axial coordinate has no meaning. We absorb the unknown motor sign into the directed generator. Tool orientation at the reference, link outlines, manufacturing zeros, inertial parameters and separate axis-sign and drive-sign conventions are outside this result.

Order runs from base to tip. Adjacent commuting generators can always exchange places. A suffix of rotations fixing the observed point is invisible under every input. In particular, when the terminal axis goes through the observed point we cannot identify every hinge from this channel. The constructive direction below assumes that the last port moves the point. All mixed derivatives refer to the first three coordinates at the same reference pose.

## Proof by cases

Matrix differentiation replaces each exponential by the indicated power of its generator, in chain order. In particular $F_i=J_i$ and $F_{ii}=\Omega_iJ_i$. Write **visible** for $J_i\ne0$ at this reference.

### Two visible ports

For each visible port,

$$\omega_i=\frac{J_i\times F_{ii}}{\|J_i\|^2}.$$

The mixed derivative $F_{ij}$ is $\Omega_iJ_j$ if $i$ precedes $j$, and $\Omega_jJ_i$ otherwise. This is the translational block of the familiar manipulator Hessian. Unequal candidates settle the pair. Equality is a proper algebraic condition on the generators, so generic visible axes resolve every pair at order two. First derivatives alone cannot determine an ordering because they are unchanged by every permutation of the same home generators.

In the tied case set $c=\omega_i\times\omega_j$. The commutator $[X_i,X_j]$ has angular part $[c]_\times$ and zero translation. If $c=0$, the generators commute. Otherwise the differences between the two candidate third derivatives, in orders $ij$ minus $ji$, are

$$F_{iij}^{ij}-F_{iij}^{ji}=c\times J_i,\qquad
F_{ijj}^{ij}-F_{ijj}^{ji}=c\times J_j.$$

This follows by expanding the commutators of a square with a generator and using $[X_i,X_j]e=0$. Both differences cannot vanish. If $J_i=a c$ and $J_j=b c$, the tie would give $(b\omega_i-a\omega_j)\times c=0$. This vector in parentheses is perpendicular to $c$ and thus zero. Independence of the angular directions then forces $a=b=0$, contradicting visibility.

### One invisible port and one visible port

Let $J_i=0$ and $J_j\ne0$. If $i$ follows $j$, both $F_{ij}$ and $F_{ijj}$ vanish. If it precedes $j$, these are

$$\omega_i\times J_j,\qquad \omega_i\times(\omega_j\times J_j).$$

The arguments of the two cross products are nonzero and perpendicular. The pair of linear maps in $\omega_i$ is injective, so the outputs cannot both vanish. This settles the order and recovers the invisible angular generator as soon as it has any visible successor. Our terminal hypothesis supplies such a successor to every invisible port. This step requires no advance knowledge of which port is last.

### Two invisible ports

Take a common visible successor $k$, found from the previous step. For invisible $i,j$ the commutator has zero translation, and again put $c=\omega_i\times\omega_j$. If $c=0$ the pair commutes. Otherwise the two orders give differences

$$F_{ijk}^{ijk}-F_{ijk}^{jik}=c\times J_k,\qquad
F_{ijkk}^{ijk}-F_{ijkk}^{jik}=c\times(\omega_k\times J_k).$$

At least one is nonzero. Every pair of noncommuting ports is now ordered. To transform one compatible permutation into another, move its desired first entry leftward over the preceding entries. Each crossed pair must commute, since a noncommuting comparison would forbid the move. Induct on the remaining suffix. This proves uniqueness modulo adjacent commuting swaps.

## Two exact lower witnesses

Write a hinge as $(\omega,J)$ and use Cartesian unit vectors $x,y,z$.

- **Order three.** Use $(x,y),(y,x)$ and swap the two ports. Both mixed quadratic predictions vanish. The derivative with powers $(1,2)$ differs.
- **Order four.** Use $(x,0),(y,0),(x,z)$ and swap the first two ports. A derivative sensitive to that swap must involve both invisible hinges and the last hinge. Through order three this leaves only powers $(1,1,1)$. The difference is $z\times z=0$. At powers $(1,1,2)$ it is $z\times(x\times z)=x$.

[Integer matrix checks](../tests/test_fingertip.py) enumerate every lower multi-index and verify the separating derivative. These examples establish sharpness for a jet at a fixed reference. A change of posture can move the observation out of the degeneracy.

## A finite construction without derivatives

Assume every port can be independently set in a common open box and its absolute gain is bounded above by $G$. Choose a random interior reference with an open margin, then a common step $h>0$ inside that margin with $hG<\pi$. The terminal point sweeps a nondegenerate circle when only the last joint changes. For any earlier joint, fixing all but the last port fixes the earlier axis. The circle cannot lie in a line. Thus at almost every reference every hinge is visible. This reasoning uses absolute continuity of the reference distribution.

Measure the point once at that reference and twice per port at $\pm h$. In the original world frame write

$$d_i=(p_i^+-p_i^-)/2,\quad s_i=p_0-(p_i^++p_i^-)/2,\quad
\alpha_i=2\arctan(\|s_i\|/\|d_i\|).$$

The chord is $\sin(\alpha_i)$ times the unit directed axis crossed with the radial vector. The sag is $(1-\cos\alpha_i)$ times the radial vector. Therefore the signed angular generator is $\alpha_i/h$ times the normalized $s_i\times d_i$, and the circle center is $p_0-s_i/(1-\cos\alpha_i)$. This identifies every line in the reference frame.

One more mixed query with a density in an open neighborhood separates all inequivalent orders with probability one. Indeed, each inequivalent pair of orders differs as an analytic function by the visible-port proof. Their coincidence set has measure zero. The union over the finite set of permutations still has measure zero. The order argument holds for a **fixed physical chain** with generic random queries. For a small chain [exact.py](exact.py) tries all permutations. Computational cost of that reference decoder is factorial. The query bound is an upper bound, with no claim of minimum or robust finite precision. The home axes at another configuration follow by applying the preceding rotations to each recovered line.

## What the numerical study changes

The live simulation cannot teleport to isolated joint settings. It uses simultaneous port motion, 111–251 noisy observations and a local quadratic initializer. For each possible next port $i$ and remaining set $S$ including $i$, it fits the same vector $\omega_i\perp J_i$ to all $H_{ij}=\omega_i\times J_j$ for $j\in S$. A subset dynamic program retains up to eight orders by total squared error. Each is refined by a product of rotations around unknown lines with analytic derivatives. Only the top visually competitive fits enter the effort comparison. Further updates allow adjacent swaps. The hypothesis list can be incomplete. It does not numerically evaluate high-order jets.

[Manipulator Hessians](https://arxiv.org/abs/2010.08696), [visual body schema learning](https://www.sciencedirect.com/science/article/pii/S0928425709000461) and [learned open-chain identification from pose and joint windows](https://www.mdpi.com/2227-7080/14/6/333) are prior art. The claims to examine here concern the inverse problem with one position point and unknown port order, including the singular cases. This is an author derivation and implementation, without independent verification or a claim of priority.
