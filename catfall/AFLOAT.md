# Free translation can expose the branches

[中文](../docs/afloat.zh-CN.md) · [Inverse](afloat.py) · [Two-body witness](../tests/test_afloat.py) · [Noiseless checks](jets.json)

This appendix asks what is identifiable if the fixed pivot is removed. It uses exact normalized momentum laws on either side of a payload change. The numerical checks use independently sampled configurations and instantaneous velocities. They are separate from the [248 continuous bearing trials](README.md).

**Result.** In a freely translating planar tree, the ratio of two quadratic coefficient matrices, taken entry by entry after scale alignment, has a sign pattern that determines the tree directed away from the cargo. If there are two disjoint subtrees, one negative ratio also determines the payload fraction. When the body is a single path with cargo at an end, individual masses can remain ambiguous. The displacement map of the cargo relative to the system center of mass is still identifiable in intrinsic units. Finding that map needs only the diagonal of the aligned change and the linear change.

## Model and observation

Use horizontal slides with $n\ge2$ labeled edges and $n+1$ positive-mass bodies. Let the assembly translate and rotate freely in the plane with zero total linear and angular momenta. There is no friction or other source of planar momentum. A stationary cargo is attached rigidly to one body. Its position relative to the unloaded center of mass at zero slide travel is a nonzero complex number $p$. Give the cargo-bearing body the role of root. All motor coordinates keep their signs. Reversing an edge in this representation reverses its directed vector $v_i$. The original choice of platform need not be observable.

Remove translation using the instantaneous center of mass. The angular momentum then has [the same polynomial form](THEORY.md) with positions and their slide derivatives centered by their mass means. Assume exact and sufficiently rich observations to recover the normalized coefficient pairs $(L_0,Z_0)/C_0$ and $(L_1,Z_1)/C_1$. Write $A=Z_0/C_0$, $B=Z_1/C_1$. No measured translational trajectory is required for the inverse. The coefficient recovery stage is separate from the algebraic result.

Let $M$ denote unloaded total mass, $m$ the pickup mass, $\theta=m/(M+m)$, and $f_i$ the unloaded mass fraction on the far side of edge $i$. Write $f_{ij}$ for the intersection fraction. Let $u_i=v_i/p$. The freely translating tree gives a **centered** Gram matrix

$$
A_{ij}=\frac{M|p|^2}{C_0}(f_{ij}-f_i f_j)\bar u_i u_j.
$$

To see this, write each link's position derivative as an indicator of membership in a subtree times $v_i$. Subtract its mass-weighted mean $f_i v_i$. Inner products give the covariance above. The covariance is positive definite since the root row has no edges and the other path indicators form a nonsingular triangular matrix after ordering. Every off-diagonal entry is nonzero since any two distinct subtrees are disjoint or strictly nested.

## One scale, one displacement row

For any weighted point cloud, adding a point to the cloud increases the centered sum of squared distances by the squared distance from the old center times the reduced mass $Mm/(M+m)$. Here the old center relative to the cargo changes with the slides. In home radius units the cargo-to-center vector is

$$
1+b^\top q,\qquad b_i=-f_i u_i .
$$

Expanding the added squared norm and the corresponding signed angular momentum gives, with $k=M\theta |p|^2/C_0$ and $\lambda=C_1/C_0$,

$$
D=\lambda B-A=k\bar b b^\top,\qquad
a=\lambda L_1/C_1-L_0/C_0=k b .
$$

Cargo central inertia contributes only to $C_1$. The rank-one positive increment and $n\ge2$ imply $\lambda=\max_{x\ne0} x^* A x/(x^*B x)$, as in the bearing derivation. In particular,

$$
b_i=D_{ii}/\overline{a_i}.
$$

After attachment the cargo relative to the new center is $(1-\theta)p(1+b^\top q)$. For capture configuration $q_c$ and a requested complex displacement $g$ in units of that capture vector, **every compatible body shares the same task equation**

$$
b^\top(q_e-q_c)=g(1+b^\top q_c).
$$

It is a two-row real linear solve. This presumes nonzero capture radius and a reachable endpoint. It controls relative displacement in the rotating center-of-mass frame. It does not specify absolute world position or a realizable time history.

## A sign test for the full tree

Divide aligned entries $R_{ij}=D_{ij}/A_{ij}$. All are real. Write $s_i=R_{ii}=\theta f_i/(1-f_i)$. For two different edges there are only two cases.

* If they are disjoint, $f_{ij}=0$ and $R_{ij}=-\theta$.
* If $i$ is an ancestor of $j$, $f_{ij}=f_j$ and $R_{ij}=s_i=\max(s_i,s_j)>0$. Strict positive link masses imply $s_i>s_j$.

Thus positive pairs are ordered by their diagonals. The least larger comparable score gives the parent. Edges with no ancestor meet the cargo-bearing body. This is a tree of labeled edges rooted at the load, independent of any arbitrary platform name.

When a disjoint pair exists, read $\theta$ from its negative ratio. Obtain $f_i=s_i/(\theta+s_i)$, $u_i=-b_i/f_i$ and each local mass fraction by subtracting child subtree fractions. At the root subtract child fractions from one. Multiplication by $(1-\theta)/\theta$ gives the individual mass ratios to cargo. In contrast, independent branches on a fixed bearing can rotate relative to one another without changing its yaw law. Free translation couples them through the moving center of mass.

## Counterexample at an end of a chain

Use two serial slides. Fix $C_0=1$, $p=1$, $k=1/4$, $s=(1/2,1/6)$ and $b=(-1/4,-i/8)$. For either $\theta=1/3$ or $1/2$, set $M=k/\theta$, $m=k/(1-\theta)$, $f_i=s_i/(\theta+s_i)$ and $u_i=-b_i/f_i$. The three free masses are $M(1-f_1,f_1-f_2,f_2)$, all positive. All home COMs coincide at zero. Choose total free central inertia one and cargo central inertia 0.05.

Both bodies have $L_0=0$, $A_{ij}=k\bar b_i b_j/\max(s_i,s_j)$, identical changes $D,a$ and the same loaded inertia $1+k+0.05$. The masses and directed vectors differ. The [test](../tests/test_afloat.py) computes both laws by explicit centering and checks a shared command against both physical centers of mass. This is indistinguishability under the normalized yaw laws. Actuator forces, translational measurements or extra calibrations may break it.

## Check against MuJoCo

[Generator](jets.py) · [Rows](jets.json). Four groups of eight trees each use 6–12 ports. Two groups branch at the platform and take cargo at a leaf or an interior link. The other groups use paths loaded in the middle or at one end. For each load state the evaluator draws 450 configurations and slide velocities, computes the MuJoCo mass matrix, and solves the three base velocities for zero planar momentum. Only yaw, slide positions and their rates enter the linear fit. There are no rollout or task-success claims for these draws.

All 32 recovered the edge tree and the cargo row. Maximum absolute error in any complex cargo coefficient was below $4.5\times10^{-11}$. On the 24 cases with a disjoint pair the largest relative link-to-cargo mass error was below $1.3\times10^{-9}$. The eight end-loaded cases report the fraction as unknown. Run `python -m catfall.jets` and `python -m pytest -q tests/test_afloat.py` from the repository. Noise, finite tracking trajectories and full free-body closed-loop delivery remain untested in this appendix.
