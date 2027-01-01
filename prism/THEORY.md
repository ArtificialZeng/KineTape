# Prism · What can one anonymous inertial reading resolve?

[Study](README.md) · [Protocol](PROTOCOL.md) · [Implementation](probe.py) · [Tests](../tests/test_prism.py)

Consider the free planar slide trees of [Wake](../wake/THEORY.md). Assume an exact reduced mechanical fit, nonzero strokes and positive masses, a nonzero home latch vector, a stationary incoming load, zero initial momentum and heading common to all links. The following claims concern **ambiguity remaining after that fit**, with ideal noiseless unsaturated measurements. Unknown drives, finite noisy histories, saturation, reachability, tube constraints and feedback errors are separate empirical questions.

## 1 · Find the ambiguity in the fitted equations

Orient edges away from the initial inertial package. With total empty mass $M$, centered empty home yaw inertia $C$, subtree mass fraction $F_i$ and directed metric slide stroke $v_i$, write

$$
x=C/M,\qquad w_i=-F_i v_i,\qquad d_i=(1-F_i)/(xF_i).
$$

The initial package has position $R(c+w^\top q)$ about the empty center, with $R=\exp(i\phi)$. An ideal empty fit gives $w,d$ and the ancestor relation. A disjoint pair fixes $x$ through its off-diagonal normalized coupling $-\bar w_i w_j/x$. If there is no disjoint pair the rooted tree is a chain. In either case $v_i(x)=-w_i(1+d_i x)$.

Let $P_i$ indicate membership on the inferred path to the latch. The fitted cargo law gives the normalized vector $b$ and translational increment $A=\theta |p|^2/x$, where $p$ is the home latch vector about the empty center, $\theta=m/(M+m)$, and $m$ is payload mass. Hence

$$
p b_i=w_i+P_i v_i(x)=U_i+D_i x,\qquad
U_i=(1-P_i)w_i,\quad D_i=-P_i d_i w_i .
$$

Projecting onto $b$ yields $p(x)=p_0+p_1 x$, with $p_0=b^*U/(b^*b)$ and $p_1=b^*D/(b^*b)$. If $D-bp_1$ is nonzero, the orthogonal residual fixes $x$. Otherwise, as $U$ and $D$ have disjoint supports and all $b_i$ are nonzero, either $U=0$ or $D=0$. This and the disjoint-pair test leave only the two end cases, recovered by rank in [model.py](model.py). The upstream mechanical fitter still uses family-specific parameterizations for numerical conditioning.

Define $s=\theta p$, $f=p-s$, $V=R(1+b^\top q)$. Conservation of linear momentum gives cargo displacement $f(V-V_c)$ from capture, where $V_c$ is evaluated at pickup. On either remaining family the phase of $f$ is constant and the positive magnitude is affine in $x$.

| Family | $p$ | $\theta$ | $s$ | $f$ |
|---|---|---|---|---|
| Same end | $p_0$ | $\gamma x$ | $\gamma x p_0$ | $(1-\gamma x)p_0$ |
| Opposite end | $p_1 x$ | $\rho/x$ | $\rho p_1$ | $(x-\rho)p_1$ |

Here $\gamma=A/|p_0|^2$ and $\rho=A/|p_1|^2$ in their respective rows. The controller takes the entire interval consistent with public $h=1/\theta-1\in[1.4,6.5]$. Other feasibility checks could shrink this envelope.

## 2 · Exact size of the ideal return alphabet

Suppose the possible displacement magnitudes per unit of normalized motion form $[a,b']$ with $0<a\le b'$ and common phase. Assume the other observations convey no information within that interval for any adaptive drive. A terminal command can choose any normalized displacement. For target magnitude $L$ and tolerance $\epsilon$, one common command has optimal worst error

$$
E_1=L\frac{b'-a}{b'+a}.
$$

Projecting onto the target direction can only improve the error. Choosing normalized magnitude $2L/(a+b')$ equalizes the two extreme misses. This also proves necessity by intersecting the two feasible command intervals.

When $L>\epsilon$, a single returned symbol can cover gains whose ratio is at most $r=(L+\epsilon)/(L-\epsilon)$. This follows from the same endpoint bound even for a disconnected set of gains. Each symbol covers at most $\log r$ on the log-gain line. Covering its full length requires

$$
N_{\min}=\max\left(1,\left\lceil \frac{\log(b'/a)}{\log r}\right\rceil\right),\qquad
B_{\min}=\lceil\log_2 N_{\min}\rceil .
$$

Equal log-width bins and arithmetic midpoint gains attain it. For $L\le\epsilon$ one symbol suffices. The lower bound is for a fixed-length one-way message, without extra information in timing or silence. It is exact for the continuous scalar interval problem. A finite set of simulated light and heavy draws alone need not require this many messages. For a physical converse on an entire interval, all those mechanisms must be feasible and jointly indistinguishable to the other channels. [Wake](../wake/THEORY.md) constructs indistinguishable pairs. The interval is a conservative design set here.

| Displacement | Layout | Worst miss with no message | Symbols at 1 mm | Symbols at 0.5 mm | Fixed bits used |
|---|---|---:|---:|---:|---:|
| 20 mm | Same | 3.908 mm | 4 | 8 | 3 |
| 20 mm | Opposite | 12.911 mm | 16 | 31 | 5 |
| 2 mm | Same | 0.391 mm | 1 | 1 | 0 |
| 2 mm | Opposite | 1.291 mm | 2 | 4 | 2 |

We reserve half the endpoint budget for other errors. This choice is heuristic. The extra symbols up to the next power of two are used. The formula does not certify that the planner reaches a feasible normalized endpoint.

## 3 · Realize the message without knowing the mounting link

Every path from the initial package to any **other** link in an unresolved chain crosses the same first edge $i$. Intersect the inferred paths to find it. For a remote accelerometer with unknown path $J$, arbitrary fixed lever arm, unknown constant bias $B$ and constant rotation $\beta$ with $|\beta|=1$, define $H$ as the centered second difference times the squared sample rate. After pickup,

$$
z_t=B+\beta \bar R_t\left[c' H(R)_t+
\sum_j H(Rq_j)_t\left(w_j+J_j v_j-s b_j\right)\right].
$$

The unknown complex constant $c'$ absorbs all home offsets. The loaded center has zero acceleration. The motion is sampled strictly after pickup. Multiply by $R_t$ and apply the same real smoothing operator $S$ to each column. Project $u=S H(Rq_i)$ orthogonally off the span of $SR$, $S H(R)$ and $S H(Rq_j)$ for all $j\ne i$. Let the residual be $r$. Require $r\ne0$. The linear functional $r^*/(r^*u)$ applied to $S(R z)$ kills the bias, lever arm and all other slides. Its magnitude is

$$
\lambda(x)=|-d_i w_i x-s b_i|=
\begin{cases}
(d_i+\gamma)|w_i| x &\text{same end},\\
d_i |w_i|(x-\rho)&\text{opposite end}.
\end{cases}
$$

Both functions are strictly increasing. This gives one **common construction**, including arbitrary rotation, independent of the unknown mount. Folding $S$ and $R$ into one complex weight vector lets the device return just an integer bin index. No site, lever or rotation estimate is sent. The implementation maps the gain bin boundaries to $x$ and then to $\lambda$ by affine interpolation. Sensor gain and synchronized timing remain essential. Mounting on the original link breaks $J_i=1$. Co-location also leaves the original opposite-end impossibility intact.

## 4 · Why the task benefits from motion

If a trajectory holds the cargo *perfectly* fixed then $H(R)+\sum_j b_j H(Rq_j)=0$. Since $b_i\ne0$, the target column belongs to the nuisance span and this estimator has zero residual. Small departures can make it badly conditioned. [motion.py](motion.py) lifts a slow internal wave onto a partial delivery path, then adds a faster perturbation emphasizing the shared edge. The selected waveform is a heuristic. The comparison in [report.json](report.json) tests it against continuing the quiet survey. Preserving a tube is checked on the integrated trajectory. It is not guaranteed by the projection.

For independent isotropic acceleration noise with exact encoder columns and no clipping, the complex readout's per-axis SD before taking the norm is $\sigma\|u_{\rm raw}\|_2$ for the final raw weights. No such guarantee follows for noisy columns. The diagnostic “gain” is the span in $\lambda$ divided by that weight norm, before dividing by $\sigma$. Bias drift, free roll or pitch, unknown metric gain and defects in the fitted model can all invalidate the calculation.

## Relation to prior work

[Machine learning-driven self-discovery of the robot body morphology](https://pubmed.ncbi.nlm.nih.gov/38091427/) demonstrated morphology inference, including on physical robots. [Elia and Mitter](https://mitter.lids.mit.edu/publications/95_stabilization_linear_IEEE.pdf) established logarithmic quantization results for a different stabilization problem. [Olsson et al.](https://arxiv.org/abs/1903.07353) study inertial joint-axis constraints and excitation. Here the specific question is whether one can implement a task-dependent scalar interval code with a single unknown-site projection after capture. We make no priority or general data-rate claim.
