# What closes when two paths miss each other?

Take an angle vector $q$ in radians and its simultaneous link torque vector $u$ in N m. Reference paths $A,B$ carry nominal 200 g and 600 g loads. Path $X$ is a new lift on the same arm. All paths use consistent joint units and corresponding channels. The predictor needs no joint names, axes, gravity model, end-effector pose, velocities or accelerations.

## Phase and data boundary

Only the two calibration paths set the phase. On each one, locate the 24-frame block of greatest mean distance from the first 20-frame mean. Use its mean pose for the top. Use the mean of 24 frames preceding the last pre-top sample within 5% of the distance at the start of the top block for the bottom. Average the two bottom poses to obtain $o$ and the top poses to obtain $p$. This heuristic exploits the recorded lift shape. It needs settled starts and separated endpoints. The phase is

$$s(q)=(q-o)^\top(p-o)/\|p-o\|^2.$$

Use the first upcrossing of each phase and interpolate both $q$ and $u$ along that sample edge. The output is available **at the right-hand sample**, with its zero-based index included in [the archive](traces.json). No query endpoint, phase from a future query pose, timestamp, trajectory length or velocity enters a prediction. The evaluator can read the CSV ahead of time. The estimator accepts an iterator and yields before asking for more input.

Take a common starting phase $s_0=0.05$. For a path $P$ use the signed work on the observed segments, including partial segments at either end,

$$W_P(s)=\sum_{i\in[s_0,s]}\tfrac12(u_i+u_{i+1})^\top(q_{i+1}-q_i).$$

The implementation subtracts two cumulative trapezoidal sums. On a segment with linear interpolation the trapezoids add exactly in real arithmetic. The forecast target from $s$ to 0.95 includes the part of the crossing edge already seen. Subtract its known work from both target and forecast to obtain a strictly post-sample forecast with the same signed error whenever the 0.95 crossing is later. No claim of zero sensor delay.

## A discrete invariance

Between two paths at phase $s$, define the virtual segment

$$C(P,Q;s)=\tfrac12(u_P+u_Q)^\top(q_Q-q_P).$$

Close the loop virtually, without executing either connector,

$$D(P,Q;s)=W_Q(s)-W_P(s)+C(P,Q;s_0)-C(P,Q;s).$$

**Proposition.** Add the same unknown field $b+Kq$ with $K=K^\top$ to all observed torques, including the reference trials. Every $D$ is unchanged for any sampled paths, arbitrary phase speeds and mismatched endpoints. The result includes constant offsets and coupled linear springs.

**Proof.** Interpolated values of an affine field agree with the field at the interpolated pose. For any measured or virtual edge $x\to y$, the added work is exactly

$$[b+\tfrac12 K(x+y)]^\top(y-x)=V(y)-V(x),\qquad V(x)=b^\top x+\tfrac12 x^\top Kx.$$

The four paths form one polygon. Potential differences telescope. For ordinary subtraction the two differences at the end and start generally remain. This proves invariance of the closed estimator, including its conditional decisions. The forecast of absolute remaining work includes the reference arms' own work, so the same invariance does not apply to that quantity. Consistent signed permutations of coordinates and torques also preserve every dot product and the phase.

For a common smooth potential with third directional derivative bounded in absolute value by $L$ along unit directions on the polygon, replacing exact field integrals on its edges by endpoint trapezoids incurs a total error bounded by $L\sum\|\Delta q\|^3/12$. This follows from the scalar trapezoid remainder on each edge. When a crossing is interpolated from samples, the nonlinear gradient at a virtual vertex has additional interpolation error at most $L\|\Delta q_\text{sample}\|^2/8$ if the third derivative has operator norm bounded by $L$. Multiply each such vertex error by half the sum of the adjacent edge lengths. This bound concerns only a common conservative background. It does not bound sensor noise, inertial, dissipative or contact forces.

## From contrasts to a physical coordinate

At each phase use $d=D(A,B)$, $x=D(A,X)$ and $y=D(B,X)$. Under an ideal affine load model $x=rd$, $y=(r-1)d$. For instance, with the common quadratic background above and extra torque $m f$ for constant vector $f$, a direct substitution gives

$$D(P,Q)=(m_Q-m_P)f^\top(\Delta q_Q+\Delta q_P)/2.$$

If the projected displacements $f^\top\Delta q$ agree, the model is exact, provided $d\ne 0$. The projection condition holds when $f$ is along the phase chord. The real robot does not satisfy these ideal assumptions exactly.

The unconstrained least-squares solution gives $\hat r=(1+(x+y)/d)/2$ and $\hat m=200+400\hat r$ grams. Forecast net joint work from the corresponding reference segment by affine interpolation in $\hat r$. It can extrapolate beyond the references. There is no clipping to the payload range or rounding to a known mass class. The [open comparator](work.py) uses the unclosed work differences. In that case additivity makes the one-sided and symmetric ratios identical. The position and torque comparisons separately project a stack of phase-matched differences $X-A$ onto $B-A$ using all 5% checkpoints from 10% to the current phase. The work methods integrate all measured rows in each segment.

## When can the arm answer?

Starting from the entire real line, intersect two strips at each step with everything seen so far,

$$|x-rd|\le E,\qquad |y-(r-1)d|\le E.$$

Each nonzero contrast gives an interval of radius $E/|d|$ in $r$. A vanishing contrast can reveal inconsistency without determining mass. Test two tasks independently on these intersections. Stop for the threshold when the interval falls strictly on one side of 350 g. For a 50 g error target return its midpoint when the interval diameter is at most 100 g. For an empty set stop in conflict. Each rule is valid **if the true mass passes every strip through stopping**. The saved nominal labels allow this premise to be checked after the fact. The precision rule can be wrong before any observed contradiction appears.

The common background needs restrictions. To see why, suppose all sampled poses on the three paths are distinct. Pick any alternative mass and the torque residual that a proposed model would need at each pose. Place disjoint smooth bump functions around those poses, each equal to one near its center. Multiply each bump by the desired residual dotted with displacement from the center, then sum. The gradient of this single smooth potential realizes every required residual on the finite observations. With no derivative bound one cannot rule out either mass from those observations alone. Shared poses, restrictions on the nuisance field, calibrated references and suitable task motion supply different ways of reducing that ambiguity.

## Relation to prior work

[Industrial payload identification from torque differences](https://www.sciencedirect.com/science/article/pii/S0143991X18000776) already compares loaded and unloaded motion along the same trajectory. [Online parameter differences](https://www.cambridge.org/core/journals/robotica/article/abs/an-online-payload-identification-method-based-on-parameter-difference-for-industrial-robots/23B4C016AAF275A1C4BED7322CDB23FF) and [current-based mass regression](https://pmc.ncbi.nlm.nih.gov/articles/PMC13469913/) are related approaches. This test asks what virtual connecting segments remove from discrete work, and how soon a particular question is answered on mismatched lifts. The [NeuralActuator project](https://frank-zy-dou.github.io/projects/NeuralActuator/index.html) describes a different input and prediction protocol for Franka. No model ranking or priority claim follows.
