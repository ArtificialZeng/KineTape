# What can a robot cancel by choosing its own motion?

## 1. Matched inverse dynamics

Let $x=(q,v,a)$ include the motor position, velocity and next velocity increment divided by the sampling period. Use the [implicit servo convention](../tare/TWO.md). In the central transmission region the commanded tracking error is

$$y_t=u_t-q_{t+1}=F(x_t)+\ell_t K_p^{-1}\tau_L(x_t;\theta).$$

Here $\ell_t$ indicates whether the load is attached. $F$ includes the entire empty mechanism, the diagonal rotor and servo terms including $K_d v_{t+1}$ in effort units, and any repeatable position forces, all divided row-wise by the unknown positive diagonal stiffness $K_p$. The load terms act on the unknown carrying path. Attachment must add the same rigid payload without changing $F$. There is no requirement that $F$ be linear in $x$.

If the robot revisits the same transition under load, subtracting tracking errors removes $F$ exactly. Under the specified implicit step, given the same $q,v$, the reference that produces the same next velocity is uniquely

$$u^B_t=u^A_t+K_p^{-1}\tau_L(x^A_t;\theta).$$

Indeed subtraction gives necessity, and positive definite effective inertia gives a unique next state, hence sufficiency. Iterating with exact initial matching would reproduce the path. Equating the commands alone will generally fail. The command increment is exactly the normalized wrench the robot would like to measure.

That identity is a target, not a recipe requiring the unknown dynamics as input. [Echo](match.py) fits a local free inverse map $\hat F$. On the loaded pass it computes

$$r_t=y_t^B-y_t^A-\left(\hat F(x_t^B)-\hat F(x_t^A)\right)
=K_p^{-1}\tau_L(x_t^B;\theta)+E(x_t^B)-E(x_t^A),\qquad E=F-\hat F.$$

After every block of 24 observations, it updates a regularized linear predictor for $r$ using the measurements to date. Features include gravity, acceleration and first configuration-dependent terms. Beginning at sample 48 it evaluates that predictor at upcoming **recorded free** states and adds the result to the old commands, clipped per motor to ±0.035. It sees no future loaded samples. The initial states differ in the experiment. This block rule has no exact tracking guarantee. The free and loaded records have identical duration across methods.

If one residual channel is $L$-Lipschitz in a specified state metric, the uncancelled error on a pair is bounded by $L d(x_t^A,x_t^B)$. This is attained for one exact pair by a scaled distance function. For a position-only nuisance it suffices to use the position gap. The full error can also depend on velocity, acceleration, noise and fitted coefficients. A small position gap alone gives no bound on all these terms.

## 2. A sharp test for distinguishing two load predictions

Consider fixed observed sample locations $x_i$, including free and loaded samples. In one channel suppose each proposed model $a$ predicts a signal $p_i^a$ (zero when free). Allow an unknown common-within-run residual function $f$ with Lipschitz constant at most $L$ and independent errors of magnitude at most $\epsilon$. The set of possible outputs is

$$\mathcal Y_a=\{(p_i^a+f(x_i)+e_i)_i:\operatorname{Lip}(f)\le L,\ \|e\|_\infty\le\epsilon\}.$$

A competing explanation may use a different nuisance function, also consistent across all its observations. Define $b_i=p_i^1-p_i^2$. The exact distance in sup norm between the two sets is

$$\boxed{\ \left[\tfrac12\max_{i,j}(|b_i-b_j|-2L d(x_i,x_j))-2\epsilon\right]_+\ }.$$

It is positive precisely when at least one sample pair witnesses a gap larger than $2L d+4\epsilon$. The two samples may have different load status. At an exact free/loaded match the unknown Lipschitz term vanishes. For an equal prediction gap, reducing the state mismatch improves the margin. Identical loaded predictions along the entire route can never be distinguished by this test.

**Proof.** The difference of the two nuisance functions ranges over all $2L$-Lipschitz functions, by splitting any such function into opposite halves. If a function $h$ in that class approximates $b$ within $\rho$, every pair satisfies $|b_i-b_j|\le 2Ld(x_i,x_j)+2\rho$. Conversely let $\rho$ equal half the maximum excess, nonnegative since $i=j$ is allowed. Construct

$$h(x)=\max_j\{b_j-\rho-2L d(x,x_j)\}.$$

Each term is $2L$-Lipschitz. The term $j=i$ at $x_i$ gives the required lower bound, and the pairwise inequalities give the upper bound $b_i+\rho$. Thus one can attain distance $\rho$ before sensor errors by taking nuisances $-h/2$ and $h/2$. Opposed errors shrink that distance by up to $2\epsilon$, independently at each sample. ∎

[Reference implementation](separation.py) returns a witness pair and the two nuisance vectors. Tests compare the distance with an independent linear program. The result specializes classical Lipschitz envelopes and [set-membership identification](https://doi.org/10.1016/j.automatica.2004.02.002) to contrasts on two motion records. The theorem treats the observed locations as fixed and uses a scalar unrestricted Lipschitz nuisance. It does not prove that both explanations generate a specified feedback trajectory under arbitrary mechanical constraints. The noisy policy does not know a valid bound for $E$, so this theorem motivates the experiment design and **does not certify its stopping rule**.

## 3. Solving for the motion, not only the payload

Using the change between loaded and free torque on a common trajectory for payload identification has [published precedent](https://www.sciencedirect.com/science/article/pii/S0143991X18000776). [Payload-adaptive iterative learning control](https://ms.copernicus.org/articles/13/427/2022/) also studies tracking as payloads change. The experimental question here is whether one adaptive loaded pass can reveal the carrying path and its unknown twists from encoder replies, with no torque input or previously identified robot, and still deliver through nonlinear transmissions. We do not claim priority for trajectory subtraction, recursive rigid dynamics or Lipschitz approximation.

Reciprocity of the incremental acceleration coefficient recovers relative gains over connected ports. The trace of the recovered load metric is normalized to 0.5. A common effort scale is unobservable. [Suffix elimination](../order/THEORY.md) now operates on derivatives of the **incremental** metric. A kinetic factor initializes a six-dimensional chart. The fit then releases that factor and adjusts the actual motion parameters against finite samples.

In coordinates centered at the load's home center of mass, let $P_i$ and $w_i$ be the linear and angular parts of a screw. Optimize $p_i=\sqrt m P_i$, $w_i$, central inertia $I$ and $z=\sqrt m\,\mathrm{up}$. This scales every translation by $\sqrt m$. With the linear coordinate listed first, let $s_i=(p_i,w_i)$ and $T_i=\mathrm{Ad}_{\exp(-s_i q_i)}$. Propagate body velocity $V$ and its time derivative $A$ starting at zero velocity and $A=(9.81z,0)$. For each joint,

$$V'=T_i V+s_i v_i,\qquad A'=T_i A+s_i a_i-v_i[s_i,V'].$$

At the load put $V=(u,\omega)$ and $A=(a,\alpha)$. The wrench in this chart is $(a+\omega\times u,\ I\alpha+\omega\times I\omega)$. Project onto each $s_i$ and pull back with $T_i^\top$ in reverse order. The two factors of $\sqrt m$ restore the translational mass contribution. [force.py](force.py) implements this recursion. We compare it to differences of full MuJoCo inverse dynamics in unit tests.

For speed, the [solver](fit.py) evaluates the exact finite wrench once per outer update, projects its residual onto a smoothed local feature basis and refits the local coefficients. Four outer updates are used. Initial angular norms below 0.20 are strongly regularized toward zero. This is a local numerical method. Its uncertainty proxy scales the local fit covariance by a residual estimate. A separate band-pass kinetic regression on the loaded stroke supplies the rigid coupling model for [Crossdrive](../crossdrive/THEORY.md), without using static rows. The downstream send rule retains the empirical geometry and transmission checks. Model errors, poor excitation, hidden memory, sensor drift and transfer errors can defeat them.
