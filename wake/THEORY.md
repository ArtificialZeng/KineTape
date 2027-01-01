# Wake · A sensor decision that cannot be made from the empty history

[Study](README.md) · [Experiment](PROTOCOL.md) · [Plant](plant.py) · [Controller](policy.py) · [Checks](../tests/test_wake.py)

## Statement

Consider one robot at a time. A planar chain floats freely, initially at rest. A stationary load latches inelastically. Encoders, a common world heading and past drive commands remain available. A calibrated but biased accelerometer on an unknown link is available for the first four empty seconds. Once that window ends, at most one auxiliary channel can ever be opened. The options are a further accelerometer window or body-fixed optical comparisons between that package and the latch. The optical channel is available only after pickup.

**There exist four mechanically realizable worlds with the following properties.**

1. The entire empty observation history is common, even for adaptive drives. After capture, two worlds remain indistinguishable with acceleration, and a different pair remain indistinguishable with optical comparisons.
2. For a 20 mm displacement and 1 mm endpoint tolerance, any choice of a single channel based on the empty history necessarily fails on at least one of the four worlds. The result allows arbitrarily accurate measurements of the selected type and unlimited subsequent adaptive motion.
3. After pickup, *before opening either channel*, the missing measurement type is identifiable from drive reactions under the excitation and calibration conditions below. Together with a sufficiently informative reading of the selected channel, this resolves the displacement ambiguity.

The first two assertions are impossibility results. The third is conditional identifiability. The success of actual noisy motion planning is measured separately. The theorem compares the two specified channels. A sensor giving world cargo coordinates would define another problem.

## 1. A common empty chain

Use [Moor's centered kinetic energy](../moor/THEORY.md). Orient the chain away from the package. Write $M$ for empty mass, $C$ for empty home yaw inertia, $\alpha=M/C$, $q$ for normalized slide coordinates, $R=e^{i\phi}$ for yaw, $F_i$ for subtree mass fractions and $v_i$ for metric strokes. The package position relative to the empty center is $R(c+w^\top q)$ with $w_i=-F_i v_i$. Define $d_i=\alpha(1-F_i)/F_i$. The normalized Hermitian shape matrix on a chain is

$$
Z_{ij}=\bar w_i w_j\min(d_i,d_j).
$$

Fix two fractions $a\in[0.16,0.22]$ and $b\in[0.31,0.40]$, a reduced mass $\mu$, and a home inertia $C$. For $t\in\{a,b\}$ take $M_t=\mu/t$ and keep $\sigma_i=tF_i/(1-F_i)$ fixed. Then $F_i=\sigma_i/(\sigma_i+t)$ and $d_i=\mu/(C\sigma_i)$ are compatible with fixed $w_i$ by rescaling strokes. Keep each subtree home first moment divided by $F_i$ constant. Its product with the conjugate stroke is then invariant, fixing the linear yaw coefficients $L$. Successive differences give positive link masses when the original ordering is strict. Choose central moments to maintain $C$, with a positive remaining budget. The [generator](../moor/rig.py) checks positivity.

All centered kinetic coefficients now agree in absolute units. The same normalized rotor inertias, damping, stiffness and command delays are realized by scaling physical joint parameters with stroke. Empty yaw and slide equations agree for any command. Package motion agrees up to translation, hence so do acceleration, bias, clipping and all coupled noise. Changing which end is the reference body just reverses the edge orientation and permutes link labels. The policy never sees that coordinate choice.

## 2. Two different completions of the same two empty machines

Let $\theta=m/(M+m)$ be the fraction of loaded mass in the new payload. With home latch vector $p$ and sensor-to-latch path $P$, write

$$
\rho=\theta/\alpha,\quad \delta=\theta p,\quad
k_i=\begin{cases}-d_i w_i&i\in P,\\\alpha w_i&i\notin P.\end{cases}
$$

The shift of the center toward the latch is $Q=R(\delta+\rho k^\top q)$. Expanding the added centered kinetic energy gives the [increments](../cove/THEORY.md) in units of $C$,

$$
\Delta Z=\rho\bar k k^\top,\quad
\Delta L=\bar\delta k,\quad
\Delta I_{\rm home}=|\delta|^2/\rho+J_m/C.
$$

Use the same payload central inertia $J_m$ throughout. This construction can change cargo mass without fixing a mass-to-size relation.

**Near.** Put the cargo on the package link and take $\theta=t$. Use the same $p=p_N$ for both. Now $\gamma=\theta\alpha=\mu/C$ is invariant. The three increments reduce to $\gamma\bar w w^\top$, $\gamma\bar p_N w$, and $\gamma |p_N|^2+J_m/C$. The vector from package to latch in body coordinates is the constant $p_N-c$. Even a perfect signed vector, and therefore any switch schedule, gives identical information. Relative to the loaded center, cargo position is

$$
X_N=(1-\theta)R(p_N+w^\top q).
$$

The acceleration of the package changes with $\theta$ through the second derivative of $\theta R(p_N+w^\top q)$. A nonzero acceleration of this feature is informative.

**Far.** Reverse the chain and attach at its opposite end. Set $\theta=ab/t$, swapping the fraction labels on the two empty machines. Keep $\delta=\delta_F$ fixed by choosing $p=\delta_F/\theta$. Then $\rho=abC/\mu$ and all $k_i=-d_iw_i$ are fixed. All three increments agree. The loaded package trajectory relative to the new center is $R(c+w^\top q)-Q$. The center shift at capture is itself common. Even the ideal acceleration through the impact agrees. Cargo position is instead

$$
X_F=\frac{1-\theta}{\theta}Q.
$$

Within each pair the pre- and post-capture reduced mass matrices agree. The inelastic reset preserves generalized momentum in the observed coordinates since the incoming load is stationary. Thus post-impact velocities agree too. Coupling sensor noise and controller coins, identical histories force identical commands, and induction extends the match through every adaptive experiment on the uninformative channel.

## 3. A sharp endpoint obstruction

For each unresolved pair subtract the cargo position at capture. Under common controls and stopping the two displacements have the form $g_1 z,g_2 z$ with positive gains $1-\theta$ for near or $(1-\theta)/\theta$ for far. For desired displacement $G$,

$$
\min_z \max_{j=1,2}|g_j z-G|=|G|\frac{|g_1-g_2|}{g_1+g_2}.
$$

To see the lower bound, multiply each error by the other gain and subtract. The triangle inequality gives the result. Equality in this endpoint relaxation holds at $z=2G/(g_1+g_2)$. Physical restrictions can only increase the minimax miss.

For both pairs the smallest ratio of larger to smaller gain occurs at $a=0.22,b=0.31$. The two bounds are then 1.224… mm and 4.573… mm for a 20 mm goal. Hence even an oracle freely choosing the common endpoint fails on one member. A policy that chooses after any empty history must pick the same channel for the four worlds. Whichever it picks leaves one pair unresolved. Skipping both leaves both unresolved.

Consequently zero quartets can pass in the exact matched experiment with common controller randomness. With a uniform world and independent policy randomization, averaging the coupled per-coin bound gives at most 3/4 individual success probability. Zero is not a bound on the chance that four separately randomized guesses all happen to work. Numerical drift in a simulator is outside the exact theorem. [The evaluator](study.py) records mismatches before explicitly sharing matched prefixes.

## 4. Why the channel is discoverable from drive reactions

Let $F_0=\bar R\ddot R$ and $F_j=\bar R\,d^2(Rq_j)/dt^2$. In normalized units the empty inertial contribution to slide row $i$ is

$$
\Re\left(F_0\bar L_i+\sum_j F_j Z_{ij}\right).
$$

Indeed the centered position of each link is $R(a+\sum v_j q_j)$ for its centered home vector and derivatives. Dot its acceleration with the instantaneous shape derivative $R v_i$, multiply by mass and sum. Add the rotor, damping and spring terms $D_i\ddot q_i+B_i\dot q_i+K_i(q_i-u_i^{\rm delayed})$. Their sum vanishes in empty motion. After pickup, the negative of that same sum is

$$
Y_i=\Re\left[\bar k_i\left(\delta F_0+\rho\sum_j k_j F_j\right)\right].
$$

The payload's central spin contributes to the yaw row only. Thus the vector of such residuals lies in a real plane spanned by $\Re k,\Im k$. The sensor choice can be read from its coefficients.

Assume the empty data identify $w,L,Z$ and the normalized drive parameters, the capture segment is located and the loaded real and imaginary feature columns have full rank. The coefficient of $F_0$ gives $\Delta L$. In the near case $\Delta L_i/w_i$ is a common nonzero number. In the far case it is $-\bar\delta_F d_i$. Positive link masses make the $d_i$ strictly ordered for two or more slides. The two patterns are distinct without knowing the empty mass scale. For a known nonzero coefficient difference, perfect full-column rank can be weakened to excitation in that difference direction. This is a sufficient condition, not a claim about every trajectory.

For near, $\Delta Z$ identifies $\gamma$, and $\Delta L$ then fixes $p_N$. A calibrated package acceleration projected on a nonzero second derivative of $R(p_N+w^\top q)$ fixes $\theta$ once bias is known. For far, $\Delta Z$ gives $\rho$, and $\Delta L$ fixes $\delta_F$. The package is at a common known position in loaded centered coordinates while the cargo is $hQ$, $h=(1-\theta)/\theta$. A projected sign that separates the two possibilities suffices for a known pair. For an interval of ratios, [Beam](../beam/THEORY.md) uses a sequence of signs along a moving scan. Availability of a separating pose, gain and achievable accuracy matter.

In practice [drive.py](drive.py) filters with a cosine-power window, integrates held commands over their actual intervals and searches integer delays. [contact.py](contact.py) fits a candidate for every attachment path. It uses the continuous displacement increment switched on at capture to model the velocity jump. [fit.py](fit.py) projects out servo coefficients and jointly fits angular and shape equations. On a near chain it parametrizes the model by $\theta,p_N,\gamma$ so the blind dynamics do not spuriously fix $\theta$. On a branch a disjoint subtree pair can determine $\alpha$. Mixed paths can reveal both signed factors. The implemented route is a structural rule based on inferred topology. The proof of separation only requires the paired chains.

## 5. A conditional correction rule

Let $a,b$ be two predictions of the same current error, and $p$ the closest point of their line segment to zero. Suppose the actual error $e$ lies on that segment and any command $u$ produces an exact subtraction $e-u$. Projection gives $\Re(\bar p(e-p))\ge0$. Thus the decrease in squared miss under $u=p$ is at least $|p|^2$. No command guarantees more, since $e=p$ is included. This gives a maximin action, including zero when the predictions straddle zero.

The real estimator supplies neither segment coverage nor exact tracking. [The local branches](study.py) test this hypothesis without feeding their outcomes to the robot. Their evidence is distinct from the four-world result.

## Context

The value of adaptive experiments has a long history, including [controlled sensing for multihypothesis testing](https://arxiv.org/abs/1205.0858) and [sequential and adaptive hypothesis testing](https://arxiv.org/abs/1211.2291). [Free-flying parameter identification](https://www.sciencedirect.com/science/article/pii/S0921889022001993) also predates this experiment. The contribution here is a particular mechanically realized separation for two sensor types on the same empty chains, an identification route from commanded motion, and closed-loop tests. No historical priority claim is made.
