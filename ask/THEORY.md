# How much of the body must be measured to act?

[Interactive examples](https://artificialzeng.github.io/KineTape/results/ask.html?lang=en) · [Experimental results](README.md) · [中文](../docs/ask.zh-CN.md)

A policy knows a finite menu of actions and a Cartesian product of possible elastic costs. A **read** reveals one named scalar. Decisions may depend on preceding answers. No other signal about an unread scalar is available in the lower bounds. We first use exact reads and require the policy to work throughout the domain. The last sections give the noisy extension and the separate observation model used on the random lattice.

## 1. A balanced support family with a growing gap

Let $m\ge 2$, $\delta>0$, and $j=0,\dots,m-1$. Set $p_j=p_0-3j\delta$ and $q_j=q_0+3j\delta$. Require $0<p_j<W$ where $W$ is the weight. Let $g_j=q_j-\delta-p_j$. Unknowns are a shared $g\in[g_0,g_{m-1}]$ and independent $x_j\in[-\delta,\delta]$. At each station a reference and a test triangle have peak static motor forces

$$
 F_j=\max(g+p_j,q_j),\qquad T_j=\max(g+p_j,q_j+x_j).
$$

**Realization.** Put the mass center at the origin in plan view and the shared support at $(0,Y)$. Put the other two supports at $(\pm r,-Yp_j/(W-p_j))$. A different radius selects a different pair. Vertical force and moment balance give $p_j$ at the shared support and $(W-p_j)/2$ at each of the others. Raise selected pads to $h$ and hold all others at zero. Give the shared pad an elastic contribution $g$ at $h$. Give the left pad a contribution $q_j-(W-p_j)/2$, adding $x_j$ for a test. Choose small known right-pad stiffness. Each unknown contribution comes from a spring to an idle mate, with a known positive base. Choose $q_0$ sufficiently large and split each contribution so all stiffnesses stay positive. The idle mate experiences only the coupling force, dominated by its loaded counterpart. This realizes the displayed peaks under the prescribed finite menu. Arbitrary mixtures of contacts are excluded. The [50-pad implementation](fixture.py) realizes $m=8$. Increasing $m$ requires physical resources or smaller separations, including smaller $\delta$ at fixed $W$.

**Theorem 1.** For any allowed excess $0\le\epsilon<\delta$, the optimal worst-case number of adaptive reads is two. Every fixed order, including one with arbitrary prefix stopping, needs $m+1$ reads in the worst case.

*Upper bound.* Read $g$ and put $B=\min_j F_j$. A test can strictly improve on $B$ only if both $g+p_j<B$ and $q_j-\delta<B$. Then $B\le q_j<B+\delta$, so at most one index qualifies. Read that $x_j$ if it exists, and compare to the best reference. This is exact and also reads every uncertain term in the winning row. [Implementation](route.py).

*Lower bound.* At $g=g_j$ the best station must be $j$. Earlier stations cost at least $q_j+2\delta$ by their shared term, later stations at least this much by their local term. With $x_j=-\delta$ the test wins by $\delta$, and with $x_j=+\delta$ the reference wins by $\delta$. On any such input, changing just $x_j$ reverses the required answer. Changing just $g$ to another center forces a different station. The policy must therefore read both $g$ and $x_j$. Put the required local last among locals in any proposed order. A prefix including that local and the gate must include everything. This also proves the bound for fixed subsets.

With a uniform random center and independent equiprobable local signs, a fixed order must reach at least the larger of the gate and relevant local positions. Moving the gate first never raises this cost. The optimal mean is $1+(m+1)/2$, also a lower bound for independently randomized orders with guaranteed correctness. This distribution differs from the 16 designed simulation cases. Simultaneously reading many scalars may have the same latency as reading one.

## 2. Remove all references and price the missing force

Only $T_j$ are available. For a chosen station the controller must now give its nominal motor commands, including the local term even when it does not set the peak. Let the required componentwise force error be at most $\beta$ with $0\le\beta<\delta$. It suffices to demand this at the terminal pose. Exact coefficients also give the whole nominal spring trajectory when unused pairs have zero reference strain.

**Theorem 2.** For $0\le\epsilon<\delta$, choosing an $\epsilon$-optimal row takes two reads in the worst case. Choosing it and reporting its nominal forces takes three in the worst case. There is one policy attaining the minimum **at every input** under the requirement of correctness on the entire box.

Between centers $g_j\le g\le g_{j+1}$ put $k=j+1$, $t=g+p_j-q_k$ and $a=\delta-\epsilon$. The minimum number for choice plus forces is

$$
 N(g,x)=2+\mathbf 1\{ -a<t<a,\quad x_k>t+\epsilon\}.
$$

At a shared endpoint either interval gives two. The rightmost center uses the last interval. For independent continuous uniforms on the specified intervals,

$$
 \mathbb E N=2+\frac{(1-\epsilon/\delta)^2}{6}.
$$

**Derivation.** In this interval $-4\delta\le t\le 2\delta$. Each earlier station has its shared term at least $3\delta$ above that of $j$ and at least $q_j+2\delta$. Each later station has local term at least $q_k+2\delta$ while $T_k\le q_k+\delta$. Thus only $j,k$ can win, and every other row is worse than the optimum by at least $\delta$. Subtracting $q_k$ leaves

$$
 T_j-q_k=\max(t,x_j-3\delta),\qquad T_k-q_k=x_k.
$$

For $t\le-a$ one may choose $j$ unconditionally. For $t\ge a$ choose $k$. Otherwise $T_j-q_k=t$ and reading $x_k$ suffices. Choose $k$ if $x_k\le t+\epsilon$, and $j$ otherwise. For execution, read the chosen local if still missing. At $t=0$ the two signs of $x_k$ force different choices. Changing the gate to the other station's center also forces a switch, so one read cannot guarantee selection.

On every execution path the gate and the chosen local must both be read. If either is missing, varying only that scalar across its range leaves the same transcript and output. The associated nominal force spans at least $2\delta$, too much for any one prediction with error $\beta$. In the indicated open band with $x_k>t+\epsilon$, $j$ is mandatory. Changing only $x_k$ to $-\delta$ makes $j$ unacceptable. Hence $x_k$ is also compulsory, independently of query order. The policy above attains the resulting lower bound. The inner area in each $(t,x_k)$ rectangle is $\int_{-a}^a(a-t)\,dt=2a^2$ out of $12\delta^2$. The same fraction holds for each adjacent interval and hence for any $m$. Equality at the tolerance boundary counts as acceptable.

[Executable policy](frontier.py) uses units of $\delta$ and subtracts $g_0$ from the gate. [Tests](../tests/test_ask.py) cover signs, interior values and boundary ties. [Explore the region](https://artificialzeng.github.io/KineTape/results/ask.html?lang=en#third). This calculation followed the experiments. The noisy trials with perturbed menus used a general compiler and deferred read, without optimizing this expectation. This is a lower bound for a stated information interface. Feedback during delivery, extra measurements, correlated coefficients, or relaxed force requirements can change it.

## 3. Synthesize from rows without station labels

Let action $A$ have cost $J_A(c)=\max_{i\in A}(c_i+p_{iA})$ and $c_i\in[l_i,u_i]$. For observed coordinates use singleton intervals. Write $V=\min_B J_B$ and let $c^{(i)}$ put $i$ at its upper end and every other item at its lower end. The exact maximum excess on this box is

$$
 R_A=\max_{i\in A}\big(u_i+p_{iA}-V(c^{(i)})\big).
$$

Indeed exchange the finite maximum over terms with the maximum over completions. Lowering other coordinates can only help the adversary. Increasing $c_i$ by $s$ increases $V$ by at most $s$ so the endpoint attains the maximum. If $i$ is absent from an all-low optimal row, that row remains available at the same price. Only items in one such row need a fresh evaluation of $V$, at most three for triangles. A box enclosing dependent physical costs gives an upper bound on physical regret.

A row is an acceptable leaf when $R_A\le\epsilon$ and its required unread terms number at most the allowed deferral. [The compiler](synthesis.py) supports pure choice, all row terms required, and a budget of deferred terms after commitment. Deferring one can add one more read to the two-read selection budget.

**Why the two-read test is complete.** Fix a proposed first item with value $x$, then a possible second with value $y$. For every row the leaf predicate uses only comparisons between constants, $x+p$ and $y+q$, with shifts $0,\pm\epsilon$. Comparisons among equal slopes are fixed. All boundaries are verticals, horizontals or lines $x-y=d$. Include rectangle edges. For fixed $x$ test every horizontal or diagonal event in the $y$ interval and one interior point per open interval. Ties must be tested separately.

Project onto the first axis all verticals, the no-second-read boundaries and every intersection of a diagonal with a horizontal, including the domain edges, for **every** candidate second item. Diagonals are parallel. Between consecutive projected events the order and coincidences of all second-axis events are invariant. Thus the truth of “there exists a second item such that every answer admits a leaf” is constant on each such open first interval. Test projected points and interval interiors. Reject a root if any first answer allows neither a stop nor a sufficient second read. Try every root and also check depth zero. Repeated exact reads give no extra information. This proves sufficiency and necessity for depth at most two in this model.

For integer inputs, projected cuts are integers, first midpoints are half-integers and second midpoints can be quarter-integers. The compiler multiplies all input units by four and uses integer arithmetic. Online values in the simulation use floating point. The programs do not solve general deep decision trees.

## 4. Physical readings and the scope of the bounds

At the fixture, planned lifting height is $h=18$ mm. A split creates a positive relative displacement between two free pads. For known ground stiffness $b_i$, normalized displacement $X=x/H$, normalized reduced effort $Y=f/H$, and measured gap $D=X_i-X_m>0$, estimate the link contribution as $h(Y_i-b_i X_i)/D$. If the residual at the true coefficient is bounded in force by $E$, this estimate has error at most $h E/(H D)$. Clip reconstructed costs to their known intervals. If all read errors are at most $\eta$, replace just the queried true values by these clipped estimates. The exact policy takes the same path on this hybrid body. A row and the optimal value each change by at most $\eta$, so excess is at most $\epsilon+2\eta$. For the compiled experiments $\epsilon=0$. Under the fixture's disjoint links and strains bounded by $h$, each elastic command error is at most $\eta$ if unused strains vanish. None of these static statements bounds transient tracking.

For the **separate lattice**, write $w$ for the pair stiffness, $w_{ij}$ for external links and $b_i$ for ground plus external weights. During a free window

$$
 Y_i=b_i X_i+w(X_i-X_m)-\sum_j w_{ij}X_j,\qquad d_i=b_i+w .
$$

The two common windows before the pair change bound $b_i$ using the measured partner mismatch and the external motions. Add the full allowed post-change $w$ interval. For a later split subtract the last common window (superscript 0) to get

$$
 d_i^{new}\Delta X_i=\Delta Y_i+\sum_j w_{ij}\Delta X_j+w_{new}\Delta X_m
 +(w_{old}-w_{new})(X_i^0-X_m^0).
$$

The last term matters with imperfect tracking. [Interval code](policy.py) bounds the external terms by sign, evaluates both endpoints for the pair, requires observed travel at least $0.25H$ and intersects with previous bounds. Synchronous **commands** alone do not imply identical realized motions. [A leakage example](notes/03_backlash.md) explains the distinction.

The 32-step weighted sum [removes inertial and damping terms](../carried/trial.py) by discrete summation by parts. For encoder error at most $2$ µm and reduced effort error at most $0.010$ N the per-window budget in newtons is

$$
 E=0.010+2\cdot10^{-6}\big(\|c\|_1+377+8\cdot442\big)+10^{-7}.
$$

Here $c$ is the discrete reduction stencil, and $377+8\cdot442$ bounds the absolute elastic row sum in N/m for the grid. The fixture uses the same conservative sum bound for its different springs. Window differences pay twice. These budgets assume a free tip, the stated model and bounds, known masses and damping, and a fixed body during each window. See the [prior static score derivation](../choice/THEORY.md) for separated supports. Mechanical performance is checked independently in simulation.
