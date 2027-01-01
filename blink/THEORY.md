# How many times must a controller look?

[Experiment](README.md) · [Implementation](policy.py) · [Finite-time mechanics](MECHANICS.md) · [中文](../docs/blink.zh-CN.md)

## 1. A sharp count in the rotation model

Let the known initial attitude be $R_0\in SO(3)$ and the target $T\ne R_0$. Port $i$ has a known nonzero vector $a_i$. An uninterrupted stroke of signed size $x$ right-multiplies attitude by $\exp(x[a_i]_\times)$. A permanent outage can truncate the current stroke at any fraction, then deletes all later strokes on that port. Outages can also occur on idle ports. Allow at most $f$ distinct lost ports. Their times and identities are hidden. Require exact final attitude and zero total signed input on each surviving channel. Inputs and snapshot schedules may depend on previous readings. The controller gets **no** event signals, intermediate rates, joint coordinates, completion flags or other observations between requested snapshots. A final verifier reading with no further control is irrelevant to the count.

Assume there are at least $f+2$ ports whose axes are pairwise nonparallel. A known-generator controller can always accomplish the task with at most **$f$ exact attitude snapshots**. No deterministic controller using fewer snapshots can guarantee even the orientation requirement. This counts measurements, not scalar bits, switching operations or time. The ideal model allows arbitrary finite action length.

### Necessity

Partition any execution into open-loop intervals delimited by observations. Start an interval off target with at least one erasure left. If the planned no-new-loss endpoint is off target, accept it and spend no erasure. If it hits the target, choose a moving live channel and vary its loss time within one of its nonzero strokes. The rotations before that stroke and the products after it with this channel deleted are fixed. The endpoint varies through a nonconstant arc. Some interior interruption leaves the system off target, at the cost of one erasure.

The argument also allows simultaneous integrable controls $\dot R=R\sum_j [a_j]_\times u_j(t)$ between readings. Write $P(s)$ for the no-new-loss flow to $s$, and $Q_{-j}(s,b)$ for the remaining flow without $j$. Differentiating the switched endpoint almost everywhere gives

$$
\frac{d}{ds} P(s)Q_{-j}(s,b)=P(s)[a_j]_\times u_j(s)Q_{-j}(s,b).
$$

A nonzero contribution on a set of positive measure prevents the endpoint from being constant. One channel must contribute if the no-failure plan reaches a different attitude. Thus the adversary can keep the system off target through $k+1$ intervals if $k<f$. The construction follows the deterministic policy, so it defines an admissible fixed schedule for that policy. No online decision by a physical fault generator is required.

### Sufficiency

Use any $f+2$ eligible ports as leaves of a full binary tree. Process its internal nodes bottom-up. At a node with child sets $L,R$, use the most recent attitude $Y$ and set $U=Y^{-1}T$. For every pair $(i,j)\in L\times R$, concatenate a closed pair sequence implementing $U$ if both survive, identity if either is absent throughout. All commands for this node are issued without seeing any reaction. At a nonroot node, observe the resulting attitude once. Stop on success. With no success continue to the next node. At the root finish without another observation.

**Invariant.** Each completed unsuccessful subtree has at most one surviving port. A leaf satisfies this automatically. At the start of a merge each child has at most one survivor by induction and irreversibility. If the merged group still contains two live ports at the end, each child has exactly one. Both survived the entire node. Every other port in this node was already dead when it started. Exactly one pair sequence produces $U$ and the others cancel. The endpoint is the target. Hence a miss proves the invariant even if the interrupted motion itself was arbitrary. At the root at least two ports must survive, forcing success.

There are $f+1$ internal nodes and just $f$ possible checks. Each unordered pair appears at its lowest common ancestor, hence at most $\binom{f+2}{2}$ pair sequences in total. For six ports the tested order is

```text
0 × 1       2 × 3        4 × 5       01 × 23       0123 × 45
  1           1            1            4              8      pairs
read        read         read         read           finish
```

In particular, the intermediate observations certify how many working channels a failed group can still have. They need not reveal which channels those are. The next action uses the measured residual rotation, including any turn left by a partially executed pulse. Simply treating an unsuccessful block as identity loses this information.

### Pair construction

For arbitrary nonparallel axes the connected subgroups of their rotations generate $SO(3)$. One direct local argument uses the two axes and a conjugate of one by a small rotation about the other. The three resulting directions span three dimensions. The inverse function theorem and subdivision of a rotation give a finite word for any desired rotation. Factor $U=ABA^{-1}B^{-1}$ using the half-turn construction in [Chorus](../chorus/THEORY.md). Use literal reversed negated words for inverses. Signed sums vanish per port. If one port is absent all remaining rotations commute and cancel. If a loss truncates the word, every port surviving the block still has zero signed input.

In [policy.py](policy.py) the normalized dot magnitude is at most 0.9 for a compiled pair. For unit axes $x,y$ with $|x^\top y|\le0.7$, rotate $x$ by $\beta$ about $y$ with $\cos\beta=-(x^\top y)^2/(1-(x^\top y)^2)$ to get a perpendicular Euler axis. Otherwise first replace $y$ by the half-turn of $x$ about $y$. Its dot with $x$ becomes $2(x^\top y)^2-1$ of magnitude at most 0.62. The longer conjugation now costs three pulses instead of one. Each half turn takes five or nine increments and the full pair uses 20 or 36. Each nominal increment is at most $\pi$ radians. The two half turns use opposite choices of first axis.

## 2. Unknown generators cost extra

A new port is first commanded once with size $b=0.4$. Read the attitude $Y'$ and estimate its column by $\log(Y^{-1}Y')^\vee/b$. Require $b\|a_i\|<\pi$ and a known bound away from zero and pair degeneracy for live ports. Schedule a $-b$ closing input at the **end** of the same block. If $C$ is the rotation predicted for these closures, issue the pair words for $(Y')^{-1}TC^{-1}$ using the latest reading. The probe displacement is part of the path. No reset or intermediate calibration episode is used.

Partial probe readings can give arbitrary estimates for subsequently dead ports. The sufficiency proof only needs accurate columns for ports still live. A small or degenerate estimate may suppress a pair containing a dead port. Every compiled pair still has zero signed inputs on both channels. Therefore the same proof works with up to $f+2$ extra column observations for the selected leaves. Six initially unknown generators and four possible failures need at most **ten** snapshots here. There is no claim that ten is optimal. The finite noisy case needs separate margins.

## 3. Precision is a resource

A snapshot in the exact theorem can contain unbounded information. Consider a deterministic finite-stroke controller that instead receives a total of at most $B$ binary decisions (including any timing information). Let a no-loss run from initial distance $\theta$ reach tolerance $\epsilon<\theta$. It must have a stroke with absolute rotation length at least $(\theta-\epsilon)/m$ among its $m$ strokes. Choose a subarc of length $L=\min(\pi,(\theta-\epsilon)/m)$ within such a stroke. Vary the time of the first loss of that active port on this subarc. Until the stroke ends all previous messages remain fixed. Split a stroke at every observation if necessary.

For any one complete transcript, all later commands are fixed. With that port gone, the suffix rotation is identical for all losses giving the transcript. Left and right multiplication preserve geodesic distance, hence any two interruption phases assigned this transcript can be separated by at most $2\epsilon$ if both succeed. Covering the arc thus requires $2^B\ge L/(2\epsilon)$. In particular finite messages cannot deliver exact pointing under arbitrary continuous interruption of a nontrivial turn. This bound concerns the isolated-stroke model, without automatic external observation or an uninterrupted low-level correction loop.

## 4. Small corrections have a different scale

For a pair of unit axes $A,B$, a path with zero total signed angle on each axis has no linear term in the rotation logarithm. Its quadratic term lies along $N=A\times B$. The component in the $A,B$ plane starts at cubic order. In fact, if total absolute angle is $s$, the degree-$k$ terms of the matrix product have norm at most $s^k/k!$ by the multinomial theorem. For $s$ small, the convergent logarithm after linear cancellation differs from the quadratic term by $O(s^3)$ uniformly in stroke count. A small in-plane turn of size $\delta$ therefore needs $s=\Omega(\delta^{1/3})$.

An eight-stroke retracing word gives the matching local upper order. Alternate $A,B$ four times. Start from $h(0,1,1,-1,0,1,-1,-1)$, which produces identity. Add $h(t_1,t_2,-t_1+t_3,-t_2,-t_3,0,0,0)$. Both signed sums stay zero. Write $E=A\times N$, $F=B\times N$. At $t=0$ the spatial derivatives are $h$ times the following transported axis differences, through second order in $h$:

$$
hN+\tfrac12 h^2F,\qquad -hN-h^2(E/2+F),\qquad -hN-h^2(E+F/2).
$$

In the $N,E,F$ basis scale the log coordinates by $h^{-2},h^{-3},h^{-3}$ respectively. Closure and the bracket direction remove the apparent singularities at zero. The three limiting columns are $(1,0,1/2),(-1,-1/2,-1),(-1,-1,-1/2)$, with nonzero determinant. The inverse function theorem with parameter $h$ gives a uniform neighborhood in scaled coordinates. Thus a ball of radius $c h^3$ is attainable with $O(h)$ total angle for that fixed pair. This is a worst-direction local scaling law, not a minimum number of strokes.

[trim.py](trim.py) uses this retracing pattern to initialize a numerical solve with **all** eight coordinates projected onto the zero-sum constraints. It tries both signs and multiple scales, then falls back to the large gate if necessary. The local existence result does not prove convergence of this search or the success rate under mismatched damping.

## 5. Context and boundaries

[Adaptive reaction-wheel control](https://www.sciencedirect.com/science/article/abs/pii/S009457651830780X) already studies operation without explicit fault isolation. [Under-actuated spacecraft work](https://www.sciencedirect.com/science/article/pii/S1000936123000481) includes experimental validation. [Self-triggered sampling](https://pure.rug.nl/ws/portalfiles/portal/204131679/Input_to_State_Stabilizing_Control_Under_Denial_of_Service.pdf#page=8) distinguishes scheduled readings from continuous monitoring. [Active mode observability](https://www.sciencedirect.com/science/article/pii/S0005109807001367) studies a different requirement, detecting modes. The pair and commutator constructions build on [the earlier analysis and references](../chorus/THEORY.md#5-position-relative-to-earlier-work). The contribution proposed here is the sharp observation count under irreversible input loss and the constructive group-merging policy, with the continuous mechanical realization and margin analysis below. No priority or independent validation is asserted.
