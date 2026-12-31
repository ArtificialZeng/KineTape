# How far must a direction turn before a planar correction is determined?

[Experiment](README.md) · [Exact arithmetic](certificate.py) · [中文](../docs/compass.zh-CN.md)

Consider one planar center $x$ that stays fixed in a moving tray frame. An ideal lever measures the signed projection of $x$ on a known unit direction. A weight-normalized gravity moment is one example. Each reading has unknown absolute error at most $\epsilon>0$. Up to $f$ individual readings can be arbitrarily wrong. The goal is to choose a single translation with the smallest Euclidean miss. No prior bound on $x$. Reversing the sign identifies opposite directions, so headings live on a circle of length $\pi$.

The robot can choose any directions in a **fixed accessible arc** of width $\theta\in(0,\pi]$. Measure angular travel by a single sweep from end to end, with arbitrary repeats at stops. If all readings are noiseless except for faults, two independent directions with enough repetition already suffice. Here ordinary errors are bounded and need not average away.

## A sharp sweep law

Let $R(\theta)$ be the infimum of worst-case error over finite designs and estimators, for any fixed finite $f$. Put $a=\csc(\theta/2)$. Then

$$
\frac{R(\theta)}{\epsilon}=
\begin{cases}
a & 0<\theta\le\pi/2,\\
(1-a^2/4)^{-1/2} & \pi/2\le\theta\le\pi .
\end{cases}
$$

The same infimum holds with adaptive queries **inside the given arc**. For a requested normalized tolerance $t=\tau/\epsilon$ the minimum sweep width in this infimum sense is

$$
\theta_{\min}=
\begin{cases}
2\arcsin(1/t) & t\ge\sqrt{2},\\
2\arcsin\big(1/(2\sqrt{1-t^{-2}})\big) & 2/\sqrt{3}\le t\le\sqrt{2}.
\end{cases}
$$

Below $2/\sqrt{3}$ there is no solution. At full coverage that endpoint is a limit for fixed finite schedules. At $120^\circ$ the optimum is achieved exactly. **Five headings and $5(2f+1)$ scalar readings are necessary and sufficient for precommitted designs at this angle.** The reading lower bound is for fixed schedules. A persistent bad motor can spoil many successive readings and counts differently.

## Why two candidate loads can give the wrong stopping decision

Scale $\epsilon$ to one. A set of centers can produce identical fault-free observations iff its projected range along each measured direction is at most two. Necessity is immediate. For sufficiency, answer each query with the midpoint of its range. This also works for any sequence of adaptive queries in the arc. Thus any such set forces at least its smallest enclosing radius as error, even when the controller is allowed to make no identification commitment about which load it carries.

Conversely, for actual readings, the intersection of the strips contains the truth and has those range bounds. Use its smallest enclosing disk center. A minimum disk in the plane is supported by a diameter or an acute triangle. Indeed the center belongs to the convex hull of the boundary contacts, since otherwise moving toward them reduces the radius. Carathéodory reduces the required contacts to three. For a fixed sampled design with faults, take $2f+1$ copies per heading and their medians to recover the same absolute error bound. Repetition does not remove bounded systematic errors.

Let $\beta=(\pi-\theta)/2$ and choose axes so the **missing** orientations lie between $-\beta$ and $\beta$. Then $a=\sec\beta$. Two points at $(\pm a,0)$ are indistinguishable on the entire accessible arc. If $\theta\le90^\circ$, endpoint readings confine the center to a translated diamond with half-diagonals $\sec\beta,\csc\beta$. Its larger radius is $a$, proving the short-sweep formula.

For $0\le\beta\le\pi/4$, the points

$$
(-a,0),\quad (a,0),\quad (0,\sqrt{4-a^2})
$$

still fit every reading simultaneously. The base has length $2a$ along the blind axis. The two other sides have length two. The triangle is acute or right and its circumradius is $R_*=(1-a^2/4)^{-1/2}$. For $\beta<\pi/4$ this exceeds $a$. **Even the most widely separated indistinguishable pair underestimates the necessary error.** At a full sweep one recovers the planar [Jung bound](https://mathworld.wolfram.com/JungsTheorem.html) by an equilateral triangle.

### Upper bound for the longer sweep

Assume all accessible headings are used for now. Every side has length at most $2a$. A side longer than two must point inside the missing sector. If its absolute orientation from the blind axis is $s\le\beta$, its length is at most $2/\cos(\beta-s)$ by the nearer endpoint reading.

Suppose a support triangle is acute and has circumradius $r>R_*\ge a$. It cannot have two sides longer than two. To see this, write $A,B$ for the angles opposite such sides and $s_A,s_B$ for the corresponding absolute orientations. The sine law gives

$$
\sin A\le \frac{1}{r\cos(\beta-s_A)}
<\frac{\cos\beta}{\cos(\beta-s_A)}\le \cos s_A.
$$

Thus $\pi/2-A>s_A$ and likewise for $B$. The angle between the sides is acute and at most $s_A+s_B$ since $2\beta\le\pi/2$. Yet it equals $(\pi/2-A)+(\pi/2-B)>s_A+s_B$. This is impossible.

With at most one long side, the three side bounds are $2a,2,2$. On acute triangles the circumradius increases strictly with each side when the others are fixed. For example, $r=d/(2\sin D)$ gives $\partial\log r/\partial d=\cot B\cot C/d>0$ for opposite angles $D,B,C$. One may interpolate **squared** lengths to their bounds because acute conditions in those variables are linear. This gives $r\le R_*$. A diameter already gives $r\le a$.

Finite angular nets approach the continuum bound. For nested finer nets including two independent headings, translate one support point to zero. The possible support triples stay in a fixed compact set. A convergent subsequence of extremal triples respects every limiting direction. Its radius is at most the continuum bound. At $\theta=\pi$, any finite precommitted design misses some orientation of all three sides of a rotated equilateral triangle, so it permits a slight enlargement. This explains the infimum qualification.

## Exact design at 120 degrees

Now $\beta=30^\circ$, $a=2/\sqrt3$, $h=\sqrt{8/3}$, $R_*=\sqrt{3/2}$. Use the five headings

$$
30^\circ,\quad \gamma=\arccos(1/\sqrt3),\quad 90^\circ,\quad
180^\circ-\gamma,\quad 150^\circ .
$$

Repeat each $2f+1$ times. This is a monotonic sweep. The two interior oblique readings measure along the legs of the extremal triangle.

### Sufficiency via an exact finite calculation

Use coordinates $(u,v)$ for physical $(au,hv)$. A difference of two surviving centers must belong to a polygon $P$ described by width-two constraints on the following forms. The endpoint forms are $u\pm\sqrt{2/3}\,v$, the oblique forms $(2u\pm4v)/3$, and the vertical form $hv$. Replace $\sqrt{2/3}$ by $4/5$ and $h$ by $8/5$. This only enlarges $P$, since the two endpoint tests together bound $|u|+\sqrt{2/3}|v|$.

Translate a triple to $0,p,q$. The constraints are $p,q,q-p\in P$. Its enclosing radius is a convex function of $(p,q)$, by interpolating two enclosing disks and using the triangle inequality. A maximum occurs at a vertex of this four-dimensional polytope. There must be four independent active rows. At least two are on the same difference, hence that difference is a vertex of $P$. Relabel the points to call this difference $p$. Then $q$ must be a corner of $P\cap(p+P)$.

The [standard-library checker](certificate.py) enumerates these corners by exact rational line intersections. For an acute triangle with squared sides $A,B,C$ the squared radius is $ABC/[4AB-(A+B-C)^2]$. Otherwise it is a quarter of the largest squared side. Across 80 corner pairs in the enlarged polygon family the maximum squared radius is exactly $3/2$, attained at $(p,q)=((2,0),(1,1))$. These points are feasible in the original geometry. Execute `python -m compass.certificate`.

### Why fewer readings cannot do it

For the extremal triple $0,p=(2,0),q=(1,1)$ in scaled coordinates, the only tight tests in the full arc are the two endpoint projections of $p$ and one oblique projection on each of $q,p-q$. Their four linear forms on the four coordinates are independent. The first two determine $p$ and the remaining two determine $q$.

Move just one of these four forms outward by a sufficiently small positive number, leaving the other three fixed. The radius increases. For the endpoint pair the base length has a strictly positive first derivative with respect to either form because its horizontal coordinate is their average. For each leg the active projection is along the leg, so its first derivative equals the derivative of length. The triangle is acute and the radius derivative in each length is positive. All other tests in a finite schedule that had strict slack keep it. Therefore every one of these four exact headings is necessary.

If the moved heading appears at most $2f$ times, its only violating pair can split the readings between its two possible worlds, at most $f$ bad readings in each. At each copy give a value compatible with the other two worlds. Their intervals intersect because the third world had slack against both. The larger triangle is still indistinguishable. This proves a requirement of $2f+1$ copies at **each** of the four headings.

Finally the different triple $0,p=(0,3/2),q=(4/3,3/4)$ fits all four mandatory headings with squared radius $43681/27648>3/2$. Its two shorter sides have length less than two. Only its vertical pair could conflict at extra headings. If there are at most $2f$ other readings in total, split them between those two worlds again. This proves the fifth block is necessary and matches the construction. At $f=1$ it takes 15 individual measurements. The argument does not require the fifth block to use a unique orientation.

## Relation to the arm experiment

With one trusted support square and $n$ imperfect torque observations, the empirical model is $|A_i x-b_i|\le e_i$ outside one unknown faulty row. Its surviving set is a union of bounded planar polygons. Every extreme vertex of each piece is an intersection of two strip or square boundaries. Enumerate all crossings and retain only supported points satisfying the required count. A disk covers these crossings iff it covers the whole union by convexity on each piece. This is the decision used in [disk.py](disk.py), with floating-point tolerances. An empty intersection signals model conflict, not exact localization.

The static unit-direction problem and the moving manipulator share this decision geometry. The latter uses unequal observed mechanical sensitivities, estimates its own mass and body, and can suffer slip, model error or multiple bad rows. It does **not** execute the prescribed five-angle sweep. Its radii are conditional on an empirical strip model. They cannot guarantee containment, future static friction, tracking accuracy or successful delivery.

There is substantial precedent for [joint-torque payload estimation](https://www.diag.uniroma1.it/~labrob/pub/papers/IROS17_PayloadEstimation_2199.pdf), [outlier-tolerant set estimation](https://webperso.ensta.fr/jaulin/intervalcourse.pdf) and [Chebyshev centers with unreliable sensors](https://yilinmo.github.io/public/papers/ccc-15.pdf). The specific results proposed for scrutiny here are the accessible-arc formula, the sharp finite count at 120 degrees and the test on first-encounter carry decisions. No priority or independent review is asserted.
