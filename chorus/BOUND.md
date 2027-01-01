# An integer check for a continuum of motor gains

[Model](THEORY.md) · [Verifier](certify.py) · [Exact inputs](pulses.json) · [Integer output](certificate.json) · [Numerical comparison](stress.json)

Run `python -m chorus.certify` with Python 3.12 from the repository root. Only the standard library is used. The verifier rejects a nonzero sum on any port or a bound above 250,000,000 nanodegrees. Each row of a tape gives a zero-based port and a signed **integer** angle in picoradians. There is no optimizer state in the input.

We use the zero-momentum balanced six-rotor system in [Section 3 of the derivation](THEORY.md#3-an-explicit-torque-driven-model). A missing port has zero torque. Each remaining port has an independent fixed gain $g_j=1+p x_j/100$, with $|x_j|\le1$. Both tapes aim at a 37° right rotation about $(1,2,3)/\sqrt{14}$ and restore the internal angles and rates. Each tape is identical across the specified masks and gains.

| Minimum surviving | Masks | $p$ | Doublets | Seconds | Upper bound on final error |
|---:|---:|---:|---:|---:|---:|
| 2 | 57 | 1 | 852 | 1704 | 0.129628762° |
| 5 | 7 | 2 | 156 | 312 | 0.158576440° |

These bounds apply only to the published tapes and exact mechanics. They exclude switching, disturbances, geometry and inertia errors, friction, timing offsets, torque limits, quantization of delivered torques and integration error. A different terminal target needs a new check. Neither the arbitrary table nor the learned-body experiments inherit this guarantee.

## Uniform remainder

All numbers below are in unscaled units. Represent a rotation by a unit quaternion, with scalar first. Write $v_j$ for the pure unit quaternion along the port axis. A surviving increment at signed angle $\alpha$ is

$$
F(x_j)=F(0)\exp(t v_j x_j),\qquad F(0)=\exp(\alpha v_j/2),\qquad t=\alpha p/200.
$$

A dead increment is skipped. Maintain a total-degree-three polynomial $P=\sum_\beta q_\beta x^\beta$ and a scalar $E$ such that the exact prefix quaternion $Q$ satisfies $\|Q-P\|\le E$ throughout the cube. Initialize $P=1$, $E=0$. Right multiplication by the exact $F$ preserves the previous error norm. For every stored monomial of degree $b$, expand its factor through degree $3-b$. The integral form of Taylor's theorem bounds the omitted contribution by

$$
\|q_\beta\|\frac{|t|^{4-b}}{(4-b)!},
$$

because every derivative of the real-parameter unit quaternion exponential has the corresponding power of $|t|$ as its norm. Add these bounds to $E$, along with the fixed arithmetic allowance below. Accumulate retained products by sorted monomial indices. Thus repeated appearances of one port share the **same** variable. No sampling of the gain box enters the inequality.

At the end choose the sign of the computed goal quaternion closest to the constant term. Add that distance, all nonconstant coefficient norms, $E$ and the goal allowance to bound chord distance by $d$. With $d<1$ the smaller attitude error is at most

$$
4\arcsin(d/2)\le \frac{2d}{1-d^2/4}.
$$

This follows by bounding the arcsine integrand on the integration interval. Convert to degrees using $\pi>3.14159$ and round upward to integer nanodegrees. The other three numeric fields of each case in `certificate.json` are chord contributions in units of $10^{-30}$.

## Arithmetic allowance

The verifier uses unbounded Python integers with denominator $D=10^{30}$. Let $u=1/D$. Division by floor loses less than $u$ per component, including for negative values. Products sum the four signed integer products before division. Consequently a rounded quaternion product differs by at most $2u$ in Euclidean norm from the exact product of its inputs. Integer addition is exact. Norms use one plus the integer square root and scalar remainders use ceiling division throughout.

1. The golden ratio computed by `isqrt` and halving errs by less than $u$. For every direction in the program the input norm is at least one, each component has magnitude at most three and the floored norm is at least one. The norm error including the square root floor is at most $2u$. Division and the component floors therefore cost less than $20u$ per normalized component.
2. The 32-term alternating sums for $\arctan(1/5)$ and $\arctan(1/239)$ each lose at most $32u$ to flooring and less than $u$ to the omitted terms. Machin's formula gives absolute error at most $660u$ for the stored $\pi$ and implies the lower bound above. The goal half angle adds one division floor. Motor half angles and $t$ are exact because $D$ is divisible by $2\cdot10^{12}\cdot100$.
3. At $|z|\le2$, the sine and cosine polynomials through degree 52 have remainder at most $2^{53}/53!<u$ each. Terms are formed from full integer powers before flooring. Even counting 52 floors per component, the axis and angle errors above and the final component product floors, the quaternion norm error is below $10^4u$ for both the goal and $F(0)$.
4. The computed pure generator $t v_j$ errs by less than $10u$ since $|t|\le0.05$. Recurring by multiplication and division by $k=1,2,3$ gives factor coefficient errors below $10^6u$ each. Indeed the exact coefficient norms are at most one, the computed generator norm is below 0.051, and each step propagates an error $e$ by at most $0.051e+14u$.
5. The verifier checks $\sum_\beta\|q_\beta\|\le100$ at each multiplication. There are at most 84 monomials and four retained products per source. The local arithmetic error on the cube is at most $(400\cdot10^6+336\cdot2)u<10^{-16}$. This justifies `GUARD` per surviving doublet and once for the goal. The previously accumulated error is transported by the **exact** unit quaternion, so it requires no amplification factor.

The argument is a human-readable bound with executable integer arithmetic. It has not undergone independent formal proof checking.

## How the inputs were found

[robust.py](robust.py) uses a post-hoc numerical search. In each mask let $b_i$ be the axis transported by the prefix before pulse $i$, or zero for an erased port. The spatial derivative with respect to the gain of port $j$ is $S_j=\sum_{i:j_i=j}\alpha_i b_i$. Its derivative with respect to a pulse is

$$
\partial_{\alpha_k} S_j=\mathbf 1_{j_k=j} b_k+b_k\times\sum_{i>k:j_i=j}\alpha_i b_i .
$$

Stack attitude residuals and weighted first derivatives for all masks. Use a damped step with a local approximation to the log derivative, project to zero signed sum per port, round to picoradians and correct the last angle on each port. We explored multiple starting points and lengths. Seeds 2006 and 24 are selected examples. The search makes no optimality claim. Floating-point libraries can produce different tapes. The integer check applies directly to each supplied candidate, independently of how it was found.
