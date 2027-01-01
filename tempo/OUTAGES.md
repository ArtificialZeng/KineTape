# Detecting loss while moving and measuring

[Protocol](PROTOCOL.md) · [Mechanics](THEORY.md) · [Policy](control.py) · [Outcomes](report.json)

## Standard strokes and model mismatch

Use the reduced system of [section 1](THEORY.md). Port $j$ gets $+1.8$ for $T+x$, $-1.8$ for $T$, then zero for 0.4 s, with $T=0.85$ and $|x|\le0.51$. A permanent failure removes motor torque while retaining the bearing and its damping. The zero-input velocity transition satisfies

$$
\|e^{Kt}\|\le \kappa e^{-\lambda t},\quad
\kappa=\sqrt{m_1/m_0},\quad \lambda=d_0/m_1
$$

by similarity to the symmetric generator $-M^{-1/2}DM^{-1/2}$. The generator in [airframe.py](airframe.py) has $m_0=0.00004$, $m_1=0.00022$ as eigenvalue bounds on $M$, $d_0=0.0108$ as minimum damping, $\|A\|\le0.4$ and a single applied torque of magnitude at most $\tau=2.34$. From rest the velocity norm never exceeds $V=\kappa\tau/(\lambda m_0)<2795$. These conservative numbers do not describe hardware ratings.

For an intact drive started at rest, take the exact first 0.34 s of positive torque, replace the remainder of that phase by the steady velocity $v_*$, then use the exact reverse and coast from $v_*$ out to infinite time. The result factors as $L_0\exp((T+x-0.34)[Cv_*])R_0=B\exp(x[X])$ with fixed $X=R_0^TCv_*$. Thus its magnitude is the nominal steady rate. Its direction can differ from the steady axis. A fixed burst and coast prepended to the action also change the offset.

Rotation distance between paths is at most the time integral of angular-velocity mismatch by bi-invariance. The forward replacement and subsequent exit-state mismatch together cost at most

$$
0.4(1+\kappa)\kappa(\tau/d_0)e^{-0.34\lambda}/\lambda < 7.82\cdot10^{-7}.
$$

Indeed, at 0.34 s the velocity error from steady is at most $\kappa\|v_*\|e^{-0.34\lambda}$, and the error decays until reversal and through the exit. Incoming residual velocity and truncating the physical coast cost at most $2(0.4)\kappa^2 V e^{-0.4\lambda}/\lambda <7.44\cdot10^{-7}$ in total. Compare the actual trajectory to the rest-start trajectory up to the finite endpoint, then extend the latter with the missing tail. We use $\eta=4\cdot10^{-6}$ rad per standard stroke. If already dead, the ideal increment is identity with only a residual tail. The bound assumes continuous dynamics and excludes numerical integration error.

At 0.35 s of final coast, $\|v\|\le\kappa V e^{-0.35\lambda}<0.000227$. For a live port whose net command area is zero the unwrapped angle error is at most $m_1(0.000227)/d_0<4.63\cdot10^{-6}$ rad. When a port was never powered its net area is also zero. Interrupted ports can have arbitrary residual angles. The evaluator checks the full simulated base and rotor velocities too.

## What one observation can exclude

A requested attitude has error at most $\nu=0.0002$ rad. Each measured relative rotation at $x=\pm h$ ($h=0.05$ s) has error at most $a=2\nu+\eta$ from the ideal curve if the port survived. For $F_\pm=B\exp(\pm h[X])$, recover $X$ from $\log(F_-^TF_+)/(2h)$. The relative log stays on the principal branch since $2h\|X\|\le2.71$ and perturbations add at most $2a$. The operator norm of the inverse rotation Jacobian is at most $\pi/2$ on this branch, so the generator error is at most $\pi a/(2h)$. The interval [6.42,27.3] contains all the resulting intact rate estimates. Falling outside it proves loss under the assumptions. Being inside does not establish survival.

Predict each commanded increment by expanding from the nearer of the two measured anchors. Add the terminal and starting sensor errors and sum the per-stroke errors. For a word $w$ a conservative envelope is

$$
2\nu+(2\nu+2\eta)\sum_{x\in w}\left(1+\pi\frac{\left||x|-h\right|}{2h}\right).
$$

Exceeding it proves at least one of the two ports has failed by the observation. Previously failed ports cannot recover. To resolve the pair, repeat one measured anchor on the lower indexed member, choosing the one pointing closer to the goal among those turning by over 0.20 rad. At least one qualifies because the two fitted anchors are separated by at least 0.642 rad. Two independent deductions follow.

* Motion above $2\nu+\eta$ means this member was still active when tested, hence its partner had failed.
* Disagreement with that measured anchor above $4\nu+2\eta$ means the tested member did not survive, even if it moved.

The alternatives cover every result by the triangle inequality. Both can apply if the test itself is interrupted. Carry any uncompensated offset on a retained member into the next balanced plan. No stale pair is trusted again. If measured goal error is at most 0.23°, true error at the observed instant is at most $0.23°+\nu\cdot180/\pi<0.25°$. The held trajectory is checked separately.

## Conditional observation count

In the **exact** stroke model with exact readings, nonparallel surviving generators, separable anchors and an exact planner, any intact balanced plan reaches the goal. A miss forces a pair exclusion and one witness removes at least one failed member. Under at most $n-2$ permanent outages the count is bounded by $2n$ calibration reads, $2(n-2)$ failed turns plus witnesses together, and one arrival check, hence $4n-3$. Balanced plans exist by [section 4](THEORY.md) and can repay the retained test offset. Failures during calibration can waste the two reads but cannot corrupt the estimate of a surviving member.

This is **not** a noisy worst-case arrival guarantee. A noisy miss inside the envelope may cost another plan and the finite solver can fail. The frozen empirical budget is $4n-2$. The clock experiment fixes actual cut times across policies. Late and Cross condition on the policy's own commands, so the challenging rule can be identical while physical intervention times differ.
