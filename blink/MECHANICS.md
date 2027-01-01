# From interrupted torque to repeatable rotations

[Observation theorem](THEORY.md) · [MuJoCo evaluator](plant.py) · [Protocol](PROTOCOL.md)

## Why a mechanical change matters

In the frictionless [Chorus system](../chorus/THEORY.md#3-an-explicit-torque-driven-model), the generalized rotor momentum $p=M\dot q$ obeys $\dot p=\tau$ with constant positive definite $M$. Cut any motor $j$ during a nonzero impulse at a time when $p_j\ne0$. That component can never change again, even under instantaneous feedback using all other motors. Rest is impossible. An unknown loss during a torque pulse is qualitatively different from dropping a complete accelerating and braking pair.

Here every bearing exerts passive viscous drag even after its motor loses all torque. Failed rotors need to stop but may finish at another angle. This change is essential to the result. No latch, brake command or observation is triggered by a loss.

## Reduced equations

Let $I=0.0002$ kg m² be each spherical rotor inertia, $rI$ the base inertia with $2\le r\le5$, $H=6+r$ and $W$ the matrix of six unit axes fixed in the base. Centers coincide. Let $v=\dot q$ denote relative rotor rates, $\omega$ base spin in body coordinates, $D$ the bearing damping matrix, $\tau$ the applied motor torques. Elimination of zero angular momentum gives

$$
\omega=-Wv/H,\qquad M\dot v+Dv=\tau,\qquad M=I(\mathrm{Id}-W^\top W/H).
$$

The notation $I$ here denotes the scalar inertia. The reduced equations follow by eliminating base spin in the kinetic energy $2K=I(H\|\omega\|^2+2\omega^\top Wv+\|v\|^2)$. Neither absolute attitude nor accumulated rotor angles affect this linear system. The attitude still obeys a nonlinear rotation equation.

For the primary family, $WW^\top=2\mathrm{Id}$ and $D=d\,\mathrm{Id}$. Thus

$$
I(1-2/H)\dot\omega+d\omega=-W\tau/H .
$$

One isolated rectangular torque on port $j$, including one truncated at any instant, produces spin about a fixed axis when launched from rest. Integrate until the tail dies out. A full 0.2 second stroke of command amplitude $x$ and torque multiplier $g_j$ produces rotation vector $a_j x$ with $a_j=-0.2g_j w_j/(dH)$. A partial stroke scales that vector by the delivered fraction. A dead port has zero delivered fraction. A single reading identifies a live column, including its sign, without identifying $d,r,g_j$ separately. In particular a common scaling of $d$ and gains leaves these settled rotation columns unchanged.

## Finite slots, continuous-time bound

The following is an analytic estimate in exact arithmetic for the primary family. It excludes integrator error, numerical decomposition error and quantization of issued commands. It allows **arbitrary** times of up to four permanent motor outages and worst-case attitude reading errors ≤$10^{-6}$ rad. Use the column bounds and pulse limit in the protocol.

1. The eigenvalues of $M$ lie in $[0.75I,I]$. One active channel at a time, command magnitude below 5 and gain at most 1.3 imply $\|\tau\|\le6.5$. The norm of the convolution kernel is at most $e^{-dt/I}/(0.75I)$, hence $\|v\|<723$ rad/s starting from rest. After the 0.4 s quiet part of any slot, $\|v\|\le723e^{-24}<2.74\cdot10^{-8}$. Throughout the last 50 ms the bound is $723e^{-21}<5.5\cdot10^{-7}$. Base spin is at most $\sqrt2/8$ times this.
2. Compare a slot to the isolated, fully settled ideal rotation. The incoming speed contributes at most its base spin bound times $I/d$. The omitted tail costs at most the same amount. By bi-invariance, angular distance is bounded by the integral of spin difference. Each slot thus costs less than $2\cdot10^{-10}$ rad. Over the final 50 ms the additional difference from the endpoint is below $5\cdot10^{-9}$ rad.
3. Each **still live** port has column magnitude between 0.795 and 2.709. Its calibration change at amplitude 0.4 is below 1.084 rad. Two attitude observations and one slot cost at most $2.0002\cdot10^{-6}$ rad. The rotation log is locally Lipschitz with constant at most $\pi/2$ along this short connecting arc, since the largest inverse-Jacobian singular value at angle $z$ is $z/(2\sin(z/2))$. Thus each estimated live column differs by less than $7.86\cdot10^{-6}$. At this margin the 0.65 magnitude threshold and 0.9 dot threshold retain every live pair from the primary family. Each issued gate increment has magnitude ≤$\pi/0.65<5$ even if a previously interrupted column is inaccurate.
4. In a node ending with two survivors, exactly one pair has both ports live under the invariant of [the observation theorem](THEORY.md). All remaining pair words have at most one active axis throughout that block and cancel in the ideal model, independently of its estimated gain. In the one contributing word, the sum of absolute command amplitudes is at most $36\pi/0.65$. Two closing commands add at most 0.8. Matrix exponential on rotations is nonexpanding from the rotation-vector norm to angular distance. The endpoint error in radians is bounded by

$$
10^{-6}+(36\pi/0.65+0.8)\,7.86\cdot10^{-6}+552\,(2\cdot10^{-10})<0.00138.
$$

Here 552 bounds the entire run by $36\binom62+12$ slots. A measured error below 0.080° necessarily passes the 0.15° stopping test in this case. Hence any larger measured miss retains the induction invariant. The unobserved root also ends within the bound. An early stop for any other reason still gives final hold error below 0.151° by sensor and hold margins.
5. Integrate the rate equation. For each port live through termination the signed input is zero even if another motor failed mid-block. During the final quiet hold $d\,q_j=-(Mv)_j$ relative to its initial coordinate. The bound on $v$ gives less than $10^{-8}$ rad return error. All rates satisfy the 0.001 threshold. A failed channel can retain an offset from its partial impulse.

The argument uses the worst-case constants of the stated model. A uniform margin is different from checking randomly drawn switch times. The count of **four** necessary snapshots applies to the exact ideal task with known generators. A nonzero tolerance, unknown axes and finite dwell times change that task.

## Why the extra study fails and what still holds

If the axis matrix is irregular or damping varies by port, the spin response to one motor can turn in three dimensions while it decays. A rotation estimated at one amplitude no longer scales linearly to another, and opposite torques need not yield inverse rotations. Nevertheless, the rate dynamics are independent of all rotor angles, and **repeating exactly the same calibration stroke** from rest has the same rotation. This motivates the later selection experiment.

Suppose the settled rotation for each surviving calibration command is repeatable, each slot deviates by at most $\eta$ rad, and sensor error is bounded by $\nu$. An observed single-stroke rotation differs from its settled value by at most $2\nu+\eta$. For a packet of three such commands, the difference between its measured relative rotation and the product predicted on the true fixed survivor set is at most

$$
2\nu +3\eta+3(2\nu+\eta)=8\nu+6\eta .
$$

Dead ports are omitted. In this argument no port changes status during or after the packet. With $\nu=0.0002$, a 0.10° radius covers $\eta$ up to $2.4\cdot10^{-5}$ rad. For the irregular family $M$ still has eigenvalues between $0.25I$ and $I$ and $D\ge0.0108\,\mathrm{Id}$. The exact velocity flow contracts in $M$ norm at rate at least $0.0108/I$. Its Euclidean norm contracts up to a factor two. The forcing bound gives $\|v\|\le 8(6.5)/0.0108<4815$ before settling and $\|v\|<2\cdot4815 e^{-21.6}<4.1\cdot10^{-6}$ after settling. With $\|W\|\le\sqrt6$, integrating the two tails as in step 2 costs at most $2(\sqrt6/8)\,2(4.1\cdot10^{-6})I/0.0108<10^{-7}$ rad. This bounds the discrepancy for a fixed repeated command in the continuous model, independently of the turning of its spin axis.

Under these bounds the true mask cannot be removed by the packet test. If every retained mask includes a given pair then both are live. This guarantee covers selecting live ports only. It does not guarantee convergence of the later nonlinear correction, correctness under new losses, a unique mask, or tolerance under an arbitrary sensor model.
