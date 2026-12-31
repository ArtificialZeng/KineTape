# Mechanical work over one transfer

Take upward displacement as positive. Let the actuator force be
\[
f=m\ddot x+b\dot x+Kx+r,
\]
with identical tip masses and local viscous coefficients, and a time-independent, quasistatic conservative spring law. Set \(m=0\) if tip inertia is neglected. Here \(r\) is the force the tips exert on the carrier. Open contacts carry no force; closed contacts have zero normal velocity against the fixed rigid carrier. Thus \(r^T\dot x=0\), even during load redistribution. Assume no impacts or other losses.

With \(U(x)=x^TKx/2\), symmetry gives
\[
f^T\dot x=\frac{d}{dt}\left(\tfrac m2\|\dot x\|^2+U(x)\right)+b\|\dot x\|^2.
\]
Both endpoints are at rest. The stroke runs from \(H\mathbf1_A\) to \(H\mathbf1_B\). Each cut spring has extension magnitude \(H\) at both endpoints; every internal spring is relaxed at both. Hence
\[
W_{\rm net}=\int f^T\dot x\,dt
=b\int\|\dot x\|^2dt+\frac{H^2}{2}
\left(\sum_{i\in B}a_i-\sum_{i\in A}a_i\right).
\]
The payload receives zero mechanical work. The ground-energy term need not vanish. For the same system and groups, matching the velocity multiset at each instant fixes viscous loss, so **signed net work is identical**. This comparison needs no stiffness estimates. Matching only sampled ticks requires matching intersample profiles as well.

For individual drives, put \(p_i=f_i\dot x_i\) and \([z]_+=\max(z,0)\). Then
\[
W_\pm=\int\sum_i[\pm p_i]_+\,dt,\qquad
W_+=W_{\rm net}+W_-.
\]
Thus any difference in positive work equals the difference in absorbed work. Coupling changes which forces coincide with motion; neither monotonicity nor profile matching fixes those signs. Clipping summed power instead allows simultaneous power sharing and gives a different accounting convention. Net work credits all absorption; positive work credits none. Neither determines electrical consumption, holding losses, peak force, or squared-force effort. Heterogeneous damping, moving contacts, or hysteresis require revisiting the balance or the matching argument.
