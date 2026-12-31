# Work of separating one pair

Start the clock at the end of any fixed synchronized prefix. Measure displacements from that common height. Both pads have remaining stroke $L$ and must finish by $D$ (extend early finishes by holding). Assume absolutely continuous, nondecreasing commands, no speed or acceleration caps, and independent linear drags $\eta_i,\eta_j>0$.

Require $x_i(t)-x_j(t)=d$ at $0<t<D$, with $0\le d\le L$. Write the waypoint as $(z+d,z)$. Monotonicity requires $0\le z\le L-d$. Put $u=Lt/D$ and $K=1/t+1/(D-t)$. For either pad with waypoint $y$, Cauchy–Schwarz gives

$$
\int_0^D \dot x^2\,ds\ge y^2/t+(L-y)^2/(D-t)=L^2/D+K(y-u)^2.
$$

Straight segments attain equality. Minimizing the resulting quadratic gives

$$
z_* = \operatorname{clip}\!\left(u-\frac{\eta_i d}{\eta_i+\eta_j},0,L-d\right),\qquad
\Delta W_{\min}=K[\eta_i(z_*+d-u)^2+\eta_j(z_*-u)^2]
$$

above the synchronized constant-speed minimum. Clipping enforces both stroke limits. For equal drag $\eta$ without clipping, the premium is $\eta Kd^2/2$. A prescribed nonzero gap costs strictly more dissipation. Merely requiring any detectable nonzero gap in a noiseless model has infimum zero.

Summed commanded travel stays $2L$. The coupling stores $wd^2/2$ at the waypoint but returns it by completion. Positive actuator work $\sum_k\int_0^D\max(F_k\dot x_k,0)\,ds$ need not increase by the dissipation premium, or at all. When both baseline efforts are strictly negative throughout an initially assisted interval, a sufficiently small, gentle perturbation keeps them negative. Neither path draws positive work there. Afterward they coincide.
