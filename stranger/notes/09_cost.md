# Two signed probes for $d$ ports

For $d\ge2$, let $x_i\in\mathbb R^2$ collect port $i$'s scalar displacements in two simultaneous probes, with $\sum_i\|x_i\|_2^2\le E$. Assume $E>0$, freely selectable signs, and separate response pairs $y_j=g_jx_{\sigma(j)}+e_j$. The assignment $\sigma$ is unknown. Each arbitrary signed gain $g_j\ne0$ stays fixed across probes.

Only the line through each nonzero $x_i$ identifies its port in noiseless data. Angles modulo $\pi$ form a circle of length $\pi$, so the smallest of $d$ cyclic gaps is at most $\pi/d$. Attain this bound with

$$
\theta_i=(i+1/4)\pi/d,\qquad
x_i=\sqrt{E/d}\,(\cos\theta_i,\sin\theta_i),\quad 0\le i<d.
$$

The offset keeps both coordinates nonzero. Nearest-line decoding tolerates angular error strictly below $\pi/(2d)$. By tangency to the angular bisector, recovery is guaranteed when

$$
\frac{\|e_j\|_2}{|g_j|}<\rho_*=
\sqrt{E/d}\sin\!\frac{\pi}{2d}
\sim\frac{\pi\sqrt E}{2d^{3/2}}
$$

for every channel. Equality permits a tie.

This margin is also minimax for error measured per unit gain. For any guaranteed radius $\rho$, put $t_i=\|x_i\|_2^2$. Necessarily $t_i\ge\rho^2$. A perturbation disk of radius $\rho$ subtends half-angle $\arcsin(\rho/\sqrt{t_i})$. Overlapping interiors allow two identical observations by rescaling gains, making a swap undetectable. Thus the half-angles sum to at most $\pi/2$. Since $t\mapsto\arcsin(\rho/\sqrt t)$ is decreasing and convex, Jensen's inequality gives

$$
d\arcsin(\rho\sqrt{d/E})\le\pi/2,
$$

hence $\rho\le\rho_*$. Without a positive lower bound on gain magnitudes, no positive uniform absolute noise tolerance exists.
