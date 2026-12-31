# Peak command during a fixed-support lift

Take upward as positive. Throughout the lift, the same tips $S$ follow the plate exactly at $z(t)$, with $0\le z\le h$. All others are actively held at zero. Assume diagonal tip masses $m_i$ and viscous damping $b_i$, compensated tip weight, and no other forces. The plate pushes **down** on each supporting tip with magnitude $p_i(t)$. For a freely lifted plate of mass $M$, known pressure fractions give $p_i=\alpha_i M(g+\ddot z)$, with nonnegative fractions summing to one and nonnegative total reaction.

From $m_i\ddot x_i=u_i-b_i\dot x_i-(Kx)_i-p_i$, the required commands are

$$
u_i=m_i\ddot z+b_i\dot z+k_i z+p_i\quad(i\in S),\qquad
u_j=-z c_j,\quad c_j=\sum_{i\in S}w_{ji}\quad(j\notin S).
$$

Here the known lift stiffness is $k_i=(K\mathbf1_S)_i$, equal to $d_i$ for nonadjacent supports. Springs pull stationary tips upward, hence their negative commands. Braking can also reverse a supporting command.

Compute $P=\max_{i\in S,t}|u_i(t)|$ from synchronized histories, not separately maximized terms. The full peak is exactly $P$ if every admissible weighting satisfies $h c_j\le P$ for every stationary tip. Known full row sums give one sufficient upper bound on $c_j$.

In particular, with spacing at least three, each nonzero $c_j=w_{ji}<k_i$. If the lift reaches $h$ with zero velocity and acceleration, then $P\ge h k_i+p_i(T)\ge h k_i$ for every support. Thus no invisible edge can determine the peak, even if the largest command occurs earlier.

**Failure mode.** A stationary tip shared by two supports can require more holding force than either support’s peak. If an invisible cycle changes that dominant partial row sum while preserving the lift stiffnesses, the full peak changes too. Recruitment and release are excluded.
