# Rejecting a port on a prismatic edge

Assume a genuine parent–child prismatic edge driven by port $a$, with exact synchronized readings. For parent pose $(R_s,p_s)$ and child position $c_s$, rigid attachment gives
$$
t_s=R_s^\top(c_s-p_s)=h+gq_{a,s},
$$
where the constant nonzero vector $g$ absorbs axis and gain. Only translation is tested. If the parent orientation is fixed, as in an all-prismatic tree, use world differences $c_s-p_s$ directly, with error bound $E_s=2\rho$.

For a rotating parent, express the displacement in its measured frame. With position errors at most $\rho$, angular error at most $\alpha\in[0,\pi]$, and measured distance $d_s=\|\hat c_s-\hat p_s\|$,
$$
\|\hat t_s-t_s\|\le E_s=2\rho+2d_s\sin(\alpha/2).
$$
Indeed, rotating the measured displacement introduces at most the chord term, and the true rotation preserves the remaining position error norm.

For any three samples $0,1,2$, write $\Delta x_i=x_i-x_0$ and $u_i=\Delta q_{b,i}$ for candidate port $b$. **Reject $b$** if
$$
\|u_1\Delta\hat t_2-u_2\Delta\hat t_1\|>
B=|u_1|E_2+|u_2|E_1+|u_2-u_1|E_0.
$$
The noiseless combination vanishes for the correct port. Collecting the shared baseline error before applying the triangle inequality gives $B$. Thus rejection is guaranteed when
$$
\|g\|\,|u_1\Delta q_{a,2}-u_2\Delta q_{a,1}|>2B.
$$
Proportional nonzero tracks remain indistinguishable with unknown gain. For a constant candidate track, reject directly if any $\|\Delta\hat t_i\|>E_i+E_0$. Passing these tests does not establish adjacency.
