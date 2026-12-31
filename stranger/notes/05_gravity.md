# What a gravity-blind joint can hide

Fix any uniform gravity vector $-g u$, with $g>0$ and $u$ unit. Assume known kinematics in measured coordinates, linear springs with known zeros, and no other loads. Write $h_i=u\cdot p_i$ for COM height. Differentiating potential energy gives holding effort

$$
\tau_j=K_j q_j+g\sum_{i\in S_j}m_i\,\partial_j h_i ,
$$

where $S_j$ is the moving subtree. Joint $j$ carries no mass information exactly when every $\partial_j h_i$ vanishes at every sampled pose. A hinge parallel to $u$ or a slide perpendicular to $u$ guarantees this at that pose. Upstream rotation can tilt a hinge.

Only joints on link $i$'s root path can sense $m_i$. On a connected open configuration domain, changing that mass alone preserves every effort exactly when $h_i$ is constant. Unknown co-varying parameters can create further ambiguities.

## Two links

Take $z$ upward and use calibrated angles. Base pitch $\theta$ raises $x$ toward $z$. In the first link's frame about the pivot, the COMs are $(a,0,0)$ and $(a,0,b)$, with $a,b>0$. The second hinge rotates by $\phi$ about a line through the second COM parallel to the first link's $z$-axis. Thus

$$
\tau_\phi=K_\phi\phi,\qquad
\tau_\theta=K_\theta\theta+ga(m_1+m_2)\cos\theta-gb m_2\sin\theta .
$$

Zero pitch reveals total mass. Set $R(\theta)=\tau_\theta(\theta)-\tau_\theta(0)\cos\theta$. Two further stable pitches $\alpha,2\alpha$ give

$$
R(2\alpha)-2R(\alpha)=gbm_2(2\sin\alpha-\sin2\alpha),
$$

recovering $m_2$ for $0<\alpha<\pi/2$ despite the unknown spring. The child stays blind even when tilted because its COM lies on its axis.

Replace pitch with vertical yaw. Both heights stay fixed, so neither mass affects nominal holding at any reachable target.
