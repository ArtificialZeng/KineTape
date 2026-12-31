# A dormant link hides the sign of the required load

This is a model-class extension: the stated linear law plus known floors alone contains no hidden unilateral link. Two adjacent ports are minimal for an inter-pad link. Embed them in a 2×2 grid with all ordinary edges absent, unit ground springs ($K=I$), and the other ports uncoupled.

Let $b=e_1-e_2$, $d=b^Tx$, and $[z]_+=\max(z,0)$. The two models differ only in the polarity $s\in\{+1,-1\}$ of a unit-gap, stiffness-two spring. Stored energy and measured reaction are

$$
E_s(x)=\tfrac12\|x\|^2+[sd-1]_+^2,\qquad
r_s(x)=x+2s[sd-1]_+b.
$$

Both are passive, with unique equilibria under prescribed loads and floors. Every calibration pose with $|d|\le1$ returns exactly $x$ before noise. Under identical additive noise laws, coupling the noise and policy randomness gives identical transcripts inductively, even for adaptive probes confined to this strip.

## Sharp one-shot intervention bound

Install a known floor $x_1\ge2$. Before observing the intervention, choose a signed load $u\in[-1/2,1/2]$ on port 2 to hold $x_2=1/2$. Minimize $E_s-u x_2$ subject to the floor. At $x_1=2$, port-2 balance gives

$$
x_2^- =u,\qquad x_2^+ -2(1-x_2^+)=u,\quad x_2^+=(u+2)/3.
$$

Both values are below one, confirming the branches. Port-1 reaction is at least two, confirming floor contact. Exact control requires **opposite loads**: $u_-=1/2$ and $u_+=-1/2$.

The absolute errors are $e_-=1/2-u$ and $e_+=(u+1/2)/3$. Since $e_-+3e_+=1$, the worst-model expected error is at least **1/4** for any common action distribution. The constant $u=1/4$ attains equality. This bound excludes feedback after contact.

## Safe separation before installing the floor

Assume diagnostic stroke and absolute reaction limits of two per port. Command $(1+\delta,0)$ with $0<\delta\le1/3$. Reactions are $(1+\delta,0)$ versus $(1+3\delta,-2\delta)$, both safe. With per-port noise bounded by $\epsilon<\delta$, threshold port 2 at $-\delta$; lower means positive polarity. Safety uses the stipulated stiffness and gap, not an unrestricted hidden-link prior.
