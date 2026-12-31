# Permanently covered ports

Let $H$ be clamped at $h\mathbf 1$ and unread throughout calibration, and $U=V\setminus H$. Assume $H$ alone spans the projected COM, so all of $U$ can be varied independently in an open box below $h$ and read simultaneously. Assume exact readings. If support constraints forbid such excitation, the indistinguishability below still holds, but additional ambiguities may arise.

## Observable quotient

For every pose the available rows are restrictions of

$$
y_U=B x_U-hs,\qquad B=K_{UU},\qquad s_u=\sum_{p\in H\cap N(u)}w_{up}.
$$

Two models agree on every admissible probe iff their $(B,s)$ agree: equality on the box identifies the affine slope and intercept, and $h>0$. Conversely identical maps yield identical transcripts even under adaptive probing, by induction with shared random coins.

Thus all internal $U$ weights and $a_U=B\mathbf 1-s$ are known. Each boundary row admits every nonnegative split of its known total among candidate hidden neighbors. A single neighbor or zero total leaves no ambiguity. Hidden groundings and internal $H$ weights are unrestricted within the model.

## Static decisions

For a prescribed future pose $z$, a visible row $u$ is predictable exactly when $s_u=0$ or all its candidate hidden neighbors have equal heights: otherwise shifting weight between unequal heights changes the force. With the same clamp, this covers every visible force and any feasible inverse command obtained by solving $Bx_U=y_U+hs$ ($B$ is positive definite). Geometry alone determines COM coverage. Individual covered-port elastic forces at height $h$ remain unknown because their groundings vary. More generally, a guaranteed action must belong to the intersection of acceptable actions over the quotient class.

## Minimax obstruction

On a $3\times3$ grid let $H$ be the four corners, with centered COM. Give all groundings and edges unit weight. In model A increase the left edge incident to the top midpoint by $\Delta>0$; in B increase the right one instead. The quotient is identical.

Keep the corners clamped and set $U$ to $h-\delta$, $0<\delta<h$. The top-left elastic force is $h+(2+\Delta)\delta$ versus $h+2\delta$. Any prediction has the same law in both models, so the triangle inequality gives worst-case expected absolute error at least $\Delta\delta/2$. Deciding whether that force exceeds their midpoint has minimax error probability $1/2$ (fair guessing attains it).

A strictly internal hidden edge never matters under equal clamping. If a separate deployment target permits unequal heights, add the top midpoint to $H$ and compare unit weights with only its left edge increased by $\Delta$. Lowering that midpoint by $\delta$ changes the top-left force between models by $\Delta\delta$, giving the same bound without any new observations.
