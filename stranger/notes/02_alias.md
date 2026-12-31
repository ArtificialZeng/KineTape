# Parallel prismatic alias

There exist two fixed, nonisomorphic rooted trees and one command curve such that for every $N\ge2$ and every choice of $N$ distinct parameters in $(0,1]$, all observations agree. The guarantee is confined to this adversarial curve.

Use a fixed root and five labeled moving links. All slides translate along the same horizontal unit vector with unit gain. Give each marker the same rest pose in both trees, using fixed joint offsets and separate transverse positions for clearance. Set
$$
q_i(t)=t+c_i t^2,\qquad (c_1,\ldots,c_5)=(1,2,3,6,7).
$$
Rest is $t=0$. For any $0<s<t$, the ratio
$q_i(t)/q_i(s)=(t/s)(1+c_i t)/(1+c_i s)$
increases strictly with $c_i$.

In both trees ports 1, 2, 3 connect the root directly to A, B, C respectively. The remaining edges are

| Tree | Port 4 | Port 5 |
|---|---|---|
| I | C → E | A → D |
| II | B → D | B → E |

Tree I has two root children with one child each. Tree II has one with two children. Summing translations along paths gives identical displacements in both trees,
$$
D:\quad q_1+q_5=q_2+q_4,\qquad
E:\quad q_3+q_4=q_2+q_5.
$$
Orientations stay fixed. Gravity does no work along any slide, regardless of masses. With identical positive, zero-preload spring constants per port, each nominal holding effort is $K_i q_i$ in both trees.

The ambiguity matters off the curve. Moving port 5 alone from rest moves D in I and E in II.
