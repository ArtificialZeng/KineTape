# Local pruning for independent supports

Assume nonempty independent $S$, $h>0$, and nonnegative pressure supported on $S$. Write $r_i=\sum_k w_{ik}$ and
$$
M=\max_{s\in S}(d_s+p_s/h).
$$
In units of $h$, the peak is the larger of $M$ and the largest off-site load $q_j=\sum_{s\in S}w_{js}$.

For each off site $j$, split its neighbors into $T=N(j)\cap S$ and $B=N(j)\setminus S$. For either group $G$, define
$$
F_j(G)=\max_{A\subseteq G}\left[\sum_{k\in A}r_k-
\sum_{v\in N(A)\setminus\{j\}}r_v\right],
$$
where $N(A)$ is the union of neighborhoods. Include the empty set. Every unit leaving $A$ that misses $j$ consumes capacity at another neighbor. Count each such neighbor **once**, even if shared. Thus at least $F_j(G)$ must reach $j$ from $G$, giving
$$
L_j=F_j(T)\le q_j\le U_j=r_j-F_j(B).
$$
Each maximum checks at most 16 subsets. Discard a row if $U_j\le M$. A purely local test is $U_j\le r_s+\underline a_s+p_s/h$ for any adjacent selected anchor $s$, where $\underline a_s\le a_s=d_s-r_s$. If all rows pass, the peak is exactly $hM$. Conversely, discard a support that cannot improve an incumbent $C$ when $h\max(M,\max_j L_j)\ge C$. Inconclusive bounds do not establish ambiguity.

On a $3\times3$ grid give each perimeter edge weight 1 and each center spoke 3. Select the north and east side midpoints, with $h=1$, pressure 1 and ground 2 each. Use ground 1 elsewhere. Then $M=8$. At the center, both crude caps fail. Its row sum is 12 and the selected sums total 10. West and south have total 10 but only three distinct alternative corners of capacity 2 each. They force at least 4 into the center, so $U=8$. Every other off row has sum at most 5. Alternating $\pm1/2$ around the northwest cell preserves all measurements yet changes the center load from 6 to 6.5. The peak stays 8.
