# Four parallel poses: a 3-by-4 periodic coloring

Repeat the left tile horizontally and vertically, then crop to the grid. The right tile names the quotient vertices in the same positions.

```text
0 1 2     a b c
1 2 3     d e f
0 3 1     g h i
2 0 3     j k l
```

I found the tile by row-major backtracking on a torus, rejecting equal neighbors, two-color cycles and components larger than six.

**Certificate.** On the torus (including wrap edges), each row and column is cyclically proper. Each string below is a path; a repeated letter joins paths into one tree. Sizes include isolated vertices.

| Colors | All nontrivial paths or branches | Component sizes |
|---|---|---|
| 01 | `kbadgi` | 6 |
| 02 | `cajg`, `jk` | 5, 1 |
| 03 | `ghkl` | 4, 1, 1 |
| 12 | `cbed` | 4, 1, 1 |
| 13 | `dfih`, `il` | 5, 1 |
| 23 | `hefclj` | 6 |

These are 24 distinct neighboring edges, exhausting the torus. Reduction modulo the tile dimensions maps the four neighbors of each infinite-grid vertex bijectively onto its torus neighbors. From any lift of a tree root, lift the unique paths to every other vertex. Their endpoints are distinct by projection, and every incident edge of the pair is accounted for by local bijectivity. Thus each lifted component is exactly a copy of the tree. Cropping or deleting edges only splits trees.

**Decoder.** Assume fixed linear response, withdrawn stops, known zero baseline and symmetric nearest-neighbor couplings. Pose $t$ commands unit displacement on color $t$ only. Write $Y_{it}$ for the reaction and $c_i$ for color. For each pair, set $b_i=-Y_{i,\text{other color}}$ on its vertices. Without noise this sums incident pair weights, treating missing edges as zero.

Cut candidate edge $uv$ in its cropped pair tree. Let $S$ be the smaller side, with $u\in S$. Then

$$w_{uv}=\sum_{i\in S}(-1)^{d(i,u)}b_i.$$

Internal edges cancel; only the cut edge survives. At most three readings within two steps of $u$ suffice. Also $K_{ii}=Y_{i,c_i}$ and $a_i=\sum_t Y_{it}$. Per-reading absolute error $\le\epsilon$ gives errors $\le3\epsilon,\epsilon,4\epsilon$ respectively for weights, diagonals and anchors, independent of grid size. Arbitrarily small positive weights cannot be distinguished reliably from zero under noise.
