# What survives several support exchanges?

Assume all prescribed transfers share one stiffness matrix, fixed pad labels and known nonzero height. Each motion is rich enough for the stated single-transfer identifications. Give pad \(i\) the bit string \(s_i\) recording its holding group in each transfer (A = 0, B = 1).

An edge is internal, hence identified, if its endpoints agree in **any** coordinate. The only remaining candidates form
\[
F=\{ij\in E:s_j=\overline{s_i}\},
\]
where the bar flips every bit. Thus distinct signatures alone do not imply visibility. Each unordered complementary pair gives a separate bipartite graph on its two signature classes, retaining only grid neighbors.

Subtract identified edges from each transfer's cross-edge sums. At each pad every transfer now gives the **same** sum over incident edges of \(F\). Hence two feasible models are indistinguishable exactly when their weight difference \(d\) vanishes off \(F\) and satisfies
\[
\sum_{j:ij\in F}d_{ij}=0\quad\text{at every pad }i,
\]
with unchanged grounds: the diagonals are fixed and total incident weights agree. Conversely these conditions preserve every transfer's identified quantities.

Negating the incidence rows of one class per complementary pair yields oriented incidence. The kernel therefore has an alternating fundamental-cycle basis and dimension \(|F|-|V|+c(V,F)\), counting isolated pads as components. Strict positivity permits sufficiently small perturbations in either direction. Joint uniqueness is equivalent to \(F\) being a forest.

**Smallest witness.** On one plaquette, change the cut from `AB/BA` to `AA/BB` (slashes separate rows). The first hides an alternating four-cycle. The second identifies both horizontal edges, leaving the vertical differences individually forced to zero. No smaller grid cycle exists. The smallest allowed board is \(4\times4\).

Even two individually ambiguous cuts can suffice there: put B only on opposite corners of the upper-left plaquette, then only on opposite corners of the lower-right plaquette. Each hides its own cycle, but no edge crosses both cuts. Conversely, changing groups elsewhere or swapping A and B cannot resolve a plaquette that stays checkerboard in every transfer.
