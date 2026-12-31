# Adjacent pairs and a common center of mass

**Two contacts alone are impossible.** Assume fixed planar grid locations, vertical point forces, gravity only, and no applied couple. With two strictly positive reactions, moment balance places the projected COM in the open segment between the contacts. Distinct nearest-neighbor grid edges have disjoint interiors, even on a larger grid. Equal loads specifically require coincident midpoints. Thus four square vertices cannot realize the requested reversal with pairs alone.

**One extra contact per choice suffices.** On the open grid `{0,1,2}²` label

```
· E ·
D C F
A B ·
```

Take `A=(0,0)`, unit spacing, `h=1`, total load 3 and COM `(2/3,2/3)`. The triples `ABE` and `ADF` each balance with unit reactions. Their only adjacent pairs are `AB` and `AD`, respectively. The balancing contact changes too.

In world I set `AB=CD=2`, `AD=BC=1`. In world II interchange 1 and 2 on this square. Every other grid edge weighs 1. Set grounds to 3 at A, 2 at B and D, 1 at E and F, and 6 elsewhere. Each square vertex retains incident sum 3 on the square, so both readouts coincide throughout. The diagonals are 6 at A, B, D and 4 at E, F.

Every off-row magnitude is at most 5 by its incident sum. The adjacent tips each cost `7−w` and the balancing tip costs 5. Thus peaks for `(ABE, ADF)` are `(5,6)` in I and `(6,5)` in II.

**Global optimality, even allowing unequal positive loads.** At peak ≤5, ground 6 excludes all remaining sites. In I, D can subtract at most 1 from its diagonal 6, leaving no capacity for positive pressure. Each of A, B, E, F can carry at most 1. Writing absent pressures as zero, total load and the sum of the two coordinate moments give `3p_A+2p_B=5`, forcing both to equal 1. The y-moment then forces `p_E=1, p_F=0`. Reflection across the diagonal gives the unique optimum in II.
