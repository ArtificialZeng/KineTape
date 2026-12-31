# Which pads must rise early?

For a chain **1–2–3**, start **2 alone** early. At a height gap $d>0$, the endpoint effort residuals are $-d w_{12}$ and $-d w_{23}$, respectively. The middle row alone gives only their sum times $d$. Starting 1 alone leaves 2–3 invisible. Starting both endpoints early also works, with signs reversed.

**Assumptions.** The incoming tree is known, its edge stiffnesses are independently unknown and nonnegative, and every incoming row is readable. Under quasistatic linear superposition, subtract each row's affine background, fitted at two distinct synchronized heights. No holder readings are needed. During the remaining monotone stroke, early pads $S$ follow one profile and the rest another, with a nonzero gap at a common readout.

**Exact criterion.** All stiffnesses are identifiable if and only if every edge has exactly one endpoint in $S$. Thus the only choices are the two color classes of the tree. The minimum number of early pads is the smaller class size.

**Proof.** The residual is $y_i=\sum_{j\sim i}w_{ij}(x_i-x_j)$. A same-profile edge contributes zero throughout, so varying its stiffness cannot change any reading. Conversely, delete edge $uv$ and let $A$ be the component containing $u$. Internal contributions cancel in pairs, leaving

$$
w_{uv}=\frac{\sum_{i\in A}y_i}{x_u-x_v}.
$$

Every denominator is nonzero, and choosing the root's profile forces all others by alternating along paths. The proof assumes noiseless identification. Small gaps amplify effort errors. The cut argument requires a tree. Cycles can admit indistinguishable edge contributions.
