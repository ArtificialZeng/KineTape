# Exact first-hit counts

`horizon.parts.clock.first_hit_histogram(H)` takes an integer array of shape `(n-1, D, D)`
with `n, D >= 1`. It returns a sparse `{sample: count}` dictionary of Python
integers. Missing samples have count zero; `-1` is always present for no hit.
Each delay vector has probability `1 / D**n` under independent uniform choices.

Start with every edge pair allowed. Bucket nonnegative entries by sample and
delete them in increasing sample order. Negative entries stay allowed. After
sample `t`, a vector survives exactly when none of its selected pairs has hit
by `t`. Thus the decrease at `t` is its first-hit count.

Keep a cursor at edge `i`. For cars `j <= i`, store prefix counts ending at
each fixed profile of car `j`; for `j > i`, store suffix counts starting at
each fixed profile. Initially the cursor is at zero, the left boundary is all
ones, and each suffix entry is `D**(n-1-j)`. Moving right across edge `i`
updates only car `i+1` by `left @ allowed[i]`; moving left updates only car
`i` by `allowed[i] @ right`. An untouched edge just broadcasts the sum.

Deleting `(i,a,b)` at the cursor removes exactly `prefix[i,a] * suffix[i+1,b]`
vectors: the two halves combine freely for that allowed pair. Neither stored
half uses the cursor edge. Sequential deletion therefore counts simultaneous
hits only once. Subtract all removals from `D**n` for the no-hit bin.

For `M` finite entries, `T` distinct samples and `L` cursor steps, cost is
`O(n D² + M + T log T + L D²)` arithmetic operations and `O(n D² + M)`
storage. Row-major event collection orders each bucket by edge; sweeping from
the nearer extreme bounds travel by two chain lengths per sample. Widely
scattered events can still require long sweeps. Object arrays avoid fixed-width
overflow; integer cost grows with count size. The method requires the fleet's
first hit to be the minimum finite selected edge time, not any post-hit model.
