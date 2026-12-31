# A one-error decoder for shifted fleet-count traces

**Result.** With the same 27 grid conditions and no extra sensing, the margin
decoder accepts all 1,560 clean unseen cases correctly, versus 1,527 for the
repository's global bound and 1,559 for a local-radius baseline. Of 2,396,160
single count substitutions on these cases it accepts 2,396,157 correctly, rejects
three cross-label ties, and accepts none incorrectly. This equals unique-label
nearest matching on these two tests, **not** an accuracy improvement over that
unbounded rule. The contribution here is a bounded inverse model with an exact
certificate, a dominance argument, and a measured failure boundary.

## Locked protocol

Input: `results/shared_transfer.npz` from KineTape
`75487f191bd0f7b187751f339108a0232ae2d405`. See its `benchmarks/probe_transfer.py`,
`benchmarks/check_transfer.py`, and `docs/probes.md`. Each observation is 24
integers in 0..64. Label 0 is healthy, labels 1..64 denote capped cart ID + 1.
Condition, layout and label are never supplied at inference. Only the count vector
is used; each case is independent of the other queries in its batch.

The uniform-gap grid crosses {0.66,0.70,0.74} m, common speed caps
{0.46,0.48,0.50} m/s and mass/inertia factors {0.9,1,1.1}. Deduplicating its
1,755 traces leaves 400 words. The smallest distance between **different labels**
is 3. For each axis remove its entire middle plane; for each removed word find
the closest retained word of its own label, allowing the other axes to vary.
Worst distances are 4, 2, 1 respectively. Use their maximum R=4 as a drift cap,
not a probabilistic confidence bound. Restore all grid words. `FREEZE.md` and
the 45-line `decoder.py` preceded inspection of test counts. The published
aggregate clean baseline was known. `run.py` checks the decoder digest and
records input and protocol digests. No tuning on test labels or test counts.

The test generator uses 24 layouts with 56 individually varied gaps per layout
and continuous common cap and scale in the same ranges (seed 20261231). Each
layout supplies all 65 labels. These are simulator replays, not 1,560 independent
physical trials. This is not evidence about arbitrary speed profiles or timing.

## Model and proof

Let d_l(x) be the minimum Hamming distance from x to any grid word of label l.
Define the possible **clean** words of class l by

    C_l = { x : d_l(x) <= R and min_{j != l} d_j(x) >= d_l(x) + 3 }.

An observation z is explained by l iff some x in C_l differs from z in at most
one slot. Return the set of such labels, encoded as -1 for empty or the single
label otherwise. Membership is conditional on this model, not verification that
the actual world generated z as assumed.

Each d_l is 1-Lipschitz. One substitution can shrink any margin by at most 2;
therefore every explanation forces l to be the **unique nearest label** at z.
The sets of explained observations are disjoint, and all grid words belong to
their own clean sets. Thus this extension preserves every original one-error
guarantee. Equivalently, clean cores of distinct labels are separated by at least
3. Within-label ties cost nothing. A query is rejected if tied or farther than
R+1, otherwise the decoder checks for a clean witness, including z itself.
At one repaired slot only symbols seen there on the grid, plus one representative
for all others, are needed: they induce all possible template equality patterns.
The sentinel -1 represents a physical unused symbol, never an extra observation.

**Why it dominates the bounded baselines.** For template w let D be distance to
its nearest different-label template, r=floor((D-1)/2). The local baseline uses
the union of radius-r balls (12, 171, 191, 26 templates at radii 1..4). For z in
such a ball, take one step toward w, or stay if z=w. The resulting x has distance
at most r-1 from w, hence margin at least D-2(r-1) >= 3 and drift <= R. This proves
the local shortcut in the code and the inclusions, on **every** valid observation:

    global radius 1  ⊆  local balls  ⊆  proposed  ⊆  unique-label NN.

For local balls the protected clean balls have radii r-1. The proposed model
also accounts for the direction of drift: changes need not bring a rival closer.
The acceptance inclusions are strict on this study's combined challenges. They
do not imply dominance in false-acceptance risk outside the stated model.

## Checks and results

Triples below are **correct / wrong / rejected**. The single-edit column replaces
each of 24 counts by each of its 64 other physical values. Identical equality
patterns carry their exact multiplicities; repeated clean traces retain their
full weight. All four methods also pass all 2,695,680 single edits on the grid.

| Decoder | Clean unseen | One edit unseen | Traces correct for every one-edit variant | Directed two edits |
|---|---:|---:|---:|---:|
| Global | 1527 / 0 / 33 | 1905742 / 0 / 490418 | 1222 | 2969 / 0 / 28476 |
| Local | 1559 / 0 / 1 | 2382553 / 0 / 13607 | 1550 | 29970 / 36 / 1439 |
| Proposed | 1560 / 0 / 0 | 2396157 / 0 / 3 | 1559 | 30975 / 50 / 420 |
| Unique NN | 1560 / 0 / 0 | 2396157 / 0 / 3 | 1559 | 30975 / 54 / 416 |

The clean true-label distances 0,1,2,3 occur 1222,305,32,1 times. **1,559**
clean traces satisfy the true-label core directly; the remaining one is correctly
accepted via a witness but is not covered as a clean source by the theorem. On
zero-based layout 10, label 50, replacing slot 14 by 31, 17 by 32, or 18 by 30
separately gives distance 3 to both labels 50 and 57. These exhaust all three
rejections. Thus no rule required to abstain on cross-label NN ties could attain
more correct acceptances on this finite single-edit set. This is not a bound on
all possible decoders. The worst layout has 64/65 fully robust traces, vs 46/65
global and 63/65 local.

**Outside support.** For each clean input select the closest grid template of a
different label than the nearest prediction, breaking template ties in lexical
order. Copy every pair of differing positions toward that rival, one pair per
trial. These 31,445 targeted challenges are not all double substitutions or a
noise distribution. The proposed rule wrongly accepts 50 from nine source cases;
e.g. layout 9 label 45, slots 4 and 5 both set to 31, returns 17. It is less
conservative than global. A wrong physical origin can look like a valid witness
of another class. Indeed two grid words of labels 57 and 50 differ only at slots
15,17,18. Copying 15 and 17 from the latter into the former forces **any** rule
preserving grid one-error correction to output 50. See `result.json` for both
words. No uniform two-error correction, continuous coverage, or detection of
unmodeled faults follows.

Nearest-codeword correction, set membership, variable radii, metric margins and
Hamming dilation are established ideas. See the checkout's `docs/probe-prior-art.md`
for related active diagnosis and counting-test context. This offline study makes
no literature-priority claim. Its scope is the explicit extension and audit on
this fixed probe, not a new general coding principle.

## Rerun from any directory

Only NumPy and Python are needed. Move the project by changing STUDY, and point
KINETAPE_ROOT and PYTHONPATH at the same checkout. Output is next to `run.py`.
Tests independently enumerate all 24 × 65 possible repairs on 22 inputs and check
label duplication and a forced-error witness. No simulation or training runs.

```sh
cd /path/to/KineTape
python studies/reproduce.py 05_transfer
```
