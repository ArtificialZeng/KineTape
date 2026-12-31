# When does one aggregate counter suffice for robot dispatch?

**Result.** For a synchronous exclusion fleet with a broadcast gate, the exact predictive state is a multiset of per-lane free departure calendars. This is strictly smaller than the multiset of physical lane configurations, but generally finer than even the *entire* all-green aggregate trace. There is a triangular, integer inverse from reset experiments, a sharp intervention depth independent of fleet width, and a closed form for every finite horizon. No parameters are fitted.

## Model and claim

There are `N>=1` known lanes of `L>=1` cells each. An arbitrary subset is occupied by identical carts (bit 0 = cell 1). At every tick a cart in cell `j>1` moves to `j-1` iff that cell was empty at tick start. A cart at 1 exits iff the common gate bit is 1. There are no arrivals, cross-lane transfers or private controls. Only **total exits per tick** are observed; losses can couple lanes through that total. The observer does not see positions or lane identities. All starts are allowed, including different total numbers of carts.

Two starts are H-equivalent if every binary action word of length at most H gives identical count sequences. For sorted occupied cells `p_1<...<p_m` define `r_0=-1` and `r_i=max(p_i,r_{i-1}+2)`. Keep the positive-index entries up to time H, dropping later entries. The multiset of these truncated tuples, including empties, is **exactly** the H-equivalence class identifier. With Fibonacci `F_1=F_2=1`, the number of lane types and fleet classes is

```
S(L,H) = 1 + sum_{t=1..min(H,2L-1)} F_{min(t,2L-t)}
Q(L,N,H) = binomial(S(L,H)+N-1,N).
S(L,infinity) = F_{L+3}-1.
```

### Proof

1. For any action word extended by greens, departure `d_i` is the first green at or after `max(p_i,d_{i-1}+2)` with `d_0=-1`. Without a blockage the cart reaches the gate for tick `p_i`. If ever blocked by its predecessor, the gap thereafter is at most two cells until that predecessor exits: at gap two the follower must advance, and at gap one it must wait. At the predecessor's exit tick the follower is thus at 2 or 3 and ends at 2. It can first exit two ticks later. Even without blockage, synchronous exclusion enforces that same two-tick lower bound. This proves the recursion. In particular `r` is the all-green calendar. Since `d_{i-1}>=r_{i-1}`, substituting `r_i` for `p_i` changes nothing. Entries beyond H cannot contribute. After one action, remove the first entry iff served, subtract one from remaining dates and floor entry `j` at `2j-1` (one-based). This is the calendar for a green continuation by the recursion. Thus `step` closes on the full quotient, or moves from H to H-1 with truncation. Equal counts imply an adaptive controller sees the same history by induction.

2. Every calendar prefix is realizable by deleting rear carts. For each nonempty realizable tuple `s` ending by H, reset to the same hidden start, open **only** on the dates in `s`, and record the final tick count. Let `C(r)` count lanes with prefix `r`. Each reading is a sum over nonempty prefixes of `C(r)` times the indicator that service number `len(r)` occurs on the last green for that prefix. The indicator is computed greedily (`last_hit`); probes have gaps at least two. Longer prefixes cannot contribute. At equal length every green must succeed, exactly when `r_i<=s_i` for all i. Sorting by length then lexicographically therefore gives a unit lower triangular matrix. Subtract earlier contributions to recover all `C`, then immediate child counts from parent counts (`C(empty)=N`) to obtain exact truncated multiplicities. This proves necessity, not just a sufficient encoding. It also gives full linear rank `S-1` on the nonempty types; fewer scalar linear measurements cannot recover arbitrary real mixtures of known total. This is not a lower bound on reset runs with whole traces or bounded integer priors.

3. For a last date `t<=L`, all tuples ending there with gaps at least two are realized by placing carts on their dates. Choosing nonadjacent earlier dates up to `t-2` gives `F_t` possibilities by the include/exclude recursion (one each at 1 and 2). For `t>L` the last date must equal its predecessor plus two. Deleting the rear cart gives a calendar ending at `t-2` realizable in length `L-1`; conversely append a cart at L to any such realization. This is a bijection on tuples. Iterating reaches `2L-t` for `t<=2L-1`; no later date is possible since `p_i<=L-m+i` implies `r_m<=L+m-1`. Summation gives the formula. All multisets are realizable independently. The depth `2L-1` is necessary: a full lane versus one missing only its rear cart, with other lanes identical, first differ then under all green and cannot differ earlier under any controls.

## Computation and transfer

`latent.py` has 51 nonblank lines including imports. `run.py` uses assertions and separate simulators. It checked 262,140 single-lane state/action transitions for all lengths 1–16 against a bit-mask update and checked the date census at each length. Cardinalities below count states, **not** memory allocated or runtime savings. The last two fleet rows are formula evaluations, not exhaustive fleet enumerations.

| L × N | Labeled masks | Ignoring lane order only | Predictive | Bits labeled → minimum fixed-width |
|---|---:|---:|---:|---:|
|5 × 3|32,768|5,984|1,540|15 → 11|
|8 × 4|4,294,967,296|183,181,376|2,672,670|32 → 22|
|12 × 8|2^96|1.97845e24|491,251,523,439,922,245|96 → 59|
|20 × 8|2^160|3.62485e43|1.12883e31|160 → 104|

A separate cell-column simulator placed `1 + mask mod 3` copies of every lane mask in one fleet. For L=8, 87 final scalar readings (696 ticks across resets) recovered the entire 511-lane histogram. Rolling it forward matched **65,534/65,534** nonempty binary words through depth 15, including 65,447 words outside the probe set, checking every tree edge. For L=12, 608 readings (7,296 ticks) recovered all multiplicities for 8,191 lanes. This is exact compositional extrapolation under known rules, not statistical generalization or identification from one passive trace. Reset cost grows exponentially with L.

## Control under partial observation

Uniform prior over all 32,768 labeled starts at L=5, N=3; seven ticks. Per-tick payoff for 0/1/2/3 departures is 0/1/−1/−3 (one receiving berth, overflow penalty; no terminal delivery requirement). Holding forever is permitted. `plan` pushes integer prior masses over quotient states, partitions by the observed count if feedback is enabled, and maximizes immediate weighted payoff plus the sum of child optima. This is exact by finite backward induction; children need no renormalization. A belief is not asserted minimal. Side information, when supplied, is the full nine-tick all-green count trace from a reset copy, not free sensing in a live run.

|Information available|Best fixed total|Best feedback total|
|---|---:|---:|
|No initial observation|0|16,230|
|All-green side trace|55,851|56,622|
|Revealed quotient|58,923|58,923|

Divide totals by 32,768 for expected return. Always green gives −6,840. Of 945 passive classes, 389 merge different quotient states; feedback strictly improves 41 classes covering 2,304 starts. Verification enumerated all 128 schedules on a physical representative of each class of the **full quotient**, weighted by labeled multiplicity, and independently backed up terminal scores over raw action/count histories. Both feedback optima matched. All four non-revealed policies were replayed on every labeled start. KineTape `Tape.fork` and `rerun` additionally agreed byte-for-byte on all 256 witness/word pairs and matched raw counts; carts move past zero after exit, so crossing zero marks service.

**Concrete alias.** Lane masks `(0,15,28)` and `(1,28,28)` both yield `102020200` then zeros under all green. Their quotient classes have masses 24 and 3 in this passive class. `011` yields `011` versus `012`. The best fixed plan `0111111` scores 6 and −2. Closing after the third observation only in the second case scores 6 and 0, raising the conditional optimum from 138/27 to 144/27. The reward and witness are illustrative, selected during exploration, not preregistered.

## Scope and rerun

This is a discrete local transport model, not rigid-body validation. Lane-dependent interventions, collisions between lanes, sensor errors or unknown dynamics can break the argument. The prior and simulator are supplied; belief search can still be exponential. Conceptual precedents include parallel exclusion dynamics, queue departure recursions, automaton minimization, predictive-state tests and belief planning. The candidate contribution here is their specific finite-horizon count law and constructive inverse for this broadcast system. No online literature search, priority claim or independent certification. Like action-conditioned JEPA-style planning this predicts in a compact space; unlike JEPA it has no learned encoder, embedding loss, perception or training. KineTape is a replay cross-check, not the source of the theorem.

Run from any working directory (reference checkout `75487f1`; use the repository runner). The underlying script writes `result.json` beside itself and raises on failure.

```sh
cd /path/to/KineTape
python studies/reproduce.py 07_latent
```
