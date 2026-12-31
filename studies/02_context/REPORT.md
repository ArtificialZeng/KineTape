# How many single caps can one count stream distinguish?

**Scope.** This is a constructive theorem for a clocked kinematic governor, not a result about the frozen MuJoCo wheel controller. With four shared command sequences, six reaction epochs of six samples each suffice for **4,096 locations plus healthy**, minimum count Hamming distance **4**. At full ring capacity, 36 samples are necessary for distance 4 even if the six epoch lengths can vary. Open lanes have a different sharp capacity. No training, fitting, or per-robot diagnostic messages.

## Intervention and measurements

There are even `q` types in known front-to-back order on a directed ring or disjoint directed paths, one fixed type per robot. Each slot half the types request 85 cm/s and half request 35. Every type requests high twice per **aligned four slots**, total `T` divisible by four. Types occur equally often fleet-wide; open lanes need not individually balance. An observer knows the layout, shared schedule, clock and start, and sees only the fleet count strictly above 60 cm/s once per slot. There is no fault or exactly one persistent actuator ceiling of 48 cm/s from slot one. A healthy ungoverned robot tracks its request exactly.

Split time into `k >= 3` synchronous reaction epochs. Initially all local governors are off. During an epoch, travel at the minimum of request, actuator ceiling and any active local ceiling (48). For the **next** epoch turn on the local ceiling iff the immediate predecessor's measured speed was in the open interval (41.5, 66.5) at least once in this epoch. Leaders have no predecessor. This is a two-bit controller (active and pending OR) plus shared phase; `observe` shifts the OR to the follower at the boundary, equivalent to accumulating it at the receiver. The only inter-robot input is predecessor speed. No access to its type, fault flag, or command. The cap value acts as a recognizable physical signal: this is deliberately engineered, not generic car following.

## Capacity and distance proof

Write `B_r(a)` for the binary command column of type `a` during epoch `r`, indexed from 1. Assume each type has a high in each **nonfinal** epoch. If the fault's downstream word including itself is `a_1,...,a_k` (pad beyond a tail with zero columns), the loss relative to `N/2` in epoch `r` is exactly

```
                     L_r = sum_{j=1..r} B_r(a_j).
```

Indeed only the faulty robot is limited initially. A limited high alone enters the follower's band, so the limited prefix persists and extends one hop per boundary, stopping at a tail. A limited low still travels at 35. Induction gives the formula with integer, not Boolean, sums. For a ring assume `N >= k`; smaller rings cannot improve the capacity. Healthy has zero loss; the fault itself contributes at least `T/2` nonzero samples. One may subtract already decoded columns in each epoch to read the next symbol, then look up its location.

**Ring.** Regardless of excitation, only the first `k` types can affect the loss by the deadline, hence at most `q^k` locations. Use a cyclic de Bruijn word of order `k`: traverse the directed edges (length-`k` words) of the shift graph on length-`k-1` words exactly once. An Euler circuit exists by equal degrees and connectivity (append the target). Each type occurs `q^(k-1)` times. With distinct columns in every epoch this attains the bound, since the first differing symbol separates any two words.

**Sharp converse.** At capacity every word occurs. If any type lacks a high at a nonfinal frontier epoch, choose a word with that type there. The wave loses at least one hop, making two completions differing only at the last position indistinguishable. Thus excitation is necessary. Now the exact minimum distance including healthy is

```
             d = min_r min_{a != b} Hamming(B_r(a), B_r(b)).
```

The first difference proves the lower bound (`min epoch length <= T/k`). For the upper bound swap adjacent symbols `ab` and `ba` at positions `r,r+1`, keeping all others fixed. Later sums coincide and only epoch `r` differs. For the final epoch vary just the last symbol. Thus even a long future record inside this scheme cannot rescue a weak epoch. In particular distinct columns in every epoch are necessary. For equal epochs of `4b` samples this gives an exact **type budget**: at most `6^b` distinct columns, attained for any even `q <= 6^b` by selecting `q/2` complementary pairs of legal columns and repeating each epoch.

**Open paths.** At most `q` nonempty lanes are possible since two tails of the same type collide. Each lane adds at most `k-1` short words, so `N <= q^k + q(k-1)`. Attain equality: unroll an order-`k-1` de Bruijn cycle over residues modulo `q` with its first `k-2` symbols appended. Use these as successive differences in each of `q` lanes starting at all possible residues. Every full word occurs once (differences plus first type), and suffixes of each shorter length are distinct across lanes by their last type. Every rank is balanced across lanes. This is the differences idea of the Williams layout with repeats now allowed. For equal widths `W` divisible by four, the exact distance at this capacity is `min(d_ring, W/2)` for the same schedule: the first absent symbol costs `W/2`, and a length-`k-1` suffix versus a full completion realizes that cost. Full words still realize the swap witnesses. This proves optimality for the open example below.

## Sharp time and reliability budgets on the ring

* For mere distinction each nonfinal epoch needs `q` different **nonzero** columns, the last needs `q` different columns. For `q=2` the shortest total is `2(k-1)+1`, rounded up to a multiple of four; alternate a cut and its complement. For `q=4` it is `3(k-1)+2`, rounded similarly: cycle `X,Y,not X,not Y` for the two type bits. Any three consecutive rows excite and distinguish all types; any two distinguish them. Use shortest nonfinal epochs and put rounding slack in the last. A three-epoch 8-slot run verified all 65 labels; using two samples per epoch instead for four epochs left only 139/256 distinct faults.
* For `q=2`, equal width `W >= 2` gives `d=W`. For `q=4`, let `X,Y,Z` be the two bit cuts and XOR, ignoring orientation. Every balanced row is one such cut or its complement. If their multiplicities in an epoch are `n_X,n_Y,n_Z`, the worst pair has distance `W-max(n_X,n_Y,n_Z)` since each pair agrees on exactly one cut. Thus distance 4 needs **at least six slots per epoch**; a cycle of `X,not X,Y,not Y,Z,not Z` attains it. For odd `k`, put any necessary four-slot rounding slack at the end.
* More exactly for `q=4, W>=3, 4 | kW`, the best equal-width distance is `floor(2W/3) - 1{W mod 12 in {3,8,9}}`. Balance within four rows forces each cut and its complement to occur equally often there: their three centered sign vectors are orthogonal. In the first epoch, widths 3 or 9 modulo 12 would require three equal odd multiplicities to meet the averaging bound, but only one can be odd (one or three rows of a legal block remain). Width 8 modulo 12 would require maximum at most `2 floor(W/6)+1`, impossible with all counts even. The six-row cycle above has at most `2 floor(W/6)+min(2,W mod 6)` copies of each cut in any window, meeting the stated optimum except at 2 modulo 12. For `W=12m+2 >=14` use `12m` cycle rows, `X,Y`, then `not X,not Y` and `12m` cycle rows, repeating this pair of epochs. This meets the averaging bound, preserves four-slot balance and excites all types.

## Offline verification

`context.py` (53 lines) implements the layouts, probes and direct synchronous speeds. `run.py` compares every aggregate sample for every fault and healthy with a separate prefix-sum calculation, then enumerates all unordered label pairs including healthy. No floating distances. The table counts distinct single-fault traces, excluding healthy from controls. Random is the mean [min,max] of 32 equal-multiplicity layout shuffles (NumPy seed 20261231 reset per case); periodic uses successive residues shifted by lane. Random counts use the formula, with the first shuffle per case also replayed directly. No following and periodic are direct replays.

|Topology|q,k,W|Slots|Distinct / robots|Pairs|d|No following|Periodic|Random|
|---|---|---:|---:|---:|---:|---:|---:|---:|
|Ring|4,4,3|12|256/256|32,896|1|4|4|164.91 [152,176]|
|Ring|2,10,2|20|1,024/1,024|524,800|2|2|2|648.25 [619,682]|
|Ring|4,6,6|36|4,096/4,096|8,390,656|4|4|4|2,601.22 [2,556,2,640]|
|Open|4,5,8|40|1,040/1,040|541,320|4|4|20|665.66 [645,697]|
|Ring|4,4,14|56|256/256|32,896|9|4|4|164.91 [152,176]|
|Ring|8,3,8|24|512/512|131,328|4|8|8|326.56 [313,343]|

The eight-type bridge uses three bits and their parity, each followed by its complement. The independent finite cut check enumerates all 90 legal ordered four-row blocks and combines attainable multiplicities for first-epoch widths 3–64. `kinetape.probe.decode` recovered every label under one deterministic corruption pattern per label at `2e+s=d-1` (substitutions `e`, erasures `s`), including 4,097/4,097 at one substitution plus one erasure; erasing all differences of a closest pair forced rejection. The general `2e+s<d` guarantee follows from the triangle inequality, not these trials. Histograms, witnesses (row 0 healthy, others position + 1), controls and versions are in `result.json`.

### Rerun from any directory

```sh
cd /path/to/KineTape
python studies/reproduce.py 02_context
```

Relocate the Python executable, checkout and script paths as needed. Python 3.12.13, NumPy 2.6.0, KineTape `75487f1`; no other runtime dependency for this check. Output overwrites only the adjacent JSON.

## Boundaries and antecedents

The clock, fixed directed neighbor relation, one-hop-per-epoch response, no other interactions, and known type map are model assumptions, not necessities for all possible diagnosis. Within this model the high/column conditions above are necessary at ring saturation. Speed values are sufficient, not unique: any separated low, clipped high and high bands giving the same decisions work. Independent absolute error strictly below 6.5 cm/s at both speed comparisons preserves all decisions under the nominal dynamics. This does not certify lag, spatial safety, overtaking, false local triggers beyond the margin, unknown onset, multiple faults, or noisy closed-loop wheel dynamics. The ring is a known physical arrangement, not anonymity. Robots share commands; location information is deliberately stored in spatial order.

Local references: `docs/probes.md`, `benchmarks/probe_local.py`, `docs/probe-prior-art.md`, `kinetape/probe.py`. The original one-follower law loses a count only on simultaneous highs; our delayed governor changes that law, so neither sampler bound transfers. De Bruijn universal cycles, Euler tours, Williams differences, balanced cuts, group testing and distance decoding are established ideas. The proposed contribution is their specific speed-band implementation and the matching prefix-swap, path and schedule bounds. Offline only: no novelty search, independent certification, hardware or MuJoCo validation claimed.
