# One-pass diagnosis from binary fleet observations

On KineTape `75487f1`'s **recorded** shared single-cap experiment, adaptivity buys both bits and time. Seven bits suffice by slot 11. No fixed design can separate the labels by slot 13, even using every slot; over all 24 slots no seven fixed bits suffice. The exact fixed minimum in bits remains **8 or 9**, not necessarily 9.

| Design | Worst bits | Last slot | Uniform total bits / 65 | Minimum clearance (m/s, approximate) |
|---|---:|---:|---:|---:|
| Earliest adaptive | 7 | 11 | 399/65 | 0.0401339005 |
| Maximum-clearance adaptive | 7 | 23 | 392/65 | 0.0566442609 |
| Earliest fixed witness | 13 | 14 | 845/65 | at least 0.01 |
| Short fixed witness | 9 | 24 | 585/65 | at least 0.01 |

The time metric is the last **slot**, not the earliest tick within it. Slots 11 and 14 end 1.76 and 2.24 s into the probe, excluding 0.40 s warm-up. The fixed witnesses optimize neither average stopping time nor clearance. The nine-query schedule was found by randomized greedy pair separation with single-query replacement; its saved indices are replayed deterministically. The fixed lower bounds allow arbitrary choices of times and both thresholds, not just subsampling the published count book.

## Protocol and execution

As in `docs/probes.md`, keep the commands, feedback and 0.70 m spacing unchanged. There are 24 slots, four 40 ms ticks each. Choose at most one tick per slot, strictly increasing slots along each path. At the chosen tick return only `int(number of longitudinal velocities strictly above theta > cutoff)`. Healthy count must be 32. Require global clearance at least 1/100 m/s from every sampled speed in every allowed world, **even worlds already excluded**. Synchronized, passive sensing; no reset, altered actuation, retrospective sample, count feedback or auxiliary stream. The instrument still needs all velocities or an equivalent aggregation mechanism. Only reply bits are charged, not programming, timing or computation.

`run.diagnose(tree, ask)` takes only a public tree and a one-bit callback. Offline calibration uses labeled lane recordings; the replay harness alone chooses the hidden world and checks the returned leaf. Row 0 is healthy, row j is a single cap on cart j−1 (1 through 64). `result.json` contains executable trees by deadline, zero branch before one, and fixed schedules. Query fields are `[clearance numerator, slot, tick, theta numerator, cutoff]`; slots/ticks are one-based, both numerators use denominator 2^55. Parse as integers, not JavaScript doubles. Strictly smaller post-dynamics velocity errors than the clearance preserve all replies; equality is not guaranteed.

## Recheckable proofs

1. `run.py` reconstructs 65 full worlds from `results/shared_speeds.npz` and cross-checks `shared_book.json`. Binary64 speeds lie in [1/4,1), exactly integer multiples of 2^-54; conversion is checked. `core.py` enumerates adjacent distinct speed gaps of integer width w with `50*w >= 2^54`. Exterior thresholds cannot yield healthy count 32. Every possible split is represented by its clearance-maximizing midpoint and all nonconstant integer count cuts. Keeping the widest realization per slot and mask loses nothing. There are 212 slot-specific tests, 153 distinct masks. Replay independently counts all 64 carts and checks margins with doubled integers; floating point is not used for feasibility decisions.
2. Any binary tree needs depth at least 7 since 64 < 65. For the uniform mean, a minimum external path length full tree has depths differing by at most one (otherwise split a shallow leaf and collapse deepest siblings to improve it). Hence 63 leaves at six and two at seven, total 392, attained. Six pairs remain indistinguishable under **every** test through slot 10, including rows 1 and 31. Thus 11 is earliest even with unlimited bits under the slot constraint.
3. The adaptive recursion tries every nontrivial partition whose children fit the remaining binary leaf capacity. For repeated partitions on the current subset, the earliest slot dominates later ones, including reversed branches. Binary search on widths plus infeasibility at one integer unit higher gives the exact seven-bit clearance frontier. The optimal numerators for deadlines 11–13, 14–16, 17–20, 21–22 and 23–24 are respectively `1445976155182452`, `1721400308823660`, `1740882467363896`, `1997677450536522`, `2040824578094426`. Above the final value even all tests together cannot distinguish rows 22 and 41. This last ceiling is independent of bit budget under global clearance.
4. `fixed.py` works backwards, intersecting still-colliding pair sets with the equal-answer pairs for each possible test. A pair inseparable by the entire earlier library prunes a branch. Skips need not be tried: any partial fixed schedule can be filled without creating collisions. Deadline 13 fails in 17,087 memo states; deadline 14 succeeds.
5. `lower.py` even relaxes slot conflicts. Orient each test conceptually so its minority is one; sort by decreasing minority size. Any separating set of at most seven can be padded to seven distinct tests. For r bits left each unresolved group of n needs n distinct suffixes, so n ≤ 2^r and their summed weights are at least the sum of the n smallest r-bit word weights. Sum this lower bound over groups. If the next column has minority size s, remaining total weight is at most r·s by ordering. Exhausting ordered subsets with these two necessary checks leaves no solution. Calls for r=7 down to 0: `1,39,711,7124,16570,1633,0,0`. No optimizer or floating-point relaxation is trusted.

## Offline rerun from any directory

```sh
cd /path/to/KineTape
python studies/reproduce.py 04_adapt
```

Only Python and NumPy are needed; substitute local paths when moved. The output is written beside the script. This is finite-library identification, not held-out prediction or hardware validation. Unknown timing, other caps, dynamics changes, bit flips and posterior-only margins are outside scope. No learning or new simulation. Adaptive decision trees, test cover, prefix coding and active diagnosis are established ideas; see the checkout's `docs/probe-prior-art.md` for adjacent work. The contribution claimed here is the scoped separation and joint certificates on these records, not priority for a general method. No external literature search was performed.
