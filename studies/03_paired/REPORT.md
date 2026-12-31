# Two caps with eight repeated requests: limits and a delayed echo

On KineTape `75487f1`, the original shared wheel histories support **exactly 2,025 distinct classes at best** under the specified sampler constraints. A different, bidirectional speed-feedback protocol separates **2,081/2,081** labels at **minimum Hamming distance 5**, including **2,016/2,016 doubles alone at distance 5**. This is a finite simulation result, not a claim that adding range alone solves the problem.

## Exact obstruction on the original histories

I reran `examples/probe_motion.py:run_lane` sequentially for 8 lanes × 37 local cases at 0.70 m. All 65 healthy/single traces match `shared_book.json`; maximum absolute difference from the frozen single-case speed bundle was 0.0. Combining independent lanes covers every subset of size 0–2, ID = 8 × lane + rank. The published sampler gives 2,007 distinct traces, 74 colliding unordered pairs, distance zero.

For every non-tail cart A, let B be its immediate follower and T the unique tail with A's request word. **{A,B} and {T,B} collide** (e.g. {0,1} and {1,39}). Capping the follower masks the extra effect of slowing A. This explanation is model-specific; the certificate is the following enumeration, not a presumption of exact equality of floating-point speeds.

At each of 24 slots and four ticks, sort the distinct binary64 speeds across all local cases. A legal threshold has healthy count 32 and clearance ≥1/100 m/s for every case. Thus it must split adjacent values separated by ≥1/50, checked as exact rationals. Compare to the upper endpoint with `>=` to represent each split. Deduplication within slots leaves 139 count columns. All 56 disjoint pairs above agree on **every** column, so at most 2,081 − 56 classes are possible, even using all legal readings. Conversely the stored one-column-per-slot selection (found with `kinetape.probe.design` on distinct rows) reaches 2,025, with exactly 56 colliding pairs and clearance 0.010019659 m/s. Hence 18 original collisions are avoidable. This does not cover other dynamics, thresholds without clearance, or intermediate times.

## A constructive change

Keep the exact seed-74 Williams assignment, 8 words repeated 8 times, 4 highs per lane each slot and 2 per cart per four slots. Requests are 0.35/0.85 m/s; a persistent cap limits requests to 0.48. Keep 0.4 s warm-up, 24 × 160 ms, wheel and steering dynamics. Replace headway braking with one rule: limit the target to 0.55 if **any** of the first two carts ahead was in the open speed band (0.42,0.51) one slot ago, or either of the first two behind was in it two slots ago. No wrap; missing events are false. Only actual slot-end speed is needed locally. The observer sees just the fleet count above 0.60 at each slot end. Healthy counts are all 32. This trades extra local sensing, delay memory and a cap-specific band for separability; budgets match at the request level, not after feedback.

Use 1.20 m initial spacing, not 0.70, to allow motion without headway braking. Minimum longitudinal center separation at 40 ms boundaries was 0.667110 m. Separate floors, no inter-cart contact solver or safety guarantee. This is not a controlled one-parameter comparison against the old controller.

**Closed-loop check.** Predict the band events using capped requests, simulate the resulting 567 unique per-cart target histories using `Fleet.advance`, then reconstruct all targets from the resulting measured speeds. They agree exactly. Strictly positive delays imply by induction this is the causal closed-loop trajectory, not a decoder supplied with fault flags. The four targets yield disjoint measured speed ranges (`result.json`). The smallest clearance from either local band edge or the observer cut is 0.0224374 m/s; from the observer cut alone 0.0425291. Thus ±0.02 m/s additive sample errors preserve every decision by induction, not perturbations of dynamics or timing.

Over 2,164,240 unordered comparisons, 24 attain distance 5, e.g. {37} vs {37,39}. Nearest Hamming lookup corrects two arbitrary count substitutions; three changed toward the other witness can cause error. `counts.npz` contains the 2,081 × 24 table and label pairs padded by −1. `result.json` includes witnesses and histograms indexed by distance.

**Counterexample and controls.** In the matching ideal target-bin model, no echoes give 45 classes; ahead-only depth 1 gives 2,025 and depth 2 gives 2,072, still confusing {6,7} with {7,15}: the capped tail masks its predecessor and there is no second follower. Bidirectional depth 1 gives 2,081 but distance 2; depth 2 gives distance 5. Only the selected depth-2 bidirectional design was wheel-verified. Delays were selected after an exploratory discrete sweep (1–5); no optimality or generalization claim. Local band sensing effectively detects capped high requests; other faults or cap values can invalidate that mechanism. This is engineered signalling, not spontaneous fault discovery. Counting codes, active diagnosis and shared-control symmetry breaking have precedents (see checkout `docs/probe-prior-art.md`); no external priority search or training.

## Rerun from any directory

```sh
cd /path/to/KineTape
python studies/reproduce.py 03_paired
```

Omit `--fresh` to check the supplied numerical caches without rerunning MuJoCo. Use Python 3.12 with NumPy, SciPy and MuJoCo; adjust paths when relocating. All output is beside the script. The exact certificate concerns these recorded histories; new engine builds may change them.
