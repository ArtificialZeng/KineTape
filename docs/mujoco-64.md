# One connected platoon, 64 simultaneous decisions

Each cart must decide whether to slow down. The value of slowing down depends on the speed choices ahead. A choice that looks unfavorable in isolation can improve the joint plan.

In this synthetic [MuJoCo experiment](../examples/mujoco_64.py), joint optimization selected 42 of the 64 carts to slow. It reduced the weighted loss by **23.54%** against independent decisions and **5.06%** against the best of three single-bit local searches. These percentages measure objective quality for one specified instance.

## Reproduce

Use the [fleet setup](mujoco.md) with a release build of the Rust extension. From the checkout run

```sh
python -m examples.mujoco_64
```

The [recorded JSON](../results/mujoco64.json) includes all targets and Shapley values, the evaluated policy masks and scores, verification counts and stage durations. The reported run used Python 3.12.13, MuJoCo 4.2.0 and NumPy 2.6.0 on macOS arm64.

## Physical model and task

One lane contains 64 free-chassis carts spaced 0.62 m apart. Each cart has two actuated wheels with ground contacts in its own MuJoCo world. The carts exchange positions through a synchronous 1 m sensor neighborhood. Motion is coupled through range feedback. This setup models wheel-ground dynamics and sampled inter-cart control. It omits inter-cart impact dynamics.

All carts target 0.8 m/s for 18 warmup ticks. Then each keeps that target or switches to 0.3 m/s for 12 ticks. A tick lasts 40 ms and advances 20 MuJoCo substeps. A set bit requests the slower target. Bit zero selects the lead cart. The local controller can further reduce target speeds to respond to vehicles ahead.

At the common deadline, 0.48 s after the decision, each cart has a soft target for its forward displacement. NumPy PCG64 with seed 2028 draws 64 integers uniformly from 145,000 through 390,000 micrometers inclusive. The script adds them to each cart's rounded position after warmup. A pilot with seed 2027 explored the spacing cost before the reported instance was run. These are synthetic targets for a short-horizon coordination problem. There is no claim of average performance across fleets or seeds.

Let *E* be the sum of absolute terminal position errors in micrometers. Let *H* be the sum, over the 12 decision ticks and 63 followers, of the positive shortfall below 600,000 micrometers in the gap to the preceding cart. Gaps use longitudinal positions at the beginning of each tick. Position and gap measurements are rounded individually to the nearest integer micrometer. The optimizer maximizes the negative of the integer loss *12E + 3H*. The table divides that loss by 12,000,000 for a weighted distance in meters. The spacing preference is a soft penalty and carries no safety guarantee.

| Policy | Slow carts | Terminal error sum (m) | Sum of time-mean gap shortfalls (m) | Weighted loss (m) | Reduction to optimum |
|---|---:|---:|---:|---:|---:|
| All fast | 0 | 7.301028 | 0 | 7.301028 | 39.47% |
| All slow | 64 | 5.803778 | 0 | 5.803778 | 23.86% |
| Independent switches | 19 | 3.547912 | 0.743930 | 5.779702 | 23.54% |
| Best of three local searches | 36 | 3.963934 | 0.230266 | 4.654733 | 5.06% |
| Joint optimum | 42 | 3.555625 | 0.287833 | 4.419124 | — |

The independent rule switches every cart whose isolated change improves the all-fast plan. Each local search repeatedly takes the single flip that most improves the current score, stopping at a local optimum. The three starts are all fast, all slow and the independent plan. All policies use the same objective. The joint optimum differs in six decisions from the best local search. It accepts larger spacing costs in exchange for smaller deadline errors. Compared with the independent plan, the tradeoff reverses.

## What was checked

There are 2⁶⁴ possible plans. The experiment **does not enumerate them**. The short horizon keeps the actual dependence of any one reward local, even though all carts belong to one connected sensor graph. A verification failure, a wider reward scope or a budget overrun stops the program.

1. **Compile conditional states and scores.** Recording consumed 1,920 cart updates and compilation another 6,380. The largest local transition condition fixed four bits. A reward row fixed at most three. The representation used 3,193 state rows and 3,117 reward rows. The frontier cap was 128 contexts and the compilation call limit was 60,000.
2. **Check the representation.** The independent [Python verifier](../kinetape/verify.py) checked disjoint partitions and replayed each reachable local input scope using all-pairs range checks. It made 9,776 additional calls under a separate 60,000-call limit. The argument uses induction on ticks, conditional on deterministic local dynamics, the supplied controls and the same MuJoCo implementation.
3. **Check connectivity and scope.** Bounding every supported position at every control frame gave an adjacent longitudinal separation of at least 0.419 m and an adjacent range of at most 0.821 m. Thus every adjacent pair stayed in sensor range at the sampled frames. The script also checks that each cart's reward rows only depend on its bit and the preceding two bits. These bounds are specific to this model and horizon.
4. **Reconstruct local costs independently.** Eight uninterrupted native runs repeat the eight possible three-bit patterns along the line. Every contiguous window of three decisions then sees every local setting once. The script computes losses from the native positions without the reward callback and checks every local table entry against the verified representation. Across these runs and three more representative masks including the optimum, 21,824 packed cart snapshots matched byte for byte. These native rollouts share the physical model and control rule with the compiler.
5. **Cross-check optimization and attribution.** A separate dynamic program retains the cheapest prefix for each possible pair of trailing bits. It found the same optimum as variable elimination at width three, mask `0xffff8e3f81fe1c1e` and integer loss 53,029,485. The script also computes Shapley values from all local permutations, adds the contributions of overlapping windows, and checks all 64 rational values against the compiled result.

All 63 adjacent pairs and all 62 consecutive triples had nonzero mixed finite differences in the loss around the all-fast assignment. Each third-order difference was 26,613 integer loss units, equivalent to 2.218 mm in the weighted objective. This is a concrete case where dropping three-way terms changes the score. The short-range structure also makes a specialized chain solver practical once the local cost tables are known.

The 8,300 calls cover recording and compilation only. Verification and continuous rollouts add work. The stage timings are single-run measurements. The result gives an exact optimum for this finite action menu and quantized objective. Longer horizons and denser interactions can change the dependency width and computational cost substantially.
