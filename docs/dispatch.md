# One platoon, 100 dispatch profiles

How often does the advantage in the [64-cart experiment](mujoco-64.md) survive a change in the carts' delivery targets? With 100 fresh target profiles, joint optimization improved the synthetic objective in all 100 comparisons with independent decisions and 98 of 100 comparisons with three-start local search. The latter matched the optimum twice.

**The sweep varies goals on one physical instance.** It tests sensitivity to the dispatch list. It gives no estimate of performance across new layouts, vehicles, controllers, time horizons or real robots.

## Reproduce

Use the [MuJoCo setup](mujoco.md) and run the [sweep](../examples/dispatch_sweep.py) from the repository root.

```sh
python -m examples.dispatch_sweep
```

The [JSON results](../results/dispatch.json) retain all 100 profiles, with the 64 target advances, chosen masks, integer losses, weighted distances and independent dynamic programming result for each. The generator is NumPy PCG64, restarted for each seed from 3000 through 3099 inclusive. Each target advance is an integer number of micrometers from 145,000 through 390,000 inclusive, sampled uniformly. No seed was discarded.

The original setup stays fixed. All 64 carts run in one connected sensor graph for 18 warmup ticks followed by 12 decision ticks. Each cart requests 0.8 or 0.3 m/s during that window. The cost is the sum of absolute deadline position errors plus three times the sum of each follower's mean shortfall from a preferred 0.60 m center gap. All comparisons use integer losses before display rounding. The units and controller are detailed in the [original task](mujoco-64.md).

## Policy comparison

The independent policy activates each speed reduction that improves the all-fast plan when tried alone. The local method takes the best strictly improving one-bit flip until none remains, starting separately from all fast, all slow and the independent policy. It keeps the best final score. Joint optimization uses exact variable elimination, with a peak width of three on every profile.

| Weighted loss across profiles (m) | Minimum | Median | Maximum | Mean |
|---|---:|---:|---:|---:|
| Independent switches | 4.6458 | 5.7675 | 6.6129 | 5.7561 |
| Three-start local search | 3.8638 | 4.7350 | 5.4494 | 4.7281 |
| Joint optimum | 3.7974 | 4.5942 | 5.1274 | 4.5580 |

For each profile, the relative reduction is the baseline loss minus the optimal loss, divided by the baseline loss. The mean below averages these individual percentages. A win means a strictly smaller integer loss for the joint plan.

| Baseline | Wins | Ties | Losses | Minimum | Median | Maximum | Mean |
|---|---:|---:|---:|---:|---:|---:|---:|
| Independent switches | 100 | 0 | 0 | 6.99% | 20.96% | 35.47% | 20.59% |
| Three-start local search | 98 | 2 | 0 | 0.00% | 2.94% | 10.20% | 3.49% |

The local search tied on seeds 3020 and 3023. Its largest gap was on seed 3097. The independent policy's smallest and largest gaps occurred on seeds 3052 and 3088 respectively. With the same finite action menu and objective, a correct optimum cannot lose to a feasible baseline. The informative quantities are the frequency of ties and the size of the gaps.

## What gets reused

The target positions affect only the terminal loss. For any given set of speed commands, the target list has no influence on the physical transitions or spacing penalties. The script compiles the conditional states and spacing terms once. For each new list it adds a terminal penalty to each cart's conditional final-position rows and optimizes the combined terms. This reuse would need to be reconsidered if new targets also changed the feedback controller.

Recording used 1,920 cart updates and compilation used another 6,380. The counter recorded **zero extra physics calls** in the 100-profile scoring and planning loop. Repeating exactly the same recording and compilation for every profile would require 821,700 additional cart updates by arithmetic. That figure is an illustrative work count. The script never ran 100 competing recompilations.

In the recorded macOS arm64 run, recording and compilation took 3.14 seconds together. The 100-profile loop took 11.92 seconds including the baselines and independent cost checks. Its measured components included 0.077 seconds for target updates, 1.54 seconds for exact planning and 9.95 seconds for the three local searches per profile combined over all profiles. The Python implementations have different overheads. These are single-run timings without a speedup claim.

## Independent checks

* The local verifier made 9,776 further physical calls to audit the shared conditional states and spacing rewards. The sweep checks that the support of every terminal state and spacing reward fits the appropriate three-cart window.
* Eight uninterrupted MuJoCo runs cover all local three-bit assignments through repeating patterns. They provide separate conditional tables of final positions and spacing penalties. A chain dynamic program recomputed the optimal integer loss on **every profile**. The same native tables also checked each of the three reported policy losses.
* The optimal masks for seeds 3000 and 3099 were replayed directly with persistent MuJoCo state. Every packed frame matched byte for byte, with integer losses of 52,968,780 and 55,122,687. Together the eight coverage runs and two spot checks consumed 19,200 additional cart updates. These runs share the original model and controller. They check implementation consistency within that simulation.
