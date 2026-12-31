# Which spring should move next?

[Interactive study](https://artificialzeng.github.io/KineTape/results/ask.html?lang=en) · [Two theorems and synthesis proof](THEORY.md) · [中文](../docs/ask.zh-CN.md) · [Experimental protocol](protocol.md) · [All records](data)

A loaded array must transfer a plate and then lift it on three supports. Moving two linked pads together can hide the stiffness of their spring. Advancing one member of a pair during the required stroke exposes it. Which pairs are worth separating, and when is the machine ready to act?

[![The shared support routes a measurement to one local spring](../docs/ask.png)](https://artificialzeng.github.io/KineTape/results/ask.html?lang=en)

The [previous study](../choice/README.md) measured on a fixed schedule, then selected supports. Here each sensing decision can change the remaining motion. On a designed family we can prove both a separation from fixed orders and a difference between **choosing a support** and **computing its nominal forces**. We also give a general method to decide if two exact reads suffice, and test the resulting policies with bounded noise in MuJoCo. No policy training is used.

## Two results that can be checked without a simulator

- At each of $m$ stations there is a calibrated reference triangle and a triangle with one uncertain local term. All share a support with unknown elasticity. The first reading identifies at most one local spring worth testing. Any fixed order, even with early stopping, needs $m+1$ individual reads in the worst case. The optimal adaptive policy needs two. For eight stations this is **2 versus 9**.
- Remove all references. In the equally spaced model two reads still suffice for choosing a station. On some inputs every policy needs **three** to also report the nominal forces with componentwise error below the reversal margin $\delta$. For individual exact reads and independent uniform inputs, the minimum mean number is $2+(1-\epsilon/\delta)^2/6$ for allowed excess $0\le\epsilon<\delta$. A [short policy](frontier.py) attains the minimum separately on each input. [Change the tolerance](https://artificialzeng.github.io/KineTape/results/ask.html?lang=en#third).

These results concern worst-case correctness on an interval box, a finite action menu and a specified sensor interface. Group probes or direct feedback can change the answer. The second result prices reporting the nominal forces before execution. It does not constrain all possible successful controllers.

## What the machine sees

An incoming pad can advance 5.16 mm of its existing 12 mm rise early. Its mate catches up while other pads support the plate. One such split gives the planner an extra 32 ms reduced effort window on one free pad with associated encoder readings. A pair costs one read even when several pairs advance together. This metric excludes ordinary feedback, common windows and all computation. Commands remain monotone and retain the same path length. The exchange takes 2.304 s in all arms here, including time reserved for sensing. The earlier [transfer](../transfer/README.md) took 1.280 s. We did not demonstrate a speedup.

Planner noise is bounded at 2 µm for encoders and 10 mN for reduced effort. The servo uses exact pad positions and velocities. Dynamics, allowable motion profiles, stiffness ranges and change times are supplied. There is no simulated decision latency. The final target is a level plate with selected pads at 18 mm and idle pads held at zero. **Excess** measures how much the largest absolute static motor command exceeds the best in the same eligible menu. A certificate bounds that excess from available observations. An exact match here allows $10^{-9}$ N numerical tolerance.

A full simulation pass separately requires height error at most 0.1 mm, tilt at most 0.1 degree, positive total normal reaction and command magnitude at most 45 N, scored at 1 ms steps. Incoming pads must remain clear through sensing and specified contact sets must match at the exchange and delivery checkpoints. Static certificates do not guarantee transient safety.

## A. Does the next movement depend on the reading?

[24 paired layouts](data/cases.json) · [Summary](data/summary.json) · [Policy](policy.py) · [Paired runner](batch.py)

Each 12×12 lattice has 36 candidate tips, one per incoming horizontal pair. Missing links are allowed. Eligibility includes a 40 mm center-of-mass margin, three grid steps of separation, 0.36 N minimum support force and a reflected-mass screen below $14/15$ kg. This last screen is a heuristic. The controller knows two common windows per candidate, 72 per world. Within each pair of worlds the state, readings and noise history through 336 ms are identical. Only the internal incoming springs then change differently. Six slots allow 2, 3, 4, 6, 9 and 12 splits. Identical motion prefixes are shared. All 24 layouts had candidates.

| Policy across 48 worlds | Extra splits | Certified within 0.40 N | Within 0.40 N in hindsight | Exact best | Worst excess (N) | Dynamics passed |
|---|---:|---:|---:|---:|---:|---:|
| No split | 0 | 2 | 21 | 10 | 3.88284 | 48 |
| Fixed priority, early stop | 474 | 48 | 48 | 46 | 0.06052 | 48 |
| Reorder after each slot | 410 | 48 | 48 | 47 | 0.01597 | 48 |
| All existing pairs | 1,492 | 48 | 48 | 48 | 0 | 48 |

The adaptive heuristic favors the most promising triangles by lower cost, then their most expensive tips by upper cost. Both early-stop methods use the same minimax certificate. Reordering saved **13.50%** of splits against frozen priority and **72.52%** against full coverage. It used fewer splits than frozen priority in 12 worlds, the same number in 34 and more in two. Two worlds required no split. The largest adaptive bound was 0.37752 N. All logged intervals contained the corresponding true diagonals, with minimum slack 4.22 N/m.

Of the 24 pairs, 20 changed their query sequence, 13 changed length and 12 chose different pads within a round reached by both. These categories overlap. In [pair 78000](https://artificialzeng.github.io/KineTape/results/ask.html?lang=en&seed=78000), both started with pads 10 and 126. One then advanced 34, 36 and 141, the other 36, 131 and 141. Across 192 method instances there were 179 distinct simulated continuations. The mean positive mechanical work of the exchange was 1.97734 J without splits, 2.00166 J for fixed priority, 1.99893 J for adaptive and 2.03959 J for full coverage. The saving relative to full coverage was **1.99%**.

## B. Does the two-read rule survive simulated motion?

[50-pad fixture](fixture.py) · [64 cases](data/stations.json) · [Summary](data/station_summary.json)

A separate purpose-built geometry has eight stations, 16 allowed triangles and nine unknown couplings. Ground terms are calibrated. With forces in N, $p_j=6.9-0.6j$, $q_j=10+0.6j$, $g\in[2.9,11.3]$, $x_j\in[-0.20,0.20]$. The tolerance is 0.15 N. The [analytic rule](route.py) reads the shared pair and at most one local. The control reads all eight locals in parallel after the same first measurement. Both reserve the same time. The fixed-order lower bound is analytical.

| Input design | Adaptive / full reads | Exact best, each arm | Passed, each arm | Worst adaptive excess (N) |
|---|---:|---:|---:|---:|
| 16 constructed switches | 32 / 144 | 16/16 | 16/16 | 0 |
| 48 uniform continuous | 84 / 432 | 45/48 | 48/48 | 0.02142 |
| Combined | 116 / 576 | 61/64 | 64/64 | 0.02142 |

Twelve runs stopped after the shared pair. Both arms certified all 64 decisions, with worst bound below 0.14266 N. Adaptive sensing used **79.86% fewer** pair reads. Mean positive exchange work fell from 1.09807 to 1.08793 J, about **0.92%**. A development controller missed the height limit at 0.149 mm. The scored fixture uses partial elastic feedforward plus PD. It checks that every unused spring has zero commanded strain throughout delivery.

## C. Can the controller infer the order from an anonymous menu?

[The compiler](synthesis.py) receives integer offsets and intervals for a finite menu of maxima. It knows neither the support names nor the geometry. It enumerates all cells needed to decide whether some policy works throughout the continuous domain in at most two noiseless reads. A failure excludes this depth for the specified requirements. It makes no claim about optimal deeper trees. Clipping bounded noisy estimates gives a separate excess guarantee.

1. **Offline replay.** In ten permutations the solver recovered the shared term in each possible ID position. A compiled 85-cell table matched the full-read action on all 64 previously logged cases, with 52 local requests and 12 stops. These are [reused records](data/anonymous.json).
2. **Fresh deployment.** Delete stations down to a random 5–8, shuffle item IDs and actions, and perturb the reference costs by up to 0.09 N. Compile before constructing the plant. On [12 menus with references](data/heldout_summary.json), all permitted selection and nominal force acquisition in two reads. All passed with 18 total reads. On **12 without references**, two reads could guarantee the decision on all 12 menus, but the solver ruled out complete force acquisition at that depth on every menu. The deliberately conservative fallback read all 93 relevant terms. All passed and 11 achieved the exact best. [Records](data/heldout.json).
3. **Commit, then fill the missing force.** On [24 fresh no-reference menus](data/complete.json), allow at most one deferred term. Once selected, the action cannot change. The compiler accepted all 24. Fifteen requested a deferred measurement, eight used three reads in total and the others used two. This consumed **56 reads across 177 relevant terms**. Full measurement here is a count of available terms. No additional baseline trajectories were run. [Summary](data/complete_summary.json).

| Deferred batch | Reads / relevant | Needed a third under this policy | Certified and passed | Exact best | Worst excess (N) |
|---|---:|---:|---:|---:|---:|
| 12 selected crossings | 30 / 91 | 6 | 12 | 12 | 0 |
| 12 continuous draws | 26 / 86 | 2 | 12 | 11 | 0.000533 or less |

The first attempt at the deferred run aborted because only two sensor noise rows were allocated. [The fix](https://github.com/ArtificialZeng/KineTape/commit/53d3750) added a third while preserving the existing rows and the scoring rules. The equally spaced optimal mean in the theorem is a subsequent derivation under different assumptions.

## Context and limits

[Learning On The Job](https://arxiv.org/abs/2510.20483) already integrates identification with task execution. [RSS 2025 work on payload identification](https://www.roboticsproceedings.org/rss21/p121.pdf) gives parameter bounds and robot experiments. [Minimax elicitation](https://www.cs.toronto.edu/~cebly/Papers/minimax-abs.html) and [optimization under explorable uncertainty](https://arxiv.org/abs/2010.03517) provide related ways to decide what to ask. Our narrower contribution is a balanced contact construction, a per-input price for supplying nominal forces, and a depth-two synthesis procedure exercised during loaded transfers. These are conceptual comparisons. No cross-paper performance ranking or priority claim is supported.

The menus, force objective, observation interface, tracking controller and available profiles remain engineered. The lattice order is heuristic. The fixture is deliberately structured. No hardware validation, external preregistration or independent replication has been performed. A useful next test would hide the coupling graph and allow the controller to trade acquisition time against error on actual hardware.

## Reproduction

Use Python 3.12 and the [tested package versions](../requirements-tested.txt) from the repository root. The compiler and the pointwise policy alone need only the standard library. Open [the self-contained page](../results/ask.html) in a browser for a no-install view. Simulation files include the full outcome tables. To regenerate them in a separate directory run

```sh
python -m pip install numpy==2.6.0 scipy==1.18.1 mujoco==4.2.0 pytest==9.2.0
python -m pytest -q tests/test_ask.py
python -m ask.batch scratch/ask
python -m ask.stations scratch/ask
python -m ask.heldout scratch/ask
python -m ask.complete scratch/ask
```

`python -m ask.anonymous` reads the committed station records and writes `ask/data/anonymous.json`. `python -m ask.page` embeds the committed paired lattice histories into `results/ask.html`. The [protocol](protocol.md) records the order of internal design decisions and follow-ups. [Ten topic notes](notes) explore alternative settings, including observability, ties and work. They are exploratory derivations. The [CLI record](data/workstreams.json) lists requested settings and metadata warnings. It does not attest to the backend model.
