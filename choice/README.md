# Which three supports? · Choosing contacts after a handoff

[Interactive comparison](https://artificialzeng.github.io/KineTape/results/choice.html?lang=en) · [中文](../docs/choice.zh-CN.md) · [Theory and proofs](THEORY.md) · [Frozen comparisons](protocol.md)

[![Two different supports on the same plate](../docs/choice.png)](https://artificialzeng.github.io/KineTape/results/choice.html?lang=en)

A loaded machine has to pass a plate from one set of pads to another. We let the machine sense its own response during that motion. Only **after** the exchange does it receive the list of pads available for a new lift. It selects a support triangle, computes its load distribution and commits once. The former [One Transfer](../transfer/README.md) experiment specified four contacts and tested an open-loop continuation. This experiment supplies no triangle and keeps feedback on for all methods.

## What the machine needs to know

A checkerboard makes every neighbor of a moving pad a holder. Two short free-response windows give one slope per pad. The slope is the diagonal of the elastic matrix in the ideal model. No edge reconstruction or policy training is needed for selection. The initial holding effort still uses the old model.

With three sufficiently separated contacts, at height 18 mm the worst static motor command is the largest of **0.018 × slope + load share** over the three chosen pads. This ranks even goals disclosed after sensing. Individual spring forces can remain ambiguous. On an intact 12×12 grid there are 121 independent cycle directions hidden in ideal unbiased data. The actual simulated grids have some missing links.

[The proof](THEORY.md) gives an exact cycle test for universal peak observability with more general support sets. [A nine-pad counterexample](notes/01_adjacent.md) has identical ideal handoff observations and opposite optimal choices. Run [the fixture](cycles.py) to see peak pairs (5,6) and (6,5). One profile per side suffices for this decision under separation. Three profiles in the earlier study concerned stable recovery of the whole body, a different objective.

## Final paired comparison

32 initial 12×12 layouts each undergo two independent stiffness changes. Both siblings face the same payload and task. Each of the 64 resulting worlds supplies between 1,036 and 4,086 screened triangles. All methods below share the same trajectory template and position feedback, with the **old** diagonal as the lift increment. Only the triangle selection uses the information in column one.

| Selection | Complete pass | Static optimum | Within 0.1 N | Mean excess | Mean hold | Mean delivery peak |
|---|---:|---:|---:|---:|---:|---:|
| Prior diagonal | 64/64 | 2/64 | 3/64 | 1.8482 N | 12.397 N | 14.989 N |
| Low window and old ground | 64/64 | 22/64 | 31/64 | 0.3549 N | 10.926 N | 14.896 N |
| Two free windows | 64/64 | 63/64 | 64/64 | 0.00015 N | 10.574 N | 14.890 N |

The optimum is determined by enumerating eligible, inertia-screened triangles with the actual post-change diagonal, using a tolerance of 1e-9 N. The sole miss costs 0.00968 N (pair 77000, change A, the default interactive view). The excess is static. Hold is the mean maximum absolute command in the last 50 ms, averaged across deliveries. Delivery peak takes the maximum over the full 1.2 s after handoff. The hold reduction versus prior was **14.70%**, with 62 lower and two equal values. The reduction in mean delivery peak was **0.66%**. No energy savings were measured. The one-window comparison reduces the incremental hold advantage to 3.22%.

- **Can a fixed choice match this?** The measured plan changed across 31 of 32 sibling pairs. In 30 pairs no single screened triangle was within 0.1 N of both optima. Even the best shared decision per pair with access to both truths in hindsight incurs mean excess of 0.759 N averaged over pairs. This bounds policies that commit to a common choice before observing the change. A hand-written algorithm using fresh feedback is outside the bound.
- **Does the reading belong to this body?** Swapping the two estimates within each pair raised mean static excess to 3.409 N. This comparison uses static costs only.
- **Does the inertia screen deserve credit for success?** The unscreened selection also passed 64/64 in this cohort, with lower mean hold of 10.499 N. Restricting the set raised the true static optimum by 0.075 N on average. Continuing integration for the screened selection passed 64/64 as well. This cohort shows no pass-rate gain from either change. Across five arms there were 240 distinct deliveries. Identical continuations were reused 80 times. The 32 layouts, not the arm counts, are the independent design units.

[All screened records](data/screen.json) · [Summary](data/screen_summary.json) · [Code](screen.py) · [Triangle enumeration](select.py)

## How the failures changed the design

**Initial paired test.** In a separate 32-pair study at 9×9 and 12×12 with ongoing position integration, geometry alone, prior, one-window and two-window selection passed 62, 61, 60 and 61 out of 64, respectively. The two-window method found 63 static optima. Three optimal picks failed dynamically. Among 219 distinct deliveries the eight misses all had high reflected inertia. Fifteen high-inertia deliveries succeeded. The split was examined after seeing the failures. [Records](data/pairs.json) · [Summary](data/summary.json) · [Experiment](batch.py)

**Prospective controller change.** On 48 new 12×12 arrays, continuing integration with the measured pick passed 37/48. Freezing the integral after clearance and applying an incremental lift compensation passed 46/48 with either old or estimated slopes. Using the prior pick with measured compensation passed 48/48. Two measured picks still failed (76036 and 76037). This motivated filtering narrow triangles by the largest reflected inertia. The [linear analysis](THEORY.md) yields a conservative threshold of 0.933 kg in an idealized continuous fixed-contact model. There is no corresponding guarantee for the simulated discrete contacts. [Records](data/hold.json) · [Summary](data/hold_summary.json) · [Experiment](hold.py)

Commits d164673, 65e49b6 and 0ac4e4b froze the successive comparisons. These development checkpoints are internal. None was externally preregistered or independently replicated.

## What remains hand-written

- The pad lattice, bipartite partition, plate mass and center of mass, tip mass and damping, 40 ms change interval and linear elastic family are supplied. Existing links change strength. The decision estimator receives no link list. Initialization uses pre-change holding commands computed from the old matrix.
- Every pad has one monotone commanded 12 mm stroke in a 640 ms half. In normalized time the motion is a quintic smoothstep composed with itself, reversed for retraction. Read only two 32 ms windows per free pad at 160 and 448 ms in the rising orientation. Suppress effort samples while holding. Estimate elastic effort by discrete summation by parts. Use ±2 µm uniform encoder noise and ±10 mN effective effort noise per window. The servo has exact position and velocity. Real tracking makes the slope formula approximate.
- The eligible mask is sampled after the exchange. A valid triangle must have pairwise Manhattan separation of at least three grid steps, projected center at least 40 mm inside each edge and each load share at least 0.36 N. Mask restrictions apply to final supports. Enumerating triples takes cubic time in the number of eligible pads. No time is charged to simulated motion for computation.
- Recruitment, pressure transfer, clearance, lift and hold are specified phases of 240 ms each. Pass requires at most 0.1 mm height error and 0.1° tilt, positive total support, commands within 45 N, clean observation windows and exact contacts at prescribed boundaries. Score at 1 kHz. Contact forces and IDs are for evaluation. The controller cannot invent an extra contact, alter the phase order or replan after committing.
- The results are MuJoCo simulations of one mechanism family. The metric ranks the maximum absolute motor effort at the intended static hold. It does not search for arbitrary motions or new goals.

## Nearby research

The goal of collecting information needed for a task is established in [task-optimal exploration](https://proceedings.mlr.press/v139/wagenmaker21a.html) and [data informativity](https://www.math.rug.nl/~trentelman/psfiles/Data-driven.pdf). [Online safe identification](https://roahmlab.github.io/OnlineSafeSysID/) has hardware evidence and uncertainty bounds. [STOCS](https://www.roboticsproceedings.org/rss19/p044.html) jointly optimizes trajectory and contacts over richer manipulation modes. [Continuous self-modeling](https://pubmed.ncbi.nlm.nih.gov/17110570/) and [rapid embodiment adaptation](https://arxiv.org/abs/2608.01506) demonstrate changed behavior on physical robots. These are related research lines. We have no matched performance comparison to their systems or claim of priority. The specific contribution tested here is a decision rule, an observability boundary and a paired counterfactual evaluation for one loaded lattice.

## Reproduction

From the repo root on CPython 3.12, run the commands for the desired study. The web view uses the supplied observations without resimulation.

~~~sh
python -m pip install numpy==2.6.0 scipy==1.18.1 mujoco==4.2.0 pytest
python -m pytest tests/test_choice.py -q
python -m choice.cycles
python -m choice.batch build/choice
python -m choice.hold build/choice
python -m choice.screen build/choice
python -m choice.page
~~~

The JSON records include the two window arrays (normalized position and reduced effort per site in each), scoring diagonals, old model information, eligibility, selected contacts, pressures, held and peak commands, and pass details. Pad IDs are zero-based row-major. Empty candidate sets are recorded without redraw. No empty sets occurred. The web page contains rounded truth for visualization only.

Ten supplementary notes explore [adjacency](notes/01_adjacent.md), [local pruning](notes/02_admissible.md), [bounded errors](notes/03_interval.md), [feasible ranges](notes/04_sparse.md), [erased channels](notes/05_loss.md), [inertia and damping](notes/06_mass.md), [other graphs](notes/07_graph.md), [search](notes/08_search.md), [lift dynamics](notes/09_dynamic.md) and [floating tips](notes/10_resistance.md). They have separate assumptions. The [CLI metadata](data/workstreams.json) records requested settings and fallback metadata warnings. It cannot independently confirm backend model routing.
