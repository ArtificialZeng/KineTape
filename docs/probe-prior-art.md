# Can a fleet reveal a fault through one count stream?

The observer receives a synchronized time series of counts of carts above a speed threshold. The controller can address individual carts, and the decoder knows the assignment of probes to carts. This distinction matters. A count has no ID field, yet the experiment deliberately makes identities recoverable. It provides no privacy guarantee.

## Closest prior work

| Prior result | Consequence for this experiment |
|---|---|
| [Combastel, Zhang and Raka, IFAC 2011](https://skoge.folk.ntnu.no/prost/proceedings/ifac11-proceedings/data/html/papers/1690.pdf) studied multiplicative actuator faults under sufficient excitation. A numerical distillation-column example uses one distorted, noisy sensor to diagnose three actuator faults. | A single sensor and many possible actuator faults have precedent. |
| [Emad and Milenkovic, pp. 15–16](https://arxiv.org/pdf/1210.2484#page=16) give the error-correcting quantitative group testing criterion for sums of columns. [Li and Wang](https://arxiv.org/abs/2101.12653) study adversarially bounded additive noise with partial recovery. | Counting tests, combinatorial identification and distance-based correction all predate this project. An arbitrary wrong sample and bounded error at every time are different noise models. |
| [O'Keeffe et al., 2018](https://www.frontiersin.org/journals/robotics-and-ai/articles/10.3389/frobt.2018.00131/full) use behavioral discrepancies and targeted diagnostic tests. An assessing robot approaches a suspected robot and asks it to stop. [Clemente and Feletti, SAND 2025](https://doi.org/10.4230/LIPIcs.SAND.2025.10) study crash detection and identification in anonymous mobile-robot models. | Fault identification in swarms has precedent. Key distinctions here are the count-only observer, individually addressed controls, and continued motion during diagnosis. |
| [Ni et al., 2026 preprint](https://arxiv.org/abs/2606.19590) optimize probes to distinguish finite fault models through separated reachable outputs. Their examples include a physical differential-drive robot and explicit uncertainty and safety constraints. | Active discrimination through designed inputs is established. Finite simulation checks alone do not give continuous uncertainty coverage or a physical safety guarantee. |

## The discriminating test

For a fixed schedule let C(S) be the entire count trace for fault set S. A calibrated additive predictor uses the healthy trace and all one-fault traces. Its two-fault prediction is C({i}) + C({j}) − C(∅). Measure the residual against C({i,j}) under identical controls. Report how often interaction changes a trace **and** how often it changes the diagnosis. If all residuals vanish, the additive model already captures this experiment.

A strong comparison holds the observation times, speed envelope and command budget fixed. Compare a common command, randomized balanced schedules and a schedule selected for separation under the additive model. Evaluate each through the same closed-loop simulator. Count the minimum separation and ambiguous hypotheses, including the healthy case. Measure actual travel and spacing separately. Equal commanded speeds over time need not imply equal physical progress.

For arbitrary substitutions at up to e sample indices, a minimum pairwise Hamming distance of at least 2e+1 suffices by the triangle inequality. Compare traces across all allowed nuisance settings for **different** fault labels when those settings are unknown to the decoder. A same-setting check certifies only that setting. Timing shifts, unlisted failures, new initial conditions and untested sensor errors need separate evidence.

The research question is whether interaction-aware probes can preserve identifiability under these operational constraints when additive designs fail. This targeted review establishes substantial overlap. It cannot establish priority.

## Shared inputs and spatial assignment

The lane ordering adapts the [Williams design](https://search.r-project.org/CRAN/refmans/crossdes/help/williams.html) for balanced first-order carryover. Here, adjacency runs across vehicles in space. [Becker and colleagues](https://swarmcontrol.ece.uh.edu/wp-content/papercite-data/pdf/2017beckermicrochapter.pdf) study breaking symmetry in control with shared inputs. [Nagel et al.](https://www.sciencedirect.com/science/article/pii/S2405896318323826) study fault isolation and relative measurements in linear heterogeneous networks. These are precedents for the ingredients. The [experiments](probes.md) test a specific combination of repeated commands, lane order, following dynamics and one thresholded count per slot, with explicit sampling bounds for the resulting histories.
