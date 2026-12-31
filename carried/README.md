# Loaded identification · Learn the springs while supporting the plate

[Launch the interactive study](https://artificialzeng.github.io/KineTape/results/carried.html?lang=en) · [Six-page research note](loaded.pdf) · [Proof](THEORY.md) · [Protocol](protocol.md) · [中文](../docs/carried.zh-CN.md)

[![Four sensing windows on a loaded platform and paired standby outcomes](../docs/carried.png)](https://artificialzeng.github.io/KineTape/results/carried.html?lang=en)

A plate stays on a grid of mechanically coupled actuators. Each tip takes a turn carrying the load. At that instant its apparent resistance includes an unknown reaction, so we throw away its effort reading. Four groups exchange the payload and reveal the new stiffnesses from the other channels. No empty calibration fixture, external force transducer or learned policy is used. The method assumes known mechanics apart from a grid of ground and coupling stiffnesses.

## Three sharp static budgets

Assume an open L by L grid, sufficiently large to support the specified center of mass. Each site has one vertical degree of freedom and must be scheduled to carry at least once. A query specifies all positions at once and returns the free channels. The theorem treats exact command positions and worst-case errors in those readings.

| Budget | Achievable | Reason for the lower bound |
|---|---|---|
| Poses | Four | Three leave fewer equations than unknowns once contact rows are removed |
| Height levels in four poses | Three for uniform stability | A two-level schedule has near-invisible perturbations on growing arrays |
| Independent retained scalars | 3L² − 2L | One diagonal per site and one coefficient per undirected edge |

The [minimal decoder](minimal.py) separates four-edge subproblems and spends exactly this budget. Each pad follows some permutation of 1, 1/2, 0, 0. In a 19×19 open example the [algebraic check](data/certificate.json) recovered 1,045 unknowns from 1,045 scalars. The proof also shows why infrequent use of the intermediate level is insufficient. A controller returning six specified compensation plans can be inverted back to its stiffness model.

The dynamic trials use the [signed, redundant variant](code.py), with better local noise gain. This distinction matters. Four time windows contain many raw position readings, and the proof of optimality does not extend to arbitrary history-dependent sensing.

## Experiments

[Full results and limitations](RESULTS.md) · [60 layout records](data/cases.json) · [Aggregate metrics](data/summary.json) · [Flat standby pairs](data/guard.json) · [Corner standby pairs](data/corners.json)

A free rigid plate sits on a platform already supporting it at a 12 mm lift. We alter every ground and existing link, including adjacent links. A position servo operates during the scan. The estimator uses only the motor commands and position samples in four 64 ms windows, plus the physical priors. Discrete summation by parts avoids numerical differentiation of encoder noise. On completion we switch to a feedforward sequence for four exchanges. We score every millisecond, including warm-up, and archive failures. See [the implementation](trial.py) for the separation between estimator and evaluator.

- **48 ramps.** All 48 updated trials passed. Both the stale model and a model with exact new links but old grounds passed zero. The updated median peak task height error was 0.03781 mm. The true model gave 0.00780 mm.
- **12 instantaneous changes.** All 12 updated continuations passed. Four platforms briefly lost all support before estimation, so only eight complete trials passed.
- **40 new pairs, all pads level.** Under the first alternative 12/40 complete trials passed, versus 29/40 with the reference stance. Removing strain in each link made link changes invisible and did not ensure continuous contact.
- **40 further pairs, four corners.** With the four corners carrying the plate and other tips 0.10 mm below it, 40/40 passed versus 28/40 in the paired reference. The lowest sampled total support was 4.639 N. The jump time was hidden within a standby interval. Each alternative had a fresh cohort. The two alternatives are not paired with one another.

The two standby studies were designed sequentially in response to failures. The commits before the three respective experiments are `6b439c9`, `5127ad7` and `f815a9d`. The initial outcomes are preserved in `6a391d4` and `63e10fe`. No trial evaluates a change mid-handoff. This is simulation evidence, with no guarantee of hardware safety, controller latency or priority.

### Reproduction

The [offline viewer](../results/carried.html) is self-contained. The supplied evidence needs no numerical rerun. For a fresh independent run, use CPython 3.12 from the repository root.

~~~sh
python -m pip install numpy==2.6.0 mujoco==4.2.0
python -m carried.certificate
python -m carried.batch build/carried
python -m carried.guard build/carried
python -m carried.guard build/carried --corners
~~~

Rebuild the viewer from the shipped records with `python -m carried.page`. The PDF uses `python -m carried.paper` with Pandoc and a full TeX Live installation. The experiment is a research subdirectory and does not require installing the Rust extension.

[First ramp](data/trace-62000.npz) and [first step](data/trace-62048.npz) store the four pose matrix P, actual noisy means X, masked observations Y with NaN for erased rows, old, recovered and true stiffness matrices, and the scan and four continuation tracks. Every fifth tick stores seconds, signed height error in mm, tilt in degrees, contact count, peak absolute command in N, total normal force in N, seven free-body coordinates (position in m and scalar-first quaternion), 64 pad displacements in m and 64 contact flags. Contacts and loads are scoring channels. The reported peaks use every tick.

### Supporting research notes

Ten separate subproblems were investigated. These [workstream records](data/workstreams.json) report requested settings and metadata fallback warnings. The notes are exploratory, and several address alternative designs under different assumptions. They are independent of the main four-edge proof.

[Common-code obstruction](notes/01_full.md) · [Geometric height coding](notes/02_frame.md) · [Erasure criterion](notes/03_hypergraph.md) · [Support hulls](notes/04_convex.md) · [Offsets](notes/05_drift.md) · [Pose errors](notes/06_tolerance.md) · [Force bounds](notes/07_effort.md) · [Hidden ports](notes/08_zeros.md) · [Residual test](notes/09_diagnostic.md) · [Virtual static readings](notes/10_timing.md)
