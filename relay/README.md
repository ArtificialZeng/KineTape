# Relay · Four poses to calibrate, two to update

**Can a machine determine how to carry a load after its body changes, without fitting a policy?** We ask a narrower question with a provable answer. On a grounded grid of vertical actuators, how many simultaneous displacement fields give enough information for every future static support pattern?

[Research draft PDF](relay.pdf) · [Proof and assumptions](PROOF.md) · [Offline interactive replay](../results/relay.html) · [中文解读](../docs/relay.zh-CN.md)

[![Two poses after damage, paired MuJoCo replay](../docs/relay.png)](../results/relay.html)

Open the HTML file locally. Drag the time slider, switch controllers at the same instant or rotate the view. The replay uses the first layout of each batch. Each condition has 550 saved poses. The glass plate and sphere centers follow simulated geometry. The base and pistons are illustrative. Green indicates a recorded contact, including contacts with negligible pressure.

## Research claims

1. **There is a sharp cost to stability.** For fixed dimension d and growing open hypercubic grids, d+1 bounded full-field queries suffice and are necessary for exact noiseless spring recovery. Uniformly bounded worst-case amplification of Euclidean measurement errors requires exactly d+2. The lower bound covers arbitrary real, deterministic, adaptive probes. A single marker field resets long recurrences. The two-dimensional experiment uses a local four-mask Walsh decoder.
2. **A small set of actions contains the entire static model.** In two dimensions, six particular normalized compensation vectors determine all edge and ground stiffnesses. The calibration lower bound transfers to controllers required to return these forces. Separately, three affine stages are necessary and sufficient for a fixed-height static handoff between disjoint tight sets under the stated contact assumptions.
3. **The same number of measurements can give different diagnostic guarantees.** After ground drift and a matching of weakened edges, two stripe poses suffice to update a four-pose estimate given a loss margin. A square cycle can be invisible to these stripes. A second design rotates the two command signs by a quarter turn per diagonal. With exact measurements and a known old model, it certifies whether a matching explanation is possible against *all* nonnegative losses. Ambiguity remains within general losses. The proof gives a noise counterexample.

These are model-specific author derivations. See [related methods and scope](PROOF.md#5-position-relative-to-existing-methods). The design uses training-free physical system identification and model-based feedforward control. It does not implement a learned JEPA, general recursive self-improvement, or a replacement for MuJoCo.

## Protocol and observations

A layout has 64 or 144 vertical 34 g pads with 8 N·s/m damping, on a 40 mm pitch. Ground stiffnesses are uniform over 125–275 N/m. Candidate nearest-neighbor tendons are independently absent with probability 0.13 and otherwise uniform over 60–245 N/m. The loaded trial uses a free six-degree-of-freedom plate of mass 0.70–1.15 kg and horizontal center-of-mass offsets up to 18 mm per axis. Payload parameters and balanced target pressures are supplied. Pad masses, damping, candidate adjacency, geometry and the unloaded zero are known.

A query imposes ±10 mm displacements on all pads in the unloaded simulation and obtains static holding forces from MuJoCo inverse dynamics. Independent uniform measurement errors lie within ±10 mN, giving a normalized error bound of 1 N/m. The protocol assumes position control and simultaneous force sensing. It does not simulate moving the probes into position, sensor bias, material hysteresis or unloading time.

The controller prepares a complete command sequence once. It advances passive pads in an internal mechanical model, including inertia and viscous damping, and interpolates driven positions and pressure targets with a quintic schedule. The plant receives no feedback corrections. There is a 250 ms lift, three 750 ms exchanges and a 250 ms hold, with a 1 ms native dynamics step. The task requires exact contact IDs at 0.25, 1.00, 1.75 and 2.50 s. After lift, absolute height error must stay within 0.1 mm of an 18 mm lift and tilt within 0.1°. Thresholds are experimental criteria, with no hardware safety claim.

### First batch · 48 layouts, 384 trajectories

Seeds 31000–31047 comprise 32 grids of side 8 and 16 of side 12. Data are [per layout](data/runs.json) and [two example traces](data/replay.npz). Entries below summarize post-lift per-trajectory peaks. The same layout and noise prefix are used across calibrated designs.

| Method | Pass | Median height error, mm | Worst height error, mm | Median tilt, ° |
|---|---:|---:|---:|---:|
| Mean model, no calibration | 0/48 | 3.732731 | 12.939292 | 1.816630 |
| Three signed poses | 48/48 | 0.025011 | 0.051792 | 0.015825 |
| **Four signed poses** | **48/48** | **0.016799** | **0.033021** | **0.008972** |
| Five signed poses | 48/48 | 0.013448 | 0.026332 | 0.006904 |
| Exact stiffness | 48/48 | 0.009747 | 0.017154 | 0.001810 |
| Four, direct force interpolation | 0/48 | 8.880691 | 9.349282 | 0.680460 |
| Four, staged static interpolation | 0/48 | 0.465117 | 0.989114 | 0.119149 |
| Four, then +10% ground drift | 0/48 | 1.057817 | 1.197950 | 0.081070 |

Three worked on these small grids. Five was more accurate than four by these medians. The instability theorem is asymptotic and worst-case. The last three rows isolate sensitivity to the command schedule and to changes after calibration. The stored entry-error field in the drift row refers to the original matrix before the imposed change.

### Damage batch · 24 new layouts, 48 trajectories

Seeds 42000–42023 comprise 16 grids of side 8 and 8 of side 12. After initial calibration, each ground stiffness is independently scaled by 0.82–1.18. A greedy matching weakens 16 or 36 existing couplings by 40–100%. No two changed edges share an endpoint. The smallest possible loss is 24 N/m, above the resolution threshold. Both controllers use the same dynamic command algorithm and are evaluated on the same damaged plant.

| Model | Pass | Median height error, mm | Worst height error, mm | Median tilt, ° |
|---|---:|---:|---:|---:|
| Stale | 0/24 | 2.72773 | 4.57586 | 0.98433 |
| **Updated with two stripes** | **24/24** | **0.01732** | **0.03381** | **0.01167** |

The decoder found all **544 changed edges** with zero extra reports. The ratio of the two median peak errors was about 158. [All cases](data/damage.json) · [paired traces](data/damaged.npz). This is model recalibration with the payload removed. No hardware was repaired.

### Exact diagnostic study

The [phase decoder](phase.py) is a separate protocol. With a 3×3 grid, binary unit edge losses and compensating grounds, [one exhaustive census](data/phase.json) recovered all 131 matchings and rejected all 3,965 nonmatchings. There were only 3,102 distinct transcripts across 4,096 inputs. Rejection does not identify arbitrary losses. The same file exhibits pairs of matchings whose maximum weight difference stays at one while the observation difference decays as 1/(L−1). The rotated design has no dynamic benchmark here.

## Reproduction

The shipped records and interactive replay require no simulation. For a new run from the repository root, use CPython 3.12 with the [tested pins](../requirements-tested.txt). The two batches use separate seeds. Write fresh records outside the frozen data folder.

~~~sh
python -m pip install numpy==2.6.0 mujoco==4.2.0
python -m relay.certificate
python -m relay.phase_witness
python -m relay.batch build/relay
python -m relay.damage build/relay
~~~

To rebuild presentation files from the included records, run `python -m relay.page` and `python -m relay.paper`. The PDF also requires Pandoc and TeX Live with pdfLaTeX, TikZ, newtx and Source Sans. Each NPZ row stores time in seconds, lift and signed error in mm, tilt in degrees, horizontal drift in mm, contact count, plate position in m, scalar-first quaternion, 64 pad displacements in m, then 64 contact flags. Time samples are 5 ms apart. Reported peaks use the full 1 ms log.

The main and damage protocols were committed locally before their respective batches in `3a3e521` and `6fddc30`. These checkpoints document order, without independent preregistration. The proof is in [PROOF.md](PROOF.md). [Finite checks](data/certificate.json) cover the torus tile, exact examples in dimensions 1–5, the six-task inverse and the blind square. They illustrate identities and do not establish the asymptotic theorem.

### Ten distinct supporting investigations

[Bounded three-pose obstruction](parts/necessary.md) · [Alternative four-color tile](parts/four.md) · [Three-color baseline](parts/three.md) · [Unilateral contact solution](parts/contacts.md) · [Contact uncertainty](parts/certificates.md) · [Actuator loss](parts/action.md) · [Dormant links](parts/polarity.md) · [Hidden node](parts/hidden.md) · [Inertial calibration](parts/dynamic.md) · [General graph rigidity](parts/graph.md)

These are exploratory notes under their own assumptions. The simulation uses the main four-color tile and the three-color baseline. [Execution metadata](data/tasks.json) records ten separate local CLI processes, their requested model and effort and startup refresh warnings. It cannot independently attest to backend routing.
