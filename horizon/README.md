# When local predictions agree and fleet risks diverge

[Paper, 6 pages](local-risk.pdf) · [中文解读](../docs/local-risk.zh-CN.md) · [Standalone interactive experiment](../results/local-risk.html) · [Results](data/results.json)

**Question.** A model knows the exact joint distribution of emergency responses in each positioned window of eight consecutive vehicles. What can it infer about a line of 64 vehicles? Whatever it learns locally, it cannot recover the pairing of distant fragments from different windows without additional assumptions or observations.

**Result.** Two explicit laws agree at all 57 positions and disagree on first-contact risk by 8/9. That gap is sharp for the recorded contact relation. A two-flow algorithm identifies the risk interval for any given consistent collection of window laws. A separate equal-marginal control game gives sharp minimax regret even with randomized decisions. The paper also quantifies which intervention probabilities are identifiable. The model is provided, the response laws are constructed, and no neural network is fitted.

### What is actually observed

The symbol of car i is its precommitted response delay in units of 40 ms. A window measures their joint law at a given position. Equivalently one may apply any deterministic local map to those symbols, e.g. every isolated trajectory computed from them. A recording whose length reveals the whole fleet’s stopping time contains extra information. The theorem does not restrict a model that retains synchronized whole-scene examples.

We changed the previous experiment to one long lane with no steering interactions after the emergency. Before the first contact, trajectories depend only on individual delay and known initial state. Pairwise geometry determines the first hit under the prescribed sampled semantics. Continuing a free simulation through a collision gives no claim about post-contact motion. No safety-critical deployment is intended.

### Small interface

~~~python
import json
import numpy as np
from horizon.flow import bounds, shield
from horizon.separation import windows

H = np.load("horizon/data/plant.npz")["contact"]
world = json.load(open("horizon/data/witness.json"))["low"]
observations = windows([r["plan"] for r in world], 8)
print(bounds(H, observations))  # (1/9, 1) as exact fractions
print(shield(H, observations, budget=1))  # frontier from zero to one override
~~~

The graph algorithms use the integer frequencies in the observed windows. In [flow.py](flow.py), `dag_diameter` covers general finite acyclic path systems. [separation.py](separation.py) specializes to the contact chain, using a clean-run counter to avoid exponential overlap graphs. [regret.py](regret.py) implements the finite control game and query-rank certificates. The expectation inequalities and attainability arguments are in the paper.

## Ten different subproblems on one interface

Each row contributed a different algorithm or analytical limit. [Local CLI settings and overlap](data/tasks.json) describe the requested model and reasoning effort. Metadata lookup timed out at startup and backend resolution is not independently observable. These are author-side contributions.

| Part | Role in this study | Evidence or limitation |
|---|---|---|
| [01 Predictive state](parts/state.md) | Minimal deterministic summary once actions are specified | Peak width 18 for a known cut |
| [02 First-hit clock](parts/clock.md) | Count exactly when the first contact arises | Under independent uniform delays the safe fraction is about 0.00000966 |
| [03 Independent contracts](parts/boxes.md) | Largest product of individually allowed contiguous delay intervals | Retains about 1.006 × 10⁻¹⁴ of all safe delay vectors by count |
| [04 Coordinated timing](parts/projection.md) | Closest schedule guaranteed under bounded jitter | For one seeded request, zero jitter needs five edits, ±80 ms needs eleven |
| [05 Nonlocal pair data](parts/moments.md) | What if arbitrary pairs of isolated gates were visible? | At 16 sites even pair laws can agree across a safety gap of 7/9 |
| [06 Probing and repair](parts/law.md) | How does observing the realized response change the decision? | In a different two-law family, knowing the law adds zero repair value |
| [07 Constraint discovery](parts/refine.md) | Recover an optimal feasible plan using only first-failed-edge feedback | 66 oracle calls on the seeded request. No neural retraining or recursive optimizer change |
| [08 Isolated opportunities](parts/window.md) | Maximize simultaneously switchable sites spaced at least k apart | Eight sites at width eight. The sharper 8/9 gap uses overlapping path splices |
| [09 Global moment](parts/separator.md) | What can a cross-window count statistic resolve? | Distinguishes all-or-none from single-site events in the isolated family |
| [10 Feedback boundary](parts/feedback.md) | How far does a causal signal travel? | After h synchronous one-way updates a pair may require h+2 inputs, capped at n |

The components in parts/ are collated in [study.py](study.py). Only the geometry and first-contact model are shared across the calculations. The uniform benchmark, constructed witness, isolated-gate families and timing repair use different laws or objectives. The 66 feedback calls query a stored relation and do not represent 66 extra physics runs. The DP with arbitrary timing edits allows delaying the brake as well as advancing it. It is a mathematical benchmark without obstacle constraints.

## Evidence and optional regeneration

The files below are already populated. From the checkout root, use Python with NumPy for the mathematical code. [requirements-tested.txt](../requirements-tested.txt) pins the environment for MuJoCo. These commands are independent entry points. The first four construct a fresh evidence chain in a scratch copy if regeneration is desired. The viewer and article use the recorded chain.

~~~sh
python -m horizon.plant horizon/data/plant.npz
python -m horizon.physical horizon/data/witness.json
python -m horizon.physical horizon/data/override.json horizon/data/witness.json
python -m horizon.study horizon/data/results.json
python -m horizon.page
# Optional PDF build with ReportLab and a directory containing DejaVu TTF files
DEJAVU_DIR=/usr/share/fonts/truetype/dejavu python -m horizon.paper
~~~

[plant.npz](data/plant.npz) contains free poses, seed velocities, warm starts, pitches, geometric bounds, and the two tables. Use **contact** for all main results. **H** in the file is a separate 0.40 m clearance diagnostic. The symbol H in the algorithms denotes any chosen relation. A negative entry means no event in the horizon. [witness.json](data/witness.json) and [override.json](data/override.json) retain the original delay plan, first sample from the table, coupled solver result and a first contacting pair. IDs and time indices start at zero. The two policies have 36 distinct physical inputs.

### Related research

[Luo et al.](https://proceedings.mlr.press/v205/luo23a.html) study interactive joint predictions. [Padmanabhan and Natarajan](https://arxiv.org/abs/1910.06321) optimize probabilistic bounds with tree marginals. [Correlation Robust Influence Maximization](https://proceedings.neurips.cc/paper_files/paper/2020/file/4ee78d4122ef8503fe01cdad3e9ea4ee-Paper.pdf) addresses uncertain dependence in a different decision problem. [V-JEPA 2](https://arxiv.org/abs/2506.09985) motivates action-conditioned prediction. We have not benchmarked a learned model, verified research priority or obtained independent certification.
