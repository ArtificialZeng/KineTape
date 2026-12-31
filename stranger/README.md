# A body it has never seen

[Rotate and replay](https://artificialzeng.github.io/KineTape/results/stranger.html?lang=en) · [Derivations](THEORY.md) · [中文](../docs/stranger.zh-CN.md) · [Protocol](protocol.md) · [Measurements](data)

The controller receives a goal for one or two tracked points and a stream of sensor packets. It has never seen the specific robot. Motor ports and marker IDs are independently shuffled. During its first attempt it infers which links connect, which motor moves which joint, whether each joint slides or turns, its axis and gain, and intervals for the masses and spring coefficients. It solves the goal with its inferred kinematics. If compatible bodies still need different holding efforts, it requests more movement. The final 400 ms use fixed efforts with active feedback disabled.

[![The connections reconstructed from moving marker data](../docs/stranger.png)](https://artificialzeng.github.io/KineTape/results/stranger.html?lang=en)

**The strongest experimental result** is 36/36 completed first attempts in a separate moving-observation cohort. Every labeled tree was recovered after two moving observations. Twelve could commit then, while 24 needed further observations to certify the forces. All intermediate motion counts. The final approach settles before turning feedback off. Passive damping remains.

## What is given

The system is a fixed-base rigid tree with one hinge or slide per moving link, one motor per joint and a persistent six-dimensional pose marker at every center of mass. It knows gravity, zero spring preload, bounded parameter ranges, a servo interface, exact motor encoders and the noise limits. Moving identification additionally uses exact motor velocities, known isotropic rotational inertias, armatures, damping and the integration convention. Timing excludes compute latency. Geometry is contact-free and links may pass through each other. Goals are reachable by construction. These assumptions matter.

The unknown body is generated in [sim.py](sim.py). A separate configuration creates the goal. Only the selected marker IDs and their desired Cartesian positions reach the controller. The policy never receives the configuration, random seed, graph, gear map or simulator. Each scored body starts in its own neutral configuration. There are no training episodes, precomputed inverse kinematics, controller resets or rejected seeds. A common low-level controller and the exploration design are programmed. In 23/36 moving trials the first segment actually increased the maximum target distance. See [why initial progress is difficult](notes/10_limits.md).

## What changes with the measurements

1. The first movement uses signed directions around a half circle, with amplitude scaled to the goal distance. The second combines the other coordinate with a correction from the first observed response toward the goal. The [packing calculation](notes/09_cost.md) covers an idealized matching problem only.
2. [Motion analysis](sense.py) forms every possible marker pair and tests each port's observed coordinate track against the logarithm of the relative rigid motion. It requires a unique pair and type per port and one connected tree. Ambiguity triggers more motion or refusal. A [slide counterexample](notes/02_alias.md) shows why distinct command ratios alone can fail.
3. The [policy](policy.py) solves for motor targets by bounded nonlinear least squares. Measured efforts constrain masses and springs. For moving observations the [inverse dynamics](inflight.py) includes translational and rotational acceleration. Extreme feasible bodies give a holding-effort interval per port. The next motion is chosen from directions generated using those extremes, the current state and the goal. This search is heuristic.
4. Commit only when predicted target error including uncertainty is at most 2 mm and every nominal holding-effort radius is at most 0.019 in generalized motor units. On commitment, execute once and hold without active correction. Check actual marker errors every simulated millisecond during the hold. The nominal bounds and dynamic pass are separate tests.

## Three control cohorts

| Cohort | Labeled tree correct after 2 observations | Executed and passed | Observation counts | Prior midpoint held within 2 mm |
|---|---:|---:|---|---:|
| Settled, 5–12 ports | 48/48 | 48/48 | 21 × 2, 24 × 3, 3 × 4 | 40/48 |
| Settled, 10× pose noise | 12/12 | 4/12 | 4 committed, 8 refused at 7 | 4/4 executed |
| Moving, 6–11 ports | 36/36 | 36/36 | 12 × 2, 17 × 3, 5 × 4, 2 × 5 | 26/36 |

Six families cover spatial chains, binary branches, branches sharing the fixed base, other irregular trees, slides and planar hinges. The prior comparison starts from the same reached state and uses the learned geometry with the **original midpoint** masses and springs. It isolates holding effort. It does not compare whole control pipelines.

**Moving trials.** Each observation uses one moving transition every 285 ms. The first two therefore cost 570 ms of simulation. Every sample had at least one port moving faster than 0.012 motor units/s. The maximum observed ratio of dynamic residual to per-row allowance was 0.540 or less. The median across bodies of mean absolute mass error was 1.76 g. The corresponding spring coefficient error was 0.000912 in motor units. The largest target error anywhere in the 36 feedback-off holds was 0.01511 mm or less. These very small errors depend on a matched simulator and precise telemetry. See [outcomes](data/inflight_summary.json) and [packets](data/inflight.jsonl).

**Settled trials.** The same stopping rule with random follow-up movements passed 47/48 with 2.854 observations on average, compared with 48/48 and 2.625 for targeted sensing. Twenty-one trajectories were shared until completion. Random follow-ups had slightly smaller mean mass error. In 12 matched tasks a one-port-at-a-time initialization also passed all 12, using 8.25 observations on average versus 2.583. Mean simulated time was 7.870 versus 3.248 s. Under tenfold pose noise the controller refused eight times despite correct topology. These refusals count against task success. [Summary](data/summary.json) · [Packets](data/episodes.jsonl).

## The sharp ideal case and its failure in floating point

For any fixed tree satisfying the [stated assumptions](THEORY.md), exact observations of **two successive discrete transitions from rest** determine all the above unknowns with probability one under continuous independent inputs. The first acceleration isolates masses because spring deflections are zero. The second reveals the springs. Three full pose frames including rest are needed. One transition cannot reveal the unloaded springs. This result counts full-body time samples and does not promise constant sensor bandwidth, computation or a two-millisecond reaching task.

[The stress experiment](data/ticks.json) uses 36 different bodies with 4–24 motors. Without added noise, all 36 labeled trees were recovered and 35 had maximum spring error below 0.01. In the 24-link chain **86005**, maximum mass error was 0.440 kg and spring error exceeded 4,264. With the original sensor noise on exactly the same trajectories only eight graphs passed uniqueness, and none of those eight recovered springs within 0.01. The reaching controller uses longer movements and explicit uncertainty checks.

## Reproduce without handing the controller a simulator

Use the [tested versions](../requirements-tested.txt) from the repository root. The first command after installation reconstructs a policy using only the archived observation packets. It imports NumPy and SciPy, with no MuJoCo dependency.

```sh
python -m pip install numpy==2.6.0 scipy==1.18.1
python -m stranger.replay 85022
python -m pip install mujoco==4.2.0 pytest==9.2.0
python -m pytest -q tests/test_stranger.py
python -m stranger.batch scratch/stranger
python -m stranger.flight scratch/stranger
python -m stranger.ticks scratch/stranger
```

The recorded data include ground truth for scoring. [replay.decide](replay.py) takes just the observations dictionary and sensor limits. Rebuilding the [standalone explorer](../results/stranger.html) with `python -m stranger.page` reads committed traces. The [protocol](protocol.md) gives the seed ranges and development misses. A post-run change handled a preexisting HiGHS thread pool in shared test processes. Ten [supporting notes](notes) derive specific edge cases. The [CLI log summary](data/workstreams.json) lists requested settings and model refresh warnings.

## Related work and open risks

[Continuous self-modeling](https://gwern.net/doc/reinforcement-learning/robot/2006-bongard.pdf) and [body morphology discovery](https://pubmed.ncbi.nlm.nih.gov/38091427/) already address unknown body structure. [Articulated object modeling](https://ijcai.org/proceedings/2009/307) fits pair relations to build trees. [Body schema learning](https://arxiv.org/abs/2402.18675) includes physical robot experiments. [Inertial parameter identification](https://www.mdpi.com/2076-3417/11/9/4303) has a substantial literature. The specific claims here concern a discrete sample bound in a restricted class, explicit failure modes and a task-conditioned simulation stopping test. We have no external priority assessment, hardware result or independent replication. Unknown marker offsets, noisy velocities, contact and uncompensated latency are important next tests.
