# Which invisible limbs can keep moving?

[Interactive experiment](https://artificialzeng.github.io/KineTape/results/bough.html?lang=en) · [中文](../docs/bough.zh-CN.md) · [Theory](THEORY.md) · [Protocol](protocol.md) · [Scores](scores.json) · [Packets](https://github.com/ArtificialZeng/KineTape/releases/tag/bough-1)

[![Inferred connections and measured delivery errors](../docs/bough.png)](https://artificialzeng.github.io/KineTape/results/bough.html?lang=en)

Open 113002. The only external feedback during discovery is **one XYZ point on the tray**. Four more motors move limbs the camera never sees. Assign the same three secondary motions to ports 0, 5 and 7 and the box arrives within 0.37 mm. Change just port 7 to 6 and the miss is 7.35 mm. Both sets of drives tracked their secondary commands. Why does the choice matter?

An off-path joint does not directly move the tray when the other coordinates are fixed, but its motion can change several of the efforts used to weigh and locate a box. If that joint attaches near the base, many independent measurements remain. If it attaches near the wrist, it can affect almost every useful equation. **The robot uses its newly discovered connections to choose which other joints can work while it measures a load.**

## From one point to a branched body

The previous [first carry](../compass/README.md) assumed every motor lay along the tool path. Here the evaluator adds 3–6 invisible articulated joints to each of seven modified MuJoCo Menagerie arms. Each of the 35 generated bodies has 9–13 independently driven hinges. The controller knows the port count, fixed-base hinge class, gravity, units, clock, initial level convention, drive interface and goals. No body file, topology, per-link sensing, demonstrations, object properties or training data. The arm has a conditioned starting pose and collisions between links are disabled.

1. **One stroke per motor.** An ideal position drive turns each joint once without returning home. A first arc sample informs the remaining travel toward pickup. The marker identifies the subset moving the tray. At each acceleration switch, the change in all reaction efforts divided by the acceleration change gives one inertia column. When port j moves, changing coupling with port i is evidence that i lies upstream. The two directions of a symmetric coupling can be distinguished by changing the pose.
2. **Recover the useful part of the body.** Fit circles to the measured arcs, undo earlier ancestor rotations and refine candidate paths during simultaneous movement. All drives now run in forward dynamics with noisy feedback. Check the body at 0.96, 1.60 and 2.56 s after this switch. The median earlier stroke time was 3.98 s. One seed needed the second check. The robot estimates signed axes and effective inverse dynamics on the task path. It assigns hidden parent links without fitting their 3D shapes.
3. **Carry and allocate work.** Close vision, approach the pickup, take an unloaded tare reading, catch and weigh a free box, then transport it through an unseen push. Rank side joints by how many path readings they can disturb. Keep enough remaining rows to distinguish two horizontal offsets. From 1 s into transit run windowed oscillations on the permitted side joints. Measure and correct once at 1.51 s. The inferred task path uses the retained rows, conditional on its own measured motion.

The ideal drive is a substantial assumption. Exact imposed positions and instantaneous one-sided reaction readings are simulated by inverse dynamics at the first stage. At the transition all joints are at rest. They remain at the reached positions and the same body continues in torque-controlled simulation. The controller receives no inertia matrix. It has a programmed stroke routine, servo, limits, observation schedules and a single correction clock. The experiment excludes compute delay. There is no real-robot result.

## Frozen paired study

[Code frozen before evaluation](https://github.com/ArtificialZeng/KineTape/commit/3a5544abe97c4aaafdb214e2e0c31fff059f5c1d). The generator deliberately puts at least one hidden branch near the base and one near the wrist. The comparison is a structured challenge. Its incidence of such conflicts should not be extrapolated to deployed robots.

All variants share a trajectory through the first second of transport. They differ in the set of side motors given work. The first three use **the same number of jobs, identical waveform lists, the same retained sensing rows and the same correction rule**. The strength heuristic takes the smallest measured coupling norms. Random takes a uniform subset. Overlapping choices share simulations. The fixed sensing rows isolate allocation and can disadvantage alternative masks compared with a separately optimized observer.

| Allocation | Delivery / 35 | Both tasks / 35 | Secondary channels on joint successes |
|---|---:|---:|---:|
| By inferred attachment | **32** | **32** | **92** |
| By measured coupling strength | 20 | 20 | 55 |
| Uniform same count | 12 | 12 | 29 |
| Every side motor | 2 | 2 | 8 |
| Hold every side motor | 32 | 0 | 0 |

Success requires the ordered task path, pickup within 2 mm, mass within 5%, and the combined cargo XY and tray height error within 5 mm at every 0.5 ms tick from arrival through 200 ms of holding. The second task requires at least one side motor and all assigned motors tracking with RMS error at most 0.02 and range at least 0.15 port units. Each of the three count-matched policies assigned 100 secondary jobs across accepted bodies. Holding all motors has no secondary jobs by design. A separate all-moving correction using a robust single-row trim passed two deliveries.

The paired wins and losses were 12–0 against strength and 20–0 against random, with the remaining outcomes tied. The corresponding nominal two-sided binomial discordance probabilities were 0.000488 and 0.00000191. They describe these seeds under a symmetric independent discordance model. Seven parent arm designs repeat and the two comparisons share trials. These are not independent cross-platform tests or a comparison against all possible controllers.

### What was actually identified?

- All 35 ordered task paths, pickup checks and mass checks passed. Median absolute mass error was 0.42 g. The relationship tests found the correct attachment depth of every side motor in every scene.
- Change in coupling alone gave 1,161 of 1,176 strict ancestor relations before transitive closure with zero false positives. After closure and reduction, 30 complete parent maps were correct. With the visual path and comparable-set completion, 34 were correct.
- In **113014** motor 8's inferred parent was 0, its true parent 11. Both connect to the task path at depth six. The downstream decision still worked, with 0.32 mm miss. The experiment does not establish that the complete inferred map is needed.
- In **113037** no prefix passed the planned sensitivity criterion. The policy declined. Forced continuation delivered with zero secondary jobs. In **113005** and **113031** delivery missed by 5.73 and 17.39 mm. Holding all side motors also failed those two. Only **16 of 34** accepted branches satisfied the nominal residual budget at the actual load center. The criterion is a scheduling heuristic in this dynamic simulation.
- Removing every acceleration transition from the archived motion gave [a separate retrospective test](interior.md), frozen in [a1f565a](https://github.com/ArtificialZeng/KineTape/commit/a1f565adbc212637527fa13ba680f6dae9548c3d). At 50 Hz the ordinary effort samples still recovered all 35 comparability maps. Directional evidence alone recovered 13 full trees, with 77 missed ancestor pairs and no false positives. Given the original inferred task order, all attachment depths matched. This is an offline analysis using an added gain range. **No switch-free closed-loop delivery result** follows from it.

## Limits and exact results

The [derivation](THEORY.md) covers a generic directed-ancestry test, a sharp minimum angular span under bounded error and known minimum signal strength, a nine-sample noiseless alternative on a constant-acceleration segment, a coaxial ambiguity, and a maximum simultaneous-job rule under arbitrary interference in the affected equations. Check the [rational rank example](bounds.py). Existing work includes [robot morphology discovery](https://pubmed.ncbi.nlm.nih.gov/38091427/) and [inertia sparsity on trees](https://journals.sagepub.com/doi/10.1177/0278364905054928). No claim of priority, reliable field deployment or external validation.

## Reproduce

Run from the repository root or the extracted source bundle. The HTML runs offline. The packet archive can be extracted to a directory called `packets`.

```sh
python -m bough.bounds
python -m pip install -r requirements-tested.txt pytest
python -m pytest -q tests/test_bough.py
python -m bough.score
python -m bough.view
python -m bough.audit packets
python -m bough.interior packets
python -m nameless.models models
python -m bough.bench models fresh
```

The [records](data) include the controller's path and graph, hidden truth, all policy outcomes, sampled secondary trajectories and 20 ms cargo traces where completed. The audit reconstructs 1,532 acceleration switches and 141 distinct estimation branches from the measurement packets, refits the task model and checks allocation. It does not recreate the contact scores. Use the last two commands for pinned source XML and a fresh simulation. Score new records with `bough.score.score` on the resulting list of JSON dictionaries. The stored plots and default scoring commands use the archived runs.
