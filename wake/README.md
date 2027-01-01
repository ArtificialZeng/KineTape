# Wake · Which sensor should the robot turn on?

[中文](../docs/wake.zh-CN.md) · [Interactive experiment](https://artificialzeng.github.io/KineTape/results/wake.html?lang=en) · [Proof and limits](THEORY.md) · [Frozen protocol](PROTOCOL.md) · [Release](https://github.com/ArtificialZeng/KineTape/releases/tag/wake-1)

Four machines give the same readings while empty. Each will pick up a load and must move it 20 mm. Once the initial accelerometer window closes, each robot can use **either** one second of acceleration **or** a sequence of signs from an internal optical switch. It can also use neither. How long should it wait to choose?

[![Four machines sharing one empty observation history](../docs/wake.png)](https://artificialzeng.github.io/KineTape/results/wake.html?lang=en#2231000)

In [quartet 2231000](https://artificialzeng.github.io/KineTape/results/wake.html?lang=en#2231000), choose acceleration in advance. Even with an arbitrary shared endpoint, one far-end machine must miss by at least **8.07 mm**. Try the switch instead. The near-end pair now gives identical optical readings. Drag the endpoint slider to see the tradeoff. These two plots are analytic. Choose Wake for the recorded simulation. It waited for the mechanical response, chose the accelerometer on the near pair and switch on the far pair, and finished all four attempts. The largest terminal dwell error was 0.149 mm.

## How the task tells the robot what to measure

1. **Learn the unloaded mechanism.** The controller has four seconds of clipped acceleration, heading and slide positions. It estimates a tree rooted at the unknown sensor, calibrates delayed position drives and then turns acceleration off. The stationary load latches between 4.6 and 6.6 s. The robot receives no event flag.
2. **Read the reaction.** A load changes how the slides respond to commands. Apply the empty equations of motion to the observed loaded path. The unexplained force vector lies in a two-dimensional plane in the ideal model. Its coefficients reveal the attachment path. The robot checks path agreement and capture timing on successive prefixes before committing to a channel.
3. **Resolve only the missing scale.** At the same end as the package, optical separation stays constant and a short acceleration window resolves the ambiguity. At the opposite end the package acceleration is identical across the pair, even at impact. Here [Beam](../beam/README.md) sweeps the switch while moving toward the goal. Branching can remove the ambiguity entirely. Once committed, Wake continues to update from commands, heading and slide positions during [Keystone](../keystone/README.md) steering.

The [four-world construction](THEORY.md) starts with the *same two empty chains* for both attachment options. Joint responses and the reset agree within each pair for common controls. One auxiliary channel leaves each pair indistinguishable forever. If a common normalized displacement $z$ gives physical displacements $g_1z$ and $g_2z$, the best possible worse miss is $20|g_1-g_2|/(g_1+g_2)$ mm. Both pairs exceed the 1 mm tolerance. No sensor choice based on the empty history can solve all four with common policy randomness. The bound concerns the constructed pairs, these specific channels and a requirement to succeed on every member. Single machines may succeed by chance.

## Prospective simulation

[Public freeze before simulation](https://github.com/ArtificialZeng/KineTape/commit/8b3e52c584565caf24b1e02556e2d743b717d7af) · [Individual outcomes](scores.json) · [Report](report.json) · [Tests](../tests/test_wake.py)

The task also requires a corridor of radius 20 mm from pickup, return to pickup heading, then a signed turn of 0.19–0.31 rad. At both endpoints stay within 1 mm and 0.006 rad for 250 ms. Remain within 2 mm of target throughout the turn including placement. Score at 400 Hz. Each policy gets one attempt per machine. Refusals count as failures.

| Outcome | Regular noise | Stress noise |
|---|---:|---:|
| Preselect one channel, theoretical ceiling on full quartets | 0/32 | 0/20 |
| Wake, all four chose the informative channel | 32/32 | 19/20 |
| **Wake, all four completed the entire task** | **31/32** | **12/20** |
| Keystone, continuous acceleration plus optional switch | 30/32 | 7/20 |
| Wake, individual members of quartets | 127/128 | 67/80 |
| Wake, additional tree singles | 28/32 | 9/20 |
| Keystone, additional tree singles | 28/32 | 7/20 |

The preregistered unit for the primary count is the quartet. The exact 95% binomial interval for regular quartet success is 83.8–99.9%. Under stress it is 36.1–80.9%. The 208 quartet members give 52 independent quartets. The other 52 machines are independent singles. In this sample every additional tree that reached a choice used neither channel. Three stress trees refused before selection.

### What changed relative to Keystone

* **Matched regular draws.** Compared with Keystone, one quartet improved and none regressed. Median terminal error across 128 bodies fell from 0.106 to 0.073 mm. Both had a 27 s median simulated duration. Wake used 230,144 acceleration samples versus 577,580, a reduction of 60.2%. Sign counts were 1,651 and 1,643 respectively.
* **Stress.** Six quartets improved, one regressed. The near pair passed 19/20 with Wake and 11/20 with Keystone. The far pair regressed from 14/20 to 12/20. Wake used 143,040 acceleration samples versus 404,784. Among completed motions the median payload fraction error was higher with Wake, 0.00340 versus 0.00257. This comparison changes both inference and sensor use. Fewer samples need not mean lower energy or faster hardware.
* **Decisions.** All 204 quartet members that made a choice did so at 8 s. Four in [one stress draw](https://artificialzeng.github.io/KineTape/results/wake.html?lang=en#2233009) failed the initial fit. Wake recovered the tree and package site on 128/128 regular and 76/80 stress quartet members. Exact pickup frames were 126/128 and 58/80. All four selected correctly in [2231003](https://artificialzeng.github.io/KineTape/results/wake.html?lang=en#2231003), yet a far machine left the corridor. Correct selection alone cannot ensure success.

### Should the robot correct at all?

At the final correction of each executed path, also compare holding the reference and applying only the position correction supported by a segment between two predictions. These are discarded continuations from copies of the same state. They never feed back. Among the 92 executed stress cases including trees, Wake finished closer than holding on 51. One crossed into 1 mm, another crossed out. The projected action avoided the harmful crossing in [2233011](https://artificialzeng.github.io/KineTape/results/wake.html?lang=en#2233011) but lost the beneficial crossing in [2233010](https://artificialzeng.github.io/KineTape/results/wake.html?lang=en#2233010). The actual error was within 0.1 mm of the prediction segment on only 29/92 cases. The [conditional maximin property](THEORY.md) gives no physical safety certificate here.

## Assumptions and evidence

These are MuJoCo worlds with 6–9 prismatic joints, an unloaded interval, known sensor and drive conventions, a mass-ratio range, stationary inelastic capture and no planar gravity or environmental contact. The blank survey is programmed. Topology, drive values, capture time, sensor location, mass fraction and motor trajectories for the task are inferred per attempt. The sensor selection rule encodes the analytic structure test. There is no training or world XY feedback. There is no evidence here of arbitrary morphology transfer, hardware success or independent replication.

To exclude roundoff as an identifying signal, the evaluator shares the initial packet bit for bit across each quartet and subsequent blind readings within each pair after checking separate integrations. Largest observed differences before sharing were below $1.2\times10^{-13}$ in heading/slide coordinates and $2.2\times10^{-6}$ m/s² in initial acceleration. A separate test uses feedback commands and unshared observations to check the two blind channels.

## Reproduction

Run in the repository or the source bundle using Python 3.12 and [tested dependencies](../requirements-tested.txt). The [release](https://github.com/ArtificialZeng/KineTape/releases/tag/wake-1) includes the bilingual standalone viewer, source, checksum manifest and 13 non-overlapping archives of 20 recordings each. Extract the archives into the same directory. Only physical simulation and the feedback test need MuJoCo.

```sh
python -m pytest -q tests/test_wake.py
python -m wake.report
python -m wake.replay records --jobs 4
python -m wake.view
```

The replay reconstructs Wake decisions and commands from recorded inputs, compares 20 Hz command samples, and separately scores 502 complete trajectories across both methods. Use `--scores-only` to omit policy reconstruction. Fresh simulation runs with `python -m wake.study fresh --jobs 4` in a new directory. Complete groups in an existing directory are reused.

Each NPZ stores Wake's full `obs`, clipped `acc` blocks, sampled `refs` and switch tick, signed level and disturbance in `wake_switch`. The optical level, its error, both 400 Hz world traces (`wake`, `keystone`), and the `alternatives` branches are evaluator data. Positions are metres and headings radians. The [viewer](view.py) uses 10 Hz display samples plus final frames. Individual scores use double precision before archiving world traces as float32.
