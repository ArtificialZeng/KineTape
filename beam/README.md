# Beam · Make a measurement coincide with delivery

[中文](../docs/beam.zh-CN.md) · [Interactive replay](https://artificialzeng.github.io/KineTape/results/beam.html?lang=en) · [Derivation and proofs](THEORY.md) · [Frozen protocol](PROTOCOL.md) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/beam-1)

Two uncalibrated mechanisms can give nearly identical internal readings under the same commands and still move a load different distances. Can the robot arrange a movement so that **whenever its own switch fires, its load is at the goal**?

[![The two machines in draw 2211000 stop exposing the switch at different times](../docs/beam.png)](https://artificialzeng.github.io/KineTape/results/beam.html?lang=en#2211000)

In [draw 2211000](https://artificialzeng.github.io/KineTape/results/beam.html?lang=en#2211000) the light machine fired on read 11 after 3.74 s of scanning. The heavy one fired on read 44 at 5.21 s. At those instants the loads were 0.432 and 0.650 mm from their targets. Both then completed placement, heading recovery and the turn. Switch between schedules to see every negative reading.

## What the controller does

The previous [Sounding construction](../sounding/THEORY.md) leaves one hidden mass ratio $h$ on chains with a sensor opposite the load. Internal data identify a normalized displacement $Z$ but actual travel is $hZ$. Beam chooses a decreasing candidate $T$, sets $Z=G/T$ for goal $G$, and uses spare slide directions to make a fixed internal switch read the sign of $h-T$ times a positive gain. With exact continuous sensing and a realizable motion the first positive boundary is arrival for every mass in the interval. In the actual sampled simulation a measured position can miss.

The switch observes which side of a line through an onboard sensor contains the latch. Its normal is selected once from 48 body-fixed directions. Each requested sample returns one sign. The first positive disables further reads. The negatives carry information too. The interface changes [Cove's single range](../cove/README.md) to a **sequence of signs**, with an assumed spatial error bound of 0.20 mm. The optical model omits occlusion and detection failures. The robot receives neither bearing magnitude nor world XY.

There are two stopping decisions. [Initial fitting](learn.py) estimates the unknown slide tree, detects pickup, and compares two estimates on the requested heading path. A budget exit at 12 s is recorded separately. With a directly identifiable ratio the controller skips optics. Otherwise the [motion solver](plan.py) lifts three constraints through a free base with no translation or rotation drives. The [scheduler](gate.py) finds a shortest ordered subsequence of exposures on that forecast path, with a fallback to full sampling. At the first hit the robot refits using the scan observations and plans the residual placement and turn.

[Mathematics](THEORY.md) gives the arrival identity, a sharp interrogation count for constant threshold uncertainty, an exact shortest-path construction for a prescribed grid, and a continuous anchor-disagreement bound. All guarantees are conditional. No claim of general machine self-discovery or guaranteed noisy physical safety is made.

## Prospective MuJoCo results

[Freeze commit](https://github.com/ArtificialZeng/KineTape/commit/44137871d2cabbeacac86e01343860c84d0678c1) · [Every outcome](scores.json) · [Grouped report](report.json)

Start from rest with an unfamiliar planar tree of 6–9 slides. The family, interface conventions, heading reference, initial empty period, capture window and mass ratio interval are given. A stationary cargo latches inelastically. Encoder, heading and clipped acceleration records are noisy. The task requires 20 mm delivery, a corridor of radius 20 mm from capture, return to capture heading and a signed turn of 0.19–0.31 rad. Each checkpoint must hold 1 mm and 0.006 rad for 250 ms. Throughout the turn the load must stay within 2 mm. Score from 400 Hz world positions. No prior training, grasp search or real robot.

| Noise | Layout | Full task | Force at 9 s | Exact tree and sensor | Switch used |
|---|---|---:|---:|---:|---:|
| Regular | Far | 30/32 pairs | 30/32 | 64/64 | 64 |
| Regular | Side | 32/32 | 32/32 | 32/32 | 0 |
| Regular | Tree | 30/32 | 30/32 | 32/32 | 0 |
| Stress | Far | 11/20 pairs | 11/20 | 36/40 | 38 |
| Stress | Side | 14/20 | 13/20 | 18/20 | 0 |
| Stress | Tree | 8/20 | 6/20 | 17/20 | 0 |

There are 156 independent draws. Far pairs pass only when both members pass. Side chains and trees are independent singles. Structure, exposures and continuous diagnostics count individual bodies. Including correlated twins, 175/208 bodies passed. The five pre-capture refusals all count as failures. Exact pickup-frame recovery was 126/128 in regular noise and 53/80 under stress. Regular median absolute errors in payload fraction were 0.00181, 0.000535 and 0.000841 for 64 far, 32 side and 31 tree estimates. Absolute kilograms remain unknown.

### A hit is a separate outcome

All 64 regular far bodies were within 1 mm at the positive sign. Median miss was **0.301 mm** and the maximum was **0.936 mm**. There is no requirement on heading or continuous residence at that instant. [One body](https://artificialzeng.github.io/KineTape/results/beam.html?lang=en#2211017) had already left the corridor and [another](https://artificialzeng.github.io/KineTape/results/beam.html?lang=en#2211013) later violated the turn guard. Under stress 35/38 scanned bodies were within 1 mm at the hit. Two others refused before scanning.

| Far comparator | Regular full pairs | Stress full pairs | Regular median signs | Regular median miss at hit |
|---|---:|---:|---:|---:|
| Moving scan | 30/32 | 11/20 | 25.5 | 0.301 mm |
| Same path at 100 Hz | 30/32 | 13/20 | 187.5 | 0.124 mm |
| Scan at pickup, then deliver | 31/32 | 13/20 | 25.5 | 19.997 mm |
| One range, 4 mm Gaussian SD | 22/32 | 11/20 | — | — |
| One range, same spatial error budget as switch | 31/32 | 12/20 | — | — |

The median sign count fell by 86.4% relative to dense polling. Median total times were 31.87 and 31.875 s over 64 regular bodies. There is no demonstrated speed or energy advantage. Stationary scanning and the precise range had one more successful regular pair. The 4 mm range has a different noise model and cost. The clear result concerns cargo position when information arrives.

### Does the task change the stop?

* Initial fitting stopped at 9, 10 and 11 s for 117, 9 and 2 regular bodies. Under stress the counts at 9, 10, 11 and 12 s were 18, 16, 11 and 30, with five earlier refusals. Eleven of the 30 hit the budget without meeting the stability threshold. Compared with forcing a decision at 9 s, the extra time helped three stress singles in aggregate and left the far pair count unchanged.
* On the shared prefix, tightening endpoint tolerance to 0.5 mm increased reads on all 64 regular far machines and changed the stop tick on 54. Only six stopped later. More frequent reads often caught the crossing earlier. Median reads rose to 94. Eight switched to dense fallback. Replanning passed 28/32 pairs versus 25/32 when rescoring the original commands at 0.5 mm. Under stress replanning passed 4/20 versus 5/20.
* The last switch read occurred a median 1.155 s apart within regular twin pairs. Every executed primary optical scan ended in a positive sign. The silence-only branch was not exercised by this cohort.
* The ratio interval contained truth in 61/64 regular scans and 24/38 stress scans. Encoder and body-model errors lie outside the comparator-only bound. It is unsafe to interpret that interval as a calibrated confidence statement.

## Reproduce

Use Python 3.12 and [tested dependencies](../requirements-tested.txt). From the repository root or extracted source bundle run

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_beam.py
python -m beam.report
python -m beam.view
```

Open `results/beam.html` offline. For replay extract all 13 individually readable `records-*.zip` files from the release into one directory, then run

```sh
for f in records-*.zip; do unzip -q "$f"; done
python -m beam.replay records --jobs 4
python -m beam.view --records records
```

[Replay](replay.py) checks decisions from sensor inputs, all switch ticks and signs, logged range and heading callbacks, sampled primary references and scores from float32 traces. It never calls MuJoCo. The original score uses double precision. This is author replay, not independent validation. To rerun physics, use `python -m beam.study new-run --jobs 4` with an empty directory.

## Scope relative to previous work

[System identification with binary sensors](https://lsc.amss.ac.cn/~jif/paper/%5BJ31%5D.pdf) and [laser constraints in robot calibration](https://carleton.ca/johnhayes/wp-content/uploads/sites/237/KinCal-CSME-Forum02.pdf) have long histories. [Concurrent control and identification in free flight](https://nereus.mech.ntua.gr/pdf_ps/ICRA20b.pdf) is also established. Our specific question couples an absorbing switch, an indistinguishable mass family and a prescribed translational endpoint. We have no hardware test, direct benchmark against those systems or priority claim.
