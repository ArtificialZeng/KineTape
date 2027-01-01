# Regrasp · Learn a body by changing who holds one object

[Open the experiments](https://artificialzeng.github.io/KineTape/results/regrasp.html?lang=en) · [中文](../docs/regrasp.zh-CN.md) · [Planar theorem](THEORY.md) · [3D identity](SPATIAL.md) · [Data and runnable models](https://github.com/ArtificialZeng/KineTape/releases/tag/regrasp-1)

A simulated robot gets a goal and a body with unknown topology, link strokes, mass ratios, gripper locations and delayed actuators. It has a short initial accelerometer window and continuous yaw and encoders. There is one object. The controller can change grips once. A change in which joints carry the object reveals the path between the grips and the mass fraction. Freeze what it learned before delivery. Can it then predict and control motions on links that have never held the object?

**39 of 40 regular matched quartets passed the entire first task and every unseen-support control test.** This primary outcome requires four separate controllers per seed. When the additional random tree must also pass, 34/40 seeds succeed.

[![Bilingual viewer with a changed-mass forecast and its original-mass control](../docs/regrasp.png)](https://artificialzeng.github.io/KineTape/results/regrasp.html?lang=en)

## From a handoff to a body model

1. Estimate structure and hidden pickup time. Plan from the remaining set of bodies if the goal is short enough. Otherwise approach a common grasp envelope, allowing for every possible receiving link. No gripper ID or force reading is returned.
2. Compare a no-change hypothesis and all alternative mounts. For a joint crossed by the object, a signed mechanical response changes by $-(1-F_i)/F_i$, where $F_i$ is its empty subtree fraction. One changed joint suffices in the [ideal fit](THEORY.md). In noise the [estimator](fit.py) profiles a quartic cost over the target fraction for each candidate. It then fits all three stages jointly. A two-prefix check controls when to commit.
3. Save that model before delivery. The first task can continue to use feedback. All subsequent interventions use the saved model alone. The [exporter](export.py) can also write a new MuJoCo XML file using one admissible allocation of the unobservable central inertias.
4. The [spatial identity](SPATIAL.md) extends the mass-ratio calculation to prismatic and revolute edges. It needs three centered mass matrices in common units and known angular columns. A numerical check recovered the path in 384/384 three-dimensional configurations of 128 geometries. This tests an equation on exact matrices. Closed-loop identification from sensor histories is demonstrated only for planar slides.

## Frozen primary experiment

The [plan](PROTOCOL.md), simulator and controller were frozen locally at `43d2368`. No external preregistration. Score a 20 mm move and a signed pivot with 1 mm and 0.006 rad endpoint limits for 250 ms, a 20 mm corridor and a 2 mm pivot guard. On separate copies at rest, place the same object at every unused holding link. Give the frozen controller the link index and a new direction. It must generate a 280 ms move of 20 mm and forecast yaw, with no subsequent observations. Check **every sample**, including lead and hold, to 1 mm of the timed trajectory and 0.006 rad of the predicted yaw. These copies are diagnostic interventions, separate from the continuous first attempt.

| Group | First task | Unseen supports | First + all sites, bodies | Complete chain quartets |
|---|---:|---:|---:|---:|
| Regular | 194/200 | 1,383/1,385 | 193/200 | **39/40** |
| Higher noise | 87/100 | 562/664 | 70/100 | 14/20 |
| Adjacent holder | 47/48 | 292/292 | 47/48 | 11/12 |
| Opposite tip | 48/48 | 340/340 | 48/48 | 12/12 |

The exact 95% interval for the primary proportion is 86.8–99.9%. The five-body regular interval is 70.2–94.3%. Higher noise drops the five-body count to **3/20**. Links on one body share one fitted model. Individual support counts are descriptive.

- All 200 regular machines recovered topology, sensor attachment and every drive delay. All 160 matched chains requested a transfer and found the correct second holder. The 40 trees skipped it. Median relative gripper speed at transfer was 0.108 m/s. The evaluator checked continuity, conservation and energy loss at each change.
- Regular median absolute target-fraction error was 0.000054. The median across machines of the worst link mass-ratio error was 0.32%, with a 10.78% maximum. The analogous worst stroke errors were 0.356 mm median and 12.47 mm maximum. No absolute mass scale is claimed.
- Of 1,385 regular support tests, sending only delay-adjusted joint positions passed 0, keeping the original support model passed 10, and the more restrictive fixed-yaw straight-path task passed 1,134. That last planner could issue commands in 1,142 cases. The main planner allows passive yaw, predicts it and compensates for coupled dynamics. Its two misses were on random trees. All 1,076 chain interventions passed.
- In 48 same-link controls the robot declined all 48 times. In paired 2 mm tasks all 64 machines passed. The same-end machines skipped all 32 transfers they had used at 20 mm. The opposite-end machines still requested all 32. At regular noise all accepted transfers took two checks. Six of 74 accepted higher-noise transfers took three. These checks are heuristic.
- In the higher-noise group eight committed estimates included nonpositive link masses. Six still passed the first task. The consumer of a fitted model must check its physical validity separately. Missing models and failed plans count against the relevant denominators.

## Can the inferred body run on new commands?

The [secondary test](FORECAST.md) was added after seeing primary results and frozen separately at `2657ab7`. It reuses the original fitted models. Generate a new MuJoCo XML, use a random unseen support, specify a payload mass and spin multiplier of 0.5 or 2, and issue a new three-second random command sequence. Give the forecaster only the initial rest conditions and the interventions. Check position, yaw and all slides simultaneously over 1,200 frames to 1 mm, 0.006 rad and 0.005 normalized units.

| Group | Updated payload | Original payload control | Complete five-body seeds |
|---|---:|---:|---:|
| Regular | **198/200** | 0/200 | 38/40 |
| Higher noise | 72/100 | 0/100 | 4/20 |

Median peak regular position error was 0.013 mm, compared with 7.906 mm for leaving the original payload in the model. Fifteen higher-noise trials produced no export, comprising seven uncommitted trials and the eight nonpositive mass fits. The multiplier is supplied. The model never needs to discover a hidden mass change in this test. Both sides use MuJoCo, with different input models. This is a simulation study without hardware validation.

## Relation to prior work

[Continuous robot self-modeling](https://pubmed.ncbi.nlm.nih.gov/17110570/), [body schema adaptation through touch](https://vislab.isr.tecnico.ulisboa.pt/wp-content/uploads/2018/07/rzenha_icdl2018.pdf), [geometric inertial observability](https://arxiv.org/abs/1711.03896) and [free-flyer grasp identification](https://arxiv.org/abs/1802.09338) provide important precedents. The particular question here is how a **single in-place switch of an unknown holding link** alters identifiability and whether that suffices to synthesize actions on every unused support. No claim of priority or published benchmark superiority. The setup assumes 6–9 planar slides, an ideal moving clamp, the known actuation family, a metric acceleration channel for four empty seconds and ideal initial pickup. There is no auxiliary mass or repeated station service.

## Reproduction

From the source tree or expanded code archive, with Python 3.12 and [tested dependencies](../requirements-tested.txt), use

```sh
python -m pip install -r requirements-tested.txt
python -m pytest -q tests/test_regrasp.py
python -m regrasp.report
python -m regrasp.view
python -m regrasp.export 0 3 2 > inferred.xml
```

The last command creates [this example](example.xml) from trial index 0, on link 3 with the double payload. It is a dynamics model with no visual meshes. Use `simulate(xml, u)` in [forecast.py](forecast.py) to apply the per-port delays. For the experiment records, extract eight primary archives and two forecast archives into a common directory. Run `python -m regrasp.view regrasp-records forecast-records` to rebuild the viewer from measurements.

To run new simulations use fresh folders. The report and forecast scripts read the local study JSON files. In a disposable copy replace `regrasp/scores.json` with the new scores before the forecast and `regrasp/forecast.json` with its output before regenerating the report. Floating point differences may change individual outcomes.

```sh
python -m regrasp.study new-primary --jobs 4
cp new-primary/scores.json regrasp/scores.json
python -m regrasp.forecast new-forecast --jobs 4
cp new-forecast/forecast.json regrasp/forecast.json
python -m regrasp.report
python -m regrasp.spatial
```

[First attempts and interventions](scores.json) · [Forecast rows](forecast.json) · [Summary](report.json) · [Spatial check](spatial.json). Primary NPZ files contain commands, block lengths, observations, clipped acceleration, scored yaw/XY paths and per-site intervention arrays. Forecast NPZ files contain commands, truth and both predictions in XY displacement, yaw and port order. The viewer downsamples for display. Three-number summaries are median, 95th percentile and maximum over available measurements.
