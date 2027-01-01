# Prism · How much of your body do you need to know?

[Change the distance](https://artificialzeng.github.io/KineTape/results/prism.html?lang=en) · [中文](../docs/prism.zh-CN.md) · [Derivation](THEORY.md) · [Frozen protocol](https://github.com/ArtificialZeng/KineTape/tree/a2823ac1ddf324213a906f7e7e5e70ebb13f6de8/prism) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/prism-1)

On the same 64 simulated chains carrying a load at the initial sensor end, the controller requested three bits for a 20 mm displacement and skipped the auxiliary sensor entirely at 2 mm. **All 64 completed both tasks under regular noise.** At 2 mm the median across bodies of the largest slide stroke error was still 47.4 mm. This is an example of task sufficiency despite substantial uncertainty about the body.

[![Two displacement targets and a variable-length sensor reply](../docs/prism.png)](https://artificialzeng.github.io/KineTape/results/prism.html?lang=en)

## What the controller knows

One attempt per task in MuJoCo. There is no policy pretraining. The two goals branch from exactly the same pickup history and do not share subsequent discoveries. The robot has 6–9 planar prismatic joints with different slide directions in an unknown tree, known port conventions, a known servo family and a public mass-ratio interval. Its inputs include yaw, normalized encoders, its own commands and four seconds of empty acceleration on an unknown link. The task specifies a relative displacement, restored heading and a signed turn under a cargo hold constraint. The controller receives no world translation, model file, attachment time, true shape, mass or success feedback.

1. [Infer the body](../wake/policy.py) from a fixed initial survey and the response to pickup. The fitter retains mechanism-specific equations. Prism bypasses Wake's sensor selection rule.
2. [Find the remaining scales](model.py) by projecting the latch equations onto the fitted cargo vector. If the entire displacement interval can meet a 0.5 mm error allocation, use the midpoint. Otherwise calculate the fixed return width from the ratio of extreme gains. The bin-count lower bound concerns an ideal continuous interval with indistinguishable dynamics.
3. [Generate a motion](motion.py) combining partial delivery, internal motion and faster excitation. Exact cargo immobility would destroy identifiability for this projection. [Synthesize the readout](probe.py) by cancelling bias, unknown lever arm and every slide except the edge crossed by all possible remote mounting paths. Taking a magnitude removes unknown in-plane rotation. Decode a single integer. [Refit and drive](policy.py) using only encoder and yaw updates through the turn.
4. [Score](study.py) the integrated 400 Hz trajectory, including the entire path since pickup. The task requires a 20 mm corridor, 1 mm and 0.006 rad at each endpoint for 250 ms and a 2 mm pivot guard. Every refusal is a failure.

**Instrumentation cost.** The added accelerometer must sit on a different link and have calibrated SI gain and timing. An opening costs 7 s and 2,798 local two-axis samples at 400 Hz. The controller sends 2,798 complex weights plus up to 31 thresholds, about 45 kB at double precision without framing. The 0–5 bits count only the return code. This is a new sensing contract compared with [Wake](../wake/README.md). The study does not demonstrate lower total bandwidth, power or execution time. The clipped, biased auxiliary readings are generated from integrated positions in [sensor.py](sensor.py). No auxiliary frame saturated in these draws.

## Frozen results

Each quartet contains two same-end and two opposite-end worlds. The four share a bit-identical initial sensor stream. Within each pair the subsequent pre-decision yaw and slides are shared after a numerical agreement check. Intervals use independent quartets.

| Noise and task | All four, 95% exact interval | Individual passes | Additional single trees |
|---|---|---|---|
| Regular 20 mm, primary | **28/32** [71.0%, 96.5%] | 124/128 | 29/32 |
| Regular 2 mm | 29/32 [75.0%, 98.0%] | 125/128 | 31/32 |
| Stress 20 mm | 14/20 [45.7%, 88.1%] | 64/80 | 11/20 |
| Stress 2 mm | 14/20 [45.7%, 88.1%] | 64/80 | 14/20 |

| Regular layout | Reply at 20 mm | Reply at 2 mm | Passes at 20 mm → 2 mm |
|---|---:|---:|---|
| Same end | 3 bits | 0 bits | 64/64 → 64/64 |
| Opposite end | 5 bits | 2 bits | 60/64 → 61/64 |
| Independent trees | 0 bits | 0 bits | 29/32 → 31/32 |

Across the 128 regular quartet machines total replies fell from 512 to 128 bits. At 20 mm the median absolute payload-fraction error was 0.00443 and the median maximum stroke error was 2.53 mm. At 2 mm the same-end machines that skipped measurement had median fraction error 0.08105. These parameter statistics concern normalized masses and strokes. A correct task endpoint need not recover the full body.

Tree and initial site, capture frame and all drive delays were each exact on 160/160 regular machines, including independent trees. At tenfold encoder and heading noise, 92/100 reached a stable prefix, 84/100 recovered tree and site, 63/100 localized the exact frame and 92/100 recovered all delays. The four regular 20 mm quartet failures were two corridor violations, a turn miss and a guard violation. In stress quartets the same task had four fit refusals, five placement failures, five terminal failures and two guard failures. [All outcomes and percentiles](report.json) include the independent trees. [Individual scores](scores.json) give decisions and reasons.

## What the motion contributes

A separate paired diagnostic places the tag on every legal link, holding the pre-motion fit fixed. We compare the designed motion with a quiet survey of the same duration. The reported miss is the ideal normalized endpoint error caused by the decoded gain alone. Only one randomly chosen legal link participates in each scored task.

| Noise | Motion | Sites within 1 mm | Bodies passing at every site | Median / p95 miss | Corridor failures |
|---|---|---:|---:|---|---:|
| Regular | Designed | 932/932 | **128/128** | 0.260 / 0.514 mm | 2 |
| Regular | Quiet | 810/932 | 84/128 | 0.368 / 1.614 mm | 2 |
| Stress | Designed | 521/568 | 62/76 | 0.288 / 2.088 mm | 0 |
| Stress | Quiet | 368/568 | 23/76 | 0.652 / 4.291 mm | 0 |

Sites on the same body are dependent. Four stress machines refused before measurement. In a deliberately invalid control with the tag on the original link, just 9/128 regular designed motions decoded within 1 mm. Motion effort differs between the two arms. The all-site test does not check every subsequent closed-loop trajectory. No physical hardware, arbitrary morphologies, unknown sensor gains or drifting biases are tested.

## Reproduce

Use CPython 3.12 and [the recorded dependencies](../requirements-tested.txt). From the repository root or extracted source bundle run

```sh
python -m prism.report
python -m pytest -q tests/test_prism.py
python -m prism.view
```

The viewer rebuilds offline from `scores.json` and `frames.json`. To draw the benchmark again use a fresh output directory with `python -m prism.study /tmp/prism-run --jobs 4`. Completed groups are cached for resume. For an independent aggregation copy that run's `scores.json` into `prism/` in a scratch checkout. To rebuild display frames from the published traces, extract all 13 numbered archives beside each other and run `python -m prism.view records`.

Each NPZ uses `seed-layout-kind` as its file name. Keys `obs`, `cmd` and `acc` store shared inputs. For each available `main` or `short` continuation the plain key stores scored yaw and cargo XY from capture. Suffixes `_obs` and `_cmd` hold the continuation. Suffixes `_z`, `_w` and `_cuts` record the pre-clipping auxiliary signal, weights and thresholds. Apply `prism.sensor.transmit` to reproduce the code. Diagnostic `active_codes` and `passive_codes` use ascending link indices excluding the original link, then the invalid original link last. Percentile triples in `report.json` are median, 95th and maximum. World paths and later commands are float32 for storage. The scorer uses full precision.
