# How early can the arm tell?

[Interactive replay](https://artificialzeng.github.io/KineTape/results/prefix.html?lang=en) · [中文](../docs/prefix.zh-CN.md) · [Derivation](METHOD.md) · [Frozen design](https://github.com/ArtificialZeng/KineTape/commit/4eb4560) · [Every prediction](traces.json)

[![Two different decisions on a 300 g lift](../docs/prefix.png)](https://artificialzeng.github.io/KineTape/results/prefix.html?lang=en)

**At 55% progress the mass error averaged 26.25 g across 32 distinct evaluation recordings.** An ordinary difference in mechanical work gave 41.49 g. The difference comes from closing two imperfectly aligned joint paths with two virtual segments. Any common torque bias and symmetric linear spring term then drop out exactly. No model of the arm or fitted network enters the estimator.

The [NAD recordings](https://huggingface.co/datasets/frankzydou/NAD/tree/88838bce278e381a830a71af83e27dfbb1dac414/data/franka/lift_hold) come from a physical Franka Panda. We replayed them offline. Two complete labeled calibration lifts are required, 200 g and 600 g. Every query uses only the prefix of joint positions and measured joint torques from another execution of that scripted lift. All trials use the same arm, motion family, joint correspondence and physical units. **This leaves the first encounter with an uncalibrated physical arm open.**

## The most useful mistake

Select `test/300_001.csv` and an 80 mJ error allowance. The estimated range at 40% progress is 341.4–430.6 g. Its width looks good enough to give a ±50 g answer. The midpoint is 386.0 g, off by 86 g. At 80% the range is 341.4–346.2 g. The threshold answer, below 350 g, is correct, even though the true mass is still outside the range. The largest observed residual through both stops is 123.54 mJ. A narrow range can be misleading when the error assumption has already failed.

## Scoring

The [protocol](protocol.md) and code were pushed before the 33 query CSVs were retrieved. One cross-split pair, `test/200_006.csv` and `train/200_007.csv`, has [identical SHA-256](sha256.json) at the pinned revision. Neither file provided a reference. Retain the prespecified file counts and separately drop the training copy. File counts describe this release and do not imply independent samples.

At 55% of the reference chord, each cell gives mean absolute error followed by the count within 50 g. The interior subset covers 300, 400 and 500 g. The five official test files are included in both overall columns.

| Estimate | Frozen 33 files | Distinct 32 | Interior 21 | Official 5 |
|---|---:|---:|---:|---:|
| Closed work | 27.09 g · 30 | 26.25 g · 30 | 26.17 g · 21 | 23.16 g · 4 |
| Open work | 43.00 g · 19 | 41.49 g · 19 | 43.08 g · 12 | 33.33 g · 4 |
| Matched torques | 51.24 g · 14 | 50.94 g · 14 | 42.72 g · 13 | 40.90 g · 3 |
| Matched angles | 158.01 g · 2 | 161.19 g · 2 | 194.97 g · 1 | 113.29 g · 1 |
| Always 400 g | 115.15 g · 7 | 112.50 g · 7 | 66.67 g · 7 | 120.00 g · 1 |

All paths reached the 95% endpoint. On the 32 distinct records the remaining work forecast from 55% to 95% averaged **0.0485 J absolute error**. The open ratio gave 0.0509 J, matched torques 0.0723 J and the midpoint 0.1671 J. The first three all passed the 0.25 J tolerance every time. Closed work had higher worst-case error than open work, 0.169 J versus 0.133 J. Giving the interpolator the actual mass yielded 0.0443 J MAE. These numbers describe net joint work including arm motion. Negative work offsets positive work. There is no measurement of electrical consumption.

### Stopping at 80 mJ

| Decision | Files | Correct | Wrong | No answer | Median progress among answers | Truth in range at answer |
|---|---:|---:|---:|---:|---:|---:|
| Above 350 g | 33 | 29 | 0 | 4 | 25% | 27/29 |
| Within 50 g | 33 | 28 | 5 | 0 | 50% | 28/33 |
| Above 350 g, distinct | 32 | 28 | 0 | 4 | 25% | 26/28 |
| Within 50 g, distinct | 32 | 28 | 4 | 0 | 50% | 28/32 |

A fixed point estimate at 55% passed the mass tolerance more often than the early precision rule. [Scores](scores.json) include both tasks at 40, 80 and 160 mJ, unanswered cases, conditional coverage, the official subset and all 17 phases. With 40 mJ, the threshold rule made a mistake and had one conflict. With 160 mJ, the precision rule answered only 8/33.

### Does the choice of calibration matter?

In a [post hoc sensitivity check](sensitivity.json), remove the duplicated training copy and use all 5 × 6 pairs of low and high training references, always testing the same 21 intermediate masses. Closed-work mass MAE is 23.94–47.84 g, median 26.62 g. It improves on open work in 25/30 pairs and matched torque projection in 28/30. At least one reference pair leads to a threshold error. These are correlated comparisons on existing data. There are no additional independent trials here.

## Reproduce

Use Python 3.12, NumPy and curl. The replay itself opens offline. The first download fetches 35 CSVs, about 35 MB, from [Dou et al., Neural Actuation Dataset](https://huggingface.co/datasets/frankzydou/NAD/blob/88838bce278e381a830a71af83e27dfbb1dac414/README.md) and checks every file digest. Keep raw data outside the repository.

```sh
cd prefix
python -m pip install numpy
python benchmark.py /tmp/kinetape-nad --download
python score.py > scores.json
python sensitivity.py /tmp/kinetape-nad > sensitivity.json
python view.py
```

Run `python -m pytest tests/test_prefix.py -q` from the repository root with pytest installed. The [method](METHOD.md) gives a discrete cancellation proof, an identifiability obstruction, the exact input boundary and prior work. The dataset provides a nominal mass label for the recording, including approach and release. We do not use it as instantaneous force ground truth. Only the evaluator parses the query weight. No claims about deployed control, independent certification, unfamiliar tasks or superiority to a neural force estimator.

Source and credit · Zhiyang Dou et al., [NeuralActuator](https://arxiv.org/abs/2607.11734), RSS 2026. NAD is marked MIT on the pinned dataset card. The repository stores derived scores, predictions and checksums only.
