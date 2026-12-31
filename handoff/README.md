# When to stop identifying the body

[Five-page research note](ten-measurements.pdf) · [中文](../docs/handoff.zh-CN.md) · [Protocol](protocol.md) · [Data](data/paired.jsonl) · [Proof of the exact ten-query bound](../glide/THEORY.md)

The [position-only controller](../sweep) had a failure with a peak point error of 11.727 mm despite a good nominal force prediction. We used those historical cases to develop a task-space sensitivity score. Among 38 historical launches the failure scored highest at 1.306 mm, substantially underestimating its realized error. We froze a 0.600 mm threshold before 48 new trials.

![Two scores versus observed error for every original launch](../docs/handoff.svg)

## A prospective comparison

All 48 trials started with the same policy and one live state per case. Each used one of eight [modified Menagerie models](../nameless/README.md). Six seeds per model, three at ±3×10⁻⁶ position error and three at ±5×10⁻⁶ in normalized port coordinates. The controller received no velocity channel. Both rules retained the original effort, fit, IK and command gates. The new rule can postpone a launch for more sensing or decline at the deadline. At the first disagreement we saved a copy of the state and evaluated the original action on it only after the new policy finished. No other trajectory was replayed.

| Rule | Complete passes | Declined | Launched and failed |
|---|---:|---:|---:|
| Prior gates | 27 | 19 | 2 |
| Additional sensitivity screen | 27 | 21 | 0 |

The overall completion count was unchanged. The rule converted one failure into a pass and another into a refusal. It also discarded one successful action. Only four decisions changed. No safety guarantee follows from this sample.

| Seed | Original peak error | New outcome | Initial sensitivity |
|---|---:|---:|---:|
| 96004 | 0.734 mm | Declined | 0.640 mm |
| 96005 | 2.082 mm | Declined | 0.893 mm |
| 96009 | 2.753 mm | 0.331 mm | 0.969 mm |
| 96010 | 0.996 mm | 0.800 mm | 0.730 mm |

For 96009 and 96010 the launch moved from 700 to 1,080 ms. In 96009 the next score was 0.405 mm. Among the 29 launches that the original policy accepted, the Spearman rank correlation with realized maximum point error was 0.827 for task sensitivity and 0.132 for the prior meter-only width. These are descriptive correlations in the eligible subset. Threshold selection used earlier cases. There are only eight distinct base models.

## From an effort residual to an endpoint

Given the fitted inverse dynamics f(q,v,a,θ), evaluate K = ∂f/∂q, D = ∂f/∂v, M = ∂f/∂a and Y = ∂f/∂θ along the planned maneuver. The effort program is fixed. A first-order perturbation therefore satisfies

```text
M δa = −K δq − D δv − Y δθ
δv(next) = δv + h δa
δq(next) = δq + h δv(next)
```

The implementation evaluates local linearizations every 40 ticks and near arrival, interpolates the resulting acceleration maps and propagates all 1,900 steps. Model directions are the retained right singular vectors of the regression divided by their singular values. Initial position scale is the port error bound divided by √3. Initial speed scale uses a 14 ms displacement. Model scale is the larger of 10⁻⁵ and the fit RMS. Project position sensitivity into the target Jacobian at the selected endpoint. Use the largest Frobenius norm of the scaled map from arrival through the hold.

This score is neither a calibrated confidence interval nor a worst-case bound. It ignores state-model correlations, errors in the geometry and high-order effects. The noise scales, interpolation and 0.600 mm cutoff are empirical choices. The simulated robot experiences no computation delay, contact, actuator lag or real camera. No hardware tests.

## Inspect and reproduce

Use [tested dependencies](../requirements-tested.txt) from the root. The replay command reconstructs the additional gate from a sensor prefix, conditional on the original checks. It reads the declared noise bound for the seed group. The first two calls show different decisions on 96009 without loading robot XML.

```sh
python -m handoff.replay 96009 1400
python -m handoff.replay 96009 2160
python -m pytest -q tests/test_handoff.py
python -m handoff.report
python -m handoff.figure
python -m nameless.models scratch/external
python -m handoff.batch scratch/external scratch/paired
```

[All prefixes](data/packets) · [Aggregate and changed cases](data/summary.json) · [Sensitivity code](risk.py) · [Fork logic](batch.py) · [Research note generator](paper.py)

To rebuild the five-page note run `python -m handoff.paper` with ReportLab 4.4.10 and the checked-in summary. The published layout uses the macOS Georgia and Arial fonts. Other systems fall back to PDF standard fonts.
