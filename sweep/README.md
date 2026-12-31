# Handover without a velocity sensor

[Compare all predictions](https://artificialzeng.github.io/KineTape/results/sweep.html?lang=en) · [中文](../docs/sweep.zh-CN.md) · [Protocol](protocol.md) · [Results](data/summary.json)

[![Three estimators on the same records](../docs/sweep.png)](https://artificialzeng.github.io/KineTape/results/sweep.html?lang=en)

We remove the velocity input from exploration feedback, dynamics identification and handover. The only task-specific request is the index of a visible point at home and a destination. The controller still needs known zero at rest, 2 kHz port positions and efforts, synthetic partial 3D clouds, a rigid tree model class and a high-bandwidth actuator interface. After identification it fixes the final 950 ms of motor effort in advance. The [previous experiment](../glide) used exact servo velocities and logged identification samples less frequently. The two seed sets and measurement budgets differ.

## Mechanism

For step size h the simulated update gives vₜ = (qₜ − qₜ₋₁)/h. Form the instantaneous inverse dynamics matrix Y at the observed positions and their first and second differences. Apply the **same** normalized length-196 sine-fourth window to Y and motor efforts u, with a 20-tick stride. The fitted equations are (Σ wₜYₜ)θ = Σ wₜuₜ. Averaging positions and velocities before evaluating the nonlinear Y generally produces different equations. Filtering regressors and efforts is established practice in [robot identification](https://www.mdpi.com/2076-3417/11/9/4303). Here it is used inside a first-motion controller with inferred geometry.

A scalar constant mass illustrates noise sensitivity. With position errors bounded by δ, the worst noise contribution in one unsmoothed second difference is 4δ/h². In the weighted sum, shifting differences onto the zero-extended window gives δ‖Δ²w‖₁/h². For this window the ratio is 0.00028323. This example gives no uniform bound for configuration-dependent inertia or noisy geometry.

The final controller needs a velocity **now**. Use the fitted law to solve M(q) a = u − b(q,v) at recent points. Reject an estimated minimum eigenvalue ≤0.01. In the exact discrete system, for any length L,

```text
vₜ = (qₜ − qₜ₋L)/(L h) + (h/L) Σᵣ₌₁…L₋₁ r aₜ₋L₊ᵣ .
```

This follows by writing the first term as the average of the last L velocities. Average the corrected estimates for lengths 21 through 40. This reduces the direct sensitivity to endpoint noise but introduces dependence on the model. All calculations use only the available history. The ground-truth transfer velocity is recorded solely for scoring.

## Fresh trials

Four cases per modified [Menagerie model](../nameless/README.md) in the main cohort and two per model under stress. All launches start from the same live state used for exploration. Maximum point displacement error is 5 µm per observation. Motor effort noise is bounded by 0.00020. Position noise per port is ±10⁻⁶ or ±5×10⁻⁶ in normalized units. See the [frozen protocol](protocol.md).

| Group | Passed | Declined | Executed and failed | Median peak hold error among launches |
|---|---:|---:|---:|---:|
| Main | 31/32 | 1 | 0 | 0.078 mm |
| Stress | 6/16 | 9 | 1 | 0.676 mm |

In 27 main cases the program was fixed at 700 ms, in four at 1,080 ms. The other case, 94026, still exceeded the fit residual gate at 1,460 ms. All 31 launched cases recovered the points and motor tree. Median maximum velocity error at handover was 0.0000691 versus 0.002693 for one backward difference. The corrected estimate was better in all 31.

| Matched prediction on the 31 launched main paths | Median per-run RMS effort error | Maximum error ≤0.055 |
|---|---:|---:|
| Direct differences | 4.50243 | 0 |
| Window sensor inputs first | 0.13153 | 6 |
| Window dynamics rows and efforts | 0.000404 | 31 |

These predictors use identical measurements, learned geometry and planned states. Only the third drives the robot. They are diagnostic comparisons on the launching policy's selected paths. They do not establish closed-loop success rates for the other two estimators.

**Counterexample 95005.** The modified iiwa14 reached a nominal effort error of only 0.02308, yet its maximum arrival-and-hold error reached 11.727 mm. All seven stress launches met the effort gate. Only six held within 2 mm. This is a failure of task-level sufficiency. A small residual on the nominal force path need not keep the actual robot near that path.

## Reproduce

Use the [tested dependencies](../requirements-tested.txt) and run from the repository root.

```sh
python -m sweep.replay 94000
python -m sweep.replay 94026
python -m pytest -q tests/test_sweep.py
python -m sweep.page
# Full dynamics experiment, using pinned upstream XML
python -m nameless.models scratch/external
python -m sweep.batch scratch/external scratch/position-study
```

[All sensor packets](data/packets) · [Trial records](data/results.jsonl) · [Estimator](weak.py) · [Controller and scoring](run.py)

The first four commands work offline. Inputs have no native model names inside the packets, link labels, velocities, accelerations or simulator states. The clock and noise convention are specified by the experiment. Fixed-base simulation, no contacts, no command latency and synthetic points. No hardware or independent validation. Do not apply simulated commands to a real machine.
