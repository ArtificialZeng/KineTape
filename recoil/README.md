# Recoil · Can a robot feel an unseen load slip?

[Explore all 296 simulations](https://artificialzeng.github.io/KineTape/results/recoil.html?lang=en) · [中文](../docs/recoil.zh-CN.md) · [Derivation](THEORY.md) · [Primary protocol](PROTOCOL.md) · [Follow-up](FOLLOW.md) · [Download](https://github.com/ArtificialZeng/KineTape/releases/tag/recoil-1)

A free-floating mechanism receives six anonymous servo ports. The task is to move the center of a load by 20 mm in a given 3D direction. During delivery an internal spring can move the load by 9 mm relative to its mount. There is no object tracker. Can motion of the robot reveal motion of the object?

**The key measurement is the displacement of the empty robot's center.** Its mass-weighted change and the load's must cancel. Matching finite joint poses before and after pickup lets the robot learn the mass ratio and its own center map, even with different rotations and different routes to those poses. The controller never gets the simulated inertia matrix, tree, joint axes, forces or world positions. Actuation and calibration routines are programmed. It gets a calibrated clock, ideal attitude, biased noisy acceleration, encoders, known home and two ideal attachments on request. No pretraining.

[![Actual endpoints in one paired trial](../docs/recoil.png)](https://artificialzeng.github.io/KineTape/results/recoil.html?lang=en)

## Primary results

Each pair shares identification, the loaded state and the first delivery command. Success requires both declaring completion and reaching the target within **1 mm**. The rigid baseline learns its own attachment geometry. It has the same action generator, budget and sensors. Each arm receives the same noise sequence up to its own stopping time.

| Case | Bodies | Recoil successes | Rigid successes | False stops, recoil / rigid |
|---|---:|---:|---:|---:|
| Hidden shift | 96 | 56 | 0 | 7 / 63 |
| Fixed load | 48 | 23 | 26 | 4 / 1 |
| Shift, 6× acceleration noise | 24 | 0 | 0 | 12 / 12 |
| Parallel axes | 8 | Withheld all | Withheld all | 0 / 0 |

The primary success interval is 47.8–68.3% versus 0–3.8% (exact 95%). Of discordant pairs, 56 favored recoil and zero favored rigid (two-sided exact p ≈ 2.78 × 10⁻¹⁷). Median first-action observation error was **0.440 mm vs 9.025 mm**. On fixed loads rigid estimates were more accurate, 0.175 mm versus 0.391 mm. This comparison isolates a hidden shift under a specified estimator assumption. It does not establish superiority to other slip-aware controllers.

All 96 primary bodies recovered every parent, the active path and the new mount. Every estimated mass fraction was within 0.01 absolute. Median signed-axis angular error across all hinges was 0.276°. The controller stopped after 3 to 8 paired poses by design, with a median of 8. Median identification time was **105.6 simulated seconds**. The load traveled a median 451 mm including probes, sampled every 20 ms. That is substantial movement for a 20 mm goal. Of the 40 delivery failures, 33 exhausted the action budget. Reachability was never used to select cases.

## Fresh test of closed-path compensation

At the end of the identification excursions the joints return home. The base can still be rotated. Recompute translation from this rotation and the combined center, dropping 24 intervals of accumulated noise. In this experiment the shift occurs after that anchor. The follow-up compares two recoil controllers.

| Group | Median first observation error, integrated → corrected | Successes | False stops | Correct / false after optional veto on corrected arm |
|---|---|---|---|---|
| 80 shift | 0.539 → 0.139 mm | 49 → 55 | 7 → 1 | 53 / 0 |
| 40 shift, 6× noise | 2.288 → 0.765 mm | 2 → 14 | 22 → 13 | 0 / 0 |

All six and all twelve discordant deliveries favored compensation, respectively. The noise veto is a conservative post-stop diagnostic. It forfeited two correct stops on the regular group and **accepted nothing** at high noise. Zero observed false stops is no safety guarantee.

## Scope

This is a first-use simulation with extensive prescribed probing. The assumed class is a six-hinge free flyer with no external forces and stop-to-stop motion. The full tree search evaluates 16,807 candidates. The model identifies center contributions and signed axes, leaving individual inertias, absolute masses and joint origins unresolved. A station supplies the initial base grip. An ideal second grip takes the same load at home. There is no camera, approach, contact acquisition, collision checking, attitude drift, hardware test or proof for arbitrary morphologies. The simulator constructs interval-averaged acceleration from velocity changes. The closest comparisons and the limits of the equations are in [Theory](THEORY.md).

## Reproducibility

Use CPython 3.12 and [the tested dependencies](../requirements-tested.txt). The original controller and protocol were frozen at `3fd7114`, the follow-up at `ba354c3`. Local freezes in Git history are author checks, without independent preregistration. From the repository or source bundle root, the following commands use saved data.

```sh
python -m recoil.report
python -m recoil.follow
python -m recoil.view
python -m pytest -q tests/test_recoil.py
```

The [release](https://github.com/ArtificialZeng/KineTape/releases/tag/recoil-1) provides seven primary and five follow-up archives. Each is independent. Extract the first primary archive and run `python -m recoil.replay recoil-records/shift-2311000.npz`, or extract the first follow-up archive and run `python -m recoil.replay closure-records/noise-2316000.npz`. The replay checks both decisions from recorded sensors without the dynamics engine. A port command is `u`. Policy inputs are `q`, `att` in scalar-first quaternion convention, and `a`. Prefix channels are shared. Delivery arrays have an arm name prefix. Truth channels include `dx`, `offset`, `shift`, `point`, `qerr`, padded `velocity` and `true_axes`. These are evaluator diagnostics only.

The [primary scores](scores.json) and [follow-up scores](closure.json) store all bodies. In [report](report.json) and [paired](paired.json), three-element summaries are median, 90th percentile and maximum. Histories give paired pose count, fraction estimate, rank, smallest singular value and residual norm. To simulate again in a disposable checkout, use `python -m recoil.study /tmp/recoil-new 6` and `python -m recoil.follow /tmp/closure-new 6` with new output directories. These replace their respective score files. Floating-point results can vary by platform.
