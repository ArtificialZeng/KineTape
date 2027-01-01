# Weave · Can a different grip reveal the load?

[Interactive study](https://artificialzeng.github.io/KineTape/results/weave.html?lang=en) · [中文](../docs/weave.zh-CN.md) · [Derivation](THEORY.md) · [264 raw records](https://github.com/ArtificialZeng/KineTape/releases/tag/weave-1)

A free-floating robot must move a load 20 mm in a given direction. It receives anonymous hinge ports, a base inertial signal, encoders and one direct pickup on a hidden link. The load can slide while the robot is still trying to identify it. Can the robot learn its structure and determine which physical grip makes the mass measurable?

[![Compare support choices and actual target distances](../docs/weave.png)](https://artificialzeng.github.io/KineTape/results/weave.html?lang=en)

## The same motors, a different answer

In the center-balance model, a terminal load on a serial chain can absorb a change of mass fraction into unknown lever arms. Moving the fixture inward leaves a joint outside the carrying path. If its motion contributes an independent signal, the fraction becomes identifiable under the assumed path and slip line. This is a conditional identifiability result for a particular regression.

We intervened on the grip of **64 fresh simulated chains**. The commands through 910 ms, empty trajectory, body, cargo center, hidden spring shift and noise stream were paired. The evaluator supplied three comparison fixtures. A fourth arm picked a port from its own inferred geometry. All fixtures can take the same object at home. No physical approach was simulated.

| Grip | Passed at 910 ms | Committed | Correct path and fraction at commitment | Delivered within 1 mm | False stops |
|---|---:|---:|---:|---:|---:|
| Terminal link | 0 | 0 | 0 | 0 | 0 |
| One joint inward | 23 | 37 | 30 | 27 | 9 |
| Nearest base link | 53 | 53 | 53 | 43 | 1 |
| Selected by the robot | 53 | 53 | 53 | 43 | 1 |

All counts use 64 as denominator. Eleven empty fits withheld before pickup. The 910 ms screen requires the path, mass fraction within one percentage point, strength and residual checks. The predeclared one-inward comparison yielded 23 discordant pairs in its favor and zero in reverse (two-sided exact p ≈ 2.38 × 10⁻⁷). Every selected site matched the nearest-base rule. Identical sites reuse a single run. The selector showed **no advantage over that fixed placement**. See the [intervention protocol](GRIP.md), [individual trials](grips.json) and [summary](intervention.json).

## Main study with unknown mounts

The [first experiment](PROTOCOL.md) preceded the grip intervention. The controller infers ancestry from mixed center derivatives and refines a few candidate trees with full rotations. For each candidate holder it rotates measurements into that frame, projects out unobserved sliding along one fixed line and tests whether the remaining signal distinguishes load fraction. A provisional fit starts a goal-directed motion during identification. Two consecutive valid fits with the same path and close fractions are required for commitment.

| Family | Bodies | Exact tree | Committed, early arm | Delivered early / late | Early false stops |
|---|---:|---:|---:|---:|---:|
| Random six-hinge tree, slider | 96 | 87 | 87 | 56 / 56 | 1 |
| Sixfold acceleration noise | 40 | 37 | 33 | 10 / 9 | 9 |
| Fixed load | 24 | 22 | 22 | 15 / 16 | 0 |
| Nine hinges | 24 | 23 | 24 | 16 / 16 | 0 |
| Serial tip | 16 | 14 | 0 | 0 / 0 | 0 |

**Primary outcome** was 56/96 correct stops within 1 mm (exact 95% interval 47.8–68.3%). Eight withheld before pickup, one after, 30 exhausted the budget and one declared completion outside tolerance. In 55 cases the same run also recovered the tree, carrying path and fraction within one percentage point. On the 88 available records, the same first 910 ms yielded 84 correct path-and-fraction estimates with projection versus 3 ignoring slip. This diagnostic ignores the extra strength and residual conditions of the separate fixture test. Fixed loads gave 21 correct estimates with either method out of 22 available.

The two steering policies shared the first 600 ms of loaded commands. At 910 ms, 81 of the 88 active primary pairs were closer with early steering and seven tied. The median paired gain was 2.76 mm. **Exactly the same 56 bodies ultimately succeeded**. The optional post-stop reserve retained 55 correct stops and one false stop, rejecting every completion on the high-noise arm. These thresholds cannot certify safe action.

For the 87 primary commitments, the median loaded prefix was 0.91 seconds and the median total simulated time was 7.996 seconds including a 4.356-second empty sweep. Median sampled load travel was 47.73 mm. [Recoil](../recoil/README.md) used a median 105.6 seconds of identification, matched endpoints and a handoff. Weave changes the sensing rate for encoders, trajectories, fixtures and timing of slip. This comparison is descriptive. It cannot yield a controlled speedup factor.

## Assumptions and reproduction

The mechanism class, calibrated home, ideal pose-preserving pickup and zero external forces are supplied. The mixed empty stroke is prescribed. Attitude is exact, encoder noise SD is one microradian and the evaluator synthesizes 500 Hz interval-average specific force from velocity changes with constant unknown bias and sensor noise. At commitment, posture corrections use programmed bounded optimization and approximate rest intervals. No neural training, simulator inertia access, camera or measured cargo position. There is no hardware, grasp acquisition, contact or arbitrary-body result. Scope and nearby work appear in the [theory note](THEORY.md).

Use Python 3.12 and the [tested dependencies](../requirements-tested.txt). Local protocol freezes are `82a6cbd` and `c355112`. Following a finite-difference test we moved subtraction of the home offset from the forward helper into the residual function to align the helper with its Jacobian. The fitted expression and saved results are unchanged. These are author experiments without independent preregistration.

```sh
python -m weave.report
python -m weave.grip
python -m weave.view
python -m pytest -q tests/test_weave.py
```

The [release](https://github.com/ArtificialZeng/KineTape/releases/tag/weave-1) includes a self-contained viewer, source, scores, three independent weave-records archives and one grip-records archive. Extract the grip archive and run `python -m weave.replay grip-records/grip-2336001.npz` to replay decisions using NumPy and SciPy without simulation. In NPZ files, `u` is the command. Only `q`, `att` and `a` are sensor streams. The sampler stores `truth` every 10 ms for scoring. Prefixes identify the shared empty run and alternative loaded arms. Identical fixture branches refer to their shared `record` key. `at910.json` is extracted for the viewer by passing the grip records directory to `python -m weave.view`.

[Main records](scores.json) store histories as tick count, fraction estimate, ordered path, residual, strength and whether early steering was active. Unaccepted estimates may be outside physical limits. [Summary](report.json) uses group counts, with continuous delivery statistics conditioned on commitment. To simulate new copies, use a disposable checkout and fresh output directories for `python -m weave.study /tmp/weave-run 6` and `python -m weave.grip /tmp/weave-grips 6`. These overwrite the respective score JSONs. Solver wall time is excluded from simulated durations.
