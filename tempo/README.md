# Tempo · One motor left

[Interactive study](https://artificialzeng.github.io/KineTape/results/tempo.html?lang=en) · [中文](../docs/tempo.zh-CN.md) · [Theory](THEORY.md) · [Records](https://github.com/ArtificialZeng/KineTape/releases/tag/tempo-1)

**48 of 48 unfamiliar simulated bodies reached a 3D attitude target with one working motor. All six internal rotors returned to their original angles.** The controller did not know which motor worked. The other five motors supplied zero torque but their bearings could still move. Locking those bearings makes every sampled goal unreachable.

[![The largest final error among the 48 trials](../docs/tempo.png)](https://artificialzeng.github.io/KineTape/results/tempo.html?lang=en)

## What changed

[Blink](../blink/README.md) sought two usable directions after motor loss. Here a single drive can supply different directions at different times. Passive rotors react as the driven rotor speeds up and slows down. If the resulting body rates are nonparallel, reversing the signed input can reset the rotors while leaving a small turn of the body. The controller repeats that effect to make it large enough to use.

The [continuous result](THEORY.md) gives a necessary and sufficient rank condition for this free, zero-momentum system with bounded scalar torque, unlimited time and exact shape return. It also explains why **one powered and one passive rotor** can suffice. A second result characterizes the ideal one-parameter stroke family. Neither proof guarantees the finite noisy planner will work on any particular body.

[The controller](solo.py) gets a known start, goal, port count, bounds, command interface and the assumption of one working drive. It scans the ports, estimates the effect of a short balanced burst, chooses its repetition count and identifies a compound action from two relative rotations. It optimizes the durations of a sequence with zero net input. No geometry, encoder, rate sensor, fault label, reward, prior training, reset or correction between the six final actions. It learns the input-to-rotation map needed for this task. Individual inertias and the full mechanical structure remain unknown to it.

## One drive from the start

The [single-drive design](SINGLE.md) was frozen in `3cbaa5b` after developing a separate two-port study. Forty-eight new asymmetric bodies each had one random working terminal, six free bearings and a random goal. Measurements have 0.0002 rad of angular noise. Success requires declaring arrival, holding within 0.25° for the last 50 ms, and keeping all unwrapped angles and all velocity components within 0.001 of zero in SI units throughout that hold.

| Quantity | Median | Maximum |
|---|---:|---:|
| Final hold error | 0.0495° | 0.1216° |
| Attitude readings | 9 | 11 |
| Opposing 80 ms pulse pairs | 1,022 | 5,474 |
| Simulated seconds | 193.5 | 906.59 |
| Peak rotor speed | 127.76 rad/s | 195.85 rad/s |
| Peak travel from home | 123.09 rad | 188.62 rad |
| Angle left on any rotor | 3.10 × 10⁻¹¹ rad | 2.69 × 10⁻⁹ rad |

All 48 used one six-action plan after identification. The descriptive exact 95% interval for 48/48 is 92.60–100%. These are conditional draws from a filtered generator. Time is simulated motion time. Pulse pairs are additional to standard strokes. A small number of observations can require thousands of torque reversals.

**Counterfactual.** Lock all passive bearings in place. Even if the driven rotor may finish anywhere, it can only rotate the body about its steady axis. Every goal moves that axis by at least 14.56° (median 68.15°), setting a lower bound on full attitude error. This is an analytical comparison for each goal. [modes.py](modes.py) separately integrates the actual delivered controls using exact linear velocity modes and a fourth-order Magnus rotation update with steps ≤0.5 ms. Across all 48, maximum final orientation disagreement with MuJoCo was 0.000549°. This checks numerical consistency with the same inertial assumptions, without independent physical evidence.

## Change only the angle of a passive shaft

[Two spherical-inertia rotors](twin.py) share a fixed hull, goal, gain, damping and noise stream. Shaft one is vertical and powered. The goal is a 90° turn about a horizontal axis. Eight settings were fixed in `8c4092f`. This is a deterministic mechanism check, separate from the 48 trials.

| Shaft angle | 0° | 15° | 30° | 45° | 60° | 75° | 89° | 90° |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Elapsed seconds | 395.2 | 164.4 | 105.6 | 95.3 | 105.6 | 163.2 | 1,562.2 | 395.2 |
| Hold error in degrees | 90 | .018 | .018 | .018 | .018 | .018 | .034 | 90 |
| Declared arrival | No | Yes | Yes | Yes | Yes | Yes | Yes | No |

At 0° the passive rotor moved at up to 14.44 rad/s but added no direction. At 90° it stayed still. In both cases the controller stopped after an unusable fit. At 89° the turn took over 16 times as long as at 45°. There is no speed-optimality claim.

## Separate experiment · losing motors during action

The [frozen protocol](PROTOCOL.md) in `a37deb5` covers 72 different 4-, 6- and 8-port machines with up to all but two drives lost. Here only **surviving** rotor angles must return. One failed plan can implicate a pair. One more measured stroke can rule out one or both members even if power fails during that test. [Derivation and observation budget](OUTAGES.md).

| Scenario | Infer | Enumerate pairs | Drop residual rotation |
|---|---:|---:|---:|
| Last cut 1–30 ms before braking ends | 72/72 | 41/72 | 0/72 |
| Cut during diagnosis too | 72/72 | — | — |
| Identical preset outage times | 72/72 | 72/72 | — |
| No cuts | 72/72 | — | — |

All 72 passed all four Infer scenarios. Late included 288 active cuts, median 21 readings and 117.6 s, and worst error 0.08564°. Pairs passed 24, 12 and 5 of 24 at 4, 6 and 8 ports. The two-sided paired exact tests for Late gave 31–0 and 72–0 discordances (p = 9.31 × 10⁻¹⁰ and 4.24 × 10⁻²²). The rule reacts to each policy's own actions. Actual failures can differ. On identical preset schedules Pairs tied, with slightly shorter median time (69.3 versus 71.3 s). No still-live member was discarded or intact pair wrongly rejected in the recorded trials. These are repeated tests on shared bodies. Dashes denote untested combinations.

## Context and limits

Shape-change attitude control already has a [satellite literature](https://skoge.folk.ntnu.no/prost/proceedings/acc05/PDFs/Papers/0163_WeB11_2.pdf). [One Wheel Is Enough](https://arxiv.org/abs/2612.15492) studies a wheel plus three magnetic torquers. Here the only powered element is a fixed-axis internal motor, with no external torque. The contribution under study is the connection between a transfer-rank criterion, passive rotors and sparse attitude-only identification. We do not claim historical priority or a general solution for unknown robots.

**Simulation only.** No collision geometry, bearing stiction, inertia variation with spin angle, angle stops, thermal limits, external wrench, nonzero initial momentum or sensor bias. Timing and command polarity are known. Real duty cycles could rule out these maneuvers. No flight or hardware safety claims.

## Reproduce and inspect

Use the repository root or extract KineTape-Tempo.zip. Install the [tested dependencies](../requirements-tested.txt). Unpack tempo-records.zip into `records/`. For the two controller replays only NumPy and SciPy are needed.

```sh
python -m tempo.replay records/2431025.npz --save actions.json
python -m tempo.replay records/2432090.npz
python -m tempo.replay records/2428000.npz --arm late
python -m tempo.report
python -m tempo.view records
python -m pytest -q tests/test_tempo.py
```

To regenerate from scratch, use a separate checkout. These commands replace the corresponding tracked data.

```sh
python -m tempo.study --jobs 4 --out records
python -m tempo.one --jobs 4 --out records
python -m tempo.twin records > tempo/twin.json
python -m tempo.modes records > tempo/modes.json
python -m tempo.report > tempo/report.json
python -m tempo.view records
```

[Single-drive actions](single.json) · [Two-rotor cases](twin.json) · [Modal check](modes.json) · [Outage detailed results](scores.json) · [Summary](report.json). One NPZ per mechanism or axis setting, with configuration, observation matrices, saved states and final hold. Single-drive moves encode zero-based port, cycles per burst, offsets, phase, start and end times, and cumulative endpoint count. The viewer numbers ports from one. The paths connect simulator endpoints for orientation only. The controller cannot see these intermediate states. Numerical optimization can vary across library versions.
