# Blink · When is it enough to act?

[Try all 96 new trials](https://artificialzeng.github.io/KineTape/results/blink.html?lang=en) · [中文](../docs/blink.zh-CN.md) · [Observation theorem](THEORY.md) · [Mechanical assumptions](MECHANICS.md) · [Release](https://github.com/ArtificialZeng/KineTape/releases/tag/blink-1)

A robot may have enough information to choose a useful action while several different bodies still explain what it sees. On body **2413005**, one packet of commands left eight possible sets of working motors. Every set contained motors 0 and 4. The controller stopped identifying motors, used that pair and held the target within 0.136°. The alternative that repeatedly corrected the turn without selecting a pair missed by 149°.

[![Eight possible explanations share the same usable pair](../docs/blink.png)](https://artificialzeng.github.io/KineTape/results/blink.html?lang=en)

The [latest study](SELECTION.md) uses 48 fresh simulated mechanisms, each in two conditions. **47/48 passed both conditions**, versus **1/48** under repeated corrections with the same limit of five additional attitude observations. [The preceding study](TRIM.md) failed its primary endpoint, 0/48. We kept that result and used new seeds for the next comparison.

## What information reaches the controller?

Each trial starts at rest at identity with six motor ports and a target rotation of 25–165°. The controller knows the mechanical family, action limits and sensor interface. It can request an orientation snapshot, then send many strokes without feedback. No encoders, angular rates, individual inertias, axis layout, motor gains, failure notifications or simulator states reach the policy. There is no training across bodies. Identifying the effective rotation of one stroke per port is sufficient for the first design. This does **not** recover a unique physical inertia or an arbitrary body topology.

The mechanism is a free spherical base with six concentric spherical rotors, unrestricted angles and no collisions. Each pulse applies torque for 0.2 s then lets the rotors slow for 0.4 s. Loss removes motor torque permanently, including midway through a pulse. Viscous drag remains. Without it, a single cut can trap rotor momentum and make rest impossible even with feedback. [Mechanics and margins](MECHANICS.md) derive the equations and a finite-time error estimate.

A pass requires the attitude error to stay within 0.25° for all 51 samples in the last 50 ms. Each still-powered rotor must return within 0.001 rad of home and all base and rotor velocity components must be within 0.001 in SI units. A failed rotor can stop elsewhere. Physical scoring uses MuJoCo at 1 ms and never feeds hidden truth back to the policy.

## Three studies in order

### 1. How often must the body look?

[Frozen first protocol](https://github.com/ArtificialZeng/KineTape/blob/1975c41021bc1ed4dedb79de1483fd2945ac2b99/blink/PROTOCOL.md) · [Scores](scores.json) · [Summary](report.json)

In an ideal rotation model with known response vectors, an unknown permanent loss can truncate any input. For a nontrivial exact turn and up to $f$ such losses, **exactly $f$ attitude snapshots are necessary and sufficient in the worst case**, given $f+2$ eligible ports. The [proof](THEORY.md) uses an adversarial interruption for the lower bound. For the upper bound, attempt a target turn with a pair. A miss implies at most one of those two can still work. Merge two such groups and try every cross-pair without another reading. If both groups still have a working member, exactly one pair produces the target turn. The others cancel. Each unsuccessful merge preserves the invariant. The final group must succeed because at least two motors survive. The argument needs no fault identities.

Unknown response columns cost extra observations. The [controller](policy.py) opens a motion with a calibrated input on each newly used port, measures the resulting rotation, plans the remaining turn and closes the earlier input in the same block. It uses up to six such readings plus four checks. The exact lower bound does not apply to the noisy, tolerance-based unknown-body task.

| 64 bodies with paired interventions | Passed | Median final error |
|---|---:|---:|
| Four targeted interruptions, two random orthonormal triads | 64 | 0.000856° |
| Same readings and lengths, discard previous residual | 0 | 127.861° |
| Try one pair per merge | 8 | 134.299° |
| Random early outages | 64 | 0.000597° |
| Outages during the first pulse window | 64 | 0.000717° |
| No outages | 64 | 0.000548° |
| Sensor error raised from 0.000001 to 0.0002 rad | 50 | 0.1711° |
| Alternating ±3% damping changes | 16 | 0.4062° |

In the main condition all four cuts interrupted active torque on all 64 bodies. Maximum hold error was 0.002675° or less. Nominal four-loss median duration was 206.4 s. The full controller and the residual-discard control both took ten readings. Single reached four active interruptions on only 24 bodies because its shorter schedule changed exposure. Random outages can affect idle ports. The clean controller used three readings on every body. Exact body-level 95% interval for 64/64 is 94.4–100%. Paired discordant-body two-sided p values were 1.08 × 10⁻¹⁹ and 2.78 × 10⁻¹⁷ in the declared order.

### 2. One more reading and a smaller motion

[Frozen correction protocol](https://github.com/ArtificialZeng/KineTape/blob/c428d65cd9f46a72c94a6901f963319f4c07c5da/blink/TRIM.md) · [Scores](extra.json) · [Summary](comparison.json)

A closed two-axis motion has no linear net rotation and its leading quadratic term points perpendicular to both axes. An in-plane error of size $e$ needs a motion of order at least $e^{1/3}$. A retracing construction attains this local worst-direction order. [The derivation](THEORY.md#4-small-corrections-have-a-different-scale) motivates a short eight-pulse numerical correction. Reapplying the large half-turn construction to a small error can magnify calibration errors.

| Prefix | Before | Large correction | Short correction |
|---|---:|---:|---:|
| Previous noisy cases | 50/64 | 51/64 | 64/64 |
| Previous unequal damping | 16/64 | 15/64 | 64/64 |
| New, both noise and ±10% damping | 6/48 | 8/48 | 48/48 |
| New, same perturbations and irregular axes | 0/48 | 0/48 | **0/48** |

All three methods had zero successes on the paired primary endpoint of passing both fresh conditions. On irregular axes the short motion reduced median error from 11.749° to 1.838°. The required tolerance was still 0.25°. The rotated base response no longer scales as a single fixed axis times the pulse amplitude. Blind cancellation across many inactive pairs is especially vulnerable.

### 3. Use a repeated stroke as evidence

[Frozen selection protocol](https://github.com/ArtificialZeng/KineTape/blob/e14c1c84ec2de00ca8532621d0468daa61c81283/blink/SELECTION.md) · [Scores](selection.json) · [Summary](outcomes.json) · [Selection policy](select.py)

A stroke repeated at its original amplitude can still produce the measured rotation even if scaling it gives a poor prediction. Issue the calibrated strokes on 0, 2 and 4, then read attitude once. Test which of 57 sets could have produced this change. If all surviving explanations share a usable pair, stop probing. Otherwise try 1, 3 and 5. Restore the probe inputs and correct with that pair up to three times. [The packet bound](MECHANICS.md#why-the-extra-study-fails-and-what-still-holds) explains why the true fixed set stays in the list under the stated assumptions. It covers pair selection only. The final controller is numerical.

Both methods start from the same physical state after the earlier blocks. No new cut occurs during this additional repair. Both can request at most five additional readings, including the first residual. Repeat spends them on up to five short corrections across all candidate cross-pairs. Choose can use up to **15 total** snapshots including the original learning phase and checks.

| 48 new irregular bodies | Choose | Repeat | Median extra slots, choose / repeat |
|---|---:|---:|---:|
| Four targeted losses | 47 | 38 | 28 / 288 |
| One to three scheduled random losses | 48 | 1 | 28 / 240 |
| Both conditions passed on the same body | **47** | **1** | — |

The paired comparison has 46 wins and no losses, exact two-sided p = 2.84 × 10⁻¹⁴. The 95% binomial interval for 47/48 is 88.9–99.9%. All 192 targeted cuts interrupted active pulses. In the random schedule only seven cuts across 48 trials hit an active pulse and an early stop can precede a scheduled outage. Median total times for Choose were 232.8 s and 172.8 s respectively. The controls share a read ceiling, with different actions, elapsed time and computational cost.

- In 95 of 96 trials the policy requested a packet. All 95 retained the true set and selected two working motors. One flight had already stopped. Of 61 selections with ambiguity remaining, 60 succeeded.
- The single miss was **2413009**, with motors 0 and 4 correctly selected. Its final error was 0.26191°. The policy used four extra readings and reached its limit of three corrections. This is a failure even though another reading could have fit the observation budget.
- On the 48 old irregular cases used for development, Choose passed 48 and Repeat passed 29. These are retrospective and excluded from the fresh denominator.

These studies share the same mechanical inspiration and different assumption sets. Results are internal, with no real-time, independent, flight-hardware or general-robot claim. The controls are internal ablations. See [related work](THEORY.md#5-context-and-boundaries). Requiring new failures during the final packet, substantial friction uncertainty, unknown joint types and bounded travel would change the problem.

## Reproduction

Run at the repository root or extract `KineTape-Blink.zip`. Use CPython 3.12 and [tested dependencies](../requirements-tested.txt). Open `blink.html` offline. Unpack `blink-flights.zip`, `blink-trim.zip` and `blink-selection.zip` into one `records/` directory. For the following replays only scheduled observations and targets are read before generating the commands. MuJoCo is required for physical tests, not for replay.

```sh
python -m pip install -r requirements-tested.txt
python -m blink.report
python -m blink.compare
python -m blink.outcomes
python -m blink.replay records/2411000.npz
python -m blink.reconstruct records/selection/2413005.npz --kind partial --save commands.npy
python -m blink.reconstruct records/selection/2413009.npz
python -m blink.view records/selection
python -m pytest -q tests/test_blink.py
```

The three archives contain 64, 112 and 96 NPZ files. Reused trials store only continuations in the later archives. Use `numpy.load(..., allow_pickle=False)`. Commands are (port, amplitude) pairs. Times are requested read indices in complete slots. Cuts are private times in milliseconds from the origin, with infinity denoting no cut. States contain time, base position, scalar-first quaternion, six hinge coordinates, six base and six rotor velocities. States are stored after each stroke. Hold arrays retain all 51 scored samples. Commands and sensor streams for each method are separate from privileged scoring fields. Summary arrays give minimum, median, 90th percentile and maximum, except `comparison.json` which omits the minimum.

To regenerate the experiments, use a fresh copy because the commands replace score files. The last two studies depend on the preceding archives.

```sh
python -m blink.study --out records --jobs 8
python -m blink.report > blink/report.json
python -m blink.extension records --jobs 8
python -m blink.compare > blink/comparison.json
python -m blink.selection records --jobs 8
python -m blink.outcomes > blink/outcomes.json
python -m blink.view records/selection
```
