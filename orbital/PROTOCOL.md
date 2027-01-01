# Orbital · Evaluation plan

Freeze this file, generator, inference code and controller together before opening the following 240 seeds. Development on small seeds below 100 used the same simulator families, including serial and random trees, a loose carriage, noise and lack of noise. This is a local Git freeze by the authors. Each seed is a new body. Use one CPU thread per process for numerical libraries.

| Group | Range inclusive | N | Question |
|---|---|---:|---|
| tip | 2371000–2371127 | 128 | Can actively chosen motion help a serial robot place a load with three hidden translation axes? |
| tree | 2372000–2372047 | 48 | How well does the same procedure transfer to a random tree and random holder? |
| loose | 2373000–2373063 | 64 | Can the same inverse reconstruct motion even with no restoring force? Estimation only. |

## Observation contract

[Generator](plant.py) · [Scoring](study.py) · [Policy](policy.py) · [Inverse](inverse.py)

One continuous MuJoCo flight per arm in zero gravity from rest. Six independently commanded position servos and six matching encoders in unknown physical order, base attitude and interval mean acceleration in the initial base axes of each 2 ms tick. Attitude is exact. Encoder noise standard deviation is 1 µrad, accelerometer noise 0.006 m/s² and its constant per-axis bias has standard deviation 0.13 m/s². No position, payload, time of disturbance, force, mass, inertia, structure or simulator state is supplied. The policy knows the port convention, sensor convention, hinge-tree family and that the rigid cargo rotates with a single link. It can request an uninstrumented, bilateral planar guide at an unknown base point and one synchronized pickup at home. The task is a 20 mm displacement in a random direction expressed in pickup axes. No reset inside an arm, no training. An empty motion (3,660 ticks), guide (960) and loaded probe (700) are shared before branching.

The unobserved carriage translates in a random orthonormal frame. The two delivery groups have distinct diagonal stiffnesses and damping, with 3–7 independent signed reference increments in each of two windows. Start ticks are 40–509 and 710–964 from pickup, duration 1–96 ticks, magnitude 4–14 mm each, overlapping changes allowed. They finish early in the first delivery leg. In loose, set stiffness and damping to zero and apply random piecewise constant internal generalized forces of SD 0.85 N per axis, durations of 6–49 ticks. No actuator on the carriage is available to the policy. These are ideal slides without finite stops, collisions or limits on travel.

## Outcomes

Primary comparison is the **paired success count** for aimed versus direct on tip. Compare aimed versus random second, with a fixed sequence test at 0.05 (two-sided exact binomial test on discordant pairs). Use the same policy, numerical settings, budget, force history, noise by tick and stopping thresholds. Fresh data are not used for tuning. Report all failures. The three arms start from identical copies of the state after the probe.

- Aimed adds two short pulses in the two strongest right singular directions of the estimated displacement Jacobian.
- Random uses identical temporal waveforms on two random orthonormal directions, generated per leg independently of the body. The additive command norms match by tick. This does not equate work or cargo travel.
- Direct uses the target correction alone.

Allow up to six further legs of 555 ticks. Each declared stop must hold within 1 mm for **all 101 samples** at 0, 2, …, 200 ms under unchanged command, hidden from the policy. Withholding, budget exhaustion or a missing estimate counts as failure. Record false stops separately. Also evaluate stopping at the first point forecast below 0.75 mm without further checks, using a separate hold from that exact state if rejected. This control follows the same action history to that point. Report median post-probe travel and the first correction endpoint estimation error by arm. No adjustment for reachability.

Secondary outcomes at the end of the loaded probe include exact parent array, exact holder plus load fraction error at most 0.01, 3D displacement RMS over all 700 observations and its 90th percentile across bodies, slide RMS and the unrefined linear inversion on the same data. The reconstructed trajectory uses all samples through the decision. Medians use available records with denominators. Report loose separately, including scale of actual motion. No delivery claim on loose. The experiment does not test disturbances beginning after a stop decision.
