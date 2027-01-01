# Cove · Prospective protocol

Can a robot learn the structure and scale of its body while carrying a load along a short corridor? Freeze the controller, draws, score and comparisons together before running these seeds. Development used unrelated seeds below 100. No draw replacement. Resume only from complete records of this version.

## Task and observation boundary

Reuse the [Sounding plant](../sounding/plant.py) and [sensor model](../sounding/PROTOCOL.md). A free planar base at rest carries 6–9 unknown prismatic stages in a tree. Motor and sensor conventions, sampling rate, slide family and a coarse interval for unloaded-to-payload mass ratio [1.4, 6.5] are known. The first 4 s are empty. By 7 s a stationary load has latched inelastically at an unknown point on an unknown link. The actual frame is uniform from 4.6 s to just before 6.6 s. No event flag. No planar external wrench, grasp search, hard joint stops or other contacts.

Inputs are a random 20 mm world displacement and a signed 0.19–0.31 rad turn, dimensionless encoders, world-referenced yaw, a hidden co-oriented two-axis accelerometer and at most one package-to-latch range. No XY tracking, model, true parameters or noise level. Centered accelerations arrive one frame late. Apply ±8 standard gravities **per axis after noise and bias, before inference**. Discard any 35-sample acceleration regression window containing a saturated reading. Gaussian noise SDs are 0.00001 in yaw and normalized slides, 0.12 m/s² in acceleration and 4 mm in range. Stress multiplies yaw and slide SD by 10 and acceleration SD by √10. Constant bias SD is 0.3 m/s² per axis.

Use the initial empty survey to estimate the sensor-rooted tree, then lower the excitation. Locate the change from persistent acceleration residuals and a local impact detector. Starting at 8 s fit the attachment and loaded dynamics on one-second extensions through 13 s. Require repeated topology and a change score ≤0.09. Then use a 9 s motion including settling to advance and collect data. Refit the joint model. Range only on an inferred path covering every edge. The stopping gate is heuristic. Each rollout starts fresh.

## Fixed draws

| Noise | Matched far pairs | Side singles | Branched singles |
|---|---|---|---|
| Regular | 2201000–2201031 | 2201500–2201531 | 2202000–2202031 |
| Stress | 2203000–2203019 | 2203500–2203519 | 2204000–2204019 |

Each far draw makes light and heavy chains with matched internal dynamics, same goals and sensor noise, package opposite the latch. Each side draw alternates light and heavy by parity and independently selects any other package link. Trees have arbitrary package placement. **156 draw units, 208 bodies.** A pair passes only when both finish. Report groups and noise levels separately. Include refusals in denominators.

## Score and controls

From the capture pose through all identification, transport and turning frames, the true world latch must stay within 20 mm of the closed pickup-to-goal segment. Score at 400 Hz. At placement recover the capture yaw. At the final checkpoint reach the requested turn relative to capture. Both require position within 1 mm and yaw within 0.006 rad throughout the last 250 ms. During the turn including the placement checkpoint, stay within 2 mm of the goal. Up to eight steering loops per heading correction. No reset between phases.

Fork the same post-survey state with common range noise. Primary `guided` uses a nominal 12 mm allowance around the latter half of the segment for the largest mass ratio. It selects the farthest normalized radius there and uses internal shape motion to aim the sensor. This allowance is a planning choice. The score uses the full 20 mm capsule and integrated world coordinates.

* `plain` keeps that cargo waypoint and omits sensor alignment.
* `line` retains alignment and sets the nominal allowance to zero.
* `corner` uses only the [previous pose rule](../sounding/policy.py) and its 3 s transition. All three new range moves take 3.5 s including settling.
* `frozen` performs the same 9 s motion but uses the fit from before that motion to plan and decode. This isolates the value of incorporating the new data. It does not compare against a different exploration trajectory.

For direct decisions share the guided result across the three range-only controls. Report both complete success and success ignoring the corridor, matched wins/losses, violations, event and structure recovery, physical estimation errors, sensor clipping and measurement counts. Store noisy discovery, sampled commands, pose and heading callbacks and 400 Hz world motion from capture. Distinguish Gaussian experiments from the ideal bounded-error minimax result.
