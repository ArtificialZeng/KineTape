# Wake · Choose a measurement after capture

Freeze the mechanisms, controller, draws and readout before fresh simulation. Development used earlier Keystone records and small seeds below 600. No training, no controller retries, no discarding failed attempts. Resume only from completed group files.

## Matched physical experiment

One draw contains four worlds. They share all empty observations. Two receive the load at the accelerometer end (near) and two at the opposite end (far). Each pair contains a light fraction from [0.16, 0.22] and a heavy fraction from [0.31, 0.40]. The far pair uses the same two empty chains in reverse order. The empty motion and reset within each pair give identical reduced histories for common commands. After pickup, the near pair remains indistinguishable to any body-fixed latch-to-sensor optical comparison. The far pair remains indistinguishable to the accelerometer.

The claim under test is a separation between **choosing an auxiliary sensor before capture** and **deferring that choice** under the same one-channel restriction. As an analytic baseline, grant a controller choosing in advance even an arbitrary common normalized endpoint on the pair it cannot distinguish. Its smallest possible worse miss is $20|a-b|/(a+b)$ mm for gains $a,b$. Use $1-\theta$ for the near pair, $(1-\theta)/\theta$ for far. Both lower bounds exceed 1 mm throughout the draw intervals. The analytic ceiling is zero complete quartets for any preselection based on the empty history, under common policy randomness and exact indistinguishability. This comparison concerns policies required to work in all four worlds. It does not imply zero individual successes.

The common initial 4 s controller input is shared bit for bit. During the subsequent blind period, each pair shares encoder and heading input bit for bit. Independently integrate each plant, record discrepancies before sharing, and fail the study on mismatches above $10^{-8}$ pose units or $10^{-3}$ m/s² acceleration. Generate every task and endpoint from its own world. No policy sees the seed, group labels, architecture, sensor site, mass, capture flag or world translation.

## Task and information

Inherit [Keystone](../keystone/PROTOCOL.md) and [Beam](../beam/PROTOCOL.md). Planar 6–9 slide trees, unknown servo coefficients and 0–7 sample delays, known port conventions and mechanism family. Rest start. Inelastic pickup of stationary cargo at 4.6–6.6 s. Initial clipped acceleration, yaw and encoders. Encoder and heading noise SD $10^{-5}$ regular or $10^{-4}$ stress. Acceleration SD is 0.12 times the square root of the noise multiplier. Known mass-ratio interval [1.4, 6.5].

At 4 s stop acceleration. Continue with commanded references, heading and slides alone. Fit attachment path and capture frame at 7.5, 8, 9 and 10 s, stopping on adjacent agreement in path and within two ticks in time. On failure to stabilize, refuse. Based on the inferred path and empty tree, choose exactly one of the following.

* Open the accelerometer for 1 s. Use the last 398 of the 400 new readings.
* Open the internal Beam switch for an ordered sign scan while delivering. Only requested signs are available. First positive ends the scan. Count all negatives. No further acceleration.
* Use neither.

Keep updating the mechanical model from own commands, yaw and encoders. Execute the 20 mm displacement, heading restoration and signed 0.19–0.31 rad turn. Check a 20 mm corridor from capture, 1 mm and 0.006 rad at both endpoints for 250 ms and a 2 mm hold through the turn including placement. Use all 400 Hz world frames.

## Draws and readout

| Noise | Quartets | Additional single trees |
|---|---|---|
| Regular | 2231000–2231031 | 2231500–2231531 |
| Stress | 2233000–2233019 | 2233500–2233519 |

Primary outcome is the count of **complete regular quartets**. Report stress separately. Give exact binomial intervals over independent quartets. The deliberately constructed near and far pairs are dependent within a quartet. Report correct route, structure, pickup frame, optical reads and acceleration counts. Additional trees test cases with no need to open either channel. Score against their actual structure, including accidental chains. Count all refusals.

Also run unmodified Keystone decision logic with access to acceleration through commitment plus optics on the same plants. This is a richer-sensor comparator, outside the one-channel budget. Compare quartet gains and losses descriptively. Do not claim energy or hardware speed savings.

At each Wake adjustment fork two discarded 0.90 s local continuations. One holds the last reference. One replaces the requested position correction by the negative closest-to-zero point of the segment between commitment and current predicted errors. Retain yaw correction. At the last adjustment report distances, entry and exit across 1 mm versus holding, and whether the actual error was near that segment. The main policy uses its updated point estimate. No branch results return to the policy. These diagnostics are conditional on reaching execution.

Record controller inputs and 20 Hz command samples for Wake, switch calls and 400 Hz scoring paths for both, and both local alternatives. Calculate scores in double precision before archiving world traces as float32.
