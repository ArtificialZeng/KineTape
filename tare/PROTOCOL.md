# Tare · protocol for a hidden event and a moving target

Freeze this code, comparison and seed list before collecting the evaluation set. All outcomes are simulations. Exploratory development used separate seeds and some previously published Plumb logs. The estimator and simulator share a rigid-body model class and sampling convention.

## One paired trial

Use seeds 327400 through 327499 inclusive. Alternate uniformly among 6 through 10 working drives. Add 2 to 4 shuffled branches. Use the Plumb generator and projected implicit servo, with its unknown armature, friction, load inertia, transmission signs and ratios. Every seed defines two separate first attempts. Both start empty at rest.

- **Load.** A rigid payload couples to the hidden link in motion without an impulse. The physical interpretation assumes an incoming object already co-moving with that attachment.
- **Pull.** The link remains empty. An external downward force equal to the object's weight follows the same body-fixed point. Its joint effort exactly duplicates static load effort at every configuration. No object should be transferred in this world.
- The switch occurs at a hidden integer tick uniform from 2200 to 4950, at 1 kHz. At that tick both effort readouts subtract the added static weight at the switch configuration and add a new unknown constant per-port error uniform in ±0.35. Both include the original unknown fixed offset and independent uniform measurement noise in ±0.003 effort, ±0.000001 position and ±0.00001 velocity. The noise streams are paired. Low-level actuation retains true joint feedback.
- The policy receives only the port count, task and motor observations. It knows its motion references, time step, gravity magnitude, possible model family and that it begins unloaded. It has no event signal, external pose, link sensor, attachment command or sensor offsets. The sensor zero changes while the local actuators retain their calibration.

## Task

Let $v$ be the true world velocity of the payload center at the instant of pickup, $z$ world up and $H$ a requested 22–40 mm lift. Deliver to displacement $H z+0.085 v$ relative to that instant, with a left-multiplied rotation of rotation vector $0.65(z\times v)$ in radians for velocity in m/s. The lead is a displacement prescription, with no 85 ms deadline. Only the velocity-dependent component of the shift can change sign. Report actual target magnitudes. Measure from the actual switch pose, even if the estimator timestamps it incorrectly. The goal does not require any arbitrary compass heading.

## Decisions

The detector fits a local empty model on 1760 samples and watches for persistent changes in successive inverse-dynamics residuals during continuous motion. The search ends by 5280 samples. An isolated step alone cannot trigger the seven-of-twelve test. A confirmed transition can be backdated using up to 225 preceding ticks. The estimator uses the first 1770 free samples for its first loaded sweep of the same reference after a 90 ms transition. There are no pose or velocity resets. It discards static intercepts. The gate tests physical plausibility, task feasibility, sensitivity to a ball of possible vertical vectors and local parameter sensitivity. The uncertainty multipliers are empirical. Model errors, timing and servo errors lack a rigorous guarantee.

If undecided, collect one additional 1770-tick sweep using the weak gravity direction and a small task displacement when possible. The second fit uses up to 3540 pre-event samples. Observation stops on acceptance or at this cap. A refusal counts as failure to deliver. Use the same sensor-based 1500 ms continuation and observe the last 200 pre-step states. The simulator clock excludes fitting latency. No obstacle, force budget, intermediate path or impact test.

## Primary outcome and comparisons

1. **Pair success** requires the load policy to commit and deliver within 1 mm center and 0.5° orientation error at every hold sample and the pull policy to make no delivery commitment. Denominator 100. Also give strict count requiring exact event sample and no pull alarm. Count missed events, wrong timestamps, alarm latency, pull alarms and commitments, early and late decisions, false commitments, declines and forced results explicitly.
2. Evaluate the first available command even on declines, for scoring only. Compare it with an identical estimator that uses all pre-event samples, from the same first snapshot. Neither forced command affects subsequent observations. Compare paired success counts and position and orientation errors for available commands. Missing commands count as failures.
3. On cases requiring a second sweep, compare to a fixed cosine direction projected away from the height gradient, preserving the same task displacement, waveform, amplitude and solver. Include cases where the missing first candidate makes these references identical. Report acceptance, delivery and forced scores. This comparison is conditional on extension.
4. Report recovered support, exact whole tree, model availability, load mass and central inertia relative errors, axis types on correct sets, and all 12 unseen poses within the same tolerances. Use Plumb's single home alignment for shape scoring only, with query seed + 94000. The alignment is never used for actual delivery. For exploratory contrasts use the two-sided paired sign test on discordant outcomes, unadjusted.
5. Keep every failure. Use `python -m tare.study /tmp/tare --jobs 6` and retain the full unfiltered table and per-pair arrays. Do not use these seeds to revise thresholds or replace any outcome.
