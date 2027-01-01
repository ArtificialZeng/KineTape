# Chord · A change to the body before the next command

Freeze controller, evaluator and this plan in local Git before opening the new seeds. Development used small body seeds below 400. The earlier Orbital data informed the questions. No training set or demonstrations of damaged motion.

## One command tape after power loss

| Population | Seeds inclusive | Ports | Failure |
|---|---|---:|---|
| Serial | 2381000–2381071 | 6 | one |
| Random tree | 2382000–2382071 | 6 | one |
| Stress, even serial and odd tree | 2383000–2383047 | 7 | two |

The main analysis pools the two single-outage populations in equal numbers and reports each separately. The third population tests transfer. The independent sampling unit is a body. Each MuJoCo robot starts in zero gravity from rest. Independent hidden servo gains, damping, rotor inertia and filter time constants vary **by port** as in [plant.py](plant.py). A failed port retains its rotor inertia and free hinge. Its drive and damping vanish. No gravity, collisions, joint stops or other forces.

Only normal operation is observable. Use the empty motion from Pivot and an unidentified planar guide with 1.32 times Skate's stimulus, exact base attitude, six or seven matched command and encoder channels, and interval mean base acceleration. Standard deviations are 1 µrad in angle, 0.006 m/s² in acceleration and 0.13 m/s² for a constant bias. The guide constrains a single coordinate of an unreported base point. No masses, torque, geometry, program state or data from a damaged mechanism are supplied. Commands are joint position references. The controller knows the hinge tree and actuator **families**.

On guide release give the robot a target rotation of eight degrees about a random direction relative to that pose and the identity of the port or ports losing power. The target is independent of the body. Plan all arms before running the first damaged simulation. All start from the identical retained mechanical state, including residual rates. Send no observations back after power loss. A single 600-tick action tape (2 ms per tick) contains three smooth ramps to independently chosen port settings with absolute command at most 0.8 rad and then a dwell. The failed channels are zero in every arm.

- Full uses the self-identified dynamics with zero drive torque on the failed channels. It chooses up to three waypoints by six or fewer bounded local updates using virtual rollouts. The score for planning uses orientation at 1.0, 1.1 and 1.2 s.
- Powered gives the same optimizer zero references on the indicated channels but leaves their powered servos in its imagined model.
- Linear uses the same edited model and one update at the zero command. This changes computational budget as well as relinearization. It is an ablation.

**Primary outcome** is worst geodesic angle from target no greater than 0.25° at all 101 observations from 1.000 through 1.200 s, inclusive. Require it for the executed tape, irrespective of predicted confidence. Keep every missing estimate, invalid fit, simulation failure or unreachable case as a failure. First test full versus powered and then full versus linear at 0.05 in fixed order by two-sided exact binomial tests on discordant pairs. Descriptive confidence diagnostic for full uses a predicted maximum at most 0.12° over all hold samples. Report accepted counts, false accepts and missed successes. No claim of a safety guarantee.

Report secondary measures among available models with denominators. For the same full command compare peak attitude prediction errors with and without the virtual power loss. Measure maximum absolute encoder error and peak base displacement error over 601 samples. Compare the recovered mass-normalized kinetic matrices with MuJoCo's composite inertia at twenty new configurations per body drawn uniformly in [-1,1] radians per hinge. Eliminate base translation by Schur complement, remove the separately fitted armature and match channel ordering. Use the relative Frobenius norm over the stack. Aggregate by body and report median and 90th percentile. Individual link masses and the absolute scale are outside the identification claim.
