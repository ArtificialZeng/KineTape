# Chorus · Blind reorientation protocol

Freeze the control and scoring code and this plan in local Git before opening the 96 fresh seeds or computing any new matched outcome. This is internal protocol versioning. The previous Drift aggregates and scores are known. Development in this round used body seeds below 400. No cross-body training. No optimization queries to the physical evaluator.

## Physical tests

Both tests use [the Drift generator](../drift/PROTOCOL.md), a free body in zero gravity with six paired encoder and filtered servo channels. The encoder and base accelerometer are noisy, attitude is exact. The controller gets the targets and the intact sensor prefix. Only the prefix can be used for fitting. It knows the seven possibilities, without learning which one occurs. No camera, gyro rate, link poses, hidden actuator states, contact or unpowered hinge. The change is a **stale position reference**, held at its last value. The servo continues to exert force. This differs from power loss or an ideal locked joint.

Plan one common tape per body and policy before playing any branch. Identical starting state, one run per branch in MuJoCo, no observations after the tape begins. In each branch the environment replaces at most one column with its preceding constant value. All six commanded references stay below 0.85 rad in magnitude. All branches must pass, including healthy. Report the fraction of bodies with **all three survey holds and all seven final holds**. Survey requires ≤2° at all last 50 readings in each of three legs. Final attitude must stay within 0.25° geodesic distance for 101 consecutive samples (2 ms spacing) ending at the last sample. Failed models, invalid trajectories, unavailable plans and incomplete surveys are failures in the main denominator. The seven branches of a body are paired. Never use them as seven independent bodies.

### Fresh primary study

Use serial seeds 2401000–2401047 and random-tree seeds 2402000–2402047. Give the four Drift targets upfront. After the first three 2.18 s survey legs, settle for 0.44 s at the last commanded reference. The fourth target is 8° from the third specified attitude, independent of the robot's previous pointing error. Hide the possible stale channel starting with the first command of this entire turn. The tape lasts 4.8 s, including the final 200 ms hold. **Also require** every physical hinge to stay within 0.001 rad of its own initial angle at every final hold sample. All three methods command a closed shape path with the same time and amplitude limits.

- Blind optimizes the stacked attitude residuals of seven virtual worlds by bounded damped least squares. 25 free waypoints spaced by 70 ticks with 25-tick cubic ramps, then a return to the common start command and dwell. Score virtual attitudes at ticks 2300, 2350 and 2400.
- Nominal uses the identical search on the healthy world alone. It has fewer virtual evaluations per update. The optimizer can stop sooner.
- Reverse uses the blind tape's 25 waypoints in reverse order with the same ramp schedule and return. This controls the list of commanded configurations and total variation. Filter dynamics can distort a reversed path. It is an order control, without any assumption that the actual motion exactly inverts.

Compare blind with nominal and then reverse by two-sided exact binomial tests on discordant **body** outcomes at 0.05, in fixed sequence. Report the exact binomial interval for the blind rate and the split by body family, without a population or hardware guarantee. Report separately the counts ignoring earlier survey holds, maximum physical return error, maximum held attitude error, and hold prediction errors. Describe computation by the number of virtual forward trajectories, excluding sensitivity calculation. No real-time benchmark.

### Matched historical challenge

Use all 96 previously recorded [Drift](../drift/README.md) bodies, including survey misses. Read only the recorded survey, common approach, passive waiting interval and goal for planning. Reconstruct the identical physical starting state from those commands. The reference already had its constant value before any late latch, so applying the latch at the start of the continuation has identical effect. Check initial attitude against the archived reference. No active measurement, health label, or feedback on the 1.2 s continuation. Score exactly the old final orientation requirement at ticks 500–600, without a closure condition. Use 11 waypoints with 40-tick spacing and 14-tick ramps, virtual attitude samples 500, 550 and 600. Compare descriptively with the three-waypoint shared tape and feedback-enabled Drift scores on the same bodies. The old shared tape used one starting point and fewer updates. The improved search can use more planning compute and faster motions. This retrospective comparison is separate from the fresh study.

### Common search details

Use Chord's nonlinear solver and a sampled sensitivity system at 20 ms. Initial free coordinates are drawn from uniform [-0.53,0.53] with fixed seed 56, resetting the last waypoint to the initial command for the short open path. Up to 34 outer steps and six damping attempts each. A second start (seed 79, amplitude 0.74) is tried if the predicted maximum at the three scoring samples reaches 0.16°. Choose by this virtual maximum only. A predicted hold threshold is not a safety guarantee.

The generic holonomy statement and ideal pulse compiler are distinct mathematical demonstrations. They do not contribute any successes to either physical test.
