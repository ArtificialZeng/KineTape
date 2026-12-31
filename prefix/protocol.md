# Two reference lifts and a causal prefix

Freeze before retrieving the other 33 Franka CSVs at [NAD revision 88838bc](https://huggingface.co/datasets/frankzydou/NAD/tree/88838bce278e381a830a71af83e27dfbb1dac414/data/franka/lift_hold). The public names, documentation, and two calibration trials are known. Only `train/200_001.csv` and `train/600_001.csv` are development data. This is an author-run offline test on public recordings of one scripted action. There is no hardware control.

## Inputs

Use two entire reference paths with masses of 200 and 600 g. Fit no network, infer no robot-specific kinematics, and feed the predictor only ordered pairs of simultaneous joint angles and measured torques. All trials have the same channel correspondence. Withhold names, time, commands, velocities, external torque estimates, motor side, gripper, flags, payloads and all future query samples. Only the evaluator uses the nominal object weight as outcome. Do not assume this is the instantaneous supported force. Use the lift segment and avoid the release. Expect imperfect dynamics, path shifts and recording artifacts.

## Questions

- Given two reference paths, how well can one estimate the held mass from a prefix? At **55%** of a joint-space chord score continuous mass MAE in grams and count within 50 g. Do not clip, round to a label set or exclude extrapolations.
- From the same prefix predict remaining measured joint work from **55% to 95%** in joules. Score MAE and count within 0.25 J. This is net mechanical work measured at the joints, with the arm included.
- When can a prefix select between **below 350 g** and **above 350 g**? Intersect the two conditional work strips at each 5% phase from 10% through 90%. Stop the first time the nonempty interval lies strictly to one side. An empty intersection ends any still open decision. Also run a separate precision task that stops when interval diameter is ≤100 g, using its midpoint as estimate and 50 g as tolerance. Record correct, incorrect, undecided, phase at decision, truth coverage at stopping and residual failures through that phase. Use an 80 mJ allowance per contrast, with 40 and 160 mJ sensitivity checks. This is an assumed error scale selected from the reference contrast of 704 mJ at 55% and the desired 50 g tolerance. It has no advance coverage guarantee.

## Comparisons

Use the same two lift trials to establish a progress coordinate in joint space, defined in [work.py](work.py). Linear interpolation at the first crossing of each level uses the current sample and its predecessor. Work is the trapezoidal torque integral along the measured path. Subtract work starting at 5% progress. Join the two different starting poses and the two different current poses with virtual trapezoidal segments. Compare the symmetric closed work ratio to the ordinary open work ratio, projection of stacked torque differences, the analogous position-only projection and a constant midpoint. Use each mass coordinate to interpolate between the two reference remaining works. Also report a mass-oracle interpolation to expose the limits of the forecast. Only that diagnostic receives the outcome.

Score every remaining trajectory. Report 33 together, including the five official test recordings separately and the 21 trials with non-anchor masses. A missing decision counts as unresolved, a missing numeric output or endpoint fails its tolerance and the MAE denominator must be explicit. Treat each trajectory as one observation. No frame-level significance tests or leaderboard claims. Report all phase curves and any change to this protocol.
