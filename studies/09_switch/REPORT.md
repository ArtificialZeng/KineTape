# Two skims, one timed multi-bank shot

Independent offline simulation, not a KineTape benchmark result. The candidate contribution is a constructive pairing: identify a 12-parameter lossy switched system from two wall-time records, then compute the unique commanded shot for fixed initial signs and axis counts by merging two progress lists, without guessing a collision word or optimizing the aim. The inverse works for arbitrary positive wall factors under this model, conditional on feasibility. Calibration has additional observability conditions below.

## Contract

A point puck in a known 1 m square starts from a fixture. After unknown common delay d (5–45 ms), velocity is componentwise gain (0.93–1.07) times command. During flight dv/dt = −k v, k in [0.025,0.105] per second. Each wall R,L,T,B independently multiplies its normal component by −e (e in [0.87,0.98]) and its tangent by f (0.951–0.999). Parameters are fixed for three launches only. Each command component is bounded by 10 m/s in magnitude.

Two probes from (0.1,0.1) use (9,0.99) and (0.99,9). Only ordered wall IDs and timestamps from trigger are returned, up to 9 seconds, excluding the third slow-axis hit and anything later. No sensed positions, velocities, parameters, internal state or trial shots. Known resets and repeatable launches are assumed. Then one open-loop shot from a new known start must reach a new point at an exact deadline with specified signs and counts, not stop there. Start and target coordinates uniform [0.08,0.92], independent signs, 4–7 hits per axis, deadline uniform 2.5–3.8 s. Targets are not generated from feasible trajectories. Even the worst command is bounded by sum(0.87^−j, j=0..7) / (0.951^7 × 0.93 × Z_0.105(2.455)) < 9.68, by bounding each leg's cumulative losses.

## Construction (`switch.py`, 53 lines)

Write Z_k(t)=(1−exp(−kt))/k. Motion is piecewise linear in Z measured from the trigger. The first five fast hits must precede any slow hit. Their four unit-distance clock gaps A,B,C,D obey A/B=C/D=e_negative and B/C=e_positive. Solve sum log(AD/BC)=0 over both probes by scalar bracketing. Uniqueness: the derivative of log of each clock gap is minus the mean time on that interval weighted by exp(−kt). The gap between the last pair of means exceeds that between the first pair: consecutive physical durations strictly increase, and both distances of a weighted mean from its endpoints increase with interval length (translate the interval and extend either endpoint). Thus the function strictly decreases. Launch clock is first hit minus 0.9 A e_positive; invert it for delay.

Between fast hits, sum each clock increment times cumulative fast restitution, grouped by 0,1,2 previous transverse hits. The resulting three columns times (V, V f_positive, V f_positive f_negative) equal unit leg lengths. Full rank yields the other walls' tangential factors by ratios and gain V exp(−kd)/9. Swap axes for the second probe. Rank, prefix and adequate time coverage are tested, not guaranteed everywhere by the vertex sweep.

For control define shared progress ds = exp(−k(t−d)) × product of **all** past f × dt after release. In s each axis moves independently: only its own hits change speed magnitude, by e/f. Weight each axis leg length by its own preceding product of f/e. Its full sum divided by initial speed must equal final s. Thus normalized prefixes specify every hit's fractional progress independent of speed. Sort them together. Integrating back, final s is Z_k(deadline−d) divided by the sum of fractional gaps divided by cumulative all-wall f. Divide weighted distances by final s and gains, restore signs. This proves necessity and sufficiency for interior endpoints and noncoincident impacts. Sorting costs O(H log H) for H hits; a two-list merge could be linear.

## Measurements

256 new independent uniform plants/tasks (seed 901731), 205 distinct impact orders, 32–54 observed events per probe pair. Error is Euclidean at deadline, all trials included. Pass requires both counts and ≤1 mm. Quantization rounds timestamps only, retaining order, on the first 128 cases. Separate stress sweep uses all 4,096 parameter vertices with one fresh task each (seed 901732). A preliminary 6 s window missed required events at 36 vertices; the revised 9 s sweep is a regression test, not a blind holdout.

|Clock / method|Pass|Median error (m)|Max (m)|
|---|---:|---:|---:|
|Exact / direct|256/256|8.69e−14|9.93e−13|
|Exact / numerical|256/256|3.87e−15|5.64e−14|
|Exact / set f=1 only in planning|0/256|0.358|0.882|
|Vertices / direct|4096/4096|8.85e−14|4.03e−12|
|1 µs / direct|70/128|7.59e−4|8.96e−3|
|1 µs / direct + one step|128/128|3.34e−6|1.49e−4|
|1 µs / numerical|128/128|2.35e−6|1.00e−5|
|10 µs / direct|4/128|9.05e−3|0.0805|
|10 µs / direct + one step|113/128|1.03e−4|7.58e−3|
|10 µs / numerical|128/128|2.34e−5|7.45e−5|

`experiment.py` scores by physical-time propagation. First 24 exact direct shots independently integrated with DOP853 and wall events matched all orders, max error 8.33e−13 m. Exact direct tests assert predicted order, counts, bounds and sub-nanometer error. A strong same-data rival fits all parameters by bounded nonlinear least squares on labeled clock-time residuals scaled to seconds, then solves bounded two-axis shooting on continuous unfolded endpoints with a loss-aware start. Median 247 fit residual calls and 15 simulated shots across 512 paired evaluations, versus no shooting for direct. Median identification + planning wall time here 112.953 vs 1.175 ms (numerical vs direct; implementation/machine dependent, not a universal speedup). Optional one-step uses 13 residual calls for one finite-difference Gauss–Newton update before direct planning. The numerical rival is more accurate, especially with coarse clocks. The short parity estimate is ill-conditioned under quantization.

No spin, corners, missed events, actuator quantization, parameter drift or hardware validation. Exact means model-matched floating point, not physical accuracy. Unfolding, time reparameterization, event-based identification and least squares are established ideas; no priority claim or online literature review. KineTape 75487f1 supplied context only. No training, engine dependency or repository changes.

## Rerun from any directory

```sh
cd /path/to/KineTape
python studies/reproduce.py 09_switch
```

Or use the absolute script path with Python 3.12, NumPy 2.6.0 and SciPy 1.18.1. Results go beside the script; timing is console-only. Seeds, tail errors, counts and versions are in `result.json`.
