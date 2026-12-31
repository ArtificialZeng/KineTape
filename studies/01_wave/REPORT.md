# A moving displacement reads a two-drive spatial code

**Claim.** In a synchronized kinematic chain, a single missing launch boost can
be located in exactly `ceil(log2 n)` one-bit samples (known one, n ≥ 2), or
`ceil(log2(n+1))` samples if healthy is possible. Both attain the binary
decision-tree bound. The two drive profiles have identical nominal travel;
the fault moves the sampling opportunity, not an ID field. For the same relay
and a uniform drive, even the complete unordered speed multiset needs n ticks
in the worst case. This is a model construction, not a wheel-physics result.

## Plant and observation

Index from head 0 to tail n−1 for analysis only. Use metres and seconds, a
one-second tick, initial positions `x_i(0) = −i`, and a virtual pace point
`x_−1(t) = t+1` at integer tick t. The head uses that reference. At each tick
measure only the forward gap g. Set response r to −1 if g < 7/8, +1 if
g > 9/8, otherwise 0. At tick zero **only**, subtract 1 from r at the
failed site j. Physically this is a shared launch command `+p/2` on top of
a scheduled `−p/2` bias: one receiver misses the positive component. The
controller need not know the failure. This is not a permanently stalled cart.

Each site has a fixed drive choice b in {0,1}. For phase s in [0,1] command

```
p(s) = sin²(πs)                     q(s) = p(s) − sin²(2πs)
v(s) = 1 + (1−b) q(s)/4 + r p(s)/2
x(t+1) = x(t) + 1 + r/4
Y(t) = OR over carts of [v(1/2) < 5/8].
```

The position update is the exact integral: p averages 1/2 and q averages
zero. All profiles join at speed 1 with zero acceleration. The sensor can
be a thresholded count; **only one bit** reaches the decoder. No timestamps
per vehicle, site indices, neighbor data or unaggregated speeds are decoded.
Known start phase, chain order, size and assigned drive pattern are essential.

## Pulse solution and safety within the ideal model

Write `z_i(t) = x_i(t) − (t−i)`. Initially z vanishes. For t ≥ 1,

```
z_i(t) = −[i = j+t−1]/4,
r_i(t) = [i = j+t−1] − [i = j+t].
```

Indicators vanish off chain. Indeed a delayed site sees a 1.25 gap and
recovers, its follower sees 0.75 and brakes, all other gaps are 1. Induction
gives the formula including exit at the tail. At tick zero only j brakes.
There is no backward reflection. At midtick the braking site has speed 0.50
for b=1 or 0.75 for b=0; others have speed ≥1. Thus **Y(t) = b[j+t]** with
zero padding beyond the tail. Healthy gives zeros. The one-bit sensor sees a
sliding window, without passing commands or code bits between controllers.

Between boundaries the pulse displacement interpolates the two endpoint
errors with weight `2∫₀ˢ p`, in [0,1]. Adjacent pulse offsets therefore differ
by at most 1/4. The dither integral is `sin(2πs)(cos(2πs)−1)/(4π)`, of
maximum magnitude `3√3/(16π)`. Nominal-model center spacing is at least
`3/4 − 3√3/(64π) > 0.724 m`. Speeds lie in [0.25,1.75] and absolute
acceleration is at most `5π/4` m/s². No contact, tracking or hardware safety
claim follows for real vehicles.

## Coding, latency and converses

For n = 2^m assign a binary de Bruijn cycle of order m beginning with m zeros,
cut immediately before those zeros. The code uses the usual recursive necklace
construction. Its final bit and the bit after the initial zeros must be 1 by
uniqueness. Tail padding thus agrees with the cyclic continuation for every
m-bit window. All n words occur once. Healthy collides only with the head;
one further bit separates them. For nonpowers take the final n symbols of
the order `ceil(log2 n)` cycle: this excludes the all-zero start. The decoder
builds a rolling integer lookup (n entries), then reads one bit per tick.
T samples finish at T−1/2 seconds, ignoring aggregation delay. No binary
protocol can distinguish more than 2^T labels, even with adaptive decisions.

Stronger scoped converse: for T ticks, each of the n−T+1 nontruncated starts
modifies the healthy speed multiset solely according to its T-symbol window.
Equal windows remove and add identical speeds at each time, including recovery.
Thus `n−T+1 ≤ 2^T` is necessary **even with arbitrary symmetric speed
readout** for this pulse law and two fixed types. For the tested powers of two
this rules out m−1 ticks. With one additional presence bit `[any v < 7/8]`
at tick zero only, m ticks suffice even including healthy. This stronger
lower bound is not for arbitrary controllers or position-sensitive sensors.

With all b=1, the transcript is `1^(n−j) 0^j` over n ticks. Sites 0 and 1
give identical speed multisets through the first n−1 samples. With relay
disabled, only the initial type is visible. These controls keep the launch
fault and observation schedule fixed. Conversely, individually addressed
binary tests can encode log-length labels without this mechanism under a
recurring fault; those use many command patterns or repeated excitation.

## Robustness and a blind sampling phase

In the clean model the speed and gap clearances are both 1/8 in their units.
Allow each endpoint update an additive position error ≤D and each measured
gap error ≤G. Through T samples, `2(T−1)D + G < 1/8` suffices: accumulated
relative drift cannot flip the first incorrect relay decision. This assumes
the within-tick speed errors are separately bounded, not inferred from D.

For independent phase offsets ≤J < 1/6 tick let `u = sin²(πJ)`. On the
braking site the two speeds at offset magnitude J are `1/2 + u/2` and
`3/4 − 3u/4 + u²`. The smaller comparator margin over the whole interval
is `1/8 − 3u/4 + u²` (decreasing for u ≤ 1/4). Other sites stay ≥1 before
measurement error. Any strictly smaller absolute speed error preserves all
bits. At a common offset of exactly 1/6, q vanishes and both braking speeds
equal 5/8: the strict comparator is always false. Even the entire speed
multiset loses drive information. This is a sharp phase limit for this
design. It is **not** bit-error correction: the tail differs from healthy
only on tick zero, so minimum Hamming distance is one for any longer record.

## Exhaustive checks

| n | Known one: bits, correct | Including healthy: bits, correct | Stressed correct incl. healthy | Uniform / relay off: distinct faults at m+1 | Tape fork updates |
|---:|---:|---:|---:|---:|---:|
|64|6, 64/64|7, 65/65|65/65|7 / 2|1,478|
|256|8, 256/256|9, 257/257|257/257|9 / 2|8,084|
|1,024|10, 1,024/1,024|11, 1,025/1,025|1,025/1,025|11 / 2|40,786|

`run.py` integrates all sites in batches, checks every displacement and
trace against the formulas, and decodes all labels. Stress uses phase 0.625,
alternating signed D=1/256 m per step, G=1/32 m and speed error 1/32 m/s
toward the threshold. Worst remaining speed clearance: 0.00536165235 m/s.
The stress run is one deterministic case; the inequalities provide the
uniform guarantee. The blind phase uses exact p=3/4, q=0 to avoid rounding a
tie. The uniform head pair first differed at samples 64, 256, 1,024. Six
profiles checked by 16-point periodic quadrature had zero observed integral
error in binary64. KineTape separately selects neighbors by geometry, uses
the exact endpoint map and replays every single edit; three forks per size
match full reruns byte for byte. These are same-model checks, not independent
physics validation. Fork evaluations exclude recording and array copies.

## Rerun from any directory

```sh
cd /path/to/KineTape
python studies/reproduce.py 01_wave
```

Tested with Python 3.12.13, NumPy 2.6.0 and KineTape `75487f1`. For another
machine point both variables at the checkout and run the copied script by
absolute path; `result.json` is written beside it. No training or search.

**Scope and prior art.** De Bruijn positioning, pulse time of flight,
deadbeat following, active diagnosis and counting tests are established ideas.
The proposed combination is an equal-travel speed modulation read by a
moving displacement with a matching latency bound. No priority claim or
online review. Local context: `docs/probes.md`, `docs/probe-prior-art.md`,
`examples/probe_motion.py` in the referenced checkout. Its 8-lane recurring
speed-cap experiment is not a performance baseline for this different plant.
No unknown onset, multiple failures, persistent cap, finite-bandwidth servo,
or privacy guarantee is covered. A binary output still requires distributed
speed sensing or its physical equivalent and synchronized aggregation.
