# Diagnosing a moving fleet through a stream of counts

[中文研究说明](probes.zh-CN.md) · [Offline experiment](../results/probe.html) · [Related work](probe-prior-art.md) · [Blender scenes](../visuals/README.md)

![Simulated fleet showing cart 19 and the seven carts with the same command sequence](probe-en.png)

Could a fleet diagnose a fault without reporting individual robot speeds to the decoder? In this simulation, **eight speed-command sequences suffice to distinguish 64 possible locations of a single speed cap**. Each sequence is shared by eight carts. The decoder knows the formation, assignment and timing. Its only live input is a sequence of 24 integers, each the number of carts above a prescribed forward-speed threshold.

The experiment tests one possible use of a predictive simulator. It generates the responses to interventions in advance, searches for measurements that separate hypotheses, and uses those measurements to infer a hidden event. The simulator and sensors are engineered. There is no learned dynamics model or physical trial here.

## Two different protocols

| Property | Shared commands | Up to two capped carts |
|---|---:|---:|
| Initial longitudinal spacing | 0.70 m | 0.85 m |
| Distinct forward speed patterns | 8 | 64 |
| Hypotheses including all healthy | 65 | 2,081 |
| Pairs checked | 2,080 | 2,164,240 |
| Minimum Hamming distance, fixed end tick at 0.60 m/s | 4 | 2 |
| Minimum distance after sampler design | **7** | **4** |
| Guaranteed arbitrary count substitutions | 3 | 1 |
| Minimum speed clearance at selected samples | 0.010312 m/s | 0.010800 m/s |
| Shared-world MuJoCo replay | [65/65 matched](../results/shared_native.json) | [28/28 sampled cases matched](../results/probe_native.json) |

Both protocols use 8 lanes of 8 differential-drive carts. ID = 8 × lane + rank, with leader rank 0. A 0.40 s warm-up at 0.60 m/s precedes 24 slots of 160 ms. There are four 40 ms control periods per slot and twenty 2 ms integration steps per period. Each cart gets twelve requests at 0.85 m/s and twelve at 0.35 m/s with two high requests per four slots. Every lane gets four high requests every slot. Actual travel varies. Faults cap requests at 0.48 m/s for the entire 3.84 s probe, before headway feedback. The reported count is the number of longitudinal chassis velocities strictly greater than the slot threshold. Healthy counts are always 32 in the designed samplers.

Individual wheel dynamics, steering, local headway feedback and the count operation are still required. The eight patterns refer only to the forward speed requests. Each vehicle keeps its own lane setpoint. No claim of anonymity, minimal sensor hardware, safe driving, or robustness to an unknown start time follows from the count-only observer.

## Why the layout matters

Use a [Williams design](https://search.r-project.org/CRAN/refmans/crossdes/help/williams.html) in space. Read a lane from front to back. Assign speed-pattern types in order **0, 1, 7, 2, 6, 3, 5, 4**. Add the lane number modulo 8. Consecutive differences are 1, 6, 3, 4, 5, 2, 7. Each ordered pair of distinct types occurs exactly once, and each type also occurs once at the tail. A capped cart can change its follower's speed. Identically commanded carts can thus leave different traces in the same fleet count.

This combinatorial layout supplies candidate contexts. Distinct contexts alone do not guarantee distinct measurements. We held the sampler fixed and checked the following controls.

| Change | Distinct traces among 64 single caps |
|---|---:|
| Remove the range input while retaining wheel simulation | 8 |
| Keep feedback and repeat the same lane arrangement | 8 |
| Randomly permute the eight types in each lane, seeds 1 through 4 | 57, 61, 58, 57 |
| Use the directed arrangement with range feedback | **64** |

[Layout controls](../results/probe_spacing.json) · [No-following counts](../results/shared_solo.json) · [Shared schedule and counts](../results/shared_book.json). The four permutations are illustrative controls. No comparison across all arrangements was attempted. The no-following runs isolate the information path in separate cart worlds and can pass through one another. They are unsuitable as a driving policy.

## A bound that does not require trusting the optimizer

Fix the recorded velocity histories, the 24 slots, one of four sample ticks per slot, a single real speed threshold per slot, a healthy count of 32 and clearance of at least 0.01 m/s from **every** sampled speed across allowed hypotheses. All sampling choices are set before observing the counts. The [checker](../benchmarks/check_probes.py) treats recorded binary64 velocities as exact real values. Every admissible internal threshold split lies between successive distinct speeds separated by at least 0.02 m/s. Comparing the endpoints using exact rational arithmetic enumerates all possible splits, including thresholds outside the grid used for search. Exterior thresholds cannot have a healthy count of 32.

For any set of hypothesis pairs with positive integer weights w, let B(t) be the largest total weight of pairs separated by a single feasible reading in slot t. For any sampler of minimum distance d, summing separations gives

~~~text
d × sum(w) ≤ sum over pairs of w × pair distance ≤ sum over slots of B(t).
~~~

For the single-cap experiment the checker lists 15 pairs with total weight 32. The sum of the slot maxima is 255, giving d ≤ floor(255/32) = 7. For the two-cap experiment two equally weighted pairs suffice. Compare {0,1} with {1,47}, and {47,60} with {59,60}. Their distances sum to at most 9, so d ≤ 4. Full pair enumeration attains both bounds. This proves optimality of sampling within each fixed protocol, with no assertion of optimal command assignment, formation or dynamics. At 0.66 m a separately tuned sampler actually reaches 8.

The search uses binary choices, one per slot, and a minimum-distance variable with constraints for the worst separated pairs. It adds violated pair constraints until all pairs meet the bound. The two-cap search uses thresholds from 0.290 to 0.840 m/s at 0.005 m/s steps. The shared search uses gap midpoints with local double faults also included when screening margins, then rounds to five decimals. The final single-cap proof requires only single-cap and healthy velocities. Hardware-dependent floating-point differences or alternative optima can change a regenerated table. The frozen proof checks its own records directly.

If e positions are replaced and r are known erasures, uniqueness holds for 2e + r < d. The [bounded decoder](../kinetape/probe.py) returns None outside this radius. The browser also shows nearest matches and ties beyond the guarantee. An error of up to 0.01 m/s applied to every sampled speed, **after** the dynamics and before thresholding, cannot change either nominal table. A biased range controller, timing drift or unknown physical parameters can change the actual histories.

## Where the result breaks

* With the shared sampler extended to all double caps, only **2,007** distinct vectors remain for 2,081 hypotheses. The two-cap experiment uses a separate protocol.
* In the two-cap schedule, {5,61} and {34,46} produce identical observations with feedback disabled. With range feedback they differ in nine positions. We chose seed 74 after looking at 73–76 because it exposes this collision. All four tuned schedules reached distance 4. The other three ideal command-sum models have no collision.
* A stronger additive baseline uses all 64 single-cap responses and predicts each double response by adding both single responses and subtracting the healthy response. It misses 56 of 2,016 double traces. Across all 2,081 cases nearest matching gives 2,052 correct, 17 ties and 12 wrong. Its own internal minimum distance is 4. A well-separated table alone cannot validate the forward model.
* The [parameter sweep](../results/probe_report.json) changes one factor at a time. With spacing changed from 0.70 to 0.66 m, the frozen bounded single-cap decoder rejects 25/65. With the two-cap schedule at 0.81 m, ordinary nearest matching misidentifies one case and bounded decoding rejects 933/2,081.

### Unknown parameters

We locked the shared sampler before a [separate transfer experiment](../benchmarks/probe_transfer.py). The first reference set uses the nominal table. A second includes eight one-factor changes, including two small cap changes. A third uses all 27 combinations of a common gap in {0.66, 0.70, 0.74} m, cap in {0.46, 0.48, 0.50} m/s and chassis mass and inertia multiplier in {0.9, 1, 1.1}. The decoder is given no condition index. Compare **all traces belonging to different labels**, including between conditions. Multiple nearest templates of a single label count as one prediction.

For the separate evaluation, sample each of 56 initial gaps independently and uniformly in [0.66, 0.74] m. Draw a fleet-wide cap and chassis multiplier uniformly within the grid ranges. Seed 20261231 defines 24 layouts, each with 65 labels. No count substitutions were added in this evaluation.

| Templates | Minimum cross-label distance | Guaranteed errors inside template set | Nearest correct on 1,560 new cases | Bounded correct / rejected / wrong |
|---|---:|---:|---:|---:|
| Nominal | 7 | 3 | 1,560 | 1,545 / 15 / 0 |
| Nominal plus one-factor changes | 5 | 2 | 1,560 | 1,555 / 5 / 0 |
| Joint grid | 3 | 1 | 1,560 | 1,527 / 33 / 0 |

[Transfer records](../results/transfer_report.json) · [Evaluator](../benchmarks/check_transfer.py). More conditions reduce worst-case separation. The finite guarantees apply to the corresponding template set only. The additional 1,560 outcomes share 24 settings and the same simulator. They do not establish a population error rate or continuous coverage of these ranges.

## An idealized law with an exact construction

Consider an even number q ≥ 4 of command types. Arrange q lanes as cyclic shifts of 0, 1, −1, 2, −2, …, q/2 modulo q. The differences are all nonzero residues once, so each of the q(q−1) ordered distinct adjacencies occurs once, plus q tails. In a simplified one-follower law, a fault at type i removes one count if i receives high input. It also removes one count from its immediate follower j if both receive high input. Loss in slot t is b(t,i) × (1 + b(t,j)), with b(t,tail) = 0. Healthy loss is zero.

With q/2 types high at every slot, a tail i and context (i,j) differ precisely when both i and j are high. Each slot separates (q/2)(q/2−1) of these q(q−1) comparisons. Thus d ≤ floor(T(q−2)/(4(q−1))) for length T. Taking all balanced rows once attains this bound. Indeed, contexts with different first types differ whenever exactly one is high, a fraction q/(2(q−1)) of the rows. Contexts with the same first type and different actual followers differ when the first type is high and exactly one follower is high, a fraction q/(4(q−1)). A healthy trace differs in half the slots. Tail versus follower is the limiting comparison.

For q = 8 and T = 24, the bound is 5. An [explicit 24-row construction](../benchmarks/probe_local.py) reaches 5 under this idealized law while keeping two high commands per four-slot block. We found it by selecting from the 70 balanced rows subject to all pairwise separation constraints, then partitioning into balanced blocks. [Replaying](../results/probe_local.json) these commands in the wheel simulator gives 4 with a fixed sampler and 7 after tuning. The original shared commands score only 3 in the simplified law and also reach 7 after tuning in MuJoCo. The two models have different response mechanisms. The idealized bound does not constrain the wheel model.

## Reproduction

The [single-cap velocity bundle](../results/shared_speeds.npz) and [two-cap bundle](../results/probe_speeds.npz) include every candidate tick for each lane-local hypothesis plus the isolated runs. Only NumPy is needed for the certificates and transfer analysis.

~~~sh
python -m benchmarks.check_probes
python -m benchmarks.check_transfer
python -m benchmarks.probe_local
~~~

For a fresh simulation, use the [tested Python environment](../requirements-tested.txt) on Python 3.12. Execute in the checkout root. These studies use the Python Tape backend. No Rust build is needed for the probe study. Running the full repository test suite additionally requires the native extension as described in the main README.

~~~sh
python -m benchmarks.probe_study --out build/probes --cache build/probe-cache --stress
python -m benchmarks.probe_native --shared > build/probes/shared_native.json
python -m benchmarks.probe_native > build/probes/probe_native.json
python -m benchmarks.probe_transfer --out build/probes/shared_transfer.npz
python -m benchmarks.probe_spacing > build/probes/probe_spacing.json
python -m benchmarks.probe_local --simulate > build/probes/probe_local.json
python probe_web/build.py
~~~

The study writes new tables under the requested output directory. Native replays, transfer, layout controls and the web builder read the frozen tables under results. Compare regenerated tables first. Use a fresh cache after changing models or parameters.

The factored rollout uses 37 local cases per lane, including healthy, to cover all pairs, and restores only affected branches. Lanes have separate floor worlds and interact within a lane via the controller. The two-cap study used 136,118 individual control updates, including the base trajectories, versus 14,117,504 in a hypothetical full fresh loop over every label. These counts measure control updates. Wall-clock speed also depends on cache and scheduling overhead. The separate single-world audit uses 64 free bodies on common ground, checks for contacts at 2 ms resolution, and verifies that forcing two carts to overlap generates contacts. There were no inter-cart contacts in the audited trajectories. These are computational checks by the project authors using one physics engine.
