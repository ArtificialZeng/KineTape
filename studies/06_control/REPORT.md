# Three targeted headway guards suffice, and two can fail

**Scope.** KineTape `75487f1`, frozen shared 8×8 probe, nominal healthy or one capped cart, at most one substituted count. This is a deterministic finite MuJoCo experiment, not a hardware safety claim. The decision is a fixed set of individual followers to put into extra-headway mode. The budget counts these followers, not the number whose motion changes downstream. No training or parameter fitting.

## Intervention and counterfactuals

Use the original 0.70 m initial spacing, 0.80 m lane pitch, 0.40 s warm-up and **first 12** 160 ms slots with the published commands, sample ticks and thresholds. The 0.48 m/s request cap starts after warm-up and persists. Count longitudinal speeds strictly above threshold. All 65 fresh 12-count prefixes matched `results/shared_book.json`. No later measurements are used. Each of the 65 clean words is unique, but their minimum Hamming distance is only one.

`policy.py` keeps every template at distance ≤1, guards the immediate follower of each possible non-tail fault, and does nothing for healthy/tail hypotheses. Outside all balls it defaults to uniform protection (outside the tested channel). A guard clips its forward request to `max(0, 4*(longitudinal gap - 0.56))` m/s; everyone requests at most 0.85 m/s. The plant applies any cap and the original range limiter (0.36 m offset), steering and wheel dynamics. This needs known order, addressed commands and local longitudinal gaps; the dispatcher never sees the true fault or individual speeds. No repair, extra motor power or state reset.

Continue from the full integration snapshot for 1.60 s at 25 Hz. Then **the capped cart alone** gets zero wheel targets while the others hold their last wheel targets without feedback for 0.48 s (12 missed ticks); then all get zero targets for 0.48 s. Healthy has no early stop. This deliberately severe correlated stop/latency stress is common to all branches; the controller does not trigger the fault. Objective: avoid inter-cart contact, then maximize fleet net forward displacement before the early stop. Compare normal feedback only, the same guard on all 56 followers, and nearest Hamming template alone (ties: healthy then lowest ID). All use identical prefixes and timings.

## Results

For each truth enumerate the clean message and 12×64 single replacements in 0…64: **49,985 truth/message pairs**. Collapse equal actions; no message probabilities assumed. Count a truth unsafe if **any** allowed message leads to contact. For each travel column take the minimum over messages per truth, then the unweighted mean over 65 truths. Distances are sums over 64 carts in metres, not per-cart speeds. Loss is relative to normal approach travel.

| Policy | Peak guards | Truth/action trials | Unsafe truths | Approach | Loss | Through stop | Min center lower bound (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Normal | 0 | 65 | 56 | 82.962283 | 0 | 113.650337 | 0.297012 |
| Uniform | 56 | 65 | 0 | 67.660471 | 15.301812 | 96.132698 | 0.453339 |
| Nearest | 1 | 145 | 39 | 82.424560 | 0.537723 | 113.025704 | 0.297012 |
| Candidate union | 3 | 221 | 0 | 82.330338 | 0.631944 | 112.931260 | 0.383446 |

Union saved **95.87% of the uniform travel penalty**, not 95.87% of travel. Its smallest approach advantage over uniform across truths and messages was 13.834892 fleet-metres; largest loss to normal was 0.951476 m. Uniform bought more clearance. With clean counts alone union averaged 82.407166 m in approach. The common warm-up plus probing adds 2.32 s and mean 83.436982 fleet-metres, excluded from both travel columns. End absolute forward speeds were below 1.37e-6 m/s. No probe or approach contacts; 68 of 145 nearest trials had contacts during the stop phase. These are finite cases, not failure rates.

**Tight budget within this action family, conditional on lane isolation.** The message `31 32 31 32 31 31 31 31 31 31 31 31` is within one substitution of faults 0, 30 and 57, in three distinct lanes. Their unguarded continuations each produced 176 inter-cart contact rows. With only two individually guarded followers, at least one of those lanes receives no intervention and repeats its unguarded collision if that fault is real. Three suffice by exhaustive union evaluation (guards 1, 31, 58 for this message). This lower bound does not cover changing the common speed, broadcast policies, alternative sensing, or reassigning guards during motion.

## Verification and limits

`run.py` packs independent lanes by fault rank (nine fresh common-ground worlds including healthy, 35 packed continuations). It sums the eight appropriate lane counts **before** decoding, then reuses only identical lane fault/action continuations, including multi-guard lanes. Truth is used for physical composition, never as a policy argument. This is not 402 independent full-world runs. Six additional direct single-fault 64-cart continuations (IDs 8 and 19; normal, uniform and union masks `[9,19,60]` and `[20]` respectively) matched counts and all compared continuation metrics with maximum absolute difference 0. `verify.py` independently enumerates all channel outputs against the saved action pairs; simulation only needs one representative for substitutions absent from a slot's alphabet.

Original collision masks, common floor, 2 ms integration, contacts checked each step and final state, deliberate overlap positive control (5 rows). No solver warnings. Minimum adjacent longitudinal separation within lanes and lane pitch minus twice maximum lateral drift across lanes bound projected center distance; order preserved. Cross-lane bound exceeded 0.79999 m, wheel-target asymmetry below 0.001 rad/s at feedback updates, no cross-lane hits. Twice the model's enclosing radius is 0.37712534 m, leaving only about **6.32 mm** conservative sampled margin for union. This is not continuous-time certification. The observed lane isolation and two direct checks support factorization, not a proof of solver invariance under arbitrary repacking.

The cap must predict which cart brakes, with time to create space. No claims for unrelated stops, different delays, dynamics, distributions, sensor bias, double faults or delayed diagnosis. Uniform is not optimized; a tuned local or broadcast policy could cost less. No energy estimate or no-probe comparison. Active diagnosis, list decoding and headway control are established ideas; the scoped result is their specific finite closed-loop tradeoff and ambiguity witness. See checkout `docs/probes.md`, `docs/probe-prior-art.md`, `benchmarks/probe_native.py` and `examples/mujoco_fleet.py`. No external literature search or priority claim.

## Offline reproduction from any directory

Python 3.12, NumPy 2.6.0, MuJoCo 4.2.0. `result.json` includes the book digest, witnesses, per-truth metrics, full-world checks and summary. Trial indices 0 and 1 are normal and uniform. Other indices are local to a truth. Use the repository runner when relocating.

```sh
cd /path/to/KineTape
python studies/reproduce.py 06_control
```
