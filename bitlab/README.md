# One bit at a time: a finite separation between adaptive and fixed sensing

[中文报告](../docs/one-bit.zh-CN.md) · [Local experiment](../results/one-snapshot.html) · [Dispatcher experiment](../results/one-bit.html) · [Ten supporting studies](../studies/README.md)

**Question.** In a fixed simulated platoon, a dispatcher may give *at most one* follower extra headway. The dispatcher receives one binary answer per selected slot and up to three answers may be flipped. How many answers does it take to choose a contact-free intervention?

**Result.** Under the contract below, exactly **16** in the worst case. No fixed comparator schedule works, even using all 24 slots. This is a finite, computer-assisted result about a specified plant, action menu and measurement family. The lower bound is on control, including when the dispatcher does not have to report a fault ID.

## Contract

- Eight lanes of eight identical wheeled carts. Lane pitch 0.80 m, initial longitudinal separation 0.70 m. ID = 8 × lane + rank. Rank 0 leads. The full [24-slot assignment](../results/shared_book.json) and initial state are known. Eight forward command words, each shared by eight carts. Warm up 0.40 s at 0.60 m/s. Then drive for 3.84 s using the frozen assignment, 0.35 or 0.85 m/s, with the original [local feedback](../examples/mujoco_fleet.py). At most one cart has its requested speed capped at 0.48 m/s throughout the probe and approach. This is a commanded limitation, not a diagnosed motor failure.
- A slot is four 40 ms control periods. In any slot, skip it or select one tick and a comparator. Return the bit **[number of carts with vx > θ is less than k]**. Speed threshold θ may be any real value at least 0.005 m/s from every sampled speed for every allowed state at that tick. The cutoff k is an integer. No healthy-count constraint. Up to three returned bits may be replaced arbitrarily. The next question is chosen from the **delivered** bits, in strictly increasing slots. The physical drive never branches. There is no reset or access to future answers.
- Only the measurement channel is counted. The observer knows the experiment, can schedule the next threshold, and can use the received bits immediately. Local range feedback, steering, aggregation, clocks, sending the intervention and any reverse link are outside the bit budget. The channel does not permit an arbitrary computation on stored multi-cart histories, direct ID access or encoding information in response timing.
- After the last of the 24 slots, every vehicle requests 0.85 m/s subject to its cap and normal headway controller for 40 control periods. A selected follower clips that request to max(0, 4 × (longitudinal gap − 0.56)) m/s. No other individualized intervention is permitted. At that point the capped vehicle alone receives zero wheel targets. All others hold their previous wheel targets for 0.48 s, followed by 0.48 s of zero targets for all. This deliberate correlation of the stop with the cap is essential. Contact is an inter-cart contact reported at a simulated integration instant, including the final state.
- For the exhaustive action table, eight lanes are independent, each lane a contact-enabled eight-body MuJoCo simulation. A separate run puts all 64 carts in one world. Only the evaluated shared-world policies, not every counterfactual action, were checked in the latter. Both use the same MuJoCo version. No claim of continuous-time safety or hardware validation follows.

## How to verify the result

The [online controller](controller.py) walks a precomputed tree. Branching depends on delivered answers, including erroneous ones. The sensor returns one bit. The offline compiler uses simulated futures, a restricted-width search and pruning. A search failure proves nothing. The verifier independently establishes success and the lower bounds using integer arithmetic over the finite split library. The **3-error tree JSON takes 281,914 bytes** plus the shared 33,280-byte query library. Counting the few lines of the inference loop alone omits the policy and synthesis costs.

1. **Sufficient.** For each of 65 labels inject each of the sum of binomial(16,j) over j=0…3 possible error sets, including flips after an early stop as harmless padding. All 45,305 executions recover the label and therefore the prescribed action. The checker verifies slot order and clearance. Replaying 65 trajectories with all 64 bodies in one world reproduces all 80,405 candidate-query/label bits. Every prefix policy acts only after the probe, so all messages inducing the same action share an identical physical continuation.
2. **Necessary for diagnosis.** With r answers left, a label permitting i more flips needs V(r,i) = sum of binomial(r,j) over j=0…i distinct transcripts. The first place two error sets differ yields different received prefixes, even with feedback. A decoder with variable stopping can be padded to r answers. Fifteen answers cannot encode 65 × 576 = 37,440 transcripts in 32,768 slots. Likewise the synthesized policies attain 7, 10 and 13 answers at error budgets 0, 1 and 2. For fixed diagnosis, every pair must differ in at least 7 fixed bits. The [integer certificate](data/weights.json) gives total pair weight 3,778,590 and single-comparator cut at most 1,000,003. Thus at least 27 fixed comparisons would be needed, more than the slot budget. This lower bound does not assert that 27 are sufficient.
3. **Necessary for control.** Do not assume identification is necessary. In the [action sweep](data/stop.json), each of the 56 non-tail caps has exactly one successful action among doing nothing and the 56 individual follower choices. These actions are distinct. Healthy and the eight tail caps need no headway change. The simple transcript bound for 56 labels at 15 answers is inconclusive, since 56 × 576 = 32,256. To rule out 15, [proof.py](proof.py) enumerates every admissible split for every remaining slot including constants, taking complements as equivalent. Adjacent recorded speeds must have a gap ≥ 0.01 m/s, so exact endpoint comparisons suffice. At each possible next question partition the candidates by how many errors they can still tolerate. A matching answer keeps the budget, a mismatch consumes one. Both children must fit their remaining transcript volumes. We optimistically accept any surviving state after six questions. Even this relaxation fails at the root. The checker allows skipped slots and branches that finish early.
4. **Fixed control.** Give the [63 cross-lane pairs](data/lane-weights.json) positive integer weights. For every slot, maximize the weight separated by one legal comparator. Summed over all slots this gives 6,205,967, short of the required 6,999,972. The distance requirement holds even allowing a different action for every corrupted transcript. These weighted bounds concern distinct required actions. No inference of a fault ID is imposed.

All universal quantifiers here range over the fixed recorded speeds and discrete solver outcomes, not every physical trajectory consistent with an uncertain real-world model. The physical validation and exhaustive logical checks are separate.

## What changes the result

The [shift experiment](data/shift.json) reuses 24 prior random parameter settings. No bit flips were injected. At budgets 0/1/2/3, the respective policies got 950/1,363/1,516/1,494 of 1,560 labels correct. These settings were known from earlier work. This is a sensitivity test, not a prospective hardware benchmark. A speed margin protects threshold comparisons after integration. It does not stabilize changes in the dynamics. Local decision making changes the observation contract.

## A single local observation

Allow each of the 56 followers to make its own decision, 1.28 seconds after the 0.40 s warm-up. Each takes one longitudinal center-to-center gap measurement and uses the fast/slow request it has just executed. The normal driving loop still senses nearby vehicles continuously. Additional headway starts after slot eight, with the same 1.60 s approach and stop protocol. The decision rule is

~~~python
return gap_m < 0.550 + 0.032 * requested_fast
~~~

A matched test requires exactly the follower of a capped vehicle to select extra headway. With a healthy fleet or a tail cap, all 56 must decline. This action requires no uplink and does not identify a tail cap. The individual followers have access to measurements outside the central binary channel.

**Finite minimax result.** Consider every common memoryless classifier, with no access to ID, layout, or any other side information. Choose one common time from the 33 control instants from the end of warm-up through tick 32. For a fixed time, let Δ be the smallest distance between gaps requiring opposite decisions with identical available side information. The supremal worst-case additive readout error is Δ/2. At equality an adversary can report the midpoint. Below it a nearest-sample classifier works. This applies to the final gap reading alone. Noise fed into the driving loop can change the trajectories.

On the 27 combinations of uniform start gaps (0.66, 0.70, 0.74 m), caps (0.46, 0.48, 0.50 m/s) and chassis mass/inertia multipliers (0.9, 1, 1.1), the [checker](local_proof.py) maximizes this radius over all 33 instants. Tick 32 is optimal for both information sets. Gap alone yields 3.847 mm. Including the most recent local command bit yields 19.647 mm, a factor of 5.11. The two rounded thresholds above give at least 19.039 mm of clearance on this grid.

**Development and transfer.** All 4,875 development cases matched, including two sets of 24 random layouts available during rule design. The [new sample](unseen.py) uses RNG seed 661049 for 36 additional layouts within the same parameter ranges, with independent starting gaps. Twenty-four keep the command sequence and four each use seeds 73, 75, 76. Of the 2,340 new cases, all matched with exact readings. A retrospective constant threshold of 566.4 mm also matched every exact case. The two-threshold rule and constant threshold respectively tolerate worst-case ±19 mm in 2,339 and 2,317 new cases. In layout 26 (zero based), cart 61 reads 531.576 mm behind capped cart 60. A +19 mm error can reverse its decision. Layouts share interventions and these counts are not IID samples. A two-reading alternative, initial gap minus final gap > 0.12 m, also matches every development case.

**Physical continuations.** In the nominal [64-body solver](data/early.json), ordinary, local and all-follower control have 56, 0 and 0 contact cases respectively out of 65. Mean fleet progress in the approach is 83.160, 82.668 and 67.956 m. The timing differs from the 24-slot central experiment.

In the [36 new layouts](data/local-proof.json) we separately ran 36 × 8 lanes × 9 local inputs × 3 policies = 7,776 eight-body continuations. Composing independent lanes with at most one capped cart in the entire fleet gives 2,340 cases. The action selection is correct in all 2,340, but ordinary, local and all-follower control incur contact in **2,016, 1 and 0 cases**, respectively. Mean approach travel is 83.174, 82.685 and 67.789 m. The extra product count in the JSON permits one cap in *each* lane and uses the same lane records.

The failure at zero-based layout 34, capped cart 58, is [reproduced on one common floor](data/exception.json). Cart 59 correctly selects extra headway. The contact is further back, between carts 62 and 63. A post hoc change of the selected follower's headway bias from 0.56 to 0.54 m prevents contact in this one example. That change was never part of the frozen evaluation. The single reading error witness at layout 26 is a different event.

## Every subset of simultaneously capped carts

[Try the offline experiment](../results/one-snapshot.html) · [Physical inputs](data/multiple.npz) · [Composition checker](multiple_check.py) · [Results](data/multiple-proof.json)

Return to the nominal parameters, permit any subset of carts to be capped and lift the one-follower intervention limit. All capped carts brake together. The remaining wheel targets stay frozen for 480 ms before braking. The same local rule runs at tick 32. For each of eight independent lanes, run all 256 subsets through an eight-cart contact solver, then three continuations each. In these 2,048 inputs:

- The local rule selects exactly the uncapped follower immediately behind each capped-to-uncapped transition. The controller has no access to these flags. Its minimum signed margin is 40.10 mm under these nominal settings.
- Ordinary control has contact in exactly the 1,976 lane cases containing such a transition. Both extra-headway strategies have zero inter-cart contact in the lane table. There are 6,144 physical continuations in total.
- With independent lanes, the number of contact-free fleet assignments is the product of the contact-free lane counts. Ordinary control works for 9⁸ assignments, corresponding to a run of zeros followed by a run of ones in each lane. Both alternative policies cover all 256⁸ = 2⁶⁴ assignments **by composition**. These are consequences of an explicit factorization. [Sixteen additional 64-body checks](data/multi-floor.json) agree with the lane decisions, contact outcomes and distances to within 3 × 10⁻¹⁴ m. No full-world extrapolation is assumed.

A seven-bit intervention pattern cannot have adjacent ones because two adjacent 10 transitions are impossible. Every pattern without adjacent ones is attainable by marking exactly the predecessors of the selected followers as capped. Thus there are 34 patterns per lane by the Fibonacci recurrence, 34⁸ distinct fleet decisions and 41 bits to index those decisions with no side information and a fixed-length code. This count concerns reproducing the exact selector, separate from the single-cap central lower bound. Uniformly averaging over all subsets, 56/4 = 14 followers are selected, with a maximum of 32. Mean fleet travel is 56.324, 51.733 and 48.061 m for ordinary, selected and all-follower respectively. This does not prove global optimality among controllers.

**Delay counterexample.** On lane 0 with only the leader capped, [a 40 ms grid sweep](data/delay.json) from 480 to 800 ms finds that the local strategy passes through 600 ms but first shows contact at 640 ms, between cars 4 and 5. Guarding all passes all nine points. This sweep does not establish a continuous-time safety threshold.

## Prior work and scope

Distributed braking and verification have a long history. [Loos, Platzer and Nistor](https://symbolaris.com/pub/dccs.pdf) give a formal collision-freedom proof for an arbitrary number of vehicles in a hybrid control model. Our checks concern discrete MuJoCo records and a specific observation protocol. Asking questions under lies has substantial precedent, including [restricted Ulam–Rényi games](https://arxiv.org/abs/1708.08738). The [earlier literature review](../docs/probe-prior-art.md) documents active fault diagnosis, balanced spatial assignments, quantitative group testing and shared commands. [V-JEPA 2](https://arxiv.org/abs/2506.09985) learns an action-conditioned latent world model. Here the dynamics are provided and the trajectories synthesized. There are no visual encoders, learned weights or recursive changes to the optimizer. The contribution under examination is the simultaneous attainability and impossibility result under this specific physical observation and action interface. Priority has not been established.

## Reproduce

From the repository root. The first four checks need Python and NumPy only. For the remaining commands use the pinned Python 3.12 environment, a C++17 compiler with unsigned 128-bit support, and a scratch build directory. The record checks read frozen data, and the rebuild commands write comparisons to the scratch directory.

~~~sh
python -m bitlab.check bitlab/data/physical.npz
python -m bitlab.proof
python -m bitlab.local_proof
python -m bitlab.multiple_check
python -m bitlab.build build/bitlab
python -m bitlab.replay build/bitlab/physical.npz
python -m bitlab.stop build/bitlab/stop.json
python -m bitlab.common_floor build/bitlab/common.json
python -m bitlab.shift build/bitlab/shift.json
python -m bitlab.two_samples build/bitlab/local.npz
python -m bitlab.single_snapshot build/bitlab/single.npz
python -m bitlab.range_sweep build/bitlab/drops.npz
python -m bitlab.unseen build/bitlab/unseen.npz
python -m bitlab.common_floor build/bitlab/early.json --local
python -m bitlab.transfer_stop build/bitlab/transfer-stop.npz
python -m bitlab.multiple build/bitlab/multiple.npz
python -m bitlab.common_floor build/bitlab/multi-floor.json --multiple
python -m bitlab.delay build/bitlab/delay.json
python -m bitlab.exception build/bitlab/exception.json
python -m bitlab.page
python -m bitlab.fleet_page
~~~

The compiler writes the four trees and two witnesses. The weighted certificates can have multiple valid optima. For a direct comparison on this platform the regenerated JSON files matched byte for byte. Raw counters and nominal travel are in [proof.json](data/proof.json) and [certificate.json](data/certificate.json).
