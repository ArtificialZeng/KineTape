# When does a convoy need nonconsecutive interaction cuts?

**Result.** In a directed velocity-copying convoy, uniform spacing collapses a whole space-time safety check to the longest slow run immediately before a fast cart. Unequal spacing breaks this reduction, even with four carts. For unequal spacing, a failed simulated proposal yields a minimum-literal explanation per violated edge, reusable at other positions, fleet sizes and spacings. Repair transferred strongly relative to the initial model, but **did not reliably beat strong static design**. This is a counterexample-guided planner, not a claim of autonomous discovery of physics.

## Reproduce

From the repository root with the tested Python environment

```sh
cd /path/to/KineTape
python studies/reproduce.py 08_repair
```

Tested from `/`, CPython 3.12.13, NumPy 2.6.0, KineTape `75487f191bd0f7b187751f339108a0232ae2d405`. No training, network, native extension or simulated random noise. `repair.py` contains the 39-line separation/repair core. `run.py` supplies the actual simulator, optimizer, experiments and checks. It overwrites only adjacent `result.json`. Do not disable assertions.

## Model and a sharp collapse

Index front to back. At time zero each cart selects slow (0.25 m/s) or fast (0.75 m/s). In normalized units its excess speed is the chosen bit `u_i(0)`. Every 125 ms, first travel at the current velocity, then set `u_i(t+1)=(1-p)u_i(t)+p u_{i-1}(t)`. All virtual predecessors are fast. No collision response or gap feedback. In experiments `p=1/2`, horizon 8. Initial gap is 0.25 m plus `g_i/256` times 0.125 m; falling strictly below 0.25 m is failure. Within each tick gaps are linear, so endpoints suffice. Travel is integer multiples of 1/8192 m, initial steps 256 or 768 units; eight halvings are exact. One unit of `g` is four travel units. A failure is a clearance violation, not necessarily contact.

Summing the update telescopes: cumulative closure of edge i in units of `(0.75-0.25)*0.125/p` metres is `u_i(0)-u_i(t)`. Thus only fast carts can fail. Iterating the update gives `u_i(t)=E[u_{i-X}(0)]`, `X ~ Binomial(t,p)` (a deterministic convolution).

**Run theorem.** For any finite line, horizon H, and constant `1/2 <= p < 1`, let R be the longest block of consecutive slow carts immediately upstream of a fast cart (ignore a trailing slow suffix; use zero if absent). Maximum closure over all edges and times including zero is exactly `1-(1-p)^min(R,H)` in the above units. For `t <= R`, the zero-lag mass alone gives the upper bound, achieved at the end of a longest run for `t=min(R,H)`. For `t>R`, condition on the first `t-R` Bernoulli trials. Starting upstream of a fast cart, every possible residual window of R+1 sites contains a fast cart, including virtual sites. Each of its R+1 binomial atoms has mass at least `(1-p)^R`. This proves the other bound; no fast cart means zero closure. Uniform slack therefore needs only a run test. At `p<1/2`, fast–slow–fast at tick two closes by `2p(1-p)>p`, falsifying that extension.

**Executed falsification.** Front-to-back slow, slow, fast, fast (`mask=12`), gaps `[256,256,256,154]`. The last edge has no immediate slow predecessor, but lags 2 and 3 yield peak 160/256, violating by 6/2048 m. The preceding edge has enough slack. Applying the run test separately per edge misses this. The global peak identity still holds; the location of that peak no longer answers the safety question.

## Minimum cuts and termination

Let S be a bitset of upstream slow lags (bit zero = lag one). For a fast cart define `B(S)=max_t sum_{j in S, j<=t} binom(t,j) 2^(8-t)` with j a one-based lag. This is peak closure on the integer g scale. A stored support S forbids fast if all those lags are slow and `g < B(S)`. It is sound under every completion by nonnegative coefficients. Unspecified predecessors can all be fast, attaining the bound, so the guard is tight.

For each failed edge sort its observed slow lags by decreasing weight at each tick. Take the shortest prefix strictly over slack, then minimize cardinality across ticks. No smaller subset can cross at any tick since the largest weights maximize every fixed-size sum. Fixing additional fast predecessors cannot help; the current fast bit is necessary since a slow cart never fails. Thus minimum is over **all partial bit assignments explaining this edge over the horizon**, not just deletion-minimal or contiguous explanations. This is not a minimum global set of cuts for a whole job.

Start with S=1 only. Replan after adding all distinct witnesses of a failed rollout. Each is new, or the planner could not have proposed the mask. At most 254 failed iterations after initialization (255 nonempty supports); all-slow is feasible. The planner maximizes the sum of signed integer fast rewards, breaking ties by largest mask. It retains the best prefix per last eight slow bits; these determine every future cut. Packed score `reward*2^n+mask` fits int64 here (`n<=48`, `|reward|<=2400`, unreachable sentinel `-2^61` cannot win). The abstraction only removes unsafe solutions, so a verified plan is globally optimal. Unsafe plans never execute on hardware.

For a slack menu, the union of inclusion-minimal violating supports at each slack is a **minimum complete dictionary in this rule language**. Each such support is indispensable: present exactly those slow lags at that slack; a proper subset cannot reject it. Other edges can have slack 256. Conversely each violation contains a minimal support. Counts: 31 for the nine-level menu, 92 for all integer slacks 112–256. This is not a bit-complexity lower bound for arbitrary models; the formula itself is an alternative.

## Offline results

`random.Random`, independent signed magnitudes 1–50; independent edge slacks uniform on `{116,154,178,196,209,220,232,241,256}` except unused first gap. Calibration seed 8100: 96 jobs of 16 carts solved sequentially, 113 planner/rollout pairs, 17 failed proposals, 21 violated edges. Open-loop batch uses the initial model on the same first 96 plus 17 more jobs, pools the same witness extractor only afterwards: 113 pairs, 90 failures, 170 edges. Both finish with 22 supports. Batch is for model construction, not solving those jobs safely. Greedy has privileged exact local information: start with the pair and repeatedly maximize uniform coverage of violating (word,slack) cells among menu primes, ties by smaller support integer, matching adaptive dictionary size. Radius five includes all menu primes within that radius. Static dictionaries need no calibration rollouts given the formula.

Each split has 256 fresh 48-cart jobs: menu seed 8101; shift seed 8102 uniform integers 112–256, including some old values. First proposal uses a frozen dictionary; subsequent repair is private to that job and discarded. Entries are **first failures / total rollout calls / failed calls**; one planner call per rollout, success included. All final masks matched exact DP.

| Start | Rules | Menu | Shift |
|---|---:|---:|---:|
| Pair | 1 | 253 / 809 / 553 | 256 / 845 / 589 |
| Run only | 8 | 229 / 637 / 381 | 244 / 659 / 403 |
| Radius five | 13 | 119 / 399 / 143 | 143 / 427 / 171 |
| Batch | 22 | 62 / 319 / 63 | 108 / 375 / 119 |
| Greedy | 22 | 33 / 291 / 35 | 89 / 353 / 97 |
| Adaptive | 22 | 72 / 336 / 80 | 121 / 400 / 144 |
| Complete menu | 31 | 0 / 256 / 0 | 77 / 337 / 81 |
| Complete interval | 92 | 0 / 256 / 0 | 0 / 256 / 0 |

**Replication added after seeing the first split**, not preregistered: 16 new calibration seeds 9000–9015, each with 64 new menu jobs at seed +1000, frozen first proposal only. Adaptive and batch each spent 1,791 calibration calls (255 vs 1,425 failures). Across 1,024 tests per model: pair 1,020 failures; same-96-job batch 282; equal-call batch 240; adaptive 181; size-matched greedy 154. Adaptive beat equal-call batch on 12/16 seeds, lost four; against greedy won four, tied two, lost ten. Mean adaptive/batch sizes 20.875/21.0625. The main seed reverses the batch comparison. No uniform superiority or statistical independence of jobs sharing calibration is assumed.

**Checks and costs.** 256 directly integrated local words checked the kernel and run theorem; 627 violating menu cells checked minimum cardinality by subset enumeration. Eight independent nine-cart objectives exhaustively simulated all 4,096 masks in aggregate. KineTape `planning.optimize` independently checked 32 compiled objectives on 12 carts (peak width 9); it is not an independent physics engine. Including one falsifier, 226 initial calibration, 6,955 main test, 3,582 replication calibration and 5,120 replication test calls gives **20,236 fleet integrations** overall, each eight ticks. Reference DP, dictionary coverage and analytic separation are not integrations. JSON includes trace, paired disagreements, failures and per-seed counts.

Counterexample-guided refinement, lazy constraint generation, conflict learning, binomial consensus and finite-memory DP are established ideas. KineTape already supports exact local planning and retargeting (`examples/dispatch_sweep.py`); no priority claim or external literature search. Here the narrower findings are the run identity, its failure as a heterogeneous decision rule and measured transfer of exact sparse cuts. The simulator is an idealized kinematic line, not MuJoCo or hardware. Known linear dynamics make static compilation especially strong; no evidence for unknown dynamics, arbitrary graphs, noise or wall-clock advantage.
