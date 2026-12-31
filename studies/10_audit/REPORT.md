# One clock can move four counts in the wrong direction

Offline audit of KineTape `75487f191bd0f7b187751f339108a0232ae2d405`, shared single-cap probe. This tests a change to synchronization, not a violation of the published Hamming bound.

## Counterexample

Keep all commands, thresholds, dynamics and initial conditions fixed. In a distributed implementation, one unknown cart contributes its threshold bit at the same signed offset in every slot; all other carts sample on time. Positive means sampling **later**, not later packet delivery. The clock does not affect control. The observer still gets 24 counts, not IDs. A final extra 40 ms holds the last requests with feedback and cap active, allowing late observations. The simulation is not a field measurement of clock error prevalence.

**Cart 31 capped, cart 4 sampling 32 ms late:** slots 9, 12, 16 and 19 (one-based) each lose one count. The resulting distances to the true trace and cart 22 are 4 and 3. The repository's `kinetape.probe.decode` accepts cart 22. No count corruption was injected. This uses the fewest possible changed slots: distance 7 and acceptance radius 3 require at least 4 by the triangle inequality. Enumerating all 65 labels (including healthy), all 64 sensor choices, and all 41 offsets from −40 to +40 ms in 2 ms steps finds **no wrong acceptance below 32 ms absolute offset**. This is grid minimality only, not a continuous-time or universal minimum. The failure is structured: one sensor can repeatedly perturb exactly those slots that separate two labels.

## Correction and certificate

For each label store distinct traces over sensor identity and clock offset. If the nominal count is `C` and the chosen sensor's bit is `b`, the perturbed count is exactly `C − b(on time) + b(offset)`. This avoids rerunning physics for timing variations. Search just ten common advances (0, 2, …, 18 ms), with the same thresholds, command schedule and 24 aggregate observations. All preserve every fault-free-clock codeword, even under a cap. Maximize minimum cross-label distance, then maximize correct nominal-decoder acceptances. No holdout inputs enter the choice.

With no advance the 2,054 distinct labeled traces have minimum distance **2** (carts 22 and 31). Hence **no decoder** can always recover the label with one extra arbitrary count substitution: splice the two differing coordinates to make a common one-error observation. Advancing by **16 ms** gives 1,710 traces, minimum distance **4**. Store 41,040 bytes of int8 counts plus labels. Accept only a unique label within distance 1 of any template. Three or fewer total steps cannot connect different labels, so this corrects one additional substitution even with one known erasure if that slot is omitted. Two arbitrary substitutions are impossible to guarantee by the same midpoint argument. This is optimal only among the ten tested advances. The phase adjustment needs finer-than-control-period sampling, outside the repository sampler theorem. It does not preserve the original speed-clearance guarantee by construction.

## Transfer and ablations

Each world enumerates 170,560 label × sensor × offset assignments. Holdout: three fresh worlds, NumPy seed 317004, each drawing 56 independent uniform gaps in [0.66, 0.74] m, one cap in [0.46, 0.50] m/s and one chassis mass/inertia factor in [0.9, 1.1], in that order. The nominal dictionaries stay frozen. No additional substitutions or erasures are injected. Entries are **correct / wrong accept / rejected**.

| Decoder | Nominal physics | Three unseen worlds |
|---|---:|---:|
| Original radius 3 | 155092 / 40 / 15428 | 448766 / 88 / 62826 |
| Advance only, original radius 3 | 169567 / 0 / 993 | 484445 / 0 / 27235 |
| Dictionary only, radius 0 | 170560 / 0 / 0 | 326203 / 0 / 185477 |
| Advance + dictionary, radius 1 | 170560 / 0 / 0 | 454202 / 0 / 57478 |

**Best empirical transfer: advance alone**, an unchanged 65-row decoder with 35,679 more correct results than the original. The combined method instead buys the finite substitution guarantee; its radius is conservative under parameter shifts. Its closest labels are 0 and 38. The on-time minimum speed margin after advancing is only **0.002301 m/s**, below 0.01 m/s. The three worlds are the independent physical draws, not 511,680 independent trials; even zero offset repeats each label 64 times. No general error rate, asynchronous multi-clock guarantee, arbitrary drift, actuator latency or continuous-time certificate follows.

## Reproduction

From any directory, with the supplied checkout and environment:

```sh
cd /path/to/KineTape
python studies/reproduce.py 10_audit
```

For another machine use the repository runner. `run.py` rebuilds all four worlds and writes `result.json` next to itself. `simulate.py` imports the original cart XML but independently integrates persistent per-cart MuJoCo states in predecessor order, reusing unaffected leaders. It checks lane drift and spacing. Nominal comparison covers all 55,296 frozen single/healthy lane speeds at control boundaries; maximum absolute difference was 1.984e−12 m/s. The 2 ms intermediate velocities are new calculations, not separately certified by those samples. No inter-cart contact dynamics, external data, training, or physical validation. The reported execution used staged in-memory/file intermediates for the same replay and audit functions.

This is an application-specific counterexample and finite repair. Hamming packing, nuisance-template matching and phase adjustment are not claimed as new. See the checkout's `docs/probes.md`, `docs/probe-prior-art.md` and `benchmarks/check_transfer.py`; no online priority search was performed.
