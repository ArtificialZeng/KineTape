# Measurements and reproduction

## Native planner

Use a release build. On the recorded run the host was an Apple M3 Max, macOS arm64, rustc 1.97.1. One native thread, no CUDA. The [runner](../src/bin/measure.rs) alternates execution order and retains all seven samples per case after warmup. Its input uses seed 71 and 555 mm pitch. Wall time excludes setup, printing, correctness checks and I/O. Ratios divide medians, not the reverse of an average speedup. These measurements are machine and load specific.

| Binary route choices | Compile + optimize, ms | Exhaustive optimum, ms | Exhaustive / compiled | Full-state masks checked |
|---:|---:|---:|---:|---:|
| 4 | 0.909 | 0.139 | 0.15× | 16 |
| 8 | 4.039 | 4.551 | 1.13× | 256 |
| 12 | 7.337 | 115.192 | 15.70× | 4,096 |
| 16 | 10.997 | 2,608.936 | 237.24× | 66 |
| 32 | 17.025 | — | — | 67 |
| 64 | 36.247 | — | — | 67 |

[Raw samples and ablation](../results/native.json) · [Reimplemented Python check](../results/audit_crossing.json) · [Negative control](../results/dense_limit.json)

The exhaustive baseline computes only the requested best plan and score. It runs the same dynamics, skips distant indices using a proved bound, avoids trajectory logging and compares all 65,536 assignments at K=16. No branch has a common action prefix because all decisions begin at tick zero. It is a strong direct enumerator, not the best conceivable solver. Both implementations allocate vectors, neither uses SIMD-specific kernels or multiple threads. Specialized factor graphs built by hand, SAT/constraint encodings or domain-specific planners may do better. There is no claim against the performance of MuJoCo, Isaac Sim, a GPU, or an alternative research implementation.

For the baseline bound, the horizontal velocity filter is stable with unit DC gain and zero initial velocity. A pulse of at most 0.365 m/s for 7 steps of 0.1 s causes at most 0.2555 m of lateral displacement. At or above 0.50 m pitch an index difference of 3 ensures at least 0.989 m lateral separation, exceeding the 0.81 m sensor range. Thus the baseline can check at most four candidate neighbors.

With 12 robots and sibling folding disabled, the runner uses 21,730 transitions versus 3,779 with folding. At 64 robots, the compiler uses 25,386 local transitions with at most 8 constrained bits in one context. The maximum input width, reward support and optimization bucket width measure different costs. This instance has seven genuine sixth-order interactions, confirmed by mixed differences of independently replayed global trajectories. The separate Python audit checks 149,112 local inputs and 412 full trajectories. These checks are extra work outside timed runs.

## Portability

The browser lab embeds the Rust core in a WebAssembly module with no host imports. It recomputes a plan when settings change and checks that plan by full all-pairs replay. Switching individual routes queries the program. It uses the kinematic model. The other HTML file plays audited MuJoCo trajectories and does not ship or run MuJoCo. Both run offline.

Run the following commands at the repository root after installing the Python and Rust tools described in the README.

~~~sh
cargo build --release --locked --bin crossing
cargo run --release --locked --bin measure
python -m benchmarks.audit_crossing
python -m examples.dense_limit
rustup target add wasm32-unknown-unknown
cargo build --release --locked --lib --target wasm32-unknown-unknown
python web/build.py
node benchmarks/wasm.mjs
python -m viewer.make_mujoco
~~~

The [Node comparison](../results/wasm.json) loads the exact bytes extracted from the standalone HTML and tests eight parameter sets, each with five queries. It checks plans, statistics, scores, positions and close pairs. The one-shot timing fields include runtime and system noise and should not be compared with native benchmark medians. The browser UI was exercised in offline Chrome at desktop and mobile viewport widths on the same Mac. A narrow viewport is not an on-device phone test.

[Eight arm64 and translated x86-64 runs](../results/architectures.json) matched byte for byte, including the 1,602,415-byte serialized program for 64 carts at seed 71 and 555 mm pitch. Both targets ran on the same Mac. On an Apple Silicon machine with Rosetta, the optional [cross-architecture check](../benchmarks/architectures.py) builds an additional target and compares entire serialized conditional programs and planner reports.

~~~sh
rustup target add x86_64-apple-darwin
cargo build --release --locked --bin crossing --target x86_64-apple-darwin
python -m benchmarks.architectures
~~~

The [MuJoCo family](mujoco.md), [connected platoon](mujoco-64.md) and [100 dispatch profiles](dispatch.md) have separate baselines. Step counts and native crossing times must not be substituted for end-to-end MuJoCo times.

## A strong geometry-specific baseline catches up

We ran a separate [crossing sweep](../benchmarks/route_sweep.py) over 50 combinations of seeds 100 through 109 and horizontal pitches 500, 555, 610, 680 and 760 mm. These cases vary initial y positions, route preferences, route costs and geometry. Each case has 64 decisions and the same controller. The native solver replayed its optimum using the full neighbor check. The Python min-fill solver independently optimized the compiled scores. All optimal scores agreed. The following percentages compare integer losses, without timing the competing searches.

| Competitor | Strictly lower KineTape loss | Ties | Mean relative reduction |
|---|---:|---:|---:|
| Simultaneous choices using isolated gains | 50 | 0 | 98.25% |
| Best one-bit descent from three starts | 50 | 0 | 89.64% |
| Best of 65 geometric splits | 0 | 50 | **0.00%** |

[All outcomes and settings](../results/route_sweep.json). Reproduce with `python -m benchmarks.route_sweep` after building the crossing binary.

The strong baseline was added **after** inspecting the first two comparisons. It exploits this exact road geometry. Pick one dividing line, send every robot to the left of it west and every other robot east. Include both uniform directions. Score all 65 such assignments. The published runner uses the same compiled objective for the heuristic comparisons to isolate decision quality. No separate speed advantage against this strategy was measured.

The two large percentage gains are sensitive to costly near misses. They do not establish a practical advantage over an informed traffic rule. Even the presence of sixth-order interactions does not imply a difficult optimum. These experiments demonstrate automatic recovery of an optimum without passing the geometry rule to the compiler. The 16-vehicle timing comparison earlier in this document is solely against exhaustive search.
