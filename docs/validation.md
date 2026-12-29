# Validation log and scope

All checks were executed by the development team on one Apple Silicon Mac. Several verification paths were implemented separately within the project. No external lab, hardware partner or peer reviewer has certified the results.

## Low-cost offline check

From the checkout run the following command with Python 3.12. Only the standard library is used.

~~~sh
python -m benchmarks.check_release
~~~

The checker reads the 4,016-byte table, reconstructs 101 dispatch solutions by a backward pass starting at the last cart, checks the complete masks against a separate forward solver, verifies the integer losses and recomputes the comparison means. It also checks local documentation links, benchmark medians, the table embedded in the browser and consistency of the recorded cross-target results. This is an arithmetic and packaging check. It does not regenerate the physics.

## Build used for this run

- Apple M3 Max, macOS arm64. The x86-64 binary was executed under Rosetta.
- Python 3.12.13, NumPy 2.6.0, MuJoCo 4.2.0, pytest 9.2.0, stable Rust 1.97.1. Cargo.lock records the Rust dependencies.
- The prebuilt wheel is specific to macOS Apple Silicon and CPython 3.12. Install it with pip or uv in a clean environment. The project checkout uses a mixed Python/Rust layout. From inside a checkout use maturin develop so that Python can find the extension alongside the sources. To test an installed wheel directly, launch Python from outside the checkout.
- The two offline Wasm modules are different builds. The interactive crossing lab embeds a 145,415-byte Rust kernel. The dispatcher embeds a 657-byte Wasm build of a fixed-task C solver. The MuJoCo replay contains recorded data and JavaScript.

## Test record

| Check | Observed result | What it tests |
|---|---|---|
| Python tests, checkout and fresh wheel | 52 passed in each environment | All 32 masks for 14 randomized scenes, guard verification, malformed certificates, new encounters, vanished neighbors, signed zero, radius rounding, limits, exact attribution and planning |
| Rust library tests | 5 passed | Fixed-order solver, small exhaustive comparisons, wide integer totals and 64-bit chain |
| Rust integration tests | 2 passed | All 256 masks at five pitches plus limit errors |
| MuJoCo, four brake switches | 16/16 worlds matched continuous rollout | Full packed state bytes, progress and permutation Shapley |
| Independent crossing audit | 149,112 local transitions and 412 complete replays | Reimplemented Python controller against the Rust compiler |
| Desktop architecture comparison | Eight pairs of serialized programs and plans agreed | arm64 and translated x86-64 on the same host |
| Browser crossing kernel | Eight configurations, five queries each | Native binary compared to the module extracted from the offline page |
| Edge dispatch | 100 complete masks and integer losses agreed in C and two instruction emulators | [Cortex-M4 and RV32IM](../results/edge.json) |
| Edge WebAssembly | 101 masks and integer losses agreed | [The module inside the dispatch page](../results/edge_web.json) |

The Rust library and integration tests were executed separately. A combined all-target rebuild was interrupted during redundant CLI test-harness linking on a heavily loaded host. Both release CLIs ran independently for the measurements. The shipped Python wheel was built in release mode, installed with NumPy in a new environment and tested from outside the source tree.

## What counts as independent

The Rust crossing compiler, the Python full-pair checker and the separate Python crossing controller have different implementations. They still share the stated transition and reward specification. The MuJoCo checks use one physics library. Persistent per-cart data provides an oracle for the packed state restore path. The eight periodic covering trajectories rely on a prior verification of the three-cart support bound. They cannot establish that bound on their own. The standard-library dispatch checker trusts the exported table. A full re-export rechecks the bound, terminal states and penalty values.

The standalone pages were tested in offline Chrome, at desktop and narrow phone viewport widths, including changing settings, switching scenarios and downloading a plan. No physical handset or microcontroller was tested. No benchmark was run against KUDA. The comparison to [EwokOS's documented driver API layer](https://github.com/MisaZhu/ewokos/blob/master/docs/wiki/28-kuda.md) concerns portability as an engineering objective. The systems address different workloads.
