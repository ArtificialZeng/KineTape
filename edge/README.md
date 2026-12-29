# A 4,016-byte dispatch table for 64 simulated carts

[Open the offline dispatcher](../results/dispatch.html) · [Table](platoon.bin) · [C99 planner](dispatch.h) · [Export measurements](../results/edge_export.json) · [Emulation](../results/edge.json) · [Wasm](../results/edge_web.json)

A dispatcher changes the desired distance each cart should travel over the next 0.48 seconds. The available choices are to request 0.8 or 0.3 m/s. In this fixed scenario the physics of either request does not depend on the desired distance. That lets us export the outcomes required by this one objective and optimize new dispatch targets without running a simulator on the device.

### What fits

For the [specific verified platoon](../docs/mujoco-64.md), each local terminal displacement and the accumulated weighted headway penalty depend on at most the current cart and its two predecessors. The exporter tests this condition against the compiled rows. All 502 entries also have to agree with eight continuous MuJoCo cover runs. The first cart has two entries, the next has four, and the other 62 have eight each. A wider dependency causes an error.

Every entry contains two little-endian 32-bit integers. The first is the signed difference of rounded terminal and warmup x positions in micrometers. The second is the nonnegative sum of 12 weighted longitudinal gap shortfalls used in the original scoring rule. The byte count is (2 + 4 + 62 × 8) × 8 = **4,016**. The file has no header and is intended only for the matching code and manifest. Verify its SHA-256 against the [export record](../results/edge_export.json) before use.

Each cart's rows are in increasing order of the local bit pattern. Cart 0 is the leading cart and owns the least significant bit of the plan. At cart i the lowest local bit is cart max(0,i−2). The C solver reads one row for each possible predecessor state and current decision. Add 12 times the absolute difference between the stored displacement and the desired displacement to the second integer. The sum over all carts, divided by 12,000,000, gives weighted loss in meters.

The planner carries the best prefix cost and 64-bit mask for each of four possible last-two-bit histories. Future costs depend on no earlier bit. Keeping the cheapest prefix for each history is therefore sufficient by induction. Ties favor the numerically smaller mask. It takes 502 local evaluations and two banks of four pairs of 64-bit integers. The 128 bytes for these banks exclude the input, table, output, other locals, stack and code. No allocation or floating point is needed.

### What the size excludes

The table does not contain a general simulator, contacts, full state trajectories or a learned network. Change the robot model, initial state, layout, control law, menu, horizon or penalty definition and the table may be invalid. New target distances only change the final position error. The Cartesian controller and MuJoCo dynamics are unchanged. A newly deployed scene needs a new compilation and locality check.

| Target | Measured size, excluding table | Execution check |
|---|---:|---|
| ARM Cortex-M4, Thumb | 466 bytes of instructions, 482 allocated section bytes | 100 profiles in Unicorn 2.1.4 |
| RISC-V RV32IM | 1,004 bytes of instructions | 100 profiles in Unicorn 2.1.4 |
| WebAssembly | 657-byte module with no host imports | 101 profiles in Node, including the 2028 reference case |
| Host C | platform specific | 100 profiles on Apple Silicon |

The reported sizes exclude firmware startup code, a device runtime, UI, example goals and file-format overhead. The standalone offline page includes 101 goal lists. The two emulated targets were not run on physical boards. No board power, latency or RAM claims follow. This is a research artifact, not a controller for real vehicles.

### Reproduce

Use the release Python environment from the [README](../README.md). The prebuilt table permits the C and emulator tests without re-running MuJoCo. The browser version requires no installation.

~~~sh
python -m edge.export
uv pip install unicorn==2.1.4 pyelftools==0.33
CROSS_CC=clang sh edge/build.sh
python -m edge.check
python -m edge.page
node edge/check_web.mjs
~~~

Use upstream LLVM Clang with ARM, RISC-V and WebAssembly backends and LLD or rustup's bundled linker. On the recorded Mac the cross compiler was Homebrew LLVM 21.1.8. Apple Clang alone lacked a RISC-V target. The test uses a freestanding C entry point with arguments (table, goals, output). Output holds the plan mask followed by the integer loss. The Python harness loads the ELF sections into an instruction emulator, calls that entry point and checks its return, stack pointer, complete plan and loss. There is no model computation delegated to the host during the emulated call.

The hosted driver is also usable by itself. Each line is a list of 64 signed 32-bit target displacements in micrometers. It prints the chosen mask in hexadecimal and the integer loss.

~~~sh
cc -std=c99 -O2 edge/solve.c -o solve
python -c 'import json; print(*json.load(open("results/mujoco64.json"))["target_advances_um"])' | ./solve edge/platoon.bin
~~~

For the reference dispatch, expect the mask ffff8e3f81fe1c1e and loss 53029485.
