# Offline counterfactual replay

Run `python viewer/build.py INPUT.json OUTPUT.html` from the project root. The script resolves templates relative to its own location and needs only the Python standard library. Open the resulting HTML directly in a modern browser. It embeds the trajectories and runs offline. Share it only if the embedded data can also be shared.

This viewer compares **one lane change or temporary stop at a time** against the same unedited trajectory. The initial preview shows the earliest peak in the number of changed robots. The first play runs from the beginning. Drag the curve to seek, use the arrow keys for individual steps, select a vehicle to inspect it, or zoom to follow it.

## Reproduce the 24-cart experiment

Use `python -m viewer.make_mujoco` in the project root with the KineTape Python package, NumPy and MuJoCo installed. It generates `results/replay.json` and `results/replay.html`. Four six-cart platoons travel in the same direction. Lanes two and four start 22 controller ticks later to allow a merge. The control rate is 25 Hz. The four cases change the target lane of one leader or temporarily set one robot’s target speed to zero at the front, middle or rear of its platoon.

Each cart has an independent MuJoCo chassis and wheel–ground contact model. Other vehicles influence it through a local range controller. There is no inter-vehicle contact solver. The generator checks the complete packed states from each incrementally computed branch against its full rerun, byte for byte. It separately replays the stored wheel commands with persistent MuJoCo data and checks both the controller-rate endpoints and the separation of conservative body bounding spheres at every 2 ms physics step. This audit samples simulated states. It does not establish real-world safety or validate an independent dynamics implementation.

The generator adds measured audit metadata, lane dimensions, cart yaw, and case names. The viewer shows a verification label for these audited results. The time band represents the edited control commands, so actual braking or lane convergence can lag its start.

## Input contract

| Field | Meaning |
| --- | --- |
| `dt`, `radius` | Positive seconds per step and robot radius in metres |
| `bounds` | `[xmin, ymin, xmax, ymax]` in metres, with positive y pointing up |
| `base` | `[T + 1, N, 2]` baseline positions, including initial positions |
| `full_evals` | `N * T` robot transitions for a full rerun |
| `cases` | Nonempty array of the individual interventions below |
| `cases[].agent`, `label` | Zero-based vehicle ID and short description |
| `cases[].t`, `end` | First edited action and exclusive end, both in ticks |
| `cases[].states` | `[T + 1, N, 2]` positions under intervention |
| `cases[].changed` | `[T + 1, N]` JSON booleans comparing **full states** against the baseline at that tick |
| `cases[].evals` | Number of robot transitions evaluated for this intervention, excluding baseline recording |

The builder validates array shapes, finite coordinates, counters and index ranges. It cannot verify the original physics or reconstruct full-state equality from positions. The screen uses recorded samples without interpolation. The overhead view draws a minimum marker radius of three CSS pixels for visibility. The reported reduction is in evaluated transitions, independent of playback speed or wall-clock performance.
