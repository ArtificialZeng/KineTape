# Prism · Protocol frozen before fresh simulations

Test a task-dependent measurement synthesized from an inferred mechanical model. Inherit the [Wake plants, pickup, interference-matched worlds, delays and noise](../wake/PROTOCOL.md). Use new draws. Development used seeds below 600. No training or controller retries. Cache only complete groups. Use the commands, measured yaw and normalized slides at 400 Hz. The initial unknown-site acceleration stream ends at 4 s. The controller receives no topology, pickup time, world position, site labels, load, task feedback or seed. Its mechanical and sensing assumptions are public.

## Changed instrument

No switch or renewed acceleration at the initial site. An auxiliary planar accelerometer on **any other link** may run once after the controller decides to measure. It has known SI gain and timing, unknown fixed in-plane rotation, lever arm uniform within ±75 mm in each coordinate and unknown constant bias (per-axis SD 0.30 m/s²). Use the same ±8 g per-axis clipping and independent noise SD 0.12 m/s² regular or $0.12\sqrt{10}$ stress. Simulate the channel by second differences of independently integrated world locations rotated into the center frame, with no gravity in the plane.

If opened, it buffers 2,798 two-axis readings during a 7 s motion. The controller sends complex temporal weights and scalar thresholds derived from yaw, slides and its own dynamics estimate. The device returns **one integer** from the magnitude of a weighted sum. Count fixed-length return bits only. Also disclose the much larger outbound description, local samples, original observations and motion time. No extra information about clipping or confidence. One random legal mounting link per world, independent of the controller. This changes the available hardware relative to Wake.

## Policy and tasks

Use the same adjacent-prefix agreement as Wake. Fit the range of metric models for the public empty-to-payload mass ratio interval [1.4, 6.5]. Allocate 0.5 mm to ambiguity in the ideal displacement law. Skip the tag if the whole interval fits. Otherwise partition the possible displacement gains into equal log-width bins using the smallest sufficient fixed bit width. Generate both a slow, partially delivering internal motion and a faster perturbation. Refit and compute the temporal filter, decode once and use the midpoint gain. Update mechanics with the same code during delivery. No access to the ideal gain error or actual location.

Each group has two simultaneous matched pairs plus a separate tree. Use the same bitwise prefix checks as Wake. From the same inferred prefix execute two independent continuations for **20 mm** and **2 mm**, each with its own complete heading restoration and 0.19–0.31 rad signed turn. Both tasks inherit the same pickup. Check 20 mm tube from capture, 1 mm and 0.006 rad for each endpoint's last 100 samples, and 2 mm throughout pivot including placement. Use integrated world traces at 400 Hz. No outcomes cross between continuations.

| Noise | Quartet seeds | Separate trees |
|---|---|---|
| Regular | 2241000–2241031 | 2241500–2241531 |
| Stress | 2243000–2243019 | 2243500–2243519 |

Primary outcome is complete regular quartets at 20 mm. Give two-sided 95% Clopper–Pearson intervals by independent quartet, separate stress and paired short results, counts of openings and bits, structure and frame errors and all failures including refusals. Report errors of estimated physical parameters separately for measured and skipped tasks. Do not pool paired outcomes as independent data.

For each opened main task, test all legal sites on the actual motion and a discarded equal-duration continuation of the low-amplitude survey from the same prefix. Use the common **pre-motion** fit for both diagnostic decoders, holding calibration fixed. For each returned code compute ideal displacement error $|G|\,|f_{\rm true}/f_{\rm decoded}-1|$. Report median, 95th percentile and counts of worlds within 1 mm at every legal site. Include an invalid co-located link as a negative control. Report corridor incursions. This comparison isolates readout quality, without matching effort or claiming counterfactual closed-loop success. No fork diagnostics enter either policy.

Archive scores, input observations and commands, the auxiliary signal, filter and thresholds where used, scored trajectories and diagnostic codes. Score in double precision before compressing paths and post-decision commands to float32. Missing trace fields are expected on refusals.
