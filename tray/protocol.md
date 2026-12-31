# Measuring a free load while carrying it

## Primary study

Freeze before seeds 108000 + 4i + j, i = 0,1,2,3,4,6,7 in [source order](../nameless/sources.json), j = 0..3. Four new scenes per modified serial arm. Every scene has a shared empty approach and deposit followed by two matched continuations, quiet and a hidden lateral force. Count every failed identification, unreachable pose, lost load, refusal, uncertainty timeout and bad launch. Count a pair only if both continuations pass. Report the individual counts and all decisions, including early and late comparison failures.

Development used 6200+i for a stationary correction prototype, 6300+i for the moving test and 6401 for a full harness check. These are excluded. After the first pilot we slowed empty exploration, shortened the random transport distance and moved the decision into the carry. There is no tuning on primary outcomes.

## Plant and information

Keep the modified empty actuators, gains, drive perturbations and marker interface of the [noisy geometry study](../orbit/protocol.md). For each scene choose the home posture maximizing the smallest singular value of the five-row Jacobian of translation and horizontal angular velocity over 24 random candidates with joint margin. Only the evaluator picks this mounting pose. A fixed, level 360 mm square tray weighing 260 g is attached at the marked point. Goal data give this home point index, the loading site 30 mm above it and a requested horizontal object center 60–100 mm away with the tray top at loading height. No feasibility pretest for the target.

Six fresh shuffled 3D clouds with one persistent point per moving link, fresh clutter and up to 5 µm point error. Scaled port position errors up to 0.000001. The controller also has the applied effort readback with uniform error ±0.00020 during the empty exploration and ±0.002 during approach and transport. Zero initial port coordinates. Both feedback and inference have positions at 2 kHz, no velocity channel. Empty excitation for 1.6 s, a fitted arm model and a generated 750 ms leveling reach followed by a 320 ms settling period. The controller knows the arm class and that the tray is level at home. The arm is never reset.

Release a free rigid box 1 mm above the loading site. It has all six degrees of freedom, with mass 0.33–1.35 kg, random yaw, horizontal offsets up to 34 mm per axis, random dimensions and MuJoCo elliptic sliding friction 0.16–0.46. Use a 0.5 ms Euler step. Only tray and box contact is modeled. After 320 ms of support the controller estimates mass and horizontal offset using the last 240 ms. No camera, external force, tactile, direct load or contact channel enters the policy during or after loading. Force in the perturbed continuation is applied through the center of mass for 20 ms starting at a random 100–460 ms of the carry. Its impulse per unit mass is 0.27–0.50 m/s in a random horizontal direction. This is a single early disturbance test. No conclusion about disturbances after a decision follows.

## Decisions and controls

Start a 1.84 s level carry. At 520, 610, 700, 790, 880, 970 or 1060 ms use the previous 160 ms of moving measurements to test a load stationary relative to the tray. Apply five normalized sine-fourth windows to the complete regressor and measured efforts. Use residual allowance 0.0025 in port units per averaged row. Use the same box prior for all arms, inverse mass 0.5–5, horizontal center ±0.18 m, height 0–0.05 m and normalized inertia entries ±0.08 m². The inertia box is a relaxation. Four linear optimizations enclose the horizontal center. Keep the original path if offset change plus enclosing radius is ≤5 mm. Otherwise correct at a radius ≤4 mm. Wait for a later window on infeasibility or unresolved width. After the last window count an unresolved case as failed even if nominal delivery happens to pass.

One intervention at most. Smoothly change which point on the tray goes to the destination, with no pause or clock extension. All paths use the learned model and the same noisy 2 kHz position feedback. While the policy has no feedback about the object after the decision, the low-level servo stays on. Simulated time excludes computation. A counterfactual continuation from the same state and sensor RNG gives each comparator's actual forward result. Reuse equal continuations. Each controller has the same deadline.

1. Keep initial load and path, with no later load inference.
2. At 520 ms take the bounded least-squares point estimate using the same normalized equations, change the path iff the inferred change exceeds 5 mm.
3. Repeat the point rule at 1060 ms instead.
4. Use the adaptive interval decision above.

Check correct body graph, point identities and ≤2 mm loading error. From the instant of arrival through 200 ms of hold score every tick. Require the Euclidean norm of the two horizontal errors of the **object center** and the tray top height error to be ≤5 mm throughout. Check emergency loss, warnings, nominal effort and coordinate limits in code. Only the evaluator sees object trajectory, disturbance and physical parameters. Log the location error and whether the actual center lies inside the proposed bounds. These are conditional estimates, never unconditional guarantees. No force or computation advantage is assumed.

## Reopen a decision after a later change

The primary study had two timeouts and a fixed late point estimate passed two more pairs. Its disturbances always ended before the first check. For a new matched timing challenge retain that same inverse-mass bounded least-squares point estimator on every strategy using a new measurement. The 6503 development case revealed a 3.09 mm apparent shift on quiet transport. Use a common 5 mm displacement trigger for all strategies.

Freeze before 109000 + 3i + j for the same seven source indices and j = 0..2. Each shared prefix has three alternatives. No disturbance, the earlier distribution, and the same force at a later time uniformly distributed on 0.93–1.23 s by rescaling the original draw. Force control, startup and deadline are unchanged. All methods get at most one trajectory amendment. The simulator always applies the disturbance at its original absolute time, even when a method acts prematurely. The arms do not get its clock, force, timing class, occurrence or the outcome. Report each denominator including every failure, plus triples that passed all three. Retain all windows along nominal motion for audit. A method that acts may never access subsequent nominal windows.

- No update. Use initial load location.
- Fixed at 1060 ms. Correct if the point fit differs from the initial estimate by more than 5 mm.
- Fixed at 1420 ms. Same rule, less time to move.
- Reactive. Use the same fit every 90 ms from 340 to 1510 ms inclusive, intervening on the first shift above 5 mm.
- Monitor. Same clock and shift. Require the maximum unnormalized residual of the fitted load equations over the five weighted windows to be at most 0.009 port units. Re-evaluate earlier keep decisions until intervention or the last clock. If still waiting at the last check continue the initial trajectory. Count the actual delivery, and report cases where the last check is unresolved separately. This is a change to the primary refusal rule.

The residual check is empirical and can miss slow, compensating or later changes. A small error is not proof of sticking. The comparison isolates whether it helps to wait for agreement with rigid motion before spending one correction. The high-level monitor can use more computation and windows than either fixed rule. We make no optimality claim over fixed intervention times.

## Retrospective strongest remaining clock

After the timing results, also evaluate a single bounded point fit at the very last observation time 1510 ms. This was not a primary comparator. Reuse identical nominal or monitor actions and outcomes. Where no such result exists, reconstruct the observed prefix once per necessary continuation and require agreement of every position and effort sample with the archive before forking. Only the counterfactual ending is new. No change to the prior policies, threshold or score.
