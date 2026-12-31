# Three partial views of an unfamiliar robot

[Explore every noisy case](https://artificialzeng.github.io/KineTape/results/nameless.html?lang=en) · [中文](../docs/nameless.zh-CN.md) · [Proof and limitations](THEORY.md) · [Frozen protocol](protocol.md)

[![Three partial observations on a fixed-trunk Go2](../docs/nameless.png)](https://artificialzeng.github.io/KineTape/results/nameless.html?lang=en)

The learner gets no CAD, body names, link labels, marker orientations, point tracks or motor assignments. In the main experiment even the home cloud is incomplete. On each rigid link, six random material points occur in pairs AB, AC and BC across three views. Every pair of views shares only two points per link. A rotation around the shared segment would be invisible to a two-view rigid fit. Combining three views supplies all 15 distances for each candidate shape. We derive a [generic uniqueness result](THEORY.md) for simultaneously separating and registering multiple bodies. The proof uses a four-vector Gram determinant to rule out incorrect joins and endpoint flips.

A fixed sensor frame, n independently actuated one-axis joints, a known visibility pattern, accurate encoders, synthetic XYZ samples, measured holding efforts and known gravity directions are substantial assumptions. The goal is an index in the first cloud and a desired XYZ location. The policy infers a joint tree and a motor assignment, estimates physical combinations needed for gravity compensation, solves inverse kinematics and predicts the entire gravity response at its chosen posture. No training. The three poses are supplied statically under three orthogonal gravity directions. A separate scorer sets the final posture at rest and then runs at least 100 ms of constant-effort free motion in MuJoCo in the direction of maximum predicted-vs-true motor error. This experiment does **not** simulate the approach or certify the noisy holding law. See [Stranger](../stranger) for a dynamic approach with richer sensing.

## Results

Each row uses 32 scenarios, four per model. Exact and noisy readings are paired within each input design. The two designs use different seeds and motions. Coordinates are exact. Noisy readings add at most 5 µm Euclidean point error and 0.00020 effort error per port. Each complete pass requires all correspondences, the full directed motor tree, peak holding error ≤2 mm and worst absolute normalized motor error ≤0.05 over the sphere.

| Inputs | Released | All points and tree right | Held | Complete |
|---|---:|---:|---:|---:|
| Full home + three partial, exact | 32 | 32 | 32 | 32 |
| Full home + three partial, noisy | 29 | 29 | 29 | 27 |
| Three partial, exact | 32 | 32 | 32 | 32 |
| Three partial, noisy | 20 | 20 | 20 | 17 |

Three partial views gave four ambiguous segment partitions and eight ambiguous shape assemblies under noise. Among 20 releases, jointly fitting all screws to the same point pairs reduced worst-direction effort error for 18. Median error went from 0.041586 to 0.006501. Each fit used its own IK pose. The count meeting the effort limit went from 13 to 17. Failures after fitting were 90010, 90011 and 90018. In 90018 the error was 1.358 despite correct identities and a successful short hold. The local gravity system was close to singular. The tree fit uses an empirical tolerance sweep. It is possible for the law to be wrong even if the robot appears steady.

In the full-home cohort three cases were refused and two exceeded the effort threshold. Minimum-total-distance assignment to the home points recovered 1,678 of 2,784 observations with either measurement setting. This is a simple correspondence baseline with access to all home points. It does not perform the full task.

## Reproduction

Use Python 3.12 and the [tested dependencies](../requirements-tested.txt) from the repository root. Inspect the noisy learner packet or the viewer without downloading any model.

```sh
python -m pytest -q tests/test_nameless.py
python -m nameless.page
python - <<'PY'
import json
from nameless.partial import solve
rows = map(json.loads, open("nameless/data/partial.jsonl"))
packet = next(r["micro"]["packet"] for r in rows if r["seed"] == 90020)
print(solve(**packet)["edges"])
PY
```

To regenerate both cohorts fetch the eight pinned XML files to a separate directory. The loader checks the digest of each file after removing trailing whitespace.

```sh
python -m nameless.models scratch/external
python -m nameless.bench scratch/external scratch/audit
python -m nameless.partial scratch/external scratch/audit
```

[Three-view records](data/partial.jsonl) · [Summary](data/partial.json) · [Full-home records](data/trials.jsonl) · [Summary](data/summary.json) · [Source hashes](sources.json)

Model inputs come from [Google DeepMind MuJoCo Menagerie at 75baad4](https://github.com/google-deepmind/mujoco_menagerie/tree/75baad4273c9baa79bbafd158a96098831a96b3a). Consult each upstream directory for its license and authors. We use the rigid bodies, inertias and joint geometry of Panda, Gen3, iiwa14, Sawyer, Lite6, Go2, UR10e and UR5e. We remove assets, contacts, native servos, constraints and dry friction. Go2 has a fixed trunk and Panda fingers are fixed. The port signs, gains and observations are synthetic. No upstream XML, meshes or robot programs are bundled. Results are internal simulations on modified models, with no hardware or independent replication.
