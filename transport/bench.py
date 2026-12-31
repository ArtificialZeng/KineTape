"""A single first reach, docked pickup and a shared first loaded action."""

import copy
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from glide.audit import reference
from glide.drive import DT, LIMIT
from orbit.approach import infer
from orbit.approach import trial as approach
from orbit.bench import Scene
from stranger.batch import dump

from .motion import Loaded, fit, launch


def load_mass(b, mass, c, I):
    """Merge one rigid payload with the last body, in its own local frame."""
    m, d = b.m, b.d
    i = b.bodies[-1]
    q = d.qpos.copy()
    v = d.qvel.copy()
    clock = d.time
    p = m.body_ipos[i].copy()
    old = m.body_mass[i]
    base_R = Rotation.from_quat(np.roll(m.body_iquat[i], -1)).as_matrix()
    base_I = base_R @ np.diag(m.body_inertia[i]) @ base_R.T
    center = (old * p + mass * c) / (old + mass)

    def shift(x):
        return (x @ x) * np.eye(3) - np.outer(x, x)

    A = base_I + old * shift(p - center) + I + mass * shift(c - center)
    diag, R = np.linalg.eigh(A)
    if np.linalg.det(R) < 0:
        R[:, 0] *= -1
    m.body_mass[i] = mass + old
    m.body_ipos[i] = center
    m.body_inertia[i] = diag
    m.body_iquat[i] = np.roll(Rotation.from_matrix(R).as_quat(), 1)
    # Menagerie inputs can flag an identity inertial transform.
    m.body_sameframe[i] = 0
    mj.mj_setConst(m, d)
    d.qpos[:] = q
    d.qvel[:] = v
    d.time = clock
    mj.mj_forward(m, d)


def sample_payload(b, rng):
    mass = rng.uniform(0.65, 2.1)
    offset = rng.uniform(-0.045, 0.045, 3)
    radius = rng.uniform(0.06, 0.19, 3)
    R = Rotation.random(random_state=rng).as_matrix()
    I = mass * R @ np.diag(radius @ radius - radius**2) @ R.T / 5
    return mass, b.offset[-1, b.target % 6] + offset, I


def score(b, path, u, note):
    okay = note["ik"] <= 0.0003 and note["peak"] <= LIMIT and note["coordinate"] <= 0.9
    note.update(passed=False)
    if not okay:
        note["why"] = "limit"
        return
    sim = copy.deepcopy(b)
    try:
        sim.trace = []
        arrival, hold, drift = sim.run(u, path)
        note["trace"] = [[round(t - b.d.time, 6), p] for t, p in sim.trace]
        error = float(np.max(abs(reference(sim, path) - u)))
        note.update(
            hold=hold,
            arrival=arrival,
            drift=drift,
            maximum=error,
            why="open-loop",
            passed=bool(hold <= 0.002 and error <= 0.055),
        )
    except ValueError as error:
        note["why"] = str(error)


def trial(root, i, seed):
    rng = np.random.default_rng(59 * seed)
    b = Scene(root, i, seed, 0.0)
    pickup, packet = approach(root, i, seed, scene=b)
    row = {
        "seed": seed,
        "name": pickup["name"],
        "pickup": pickup["passed"],
        "pickup_stop": pickup["stop"],
        "pickup_hold": pickup.get("hold"),
    }
    if not pickup["passed"]:
        return row, packet
    try:
        # Dock removes residual speed only. No repositioning at pickup.
        row["docked_speed"] = float(np.max(abs(b.qv()[1])))
        b.d.qvel[:] = 0.0
        q = b.qv()[0]
        detached = copy.deepcopy(b)
        dest = np.clip(q + rng.uniform(-0.17, 0.17, b.n), -0.68, 0.68)
        b.goal = detached.pose(dest, np.eye(3)[2])[0][b.target]
        mass, c, I = sample_payload(b, rng)
        twin = copy.deepcopy(b)
        load_mass(b, mass, c, I)
        hold = (b.d.qfrc_bias - b.d.qfrc_passive)[b.order] * b.gain
        packet.update(dock=q, hold=hold, destination=b.goal)
        row.update(mass=mass, remaining=b.error())
        body, _, tip, _ = infer(packet)
        theta = fit(body, packet["measurements"])
        u, free = launch(body, tip, theta, q, hold, b.goal)
        b.step(u)
        a = b.qv()[1] / DT
        packet.update(first=u, acceleration=a)
        solver = Loaded(body, tip, theta, q, hold, u, a)
        row.update(
            rank=int(solver.rank),
            strength=solver.strength,
            estimate=solver.load[0],
            fit=solver.fit,
            sv=solver.sv,
            axis=solver.axis,
        )
        # An adversarial but physically realizable alternative payload. Its
        # two half-density copies straddle the original along the measured axis.
        body_id = twin.bodies[-1]
        J = np.zeros((3, b.n))
        mj.mj_jacBody(twin.m, twin.d, None, J, body_id)
        axis = twin.d.xmat[body_id].reshape(3, 3).T @ (J[:, b.order] @ (a * b.gain))
        axis /= np.linalg.norm(axis)
        delta = mass * 0.25**2 * (np.eye(3) - np.outer(axis, axis))
        load_mass(twin, mass, c, I + delta)
        hold2 = (twin.d.qfrc_bias - twin.d.qfrc_passive)[twin.order] * twin.gain
        twin.step(u)
        row.update(
            twin_hold_gap=float(max(abs(hold - hold2))),
            twin_acc_gap=float(max(abs(a - twin.qv()[1] / DT))),
            twin_delta=float(np.linalg.norm(delta)),
        )
        for mode in ("free", "endpoint", "project"):
            path, u, note = solver.make(b.goal, free, mode)
            row[mode] = note
            note["width"] = float(np.sqrt(2) * solver.load[0] * 0.52**2 * note["gap"])
            note["allow"] = bool(
                0 < solver.load[0]
                and solver.fit <= 1e-5
                and note["width"] <= 0.055
                and note["peak"] <= LIMIT
                and note["coordinate"] <= 0.9
                and note["ik"] <= 0.0003
            )
            # For blinded evaluation, force a downstream comparison even if
            # the ambiguity screen would have declined. Motor limits still apply.
            score(b, path, u, note)
            other = {k: note[k] for k in ("ik", "peak", "coordinate")}
            score(twin, path, u, other)
            note["twin"] = other
            note["both"] = note["passed"] and other["passed"]
    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
        row["error"] = str(exc)
    return row, packet


if __name__ == "__main__":
    root, dest = map(Path, sys.argv[1:])
    (dest / "packets").mkdir(exist_ok=True, parents=True)
    with (dest / "results.jsonl").open("w") as f:
        for i in [0, 1, 2, 3, 4, 6, 7]:
            for j in range(4):
                r, p = trial(root, i, 103000 + 4 * i + j)
                np.savez_compressed(dest / "packets" / str(r["seed"]), **p)
                print(dump(r), file=f, flush=True)
                print(
                    r["seed"],
                    r.get("error"),
                    [
                        (k, r.get(k, {}).get("passed"), r.get(k, {}).get("hold"))
                        for k in ("free", "endpoint", "project")
                    ],
                    flush=True,
                )
