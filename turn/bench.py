"""Free payload with body-frame force and moment applied at an offset marker."""

import copy
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from stranger.batch import dump

from .control import DT, HOLD, UP, log, measure, plan, rot, unit


def numbers(vals):
    return " ".join(str(float(z)) for z in vals)


class Plant:
    def __init__(self, m, c, J):
        I, V = np.linalg.eigh(J)
        if np.linalg.det(V) < 0:
            V[:, 0] *= -1
        quat = np.roll(Rotation.from_matrix(V).as_quat(), 1)
        xml = f'<mujoco><option timestep="{DT}" integrator="Euler"/><worldbody><body><freejoint/><inertial mass="{m}" pos="0 0 0" quat="{numbers(quat)}" diaginertia="{numbers(I)}"/></body></worldbody></mujoco>'
        self.m = mj.MjModel.from_xml_string(xml)
        self.d = mj.MjData(self.m)
        self.d.qpos[:3] = c
        self.c = c
        self.hold = np.r_[m * UP, np.cross(c, m * UP)]
        self.history = []
        self.samples = []

    def R(self):
        return Rotation.from_quat(np.roll(self.d.qpos[3:], -1)).as_matrix()

    def step(self, u, read=None):
        d = self.d
        R = self.R()
        d.qfrc_applied[:3] = R @ u[:3]
        d.qfrc_applied[3:] = u[3:] - np.cross(self.c, u[:3])
        if read is not None:
            self.history.append([u.copy(), read])
        mj.mj_step(self.m, d)
        if read:
            # At rest the marker acceleration equals COM acceleration
            # minus angular acceleration cross the COM offset.
            alpha = d.qacc[3:].copy()
            a = R.T @ d.qacc[:3] - np.cross(alpha, self.c)
            self.samples.append(np.r_[alpha, a])
            return alpha, a

    def evaluate(self, commands, goal, target):
        b = copy.deepcopy(self)
        worst = np.zeros(2)
        track = []
        for j, u in enumerate(commands, 1):
            b.step(u)
            if j % 25 == 0 or j >= len(commands) - HOLD:
                R = b.R()
                p = b.d.qpos[:3] - R @ b.c
                z = np.array(
                    [np.linalg.norm(p - goal), np.linalg.norm(log(R.T @ target))]
                )
                if j >= len(commands) - HOLD:
                    worst = np.maximum(worst, z)
                if j % 25 == 0:
                    track.append([j * DT, *p, *R[:, 0], *R[:, 1]])
        return {
            "point": worst[0],
            "angle": worst[1],
            "passed": bool(worst[0] <= 0.002 and worst[1] <= np.deg2rad(0.2)),
            "trace": np.round(track, 9),
        }


def trial(seed, task):
    rng = np.random.default_rng(seed)
    mass = rng.uniform(0.5, 2.8)
    c = rng.uniform(-0.09, 0.09, 3)
    axes = rng.uniform(0.065, 0.21, 3)
    R = Rotation.random(random_state=rng).as_matrix()
    J = mass * R @ np.diag(axes @ axes - axes**2) @ R.T / 5
    b = Plant(mass, c, J)
    goal = rng.uniform(-0.22, 0.22, 3)
    target = np.eye(3)
    if task == "lift":
        goal[:2] = 0.0
    if task == "random":
        target = Rotation.random(random_state=rng).as_matrix()
    if task == "half":
        target = rot(np.pi * unit(rng.normal(size=3)))
    out = {"seed": seed, "task": task, "goal": goal, "target": target, "passed": False}
    try:
        info = measure(b.hold, goal, target, b.step)
        _m, _center, _T, _est, Q, interval, count = info
        out.update(
            count=count,
            interval=interval,
            axes=Q,
            mass=mass,
            hold=b.hold,
            first=b.history,
            observed=b.samples,
        )
        if count == 2:
            n = Q[:, 2]
            x = n @ J @ n
            extreme = max(interval, key=lambda a: abs(a - x))
            change = 0.85 * (extreme - x)
            J2 = J + change * np.outer(n, n)
            out.update(hidden=x, alternative=x + change)
        elif count == 1:
            n = Q[:, 0]
            J2 = J + mass * 0.12**2 * (np.eye(3) - np.outer(n, n))
        else:
            J2 = J * 1.35
        alt = Plant(mass, c, J2)
        for u, read in b.history:
            alt.step(u, read)
        out.update(
            observation_gap=float(
                np.max(abs(np.array(alt.samples) - np.array(b.samples)), initial=0.0)
            )
        )
        for mode in ["direct", "composed"] if count == 2 else ["composed"]:
            u, g = plan(info, goal, target, adaptive=mode == "composed")
            a = b.evaluate(u, goal, target)
            t = alt.evaluate(u, goal, target)
            out[mode] = {
                **g,
                "base": a,
                "alternative": t,
                "both": a["passed"] and t["passed"],
            }
        out["passed"] = out["composed"]["both"]
    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
        out["error"] = str(exc)
    return out


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    dest.mkdir(parents=True, exist_ok=True)
    with (dest / "results.jsonl").open("w") as f:
        for j, task in enumerate(
            ["lift"] * 6 + ["translate"] * 6 + ["random"] * 24 + ["half"] * 12
        ):
            r = trial(104000 + j, task)
            print(dump(r), file=f, flush=True)
            print(
                r["seed"], task, r.get("count"), r["passed"], r.get("error"), flush=True
            )
