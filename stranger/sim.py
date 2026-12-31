"""Hidden free-space robot and port interface. Only this module imports MuJoCo."""

from dataclasses import dataclass
from time import perf_counter

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .sense import Frame, Limits

DT = 0.001
KP = 1200.0
KD = 27.0
MAX_CTRL = 85.0


def numbers(x):
    return " ".join(f"{v:.15g}" for v in x)


def unit(rng, n):
    v = rng.normal(size=(n, 3))
    return v / np.linalg.norm(v, axis=1)[:, None]


def mount(seed, n, shape):
    """Marker local frames are randomized. Link frames start world-aligned."""
    rng = np.random.default_rng(seed)
    parent = [-1]
    for i in range(1, n):
        if shape in ("chain", "flat"):
            p = i - 1
        elif shape == "fork":
            p = (i - 1) // 2
        elif shape == "forest":
            p = int(rng.integers(-1, i))
        else:
            p = int(rng.integers(max(0, i - 5), i))
        parent.append(p)
    tag = rng.permutation(n) + 1
    port = rng.permutation(n)
    rev = rng.random(n) < 0.7
    axis = unit(rng, n)
    direction = unit(rng, n)
    direction[:, 0] += 0.55
    if shape == "flat":
        rev[:] = True
        axis[:] = [0.0, 1.0, 0.0]
        axis *= rng.choice([-1, 1], (n, 1))
        direction[:, 1] = 0.0
    if shape == "slides":
        rev[:] = False
    direction /= np.linalg.norm(direction, axis=1)[:, None]
    end = direction * rng.uniform(0.108, 0.187, (n, 1))
    com = end * rng.uniform(0.43, 0.95, (n, 1))
    gains = np.where(rev, rng.uniform(0.68, 1.32, n), rng.uniform(0.08, 0.171, n))
    mass = rng.uniform(0.065, 0.235, n)
    stiff = rng.uniform(0.16, 1.22, n)
    rot = Rotation.random(n, random_state=rng).as_quat(scalar_first=True)
    pos = np.zeros((n, 3))

    def body(i):
        p = parent[i]
        d = np.zeros(3) if p < 0 else end[p]
        pos[i] = d + (0.0 if p < 0 else pos[p])
        g = gains[i]
        nested = "".join(body(k) for k in range(i + 1, n) if parent[k] == i)
        return f"""<body pos="{numbers(d)}" name="b{i}">
        <joint name="j{i}" type="{"hinge" if rev[i] else "slide"}" axis="{numbers(axis[i])}"
               armature="{0.024 / g**2}" stiffness="{stiff[i] / g**2}" damping="{KD / g**2}"/>
        <inertial pos="{numbers(com[i])}" mass="{mass[i]}" diaginertia=".0007 .0007 .0007"/>
        <geom type="capsule" fromto="0 0 0 {numbers(end[i])}" size=".009" conaffinity="0" contype="0"/>
        <site name="s{i}" pos="{numbers(com[i])}" quat="{numbers(rot[i])}"/>
        {nested}</body>"""

    bodies = "".join(body(i) for i in range(n) if parent[i] < 0)
    motors = "".join(
        f'<motor joint="j{i}" gear="{1 / gains[i]}"/>' for i in np.argsort(port)
    )
    xml = f"""<mujoco><option timestep="{DT}" integrator="implicitfast" gravity="0 0 -9.81"/>
    <worldbody>{bodies}</worldbody><actuator>{motors}</actuator></mujoco>"""
    model = mj.MjModel.from_xml_string(xml)
    idx = np.array([model.joint(f"j{i}").id for i in range(n)])
    site = np.array([model.site(f"s{i}").id for i in range(n)])
    edges = [
        (0 if p < 0 else int(tag[p]), int(tag[i]), int(port[i]), "R" if rev[i] else "P")
        for i, p in enumerate(parent)
    ]
    leaves = [i for i in range(n) if i not in parent]
    which = rng.choice(leaves, min(2, len(leaves)), replace=False)
    if len(which) == 1 and n >= 6:
        which = np.r_[which, n // 2 - 1] if n // 2 - 1 not in which else which
    which = tag[which]
    truth = {
        "edges": edges,
        "gains": gains[np.argsort(port)],
        "mass": mass[np.argsort(tag)],
        "stiff": stiff[np.argsort(port)],
        "pivot": pos[np.argsort(tag)],
    }
    target = rng.uniform(-0.47, 0.47, n)
    return (
        model,
        idx[np.argsort(port)],
        gains[np.argsort(port)],
        site[np.argsort(tag)],
        which,
        target,
        truth,
    )


@dataclass
class Goal:
    tips: np.ndarray
    points: np.ndarray


class Bench:
    factory = staticmethod(mount)

    def __init__(self, seed, n, shape, limits=None):
        self.limits = limits or Limits()
        self.seed = seed
        self.shape = shape
        self.n = n
        self.rng = np.random.default_rng(seed + 102044)
        self.m, self.i, self.g, self.s, tips, target, self.truth = self.factory(
            seed, n, shape
        )
        # A separate configuration defines a reachable goal. No controls or data
        # from the goal generator reach the policy.
        self.audit = mj.MjData(self.m)
        self.audit.qpos[self.i] = target * self.g
        mj.mj_forward(self.m, self.audit)
        self.goal = Goal(tips, self.positions(self.audit)[tips])
        self.d = mj.MjData(self.m)
        mj.mj_forward(self.m, self.d)
        self.work = self.peak = self.travel = self.maxq = self.worst_static = 0.0
        self.frames = []
        self.movement = []
        self.wall = perf_counter()

    def positions(self, d):
        return np.vstack([np.zeros(3), d.site_xpos[self.s]])

    def q(self):
        return self.d.qpos[self.i] / self.g

    def pose(self):
        r = np.concatenate(
            [np.eye(3)[None], self.d.site_xmat[self.s].reshape(-1, 3, 3)]
        )
        return r, self.positions(self.d)

    def exact(self, q):
        # Scoring only, always on a detached state.
        d = self.audit
        d.qpos[self.i] = q * self.g
        mj.mj_forward(self.m, d)
        return self.positions(d), (d.qfrc_bias - d.qfrc_passive)[self.i] * self.g

    def sample(self, effort=None):
        r, p = self.pose()
        rng = self.rng
        lim = self.limits
        p[1:] += unit(rng, self.n) * rng.uniform(0, lim.rho, (self.n, 1))
        z = unit(rng, self.n) * rng.uniform(0, lim.alpha, (self.n, 1))
        r[1:] = Rotation.from_rotvec(z).as_matrix() @ r[1:]
        if effort is not None:
            effort = effort + rng.uniform(-lim.meter, lim.meter, self.n)
            error = np.abs(effort - self.exact(self.q())[1]).max()
            self.worst_static = max(self.worst_static, float(error))
        return Frame(self.q(), r, p, effort)

    def metric(self, p):
        return float(np.linalg.norm(p[self.goal.tips] - self.goal.points, axis=1).max())

    def record(self):
        self.frames.append(
            [round(self.d.time, 4), np.round(self.positions(self.d)[1:], 6).tolist()]
        )

    def move(self, goal, feed=None):
        d, m = self.d, self.m
        if feed is None:
            feed = np.zeros(self.n)
        if np.max(abs(goal)) > 0.901:
            raise ValueError("command limit")
        start = self.q()
        dist = float(np.max(abs(goal - start)))
        steps = max(140, int(np.ceil(1280 * dist)))
        ticks = 0
        quiet = 0
        before = self.metric(self.positions(d))
        for t in range(1, steps + 4201):
            s = min(1.0, t / steps)
            z = s * s * s * (10 + s * (-15 + 6 * s))
            ref = start + z * (goal - start)
            q = self.q()
            u = np.clip(KP * (ref - q) + z * feed, -MAX_CTRL, MAX_CTRL)
            d.ctrl[:] = u
            mj.mj_step(m, d)
            now = self.q()
            dq = now - q
            self.travel += float(abs(dq).sum())
            self.work += float(np.maximum(0.0, u * dq).sum())
            self.peak = max(self.peak, float(abs(u).max()))
            self.maxq = max(self.maxq, float(abs(now).max()))
            if t % 35 == 0:
                self.record()
            if d.warning.number.any() or not np.isfinite(now).all() or self.maxq > 1.05:
                raise RuntimeError("dynamic-limit")
            ticks = t
            if s == 1 and np.max(abs(dq)) < DT * 2e-7:
                quiet += 1
                if quiet >= 45:
                    break
            else:
                quiet = 0
        mj.mj_forward(m, d)
        self.record()
        self.movement.append(
            {
                "start_error": before,
                "end_error": self.metric(self.positions(d)),
                "elapsed": ticks * DT,
                "quiet": quiet,
                "command": goal.tolist(),
            }
        )
        if quiet < 45:
            raise RuntimeError("settling-timeout")
        return self.sample(KP * (goal - self.q()) + feed)

    def coast(self, u, record=False):
        """Remove all active feedback. Passive joint damping stays in place."""
        d = self.d if record else mj.MjData(self.m)
        if not record:
            d.qpos[:] = self.d.qpos
            d.qvel[:] = self.d.qvel
            d.time = self.d.time
            mj.mj_forward(self.m, d)
        d.ctrl[:] = u
        start = self.positions(d)
        worst = drift = 0.0
        for k in range(400):
            q = d.qpos[self.i] / self.g
            mj.mj_step(self.m, d)
            if record:
                now = self.q()
                self.travel += float(abs(now - q).sum())
                self.work += float(np.maximum(0.0, u * (now - q)).sum())
                self.peak = max(self.peak, float(abs(u).max()))
                self.maxq = max(self.maxq, float(abs(now).max()))
            if d.warning.number.any() or not np.isfinite(d.qpos).all():
                raise RuntimeError("hold dynamics")
            mj.mj_forward(self.m, d)
            p = self.positions(d)
            worst = max(worst, self.metric(p))
            drift = max(drift, float(np.max(np.linalg.norm(p - start, axis=1))))
            if record and k % 35 == 0:
                self.record()
        if record:
            self.record()
        return {"worst_goal": worst, "drift": drift}
