"""Evaluator only. Free planar translation and spin, hidden slide servos and an inelastic capture."""

from copy import copy, deepcopy
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from catfall.motion import HZ
from screw.plant import vec
from spindle.policy import ancestry


def shape(rng, n, branch, theta):
    order = rng.permutation(n)
    parent = np.full(n, -1)
    for k, j in enumerate(order[1:], 1):
        if not branch:
            parent[j] = order[k - 1]
        elif k > 1:
            parent[j] = rng.choice(np.r_[-1, order[:k]])
    paths = ancestry(parent).astype(float)
    w = rng.uniform(0.65, 1.35, n + 1)
    w /= w.sum()
    free = paths.T @ w[:-1]
    phi = rng.uniform(-np.pi, np.pi, n)
    phi[order[1]] = phi[order[0]] + rng.uniform(0.9, 2.2) * rng.choice([-1.0, 1.0])
    v = rng.uniform(0.115, 0.195, n) * np.exp(1j * phi)
    p = rng.uniform(0.17, 0.24) * np.exp(1j * rng.uniform(-np.pi, np.pi))
    mass = rng.uniform(2.9, 4.0)
    home = rng.uniform(-0.034, 0.034, n + 1) + 1j * rng.uniform(-0.034, 0.034, n + 1)
    home -= w @ home
    inertia = rng.uniform(0.063, 0.096)
    # Build two distinct mechanisms with the same reduced kinetic energy.
    # The branched controls use ordinary arbitrary links, without this rescaling.
    reference = theta if branch else 0.24
    mu = mass * reference
    if theta != reference:
        score = reference * free / (1 - free)
        f = score / (theta + score)
        v *= free / f
        moment = paths.T @ (mass * w[:-1] * home[:-1])
        local = np.linalg.solve(paths.T, moment * f / free)
        weights = np.linalg.solve(paths.T, f)
        w = np.r_[weights, 1.0 - weights.sum()]
        mass = mu / theta
        home = np.r_[local, -local.sum()] / (mass * w)
    masses = w * mass
    central = inertia - masses @ abs(home) ** 2
    assert min(masses) > 0 and central > 0
    return (
        parent,
        v,
        p,
        masses,
        home,
        central * w,
        mu / (1 - theta),
        rng.uniform(0.002, 0.005),
    )


def inertial(node, x, mass, moment):
    ET.SubElement(
        node,
        "inertial",
        mass=str(mass),
        pos=vec([x.real, x.imag, 0.0]),
        diaginertia=vec(moment * np.array([0.7, 0.75, 1.0])),
    )


class Drifter:
    def __init__(
        self, seed, kind, sigma=1.0e-5, steps=4, *, geometry=None, fraction=None
    ):
        self.seed, self.kind, self.sigma = seed, kind, sigma
        rng = np.random.default_rng(seed)
        n = self.n = int(rng.integers(6, 10))
        rand_fraction = rng.uniform(0.14, 0.37)
        self.theta = {"light": 0.14, "heavy": 0.45, "tree": rand_fraction}[kind]
        if fraction is not None:
            self.theta = fraction
        factory = geometry or shape
        parent, v, p, mass, home, mom, load, ic = factory(
            rng, n, kind == "tree", self.theta
        )
        self.parent, self.v, self.p, self.mass, self.load = parent, v, p, mass, load
        self.b = -(ancestry(parent).T @ mass[:-1] / mass.sum()) * v / p
        self.goal = rng.uniform(0.09, 0.15) * np.exp(1j * rng.uniform(-np.pi, np.pi))
        self.turn = rng.uniform(0.19, 0.31) * rng.choice([-1.0, 1.0])
        self.tick = 0
        self.at = int(rng.integers(int(4.6 * HZ), int(6.6 * HZ)))
        self.loaded = False
        self.noise = np.random.default_rng(seed + 987101)
        self.delay = rng.integers(0, 8, n)
        self.steps = steps
        self.buffer = np.zeros((8, n))
        self.port = np.arange(n)
        self.record = []
        root = ET.Element("mujoco")
        base = ET.SubElement(ET.SubElement(root, "worldbody"), "body", name="catch")
        for tag, axis in [("slide", "1 0 0"), ("slide", "0 1 0"), ("hinge", "0 0 1")]:
            ET.SubElement(base, "joint", type=tag, axis=axis)
        nodes = {-1: base}
        inertial(base, home[-1], mass[-1], mom[-1])
        for j in ancestry(parent).sum(axis=1).argsort():
            nodes[j] = ET.SubElement(nodes[parent[j]], "body")
            ET.SubElement(
                nodes[j],
                "joint",
                name=f"j{j}",
                type="slide",
                axis=vec([v[j].real, v[j].imag, 0.0]),
            )
            inertial(nodes[j], home[j], mass[j], mom[j])
        a = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        cargo = ET.SubElement(base, "body", name="load", pos=vec([p.real, p.imag, 0.0]))
        inertial(cargo, 0j, load, ic)
        self.loaded_xml = ET.tostring(root, encoding="unicode")
        b = mj.MjModel.from_xml_string(self.loaded_xml)
        self.devices = [(a, mj.MjData(a)), (b, mj.MjData(b))]
        self.drive = np.zeros((n + 3, n))
        self.address = np.array([a.joint(f"j{i}").dofadr[0] for i in self.port])
        self.drive[self.address, self.port] = abs(v)
        spring = rng.uniform(54.0, 92.0, n)
        damping = rng.uniform(1.1, 2.7, n)
        rotor = rng.uniform(0.006, 0.013, n)
        for m, _ in self.devices:
            m.opt.integrator = mj.mjtIntegrator.mjINT_RK4
            m.opt.timestep = 1 / (steps * HZ)
            m.jnt_stiffness[self.address] = spring / abs(v) ** 2
            m.dof_damping[self.address] = damping / abs(v) ** 2
            m.dof_armature[self.address] = rotor / abs(v) ** 2
        self.force = spring / abs(v)

    def latch(self):
        a, old = self.devices[0]
        b, new = self.devices[1]
        new.qpos[:] = old.qpos
        before = np.empty((a.nv, a.nv))
        after = np.empty_like(before)
        for m, d, mat in [(a, old, before), (b, new, after)]:
            mj.mj_forward(m, d)
            mj.mj_fullM(m, d, mat)
        new.qvel[:] = np.linalg.solve(after, before @ old.qvel)
        self.loaded = True
        self.dock = new.qpos.copy()
        self.origin = complex(*new.subtree_com[0, :2])
        self.start = complex(*new.body("load").xpos[:2])

    def fork(self):
        other = copy(self)
        other.devices = [(m, copy(d)) for m, d in self.devices]
        other.buffer = self.buffer.copy()
        other.noise = deepcopy(self.noise)
        other.record = []
        return other

    def move(self, commands, feedback=None):
        if (
            commands.shape[1] != self.n
            or (feedback is None and abs(commands).max() > 1)
            or not np.isfinite(commands).all()
        ):
            raise ValueError("reference outside range")
        states = np.empty((len(commands), self.n + 3))
        noise = self.noise.normal(0, self.sigma, (len(commands), self.n + 1))
        commands = commands.copy()
        for j, u in enumerate(commands):
            if feedback is not None:
                angle = None if j == 0 else states[j - 1, 2] + noise[j - 1, 0]
                u[:] = feedback(u, angle)
                if max(abs(u)) > 1.0 or not np.isfinite(u).all():
                    raise ValueError("invalid feedback")
            if self.tick == self.at:
                self.latch()
            m, d = self.devices[self.loaded]
            self.buffer[self.tick % 8] = u
            d.qfrc_applied[self.address] = (
                self.force * self.buffer[(self.tick - self.delay) % 8, self.port]
            )
            mj.mj_step(m, d, nstep=self.steps)
            states[j] = d.qpos
            self.tick += 1
        q = states[:, self.address] / abs(self.v)
        true = np.column_stack((states[:, 2], q))
        obs = true + noise
        # Cargo in world metres from integrated base coordinates. No estimated COM law.
        cargo = states[:, 0] + 1j * states[:, 1] + self.p * np.exp(1j * states[:, 2])
        self.record.append((commands.copy(), obs.copy(), true, cargo))
        return obs

    def follow(self, cmd, feedback=None):
        return float(self.move(cmd, feedback)[-1, 0])
