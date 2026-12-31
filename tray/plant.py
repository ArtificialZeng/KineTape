"""Evaluator only. Add a real contact pair to a modified Menagerie mechanism."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from glide.drive import DT, LIMIT
from nameless.models import SOURCES, inertial_tree
from orbit.bench import Scene

XYZ = 5e-6
ENCODER = 1e-6
TORQUE = 0.002
PAD = 0.18
G = 9.81


def vec(x):
    return " ".join(map(str, x))


class Table(Scene):
    def __init__(self, root, i, seed):
        super().__init__(root, i, seed, ENCODER)
        m, d = self.m, self.d
        rng = np.random.default_rng(seed * 5189)
        # The mounting jig levels the plate at a nonsingular starting pose.
        # Pick on conditioning alone, without evaluating any controller.
        mid = self.home.copy()
        rad = np.where(m.jnt_limited, np.diff(m.jnt_range).ravel() / 2, 2.5)
        room = np.minimum(1.35, rad - 1.05)
        A = np.empty((6, self.n))
        best = 0.0
        for _ in range(24):
            d.qpos[:] = mid + rng.uniform(-room, room)
            mj.mj_forward(m, d)
            mj.mj_jac(m, d, A[:3], A[3:], self.raw()[self.target], int(self.bodies[-1]))
            sv = np.linalg.svd(A[[0, 1, 2, 3, 4]], compute_uv=False)[-1]
            if sv > best:
                best = sv
                self.home = d.qpos.copy()
        self.condition = best
        d.qpos[:] = self.home
        mj.mj_forward(m, d)
        self.homepoint = self.raw()[self.target]
        self.goal = self.homepoint + [0.0, 0.0, 0.03]
        tip = int(self.bodies[-1])
        R = d.xmat[tip].reshape(3, 3)
        quat = Rotation.from_matrix(R.T).as_quat(scalar_first=True)
        offset = self.offset.reshape(-1, 3)[self.target]
        self.material = offset
        tree = inertial_tree(root, list(SOURCES)[i])
        world = tree.find("worldbody")
        last = world.find(f".//body[@name='{m.body(tip).name}']")
        tray = ET.SubElement(last, "body", name="tray", pos=vec(offset), quat=vec(quat))
        ET.SubElement(
            tray,
            "geom",
            name="plate",
            type="box",
            size=vec([PAD, PAD, 0.005]),
            mass="0.26",
            pos="0 0 -0.005",
            friction="0.02 0.001 0.0001",
            condim="3",
            contype="1",
            conaffinity="1",
        )
        self.mass = rng.uniform(0.33, 1.35)
        self.mu = rng.uniform(0.16, 0.46)
        self.size = rng.uniform([0.027, 0.023, 0.009], [0.041, 0.035, 0.019])
        self.offset_xy = rng.uniform(-0.034, 0.034, 2)
        self.spin = rng.uniform(-np.pi, np.pi)
        self.destination = self.goal.copy()
        phi = rng.uniform(-np.pi, np.pi)
        self.destination[:2] += rng.uniform(0.060, 0.100) * np.array(
            [np.cos(phi), np.sin(phi)]
        )
        self.impact = rng.uniform(0.10, 0.46)
        phi = rng.uniform(-np.pi, np.pi)
        self.hit = rng.uniform(0.27, 0.50) * np.r_[np.cos(phi), np.sin(phi), 0]
        extra = self.add_limbs(world, m, seed)
        box = ET.SubElement(world, "body", name="cargo", pos="0 0 -10")
        ET.SubElement(box, "freejoint")
        ET.SubElement(
            box,
            "geom",
            name="block",
            type="box",
            size=vec(self.size),
            mass=str(self.mass),
            friction=vec([self.mu, 0.001, 0.0001]),
            solref="0.004 1",
            solimp="0.96 0.99 0.001",
            priority="2",
            condim="3",
            contype="1",
            conaffinity="1",
        )
        self.m = M = mj.MjModel.from_xml_string(ET.tostring(tree, encoding="unicode"))
        assert M.nv == m.nv + extra + 6 and M.nq == m.nq + extra + 7
        M.opt.integrator = m.opt.integrator
        M.opt.disableflags = m.opt.disableflags
        M.opt.timestep = DT
        M.opt.cone = mj.mjtCone.mjCONE_ELLIPTIC
        M.opt.gravity[:] = m.opt.gravity
        M.dof_frictionloss[:] = 0
        M.dof_armature[: self.n] = m.dof_armature
        M.dof_damping[: self.n] = m.dof_damping
        M.jnt_stiffness[: self.n] = m.jnt_stiffness
        M.qpos_spring[: self.n] = self.home
        if extra:
            self.remap(m, M, seed)
        self.d = D = mj.MjData(M)
        mj.mj_setConst(M, D)
        D.qpos[: self.n] = self.home
        mj.mj_forward(M, D)
        self.plate = M.body("tray").id
        self.block = M.body("cargo").id
        np.testing.assert_allclose(D.xpos[self.plate], self.homepoint, atol=1e-9)
        np.testing.assert_allclose(
            D.xmat[self.plate].reshape(3, 3), np.eye(3), atol=1e-9
        )
        self.trace = []
        self.loaded = False
        self.start = self.error()
        self.sensor = np.random.default_rng(seed * 1201)

    def add_limbs(self, world, model, seed):
        return 0

    def deposit(self):
        d = self.d
        # Release a free box 1 mm above the loading site. Arm state is continuous.
        d.qpos[self.n : self.n + 3] = (
            self.goal + np.r_[self.offset_xy, self.size[2] + 0.001]
        )
        d.qpos[-4:] = Rotation.from_rotvec([0, 0, self.spin]).as_quat(scalar_first=True)
        d.qvel[self.n :] = 0
        mj.mj_forward(self.m, d)
        self.loaded = True

    def step(self, u):
        if np.max(np.abs(u)) > LIMIT + 1e-9:
            raise ValueError("effort")
        d = self.d
        d.qfrc_applied[self.order] = u / self.gain
        mj.mj_step(self.m, d)
        self.ticks += 1
        if d.warning.number.any() or not np.isfinite(d.qpos).all():
            raise ValueError("simulation warning")
        if self.ticks % 10 == 0:
            if np.any(d.efc_type[: d.nefc] == mj.mjtConstraint.mjCNSTR_LIMIT_JOINT):
                raise ValueError("joint limit")
            if self.loaded:
                mj.mj_kinematics(self.m, d)
                self.trace.append(
                    np.r_[
                        self.ticks * DT, d.xpos[self.plate], d.xpos[self.block], d.ncon
                    ]
                )
                if d.xpos[self.block, 2] < self.goal[2] - 0.12:
                    raise ValueError("lost load")

    def sense(self, effort):
        q = self.qv()[0] + self.sensor.uniform(-ENCODER, ENCODER, self.n)
        u = effort + self.sensor.uniform(-TORQUE, TORQUE, self.n)
        return q, u
