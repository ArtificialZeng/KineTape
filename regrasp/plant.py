"""A second, unlabelled gripper on the same moving robot. No helper bodies."""

from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from screw.plant import vec
from spindle.policy import Wait, ancestry
from wake.plant import Quartet


def mechanics(m, d):
    mj.mj_forward(m, d)
    M = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, M)
    J = np.empty((3, m.nv))
    mj.mj_jacBody(m, d, J, None, m.body("load").id)
    return M, J


class Pair(Quartet):
    def __init__(self, seed, kind, noise, layout, mode):
        super().__init__(seed, kind, noise, layout)
        rng = np.random.default_rng(seed + 581710)
        paths = ancestry(self.parent)
        choices = {
            "any": np.arange(self.n),
            "far": np.where(paths.sum(1) == paths.sum(1).max())[0],
            "adjacent": np.where(self.parent == -1)[0],
            "same": np.array([-1]),
        }
        self.other = int(rng.choice(choices[mode]))
        self.shift = self.v * paths[self.other] if self.other != -1 else self.v * 0
        self.mount = rng.uniform(0.0005, 0.003) * np.exp(
            1j * rng.uniform(-np.pi, np.pi)
        )
        self.exchange_log = {}

    def grip(self):
        assert self.loaded and not self.exchange_log
        a, d = self.devices[1]
        before, J = mechanics(a, d)
        q = d.qpos[self.address] / abs(self.v)
        off = self.shift @ q
        gap = abs(self.mount + off)
        self.exchange_log.update(tick=self.tick - 1, gap=float(gap))
        if gap > 0.012:
            raise Wait("missed jaws")
        # The new clamp closes around the same rigid object at its current pose.
        root = ET.fromstring(self.loaded_xml)
        base = root.find(".//body[@name='catch']")
        load = base.find("body[@name='load']")
        base.remove(load)
        p = self.p - off
        load.set("pos", vec([p.real, p.imag, 0.0]))
        dest = (
            base if self.other < 0 else base.find(f".//joint[@name='j{self.other}']/..")
        )
        dest.append(load)
        b = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        b.opt.integrator = a.opt.integrator
        b.opt.timestep = a.opt.timestep
        b.jnt_stiffness[:] = a.jnt_stiffness
        b.dof_damping[:] = a.dof_damping
        b.dof_armature[:] = a.dof_armature
        e = mj.MjData(b)
        e.qpos[:] = d.qpos
        e.time = d.time
        after, K = mechanics(b, e)
        # Project pre-impact momentum into the new constraint's tangent space.
        # All links share yaw, so intrinsic spin contributes the same row.
        rhs = before @ d.qvel + self.load * (K - J).T @ (J @ d.qvel)
        e.qvel[:] = np.linalg.solve(after, rhs)
        mj.mj_forward(b, e)
        pose_gap = np.linalg.norm(d.body("load").xpos - e.body("load").xpos)

        def conserved(m, x):
            mj.mj_subtreeVel(m, x)
            return np.r_[
                x.subtree_linvel[0] * m.body_subtreemass[0], x.subtree_angmom[0]
            ]

        err = np.max(abs(conserved(a, d) - conserved(b, e)))
        loss = (d.qvel @ before @ d.qvel - e.qvel @ after @ e.qvel) / 2
        assert err < 1e-9 and pose_gap < 1e-10 and loss >= -1e-11
        self.exchange_log.update(
            speed=float(np.linalg.norm((J - K) @ d.qvel)),
            pose_gap=float(pose_gap),
            momentum=float(err),
            loss=float(loss),
        )
        self.devices[1] = b, e
        self.offset_at_transfer = off

    def move(self, u):
        x = super().move(u)
        if hasattr(self, "offset_at_transfer"):
            _, _, state, path = self.record[-1]
            path += np.exp(1j * state[:, 0]) * (
                state[:, 1:] @ self.shift - self.offset_at_transfer
            )
            m, d = self.devices[1]
            mj.mj_forward(m, d)
            assert abs(path[-1] - complex(*d.body("load").xpos[:2])) < 1e-10
        return x
