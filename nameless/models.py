"""Pinned external inertial trees. No shared models or assets are vendored."""

import hashlib
import json
import sys
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

REV = "75baad4273c9baa79bbafd158a96098831a96b3a"
BASE = f"https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/{REV}/"
SOURCES = json.loads(Path(__file__).with_name("sources.json").read_text())


def check(name, content):
    if hashlib.sha256(content.rstrip()).hexdigest() != SOURCES[name]:
        raise ValueError(f"unexpected source {name}")


def inertial_tree(path, name):
    content = (path / name).read_bytes()
    check(name, content)
    root = ET.fromstring(content)
    # Use only explicit joint and body dynamics, without vendor meshes, motor
    # servos, coupled fingers, floor, floating base or collision constraints.
    remove = {
        "freejoint",
        "asset",
        "material",
        "geom",
        "texture",
        "mesh",
        "actuator",
        "site",
        "contact",
        "keyframe",
        "tendon",
        "sensor",
        "equality",
        "camera",
        "light",
        "visual",
    }
    for parent in list(root.iter()):
        for e in list(parent):
            if e.tag in remove or e.get("name", "").startswith("finger_joint"):
                parent.remove(e)
    return root


def inertial(path, name):
    root = inertial_tree(path, name)
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    if m.nv != m.njnt or not np.all(m.jnt_type == mj.mjtJoint.mjJNT_HINGE):
        raise ValueError("expected independent hinges")
    if np.any(m.jnt_stiffness):
        raise ValueError("unmodeled springs at home")
    m.dof_frictionloss[:] = 0.0
    return m


class Rig:
    def __init__(self, path, name, seed):
        self.m = m = inertial(path, name)
        self.d = mj.MjData(m)
        self.n = n = m.nv
        rng = np.random.default_rng(seed)
        self.order = rng.permutation(n)
        self.port = np.argsort(self.order)
        self.gain = rng.choice([-1.0, 1.0], n) * rng.uniform(0.75, 1.08, n)
        self.home = np.where(m.jnt_limited, m.jnt_range.mean(axis=1), m.qpos0)
        self.bodies = m.jnt_bodyid
        self.parent = []
        for b in self.bodies:
            p = m.body_parentid[b]
            while p > 0 and p not in self.bodies:
                p = m.body_parentid[p]
            self.parent.append(
                -1 if p == 0 else int(np.flatnonzero(self.bodies == p)[0])
            )
        # Random virtual surface samples in the moving frame. No canonical
        # distances, colors, array adjacency or marker names are transmitted.
        self.offset = rng.uniform(-0.065, 0.065, (n, 6, 3))
        self.hidden = np.array([rng.permutation(6) // 2 for _ in range(n)])
        self.target = int(6 * (n - 1) + rng.integers(0, 6))

    def raw(self):
        R = self.d.xmat[self.bodies].reshape(-1, 3, 3)
        p = self.d.xpos[self.bodies]
        return (p[:, None, :] + np.einsum("mij,mkj->mki", R, self.offset)).reshape(
            -1, 3
        )

    def pose(self, q, up):
        self.m.opt.gravity[:] = -9.81 * up
        self.d.qpos[:] = self.home
        self.d.qpos[self.order] += self.gain * q
        lim = self.m.jnt_limited.astype(bool)
        if np.any(
            (self.d.qpos[lim] < self.m.jnt_range[lim, 0])
            | (self.d.qpos[lim] > self.m.jnt_range[lim, 1])
        ):
            raise ValueError("range")
        self.d.qvel[:] = 0.0
        self.d.qfrc_applied[:] = 0.0
        mj.mj_forward(self.m, self.d)
        u = self.d.qfrc_bias[self.order] * self.gain
        return self.raw(), u

    def chart(self, q):
        return np.array([np.zeros(self.n)] + [self.pose(q, z)[1] for z in np.eye(3)])

    def release(self, q, up, effort, goal):
        start = self.pose(q, up)[0][self.target]
        self.d.qfrc_applied[self.order] = effort / self.gain
        errors = [float(np.linalg.norm(start - goal))]
        for _ in range(int(np.ceil(0.100 / self.m.opt.timestep))):
            mj.mj_step(self.m, self.d)
            mj.mj_forward(self.m, self.d)
            errors.append(float(np.linalg.norm(self.raw()[self.target] - goal)))
        return max(errors)


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    for name in SOURCES:
        f = dest / name
        if f.is_file():
            check(name, f.read_bytes())
            continue
        with urllib.request.urlopen(BASE + name, timeout=30) as response:
            content = response.read()
        check(name, content)
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_bytes(content)
