"""Hidden balanced spherical transmissions on torque-controlled carriers."""

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from fulcrum.plant import Forest
from swivel.plant import Bearing
from tray.plant import vec


class Sphere(Forest):
    def add_limbs(self, world, model, seed):
        n = Bearing.add_limbs(self, world, model, seed)
        tip = world.find(f".//body[@name='{model.body(self.bodies[-1]).name}']")
        nodes = [tip.find("body[@name='tray']")] + [
            tip.find(f"body[@name='rotor{j}']") for j in range(1, n)
        ]
        rng = np.random.default_rng(15863 * seed)
        self.parallel = seed % 5 == 0
        count = int(rng.integers(1 if self.parallel else 3, n + 1))
        self.select = count - 1
        axes = rng.normal(size=(n, 3))
        if self.parallel:
            axes[:count] = [0.0, 0.0, 1.0]
        else:
            basis = Rotation.random(random_state=rng).as_matrix()
            while True:
                sub = basis + rng.normal(size=(3, 3)) * 0.21
                axes[:3] = sub / np.linalg.norm(sub, axis=1)[:, None]
                if np.linalg.svd(axes[:3], compute_uv=False)[-1] > 0.65:
                    break
        for j, node in enumerate(nodes):
            contact = str(int(j == self.select))
            node.find("geom").attrib.update(contype=contact, conaffinity=contact)
            value = rng.uniform(0.002, 0.005)
            node.find("inertial").attrib.update(
                pos="0 0 0", diaginertia=vec([value] * 3)
            )
            node.find("joint").attrib.update(
                axis=vec(axes[j]),
                damping=str(rng.uniform(1.0, 4.0)),
                armature=str(rng.uniform(0.105, 0.165)),
            )
            if j:
                parent = j - 1 if j < count else int(rng.integers(-1, j))
                if parent >= 0:
                    tip.remove(node)
                    node.set("pos", "0 0 0")
                    node.set("quat", "1 0 0 0")
                    nodes[parent].append(node)
        return n

    def __init__(self, root, i, seed):
        super().__init__(root, i, seed)
        self.angle += np.sign(self.angle) * 0.115
        self.zero = self.d.xmat[self.flange].reshape(3, 3).copy()
        self.axis = self.d.xaxis[self.order] * self.gain[:, None]
        chain = []
        j = self.wheel
        while j in self.port[self.spine :]:
            chain.append(int(j))
            j = self.parents[j]
        self.chain = chain[::-1]

    def pose_readout(self):
        mj.mj_kinematics(self.m, self.d)
        R = self.d.xmat[self.flange].reshape(3, 3) @ self.zero.T
        p = self.d.xpos[self.socket]
        return np.r_[
            p,
            R.T @ (self.d.xpos[self.block] - p),
            (R.T @ self.d.xmat[self.block].reshape(3, 3)).ravel(),
            (R.T @ self.d.xmat[self.socket].reshape(3, 3)).ravel(),
        ]
