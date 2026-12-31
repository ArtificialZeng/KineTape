"""Evaluator. A contact surface can be driven by several nested shafts."""

import numpy as np

from swivel.plant import Bearing


class Forest(Bearing):
    def __init__(self, root, i, seed):
        super().__init__(root, i, seed)
        self.flange = self.m.body_parentid[self.m.body("tray").id]
        self.wheel = int(self.port[self.m.body_jntadr[self.socket]])
        self.transmission = np.zeros(self.n)
        j = self.wheel
        while j in self.port[self.spine :]:
            self.transmission[j] = self.gain[j]
            j = self.parents[j]
        rng = np.random.default_rng(8147 * seed)
        self.bias = np.zeros(self.n)
        self.bias[self.port[self.spine :]] = rng.uniform(
            -0.05, 0.05, self.n - self.spine
        )
        self.offset_xy *= rng.uniform(0.55, 1.08)
        self.start_q = np.zeros(self.n)

    def add_limbs(self, world, model, seed):
        n = super().add_limbs(world, model, seed)
        tip = world.find(f".//body[@name='{model.body(self.bodies[-1]).name}']")
        nodes = [tip.find("body[@name='tray']")] + [
            tip.find(f"body[@name='rotor{j}']") for j in range(1, n)
        ]
        rng = np.random.default_rng(727 * seed)
        for j, node in enumerate(nodes):
            joint = node.find("joint")
            joint.set("damping", str(rng.uniform(1.0, 4.0)))
            joint.set("armature", str(rng.uniform(0.105, 0.165)))
            if j:
                parent = int(rng.integers(-1, j))
                if parent >= 0:
                    tip.remove(node)
                    node.set("pos", "0 0 0")
                    node.set("quat", "1 0 0 0")
                    nodes[parent].append(node)
        return n

    def sense(self, effort):
        q, u = super().sense(effort)
        return q, u + self.bias

    def start_readout(self):
        self.start_q = self.qv()[0].copy()
        super().start_readout()

    def pose_readout(self):
        row = super().pose_readout()
        row[-1] = self.transmission @ (self.qv()[0] - self.start_q)
        return row
