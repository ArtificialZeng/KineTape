"""Hidden interventions, per-port variations and evaluation only."""

import numpy as np
from mujoco.rollout import rollout
from scipy.spatial.transform import Rotation

from recoil.plant import rot
from skate.plant import Plane


class Machine(Plane):
    def __init__(self, seed, n=6, serial=True, count=1):
        super().__init__(seed, n=n, serial=serial, noise=0.006, encoder_sd=1.0e-6)
        rng = np.random.default_rng(seed + 92349)
        self.dead = np.sort(rng.choice(n, size=count, replace=False))
        direction = rng.normal(size=3)
        self.target = direction / np.linalg.norm(direction) * np.deg2rad(8.0)
        self.goal = Rotation.from_rotvec(self.target).as_matrix()
        self.drives = np.column_stack(
            [
                rng.uniform(a, b, n)
                for a, b in [(930, 1720), (45, 70), (0.095, 0.20), (0.019, 0.047)]
            ]
        )
        # The guide mechanism is built from XML. Apply identical gains there.
        from xml.etree import ElementTree as E

        root = E.fromstring(self.empty_xml)
        for i, (k, c, a, t) in enumerate(self.drives):
            joint = root.find(f'.//joint[@name="p{i}"]')
            joint.set("armature", str(a))
            control = root.find(f'./actuator/position[@joint="p{i}"]')
            control.attrib.update(kp=str(k), kv=str(c), timeconst=str(t))
        self.empty_xml = E.tostring(root, encoding="unicode")

        import mujoco as mj

        m = mj.MjModel.from_xml_string(self.empty_xml)
        self.modes[0] = m, mj.MjData(m)

    def cut(self):
        m, _ = self.modes[0]
        m.actuator_gainprm[self.dead, 0] = 0.0
        m.actuator_biasprm[self.dead, 1:3] = 0.0

    def execute(self, command):
        m, d = self.modes[0]
        assert not np.any(command[:, self.dead]) and np.max(abs(command)) <= 0.85
        x, _ = rollout(m, d, self.state, command)
        states = np.vstack([self.state, x[0]])
        angles = rot(states[:, 4:8])
        tape = angles[0].T @ angles
        return (
            states[:, 1 + self.idx],
            tape,
            (states[:, 1:4] - states[0, 1:4]) @ angles[0],
        )
