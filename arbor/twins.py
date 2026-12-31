"""A two-shaft ambiguity witness, separate from the archived transfer study."""

import json

import mujoco as mj
import numpy as np

from .infer import path

DT = 0.0005
RATIO = np.array([0.85, 1.0])
I = np.array([0.0009, 0.0051])
D = I[::-1].cumsum()[::-1]
GEAR_DIAGONAL = 0.118


class Rig:
    def __init__(self, swap):
        # Internal shaft positions root -> leaf. External labels A and B can swap.
        self.ids = np.array([0, 1, 3, 2] if swap else [0, 1, 2, 3])
        self.gain = np.r_[1.0, 1.0, RATIO]
        links = ""
        for j, (g, inertia, subtree) in enumerate(zip(RATIO, I, D, strict=True)):
            links += f"""
            <body name="shaft{j}">
                <joint axis="0 0 1" damping="{2 / g**2}" armature="{GEAR_DIAGONAL / g**2 - subtree}"/>
                <inertial pos="0 0 0" mass=".12" diaginertia=".004 .004 {inertia}"/>
            """
        self.m = mj.MjModel.from_xml_string(f"""
        <mujoco>
          <option timestep="{DT}" integrator="RK4"/>
          <worldbody>
            <body>
              <joint axis="0 0 1" damping=".3"/>
              <inertial pos="0 0 0" mass="1" diaginertia=".09 .09 .09"/>
              <body>
                <joint axis="1 0 0" damping=".3"/>
                <inertial pos="0 0 0" mass="1" diaginertia=".06 .06 .06"/>
                {links}</body></body>
              </body>
            </body>
          </worldbody>
        </mujoco>""")
        self.d = mj.MjData(self.m)

    def roll(self, inputs):
        rows = []
        for u in inputs:
            self.d.qfrc_applied[:] = u[self.ids] / self.gain
            mj.mj_step(self.m, self.d)
            rows.append((self.d.qpos / self.gain)[self.ids])
        return np.array(rows)

    def static(self, angle):
        # A separate equilibrium test. Project a point weight through MuJoCo.
        m, d = self.m, self.d
        mj.mj_resetData(m, d)
        d.qpos[1] = angle
        mj.mj_forward(m, d)
        leaf = m.body("shaft1").id
        point = d.xpos[leaf] + d.xmat[leaf].reshape(3, 3) @ np.array([0.07, 0.0, 0.0])
        tau = np.zeros(m.nv)
        mj.mj_applyFT(
            m, d, np.array([0.0, 0.0, -0.7 * 9.81]), np.zeros(3), point, leaf, tau
        )
        return (-tau * self.gain)[self.ids][2:]


def witness():
    rng = np.random.default_rng(2718)
    inputs = np.repeat(rng.uniform(-1.0, 1.0, (128, 4)), 32, axis=0)
    rigs = [Rig(False), Rig(True)]
    q = [rig.roll(inputs) for rig in rigs]
    report = {
        "ticks": len(inputs),
        "max_encoder_difference": float(np.max(abs(q[0] - q[1]))),
        "peak_displacements": np.max(abs(q[0]), axis=0).tolist(),
        "worlds": [],
    }
    for rig in rigs:
        change = rig.static(0.1) - rig.static(0.0)
        gain = change / (0.7 * 9.81 * 0.07 * np.sin(0.1))
        c = (RATIO * D)[rig.ids[2:] - 2]
        report["worlds"].append(
            {
                "c": c.tolist(),
                "delta": change.tolist(),
                "gain": gain.tolist(),
                "inferred": path(c, gain).tolist(),
                "actual": (rig.ids[2:] - 2).tolist(),
            }
        )
    return report


if __name__ == "__main__":
    print(json.dumps(witness(), indent=2, allow_nan=False))
