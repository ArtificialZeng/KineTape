"""Swapped-axis machines with identical locked data and identical reachable goals."""

import json
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .drive import Servo
from .infer import regressors
from .plant import Rig, motion, vec
from .policy import compare, decide, motion_plan, observe
from .study import errors, native


def distribution(mass, point, variance):
    p = np.r_[point, 1.0]
    return mass * (np.outer(p, p) + np.diag([*variance, 0.0]))


def inertia(node, P):
    m = P[3, 3]
    r = P[:3, 3] / m
    C = P[:3, :3] - m * np.outer(r, r)
    I = np.trace(C) * np.eye(3) - C
    assert np.linalg.eigvalsh(P)[0] > 0
    ET.SubElement(
        node,
        "inertial",
        pos=vec(r),
        mass=str(m),
        fullinertia=vec(I[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]),
    )


class Twin(Rig):
    def __init__(self, reverse):
        self.n = 4
        self.active = np.array([3, 1, 0, 2] if reverse else [3, 0, 1, 2])
        self.map = np.eye(4)[self.active]
        self.noise = 0.0001
        self.sensor = np.random.default_rng(42)
        self.bias = self.sensor.uniform(-0.05, 0.05, 10)
        self.mass = 0.92
        self.lever = np.array([0.14, -0.11, 0.12])
        root = ET.Element("mujoco")
        node = ET.SubElement(ET.SubElement(root, "worldbody"), "body")
        ET.SubElement(node, "freejoint")
        h = 0.11
        ez = np.array([0.0, 0.0, 1.0])
        R = Rotation.from_euler("XYZ", [0.33, 0.29, 0.30]).as_matrix()
        offsets = []
        for angles in ("XYZ", "YXZ"):
            a, b, _ = Rotation.from_matrix(R).as_euler(angles)
            U = Rotation.from_euler(angles[0], a).as_matrix()
            V = Rotation.from_euler(angles[1], b).as_matrix()
            offsets.append(
                (1 if angles == "XYZ" else -1) * h * (np.eye(3) - 2 * U + U @ V) @ ez
            )
        shift = offsets[1] - offsets[0]
        direction = shift / np.linalg.norm(shift)
        self.goal = (R @ self.lever + np.mean(offsets, axis=0), R)
        A = distribution(1.0, h * ez, [0.02, 0, 0])
        B = distribution(1.0, -h * ez, [0, 0.02, 0])
        C = distribution(1.0, 0.0 * ez, [0.008] * 3)
        D, E = (B, A) if reverse else (A, B)
        inertia(node, C)
        node = ET.SubElement(node, "body")
        ET.SubElement(node, "joint", type="slide", axis=vec(direction))
        inertia(node, C + E / 2)
        for i, port in enumerate(self.active[1:]):
            node = ET.SubElement(node, "body")
            ET.SubElement(
                node,
                "joint",
                type="hinge",
                axis=vec(np.eye(3)[port]),
                pos=vec([h * ez, -h * ez, ez * 0][port]),
            )
            inertia(node, [(A + B) / 2, C + D / 2, C][i])
        self.m0 = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        cargo = ET.SubElement(node, "body", name="box", pos=vec(self.lever))
        ET.SubElement(
            cargo,
            "inertial",
            pos="0 0 0",
            mass=str(self.mass),
            diaginertia=".004 .005 .006",
        )
        self.m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.d0, self.d = mj.MjData(self.m0), mj.MjData(self.m)
        self.cargo = self.m.body("box").id


def pair():
    machines = [Twin(False), Twin(True)]
    before, after = motion(), motion(True)
    X0, X = regressors(*before), regressors(*after)
    histories = []
    for r in machines:
        empty = np.stack([r.measure(*args) for args in zip(*before)])
        loaded = np.stack([r.measure(*args, q=np.zeros(r.n)) for args in zip(*after)])
        histories.append(np.vstack((empty, loaded)))
    delta = abs(histories[1] - histories[0]).max()
    # Give both decisions the exact same bytes throughout the locked portion.
    common = histories[0]
    goal = machines[0].goal
    m, _, _, log = observe(X0, common[:361], X, iter(common[361:]))
    plan = motion_plan(m, goal)
    first = plan.query
    results = []
    for r in machines:
        servo = Servo(r, plan.up)
        q, u = servo.drive(first)
        best, residual = compare(plan, q, u)
        cmd, decision = decide(plan, goal, best, residual)
        assert decision == "go"
        servo.drive(cmd)
        hold = servo.hold(cmd)
        results.append(
            {
                "truth": r.active,
                "inferred": plan.orders[best],
                "q": q,
                "u": u,
                "cmd": cmd,
                "errors": residual,
                "hold": np.stack([errors(r, x) for x in hold]).max(axis=0),
                "cross": errors(machines[1 - len(results)], cmd),
            }
        )
    R = goal[1]
    d = 2 * np.sin(0.015 / 2)
    intervals = []
    for x, y in [(R[0, 0], -R[0, 1]), (R[1, 1], R[1, 0])]:
        radius = np.arcsin(d / np.hypot(x, y))
        intervals.append(np.arctan2(y, x) + radius * np.array([-1, 1]))
    return {
        "delta": delta,
        "goal": goal,
        "lever": m.lever,
        "up": plan.up,
        "query": first,
        "orders": plan.orders,
        "log": log,
        "intervals": intervals,
        "twins": results,
    }


if __name__ == "__main__":
    print(json.dumps(pair(), default=native, allow_nan=False, indent=1))
