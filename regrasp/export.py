"""Compile the frozen coefficients into a standalone MuJoCo mechanism."""

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from catfall.motion import HZ
from spindle.policy import Wait, ancestry

from .world import Body


def vec(*xs):
    return " ".join(str(float(x)) for x in xs)


def model(b, site, factor):
    # Gauge C=1. The first moment of each subtree is fixed by L.
    if factor <= 0 or site not in range(-1, len(b.parent)):
        raise ValueError("site or payload multiplier")
    mass = b.m / b.x
    if min(mass) <= 0:
        raise Wait("mass")
    if np.min(b.servo) <= 0:
        raise Wait("drive")
    P = ancestry(b.parent)
    H = np.linalg.solve(P.T, (b.L / b.v).conj())
    home = np.r_[H, -H.sum()] / mass
    remaining = 1 - mass @ abs(home) ** 2
    if min(remaining, b.spin) <= 0:
        raise Wait("inertia")

    def inertial(body, p, m, J):
        ET.SubElement(
            body,
            "inertial",
            pos=vec(p.real, p.imag, 0),
            mass=str(m),
            diaginertia=vec(0.7 * J, 0.75 * J, J),
        )

    root = ET.Element("mujoco", model="Inferred slide tree")
    ET.SubElement(
        root, "option", integrator="RK4", timestep=str(1 / (4 * HZ)), gravity="0 0 0"
    )
    ET.SubElement(root, "size", nuser_actuator="2")
    world = ET.SubElement(root, "worldbody")
    base = ET.SubElement(world, "body", name="base")
    for kind, d in zip(["slide", "slide", "hinge"], np.eye(3), strict=True):
        ET.SubElement(base, "joint", type=kind, axis=vec(*d))
    inertial(base, home[-1], mass[-1], remaining * b.m[-1])
    nodes = {-1: base}
    for i in P.sum(1).argsort():
        link = ET.SubElement(nodes[b.parent[i]], "body", name=f"link{i}")
        nodes[i] = link
        rotor, damp, spring = b.servo[i] / abs(b.v[i]) ** 2
        ET.SubElement(
            link,
            "joint",
            type="slide",
            name=f"q{i}",
            axis=vec(b.v[i].real, b.v[i].imag, 0),
            armature=str(rotor),
            damping=str(damp),
            stiffness=str(spring),
        )
        inertial(link, home[i], mass[i], remaining * b.m[i])
    obj = ET.SubElement(
        nodes[site], "body", name="payload", pos=vec(b.p.real, b.p.imag, 0)
    )
    inertial(obj, 0j, factor * b.theta / ((1 - b.theta) * b.x), factor * b.spin)
    motors = ET.SubElement(root, "actuator")
    for i, v in enumerate(b.v):
        ET.SubElement(
            motors,
            "motor",
            name=f"port{i}",
            joint=f"q{i}",
            gear=str(b.servo[i, 2] / abs(v)),
            user=vec(b.delay[i], abs(v)),
        )
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("index", type=int)
    cli.add_argument("site", type=int)
    cli.add_argument("factor", type=float)
    args = cli.parse_args()
    log = json.loads(Path(__file__).with_name("scores.json").read_text())[args.index][
        "policy"
    ]
    if "commit" not in log:
        cli.error("no committed model for this trial")
    print(model(Body.read(log), args.site, args.factor))
