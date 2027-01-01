"""Noiseless, independently sampled zero-momentum jets from a planar MuJoCo tree."""

import json
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from catfall.connection import decode, features
from screw.plant import brick, vec
from spindle.policy import ancestry

from .afloat import recover


def trial(seed, kind):
    rng = np.random.default_rng(seed)
    n = int(rng.integers(6, 13))
    # Start with a branching platform. The last two variants replace the tree by a path.
    labels = rng.permutation(n)
    parents = np.full(n, -1)
    for idx, j in enumerate(labels[3:], 3):
        parents[j] = rng.choice(list(labels[:idx]) + [-1])
    tip = int(rng.choice(sorted(set(range(n)) - set(parents))))
    if kind in ("chain", "middle"):
        parents[labels] = np.r_[-1, labels[:-1]]
        tip = int(labels[-1] if kind == "chain" else labels[n // 2 - 1])
    elif kind == "interior":
        tip = int(rng.choice(parents[parents >= 0]))
    v = np.exp(1j * rng.uniform(-np.pi, np.pi, n)) * rng.uniform(0.1, 0.22, n)
    mass = rng.uniform(0.5, 1.5, n + 1)
    com = rng.uniform(-0.2, 0.2, n + 1) + 1j * rng.uniform(-0.2, 0.2, n + 1)
    load = rng.uniform(0.55, 1.55)
    z = 0.23 * np.exp(1j * rng.uniform(-np.pi, np.pi))
    root = ET.Element("mujoco")
    platform = ET.SubElement(ET.SubElement(root, "worldbody"), "body")
    for tag, axis in [("slide", "1 0 0"), ("slide", "0 1 0"), ("hinge", "0 0 1")]:
        ET.SubElement(platform, "joint", type=tag, axis=axis)
    nodes = {-1: platform}
    for j in [-1, *labels]:
        if j >= 0:
            node = nodes[j] = ET.SubElement(nodes[parents[j]], "body")
            ET.SubElement(
                node,
                "joint",
                name=f"j{j}",
                type="slide",
                axis=vec([v[j].real, v[j].imag, 0.0]),
            )
        brick(nodes[j], rng, mass[j], [com[j].real, com[j].imag, 0])
    first = ET.tostring(root, encoding="unicode")
    cargo = ET.SubElement(nodes[tip], "body")
    brick(cargo, rng, load, [z.real, z.imag, 0])
    coeff = []
    for xml in [first, ET.tostring(root, encoding="unicode")]:
        m = mj.MjModel.from_xml_string(xml)
        d = mj.MjData(m)
        M = np.zeros((n + 3, n + 3))
        J = np.zeros((n + 3, n))
        for j in range(n):
            J[m.joint(f"j{j}").dofadr[0], j] = abs(v[j])
        jets = []
        for _ in range(450):
            q = rng.normal(0, 0.2, n)
            dq = rng.normal(0, 1, n)
            d.qpos[:] = J @ q
            d.qpos[:3] = rng.normal(size=3)
            mj.mj_forward(m, d)
            mj.mj_fullM(m, d, M)
            vel = -np.linalg.solve(M[:3, :3], M[:3] @ J @ dq)
            jets.append((np.r_[d.qpos[2], q], np.r_[vel[2], dq]))
        coeff.append(decode(features(*map(np.stack, zip(*jets))), n))
    e = recover(coeff[0][:2], coeff[1][:2])
    p = e.parent
    # Re-root the edge-labeled graph at the body that catches the cargo.
    inc = ancestry(parents)[tip]
    rootparent = np.full(n, -1)
    edges = np.where(inc, parents, np.arange(n))
    for j, parent in enumerate(np.where(inc, np.arange(n), parents)):
        if parent != tip:
            rootparent[j] = np.flatnonzero(edges == parent)[0]
    assert np.array_equal(p, rootparent)
    axes = np.where(inc, -v, v) / (z - mass @ com / mass.sum())
    link = mass[np.r_[edges, tip]] / load

    # Relative to the free COM. This is observable even on the ambiguous chain.
    f = ancestry(rootparent).T @ mass[edges] / mass.sum()
    error = float(max(abs(e.cargo + f * axes)))
    assert (kind == "chain") == (e.theta is None)
    assert error < 1.0e-6
    row = {
        "seed": seed,
        "kind": kind,
        "n": n,
        "tree": bool(np.array_equal(p, rootparent)),
        "cargo_error": error,
        "fraction": e.theta,
        "smallest_sv": float(min(x[2] for x in coeff)),
    }
    if e.theta is not None:
        u, hm = e.member()
        row.update(
            axis_error=float(max(abs(axes - u))),
            mass_error=float(max(abs(hm / link - 1))),
            fraction_error=float(abs(e.theta - load / (mass.sum() + load))),
        )
    return row


def main():
    rows = [
        trial(2071000 + 4 * i + j, k)
        for i in range(8)
        for j, k in enumerate(("leaf", "interior", "middle", "chain"))
    ]
    print(json.dumps(rows, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
