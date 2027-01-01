"""Conditional 3D identity. Only reduced mass blocks and angular columns enter infer."""

import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from screw.plant import vec
from spindle.policy import ancestry


def infer(G, A, B, U):
    """Common-scale centered metrics in body-frame angular and joint coordinates."""
    out = []
    I = A[:3, :3] - G[:3, :3]
    for j, u in enumerate(U):
        i = j + 3
        change = B[:3, i] - A[:3, i]
        if np.linalg.norm(change) < 1e-11:
            continue
        l = A[:3, i] - G[:3, i]
        K = change - I @ u
        D = A[i, i] - G[i, i]
        E = G[i, i] - u @ G[:3, i]
        raw = -D * (1 + l @ K / (l @ l)) / E
        if np.any(u):
            K, l = np.cross(u, K), np.cross(u, l)
        estimate = -D * (1 + l @ K / (l @ l)) / E
        out.append((j, float(estimate), float(raw)))
    return out


def tensor(root, q=None):
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    if q is not None:
        d.qpos[:] = q
    mj.mj_forward(m, d)
    H = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, H)
    order = [m.joint(f"q{i}").dofadr[0] for i in range(m.nv - 6)]
    R = d.body("root").xmat.reshape(3, 3)
    U = np.array(
        [
            R.T @ d.xaxis[m.dof_jntid[i]]
            if m.jnt_type[m.dof_jntid[i]] == mj.mjtJoint.mjJNT_HINGE
            else np.zeros(3)
            for i in order
        ]
    )
    use = [3, 4, 5, *order]
    reduced = H[np.ix_(use, use)] - H[use, :3] @ np.linalg.solve(H[:3, :3], H[:3, use])
    return reduced, U, m, d


def trial(seed, layout):
    rng = np.random.default_rng(seed)

    def unit(n):
        v = rng.normal(size=n)
        return v / np.linalg.norm(v)

    def inertia(node, load=False):
        ET.SubElement(
            node,
            "inertial",
            pos=vec(np.zeros(3) if load else rng.normal(0, 0.09, 3)),
            mass=str(rng.uniform(0.4, 3.0)),
            quat=vec(unit(4)),
            diaginertia=vec(rng.uniform(0.012, 0.022, 3)),
        )

    root = ET.Element("mujoco")
    base = ET.SubElement(ET.SubElement(root, "worldbody"), "body", name="root")
    ET.SubElement(base, "freejoint")
    inertia(base)
    nodes = {-1: base}
    n = int(rng.integers(6, 11))
    parent = np.array([rng.integers(-1, i) for i in range(n)])
    for i, p in enumerate(parent):
        node = ET.SubElement(
            nodes[p],
            "body",
            name=f"part{i}",
            pos=vec(rng.normal(0, 0.12, 3)),
            quat=vec(unit(4)),
        )
        nodes[i] = node
        hinge = layout == "hinge" or (layout == "mixed" and i % 2)
        ET.SubElement(
            node,
            "joint",
            type="hinge" if hinge else "slide",
            name=f"q{i}",
            axis=vec(unit(3)),
            pos=vec(rng.normal(0, 0.08, 3)),
        )
        inertia(node)
    q = np.r_[rng.normal(size=3), unit(4), rng.normal(0, 0.13, n)]
    G, U, m, d = tensor(root, q)
    obj = ET.SubElement(base, "body", name="load", pos=vec(rng.normal(0, 0.19, 3)))
    inertia(obj, True)
    A, _, a, x = tensor(root, q)
    dest = int(rng.integers(n))
    to = d.body(f"part{dest}")
    R = to.xmat.reshape(3, 3)
    base.remove(obj)
    nodes[dest].append(obj)
    obj.set("pos", vec(R.T @ (x.body("load").xpos - to.xpos)))
    rot = R.T @ x.body("load").xmat.reshape(3, 3)
    quat = np.empty(4)
    mj.mju_mat2Quat(quat, rot.ravel())
    obj.set("quat", vec(quat))
    B, _, _, y = tensor(root, q)
    assert np.max(abs(y.body("load").xpos - x.body("load").xpos)) < 1.0e-10
    assert np.max(abs(y.body("load").xmat - x.body("load").xmat)) < 1.0e-10
    # Discard all absolute mass information. The decoder has no parent array.
    scale = rng.uniform(0.05, 6.0)
    predictions = infer(G * scale, A * scale, B * scale, U)
    return {
        "seed": seed,
        "layout": layout,
        "theta": float(1 - m.body_subtreemass[0] / a.body_subtreemass[0]),
        "path": np.where(ancestry(parent)[dest])[0].tolist(),
        "hinges": np.where(np.linalg.norm(U, axis=1) > 0)[0].tolist(),
        "fit": predictions,
    }


if __name__ == "__main__":
    data = [
        trial(seed, k)
        for k in ("slide", "hinge", "mixed")
        for seed in range(2287000, 2287128)
    ]
    Path(__file__).with_name("spatial.json").write_text(
        json.dumps(data, allow_nan=False, separators=(",", ":")) + "\n"
    )
