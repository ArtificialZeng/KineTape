"""Physical counterexamples. MuJoCo matrices here belong to the audit only."""

import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from mujoco.rollout import rollout
from scipy.spatial.transform import Rotation

from recoil.plant import vec


def outer(a):
    return a[:, :, None] * a[:, None, :]


def family(seed, n, scale):
    rng = np.random.default_rng(seed)
    mass = rng.uniform(4.0, 11.0)
    theta = rng.uniform(0.17, 0.34)
    frac = rng.uniform(0.5, 1.4, n + 1)
    frac[0] *= 3
    frac /= frac.sum()
    below = np.r_[np.cumsum(frac[:0:-1])[::-1], 0.0]
    arm = rng.normal(0, 0.075, (n + 1, 3))
    cm = rng.normal(0, 0.04, (n + 1, 3))
    ell = frac[:, None] * cm + below[:, None] * arm
    other = ell + scale * (arm - ell)
    z = (ell - below[:, None] * other) / frac[:, None]

    def cov(v, r):
        return (
            frac[:, None, None] * outer(r)
            + below[:, None, None] * outer(v)
            - outer(ell)
        )

    change = mass * (cov(arm, cm) - cov(other, z) / scale)
    # Both central second moments must be positive definite.
    val, U = np.linalg.eigh(change)
    D = (U * (0.007 + np.maximum(-val, 0))[:, None, :]) @ U.swapaxes(1, 2)
    axes = rng.normal(size=(n + 1, 3))
    axes /= np.linalg.norm(axes, axis=1, keepdims=True)
    anchor = rng.normal(0, 0.12, 3)
    a = (mass, theta, arm, cm, D, 1.0)
    b = (mass / scale, theta / scale, other, z, D + change, scale)
    return (frac, axes, anchor), a, b


def make(shared, body, mode):
    frac, axes, anchor = shared
    M, theta, arm, centers, D, k = body
    xml = ET.Element("mujoco")
    ET.SubElement(xml, "option", gravity="0 0 0", integrator="RK4", timestep=".001")
    base = ET.SubElement(ET.SubElement(xml, "worldbody"), "body", name="base")
    if mode == "pivot":
        ET.SubElement(base, "joint", type="ball", pos=vec(anchor))
    else:
        ET.SubElement(base, "freejoint")
    node = base
    for i, d in enumerate(D):
        if i:
            node = ET.SubElement(node, "body", pos=vec(arm[i - 1]))
            ET.SubElement(
                node, "joint", axis=vec(axes[i]), armature=".12", damping=".36"
            )
        vals, U = np.linalg.eigh(np.trace(d) * np.eye(3) - d)
        U[:, 0] *= np.linalg.det(U)
        ET.SubElement(
            node,
            "inertial",
            mass=str(M * frac[i]),
            pos=vec(centers[i]),
            diaginertia=vec(vals),
            quat=vec(Rotation.from_matrix(U).as_quat(scalar_first=True)),
        )
    if mode == "loaded":
        load = ET.SubElement(node, "body", name="cargo", pos=vec(arm[-1]))
        ET.SubElement(
            load,
            "inertial",
            mass=str(M * theta / (1 - theta)),
            pos="0 0 0",
            diaginertia=".011 .017 .014",
        )
        ET.SubElement(
            load,
            "joint",
            axis=vec(axes[0]),
            type="slide",
            stiffness=str(740 / k**2),
            damping=str(29 / k**2),
        )
    return ET.tostring(xml, encoding="unicode")


def reduced(m, pose, mode, k):
    d = mj.MjData(m)
    base = 4 if mode == "pivot" else 7
    d.qpos[base:] = pose
    factor = np.ones(m.nv)
    if mode == "loaded":
        d.qpos[-1] *= k
        factor[-1] = k
    mj.mj_forward(m, d)
    A = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, A)
    A *= np.outer(factor, factor)
    if mode == "pivot":
        return A
    return A[3:, 3:] - A[3:, :3] @ np.linalg.solve(A[:3, :3], A[:3, 3:])


def dynamic(m, forces, mode, k):
    d = mj.MjData(m)
    j = 3 if mode == "pivot" else 6
    u = np.zeros((len(forces), m.nv))
    u[:, j : j + forces.shape[1]] = forces
    if mode == "loaded":
        m.qpos_spring[-1] = 0.009 * k
    x = rollout(
        m,
        d,
        np.r_[0.0, d.qpos, d.qvel],
        u,
        control_spec=mj.mjtState.mjSTATE_QFRC_APPLIED.value,
    )[0][0]
    cargo = []
    if mode == "loaded":
        for row in x[::10]:
            d.qpos[:] = row[1 : 1 + m.nq]
            mj.mj_kinematics(m, d)
            cargo.append(d.body("cargo").xpos.copy())
    obs = x[:, 1 : 1 + m.nq - int(mode == "loaded")]
    return obs, np.array(cargo)


def trial(seed, example=None):
    n = 4 + seed % 5
    scale = 1.24
    shared, a, b = family(seed, n, scale)
    rng = np.random.default_rng(seed + 40000)
    t = np.arange(1500) * 0.001
    F = sum(
        rng.uniform(-1.0, 1.0, (1, n))
        * np.sin(t[:, None] * rng.uniform(3.0, 35.0, (1, n)))
        for _ in range(7)
    )
    ratio = (scale - a[1]) / (1 - a[1])
    row = {
        "seed": seed,
        "n": n,
        "theta": a[1],
        "twin_theta": b[1],
        "ratio": ratio,
        "bound_mm": 20 * (ratio - 1) / (ratio + 1),
        "min_second_moment": min(np.linalg.eigvalsh(body[4]).min() for body in [a, b]),
    }
    for mode in ("empty", "loaded", "pivot"):
        xml = [make(shared, model, mode) for model in (a, b)]
        if example:
            for i, s in enumerate(xml):
                (example / f"{mode}-{i}.xml").write_text(s + "\n")
        models = [mj.MjModel.from_xml_string(s) for s in xml]
        metrics = []
        for _ in range(5):
            pose = rng.uniform(-1.1, 1.1, n + int(mode == "loaded"))
            if mode == "loaded":
                pose[-1] *= 0.01
            first, second = [
                reduced(m, pose, mode, k) for m, k in zip(models, [1.0, scale])
            ]
            metrics.append(np.linalg.norm(first - second) / np.linalg.norm(first))
        (x, X), (y, Y) = [dynamic(m, F, mode, k) for m, k in zip(models, [1.0, scale])]
        row[mode] = {"relative_metric": max(metrics), "max_pose": np.max(np.abs(x - y))}
        if mode == "loaded":
            X -= X[0].copy()
            Y -= Y[0].copy()
            row["scale_error"] = np.max(abs(Y - ratio * X))
            row["separation"] = np.max(np.linalg.norm(Y - X, axis=1))
            if example:
                row.update(twin_tracks=[X, Y], free_pose=[x[::10], y[::10]])
        if mode == "pivot" and example:
            row.update(pivot_pose=[x[::10], y[::10]])
    return row


def convert(x):
    return x.tolist()


if __name__ == "__main__":
    folder = Path("pivot/example")
    folder.mkdir(exist_ok=True)
    records = [
        trial(s, folder if s == 2351000 else None) for s in range(2351000, 2351048)
    ]
    Path("pivot/twins.json").write_text(
        json.dumps(records, default=convert, allow_nan=False, separators=(",", ":"))
        + "\n"
    )
