"""Native vertical actuators, hidden fixed-tendon network, free payload."""

from pathlib import Path

import mujoco as mj
import numpy as np

from .inverse import commands
from .model import grid

AMP = 0.010
NOISE = 0.010
HEIGHT = 0.018
DT = 0.001
SAMPLES = 250
# Four support sets. Lift, three exchanges, settle.
ROOT = Path(__file__).parent


def build(seed, L=8):
    rng = np.random.default_rng(seed)
    n = L * L
    pitch = 0.04
    xy = (np.indices((L, L)).reshape(2, -1).T - (L - 1) / 2) * pitch
    anchors = rng.uniform(125, 275, n)
    _labels, edges = grid(L)
    weights = rng.uniform(60, 245, len(edges)) * (rng.random(len(edges)) > 0.13)
    mass = float(rng.uniform(0.7, 1.15))
    cc = rng.uniform(-0.018, 0.018, 2)
    # Four disjoint quadrilaterals. Assign a positive vertical load to each corner.
    corners = [
        np.flatnonzero(((xy[:, 0] * sx) > 0.029) & ((xy[:, 1] * sy) > 0.029))
        for sx, sy in [(-1, -1), (-1, 1), (1, 1), (1, -1)]
    ]
    for _ in range(200):
        selected = np.array([rng.choice(ix, 4, replace=False) for ix in corners]).T
        pressures = np.zeros((4, n))
        for j, ids in enumerate(selected):
            M = np.vstack((np.ones(4), xy[ids].T))
            pressures[j, ids] = np.linalg.lstsq(
                M, np.r_[1, cc] * mass * 9.81, rcond=None
            )[0]
        if (pressures[np.arange(4)[:, None], selected] > 0.36).all():
            break
    else:
        raise ValueError("cannot balance")
    parts = []
    for i, ((x, y), k) in enumerate(zip(xy, anchors)):
        parts.append(
            f'<body pos="{x} {y} 0" gravcomp="1"><joint name="p{i}" type="slide" axis="0 0 1" damping="8" stiffness="{k}"/><geom type="sphere" size=".009" mass=".034" contype="1" conaffinity="2"/></body>'
        )
    links = [
        f'<fixed stiffness="{w}"><joint joint="p{i}" coef="1"/><joint joint="p{j}" coef="-1"/></fixed>'
        for (i, j), w in zip(edges, weights)
        if w
    ]
    motors = [f'<motor joint="p{i}"/>' for i in range(n)]
    r = 0.5 * pitch * L
    a = mass * (r * r + 0.012**2) / 3
    c = 2 * mass * r * r / 3
    lid = f'<body pos="0 0 .021"><freejoint/><inertial pos="{cc[0]} {cc[1]} 0" mass="{mass}" diaginertia="{a} {a} {c}"/><geom type="box" size="{r} {r} .012" contype="2" conaffinity="1"/></body>'

    def xml(payload):
        return f"""<mujoco><option timestep="{DT}" integrator="implicitfast" cone="elliptic" tolerance="1e-11"/><default><geom friction=".6 .005 .0001" solref=".004 1" solimp=".995 .999 .001"/></default><worldbody>{"".join(parts)}{lid if payload else ""}</worldbody><tendon>{"".join(links)}</tendon><actuator>{"".join(motors)}</actuator></mujoco>"""

    K = np.diag(anchors)
    for (i, j), w in zip(edges, weights):
        K[i, i] += w
        K[j, j] += w
        K[i, j] = K[j, i] = -w
    return (
        mj.MjModel.from_xml_string(xml(False)),
        mj.MjModel.from_xml_string(xml(True)),
        K,
        pressures,
        {
            "seed": seed,
            "L": L,
            "mass": mass,
            "com": cc.tolist(),
            "supports": selected.tolist(),
            "links": int((weights > 0).sum()),
        },
    )


def sense(model, P):
    """Only the static actuator holding forces at imposed positions."""
    d = mj.MjData(model)
    out = []
    for col in P.T:
        d.qpos[:] = AMP * col
        mj.mj_inverse(model, d)
        out.append(d.qfrc_inverse.copy() / AMP)
    return np.array(out).T


def play(m, frames, mode="relay", record=False):
    n = m.nu
    d = mj.MjData(m)
    force = None
    if isinstance(frames, tuple):
        frames, commands_matrix = frames
        force = commands(commands_matrix, frames, DT, SAMPLES)
    ids = [0, 1, 4, 7, 10] if mode == "blend" else list(range(len(frames)))
    log = []
    poses = []
    held = []
    tick = 0
    peak = 0.0
    for ia, ib in zip(ids, ids[1:] + [ids[-1]]):
        u, v = frames[ia, 2], frames[ib, 2]
        for j in range(1, (ib - ia or 1) * SAMPLES + 1):
            a = j / ((ib - ia or 1) * SAMPLES)
            s = a * a * (3 - 2 * a)
            d.ctrl[:] = (1 - s) * u + s * v if force is None else force[tick]
            peak = max(peak, float(np.max(abs(d.ctrl))))
            if peak > 40:
                raise RuntimeError("out of actuator range")
            tick += 1
            mj.mj_step(m, d)
            q = d.qpos[n:]
            if tick in (250, 1000, 1750, 2500):
                expected = set(np.flatnonzero(frames[1 + 3 * ((tick - 250) // 750), 1]))
                actual = {int(min(a.geom)) for a in d.contact}
                held.append(expected == actual)
            if tick > 0:
                tilt = 2 * np.arcsin(min(1.0, np.linalg.norm(q[4:6]))) * 180 / np.pi
                target = HEIGHT * (
                    (s if force is None else a**3 * (10 - 15 * a + 6 * a * a))
                    if ia == 0
                    else 1
                )
                log.append(
                    [
                        d.time,
                        1000 * (q[2] - 0.021),
                        1000 * (q[2] - 0.021 - target),
                        tilt,
                        1000 * np.linalg.norm(q[:2]),
                        d.ncon,
                    ]
                )
                if record and tick % 5 == 0:
                    active = np.zeros(n)
                    for contact in d.contact:
                        idx = int(min(contact.geom))
                        if idx < n:
                            active[idx] = 1
                    poses.append([*q, *d.qpos[:n], *active])
    if d.warning.number.any() or not np.isfinite(d.qpos).all():
        raise RuntimeError("solver")
    log = np.asarray(log)
    during = log[:, 0] > SAMPLES * DT + 1e-8
    x = log[during]
    return (
        {
            "keyframes": held,
            "peak_height_error_mm": float(abs(x[:, 2]).max()),
            "peak_tilt_deg": float(x[:, 3].max()),
            "peak_drift_mm": float(x[:, 4].max()),
            "min_contacts": int(x[:, 5].min()),
            "final_height_mm": float(x[-1, 1]),
            "peak_command_N": peak,
        },
        log,
        np.asarray(poses),
    )
