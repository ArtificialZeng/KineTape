"""Secondary, post-hoc forecast test. No target observations seed any rollout."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

from catfall.motion import HZ, smooth
from spindle.policy import Wait, ancestry

from .export import model
from .plant import Pair
from .report import rows
from .world import Body


def signals(r):
    rng = np.random.default_rng(35971 + r["seed"])
    sites = [v["site"] for v in r["unseen"]]
    site = int(rng.choice(sites))
    factor = float(rng.choice([0.5, 2.0]))
    t = np.arange(3 * HZ) / HZ
    w = rng.uniform(0.7, 9.7, (48, r["n"]))
    phase = rng.uniform(-np.pi, np.pi, w.shape)
    y = sum(
        np.sin(np.outer(t, 2 * np.pi * h) + p) for h, p in zip(w, phase, strict=True)
    ) / np.sqrt(24)
    u = 0.18 * np.tanh(y) * (smooth(t / 0.18) * smooth((2.72 - t) / 0.28))[:, None]
    return site, factor, u


def simulate(xml, u):
    b = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(b)
    delay = b.actuator_user[:, 0].astype(int)
    mag = b.actuator_user[:, 1]
    adr = b.jnt_qposadr[b.actuator_trnid[:, 0]]
    v = np.vstack((np.zeros((8, b.nu)), u))
    y = np.empty((len(u), 3 + b.nu))
    mj.mj_forward(b, d)
    p = d.body("payload").xpos[:2].copy()
    for j in range(len(u)):
        d.ctrl[:] = v[j + 8 - delay, np.arange(b.nu)]
        mj.mj_step(b, d, nstep=4)
        mj.mj_kinematics(b, d)
        y[j, :2] = d.body("payload").xpos[:2] - p
        y[j, 2] = d.qpos[2]
        y[j, 3:] = d.qpos[adr] / mag
    return y


def observe(r, site, factor, u):
    m = Pair(r["seed"], r["kind"], r["noise"], r["layout"], r["mode"])
    m.other = site
    m.shift = m.v * ancestry(m.parent)[site]
    m.tick = 1
    m.latch()
    m.grip()
    b, d = m.devices[1]
    b.body("load").mass[0] *= factor
    b.body("load").inertia[:] *= factor
    mj.mj_setConst(b, d)
    m.move(u)
    _, _, x, z = m.record[-1]
    y = z - m.p
    return np.column_stack([y.real, y.imag, x])


def assess(y, z):
    err = y - z
    peak = float(max(np.linalg.norm(err[:, :2], axis=1)))
    yaw = float(max(abs(err[:, 2])))
    slide = float(np.max(abs(err[:, 3:])))
    return {
        "peak": peak,
        "yaw": yaw,
        "slide": slide,
        "success": peak <= 0.001 and yaw <= 0.006 and slide <= 0.005,
    }


def trial(r, folder):
    site, factor, u = signals(r)
    rec = {
        "seed": r["seed"],
        "group": r["group"],
        "kind": r["kind"],
        "layout": r["layout"],
        "site": site,
        "factor": factor,
    }
    p = r["policy"]
    if "commit" not in p:
        return dict(rec, reason="no model")
    try:
        b = Body.read(p)
        y = simulate(model(b, site, factor), u)
        z = simulate(model(b, site, 1.0), u)
    except Wait as e:
        return dict(rec, reason=str(e))
    true = observe(r, site, factor, u)
    rec.update(predicted=assess(y, true), unchanged=assess(z, true))
    np.savez_compressed(
        folder / ("forecast-{group}-{seed}-{layout}-{kind}.npz".format(**r)),
        cmd=u,
        actual=true,
        predicted=y,
        unchanged=z,
    )
    return rec


def worker(spec):
    return trial(*spec)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("folder", type=Path)
    cli.add_argument("--jobs", type=int, default=4)
    args = cli.parse_args()
    args.folder.mkdir(parents=True, exist_ok=True)
    d = [(r, args.folder) for r in rows() if r["group"] in ("regular", "stress")]
    with ProcessPoolExecutor(args.jobs) as pool:
        out = list(pool.map(worker, d))
    (args.folder / "forecast.json").write_text(
        json.dumps(out, allow_nan=False, separators=(",", ":")) + "\n"
    )
