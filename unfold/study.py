"""Frozen paired evaluation. The hidden world lives on this side only."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from tare.blind import HiddenServo
from tare.policy import execute
from tare.proprio import detect

from .agent import ERRORS, direct, pickup, prepare
from .correction import CAP, plan
from .fit import plausible
from .rig import assess, machine, metric, request
from .task import Request, frame

N = 80
TRIALS = [(840200 + i, i < 60) for i in range(N)]
METHODS = ("open", "random", "null", "volume")
HEIGHT = 0.008


def score(r, states, p, T, anchor):
    pts, rot = zip(*(r.pose(q) for q in states), strict=True)
    mm = float(1000 * np.max(np.linalg.norm(pts - p, axis=1)))
    deg = float(np.rad2deg(Rotation.from_matrix(np.array(rot) @ T.T).magnitude().max()))
    distance = float(np.max(np.linalg.norm(np.array(states) - anchor, axis=1)))
    return {
        "mm": mm,
        "deg": deg,
        "travel": distance,
        "ok": mm <= 1.0 and deg <= 0.5 and distance <= CAP,
    }


def test_pose(s, case, h, request, qstar, name, raw):
    run = s.fork()
    q, risk = direct(h, request)
    commit = plausible(h) and risk <= 1.0
    obs = execute(s.r.n, run.read, case.last, q)
    raw.update(
        {
            name + "_q": q,
            name + "_obs": obs,
            name + "_commands": run.commands,
            name + "_states": run.states,
        }
    )
    result = assess(s.r, qstar, run.states[-200:])
    return {
        "risk": risk,
        "commit": commit,
        "forced": result,
        "delivered": commit and result["ok"],
    }


def move(s, case, h, d, late, name, raw):
    r = s.r
    run = s.fork()
    ref, log = case.move(d, run.read)
    actual = run.states[-1]
    lift = 1000.0 * (r.pose(actual)[0] - r.pose(s.drive.q)[0])[2]
    J, G = metric(r, actual)
    minimum = float(max(0.0, np.linalg.eigvalsh(G)[0]))
    row = {
        "lift": float(lift),
        "lift_ok": bool(abs(lift - HEIGHT * 1000) <= 3.0),
        "minimum": minimum,
        "sigma": float(
            np.linalg.svd(np.vstack([J[:3], 0.115 * J[3:]]), compute_uv=False)[-1]
        ),
    }
    raw[name + "_ref"] = ref
    raw[name + "_log"] = log
    raw[name + "_position"] = actual
    if h is None:
        return row
    E, delta, turn = late
    # The anchor was observed just before the last servo tick of the movement.
    p, R = r.pose(actual)
    args = (log[-1, 0], case.approach, delta, turn)
    try:
        updated, pt = case.update(h, ref, log)
        q, risk = plan(updated, args)
        commit = plausible(updated) and risk <= 1.0
        run = run.fork()
        obs = execute(r.n, run.read, args[0], q)
        result = score(r, run.states[-200:], p + E @ delta, E @ turn @ E.T @ R, actual)
        row.update(
            risk=risk, commit=commit, forced=result, delivered=commit and result["ok"]
        )
        raw.update(
            {
                name + "_q": q,
                name + "_obs": obs,
                name + "_commands": run.commands,
                name + "_states": run.states,
                name + "_delta": pt.delta,
                name + "_updated": updated.x,
            }
        )
    except ERRORS as exc:
        row["error"] = str(exc)
    return row


def trial(job):
    i, out = job
    seed, singular = TRIALS[i]

    def plant(mode):
        return machine(seed, mode) if singular else HiddenServo(seed, 6, mode)

    s = plant("load")
    r = s.r
    t, raw = pickup(r.n, s.read)
    aa, uu, tt, _ = detect(r.n, plant("pull").read)
    raw.update(pull=aa, pull_ref=uu)
    row = {
        "seed": seed,
        "family": "aligned" if singular else "natural",
        "ports": r.n,
        "path": r.path.tolist(),
        "event": s.time,
        "alarm": len(raw["a"]),
        "estimated": t,
        "pull": tt,
    }
    rng = np.random.default_rng(280191 + i)
    a, b = rng.normal(size=(2, 3))
    delta = 0.003 * a / np.linalg.norm(a)
    turn = Rotation.from_rotvec(np.deg2rad(2.0) * b / np.linalg.norm(b)).as_matrix()
    random = rng.normal(size=6)
    J, G = metric(r, np.zeros(r.n))
    row.update(
        rank=int(np.linalg.matrix_rank(J, tol=1.0e-10)),
        initial=float(max(0.0, np.linalg.eigvalsh(G)[0])),
    )
    raw.update(delta=delta, turn=turn, random=random)
    if "b" in raw and s.start is not None:
        try:
            case = prepare(raw["a"], raw["u"], t, raw["b"], raw["v"])
            o = case.o
            row["order"] = o.tolist()
            if len(o) != 6:
                raise ValueError("support mismatch")
            plans, e, eig = case.opening(HEIGHT, random)
            row.update(sixth=float(eig[0]), signal=float(np.linalg.norm(e)))
            approach = np.asarray([s.states[s.time - j] for j in (0, 19, 38)])
            E = frame(np.array([0.0, 0.0, 1.0]), [r.pose(q)[0] for q in approach])
            a, b, qstar = request(r, approach, seed)
            req = Request(case.approach, a, b)
            raw.update(
                witness=e,
                approach=approach,
                pose_delta=a,
                pose_turn=b,
                qstar=qstar,
                gain=case.gain,
                base=s.drive.q,
                start=s.start,
                velocity=s.velocity,
            )
            row.update(
                pose_mm=float(1000 * np.linalg.norm(a)),
                pose_deg=float(np.rad2deg(Rotation.from_matrix(b).magnitude())),
            )
            h = None
            try:
                h, reduced = case.fit()
                row.update(reduced=reduced)
                raw.update(W=h.f.W, P=h.f.P, up=h.f.up, mass=h.f.mass, I=h.f.I)
                row["pose"] = test_pose(s, case, h, req, qstar, "pose", raw)
            except ERRORS as exc:
                row["pose"] = {"error": str(exc)}
            try:
                if h is not None and not row["reduced"]:
                    row["legacy"] = row["pose"].copy()
                else:
                    row["legacy"] = test_pose(
                        s, case, case.fit(legacy=True)[0], req, qstar, "legacy", raw
                    )
            except ERRORS as exc:
                row["legacy"] = {"error": str(exc)}
            for name, d in plans.items():
                row[name] = move(s, case, h, d, (E, delta, turn), name, raw)
        except ERRORS as exc:
            row["error"] = str(exc)
    for name in (*METHODS, "pose", "legacy"):
        item = row.setdefault(name, {})
        item["pass"] = bool(
            item.get("delivered")
            and (name not in METHODS or item["lift_ok"])
            and tt is None
        )
    np.savez(out / f"{seed}.npz", **raw)
    dest = out / f"{seed}.json"
    dest.with_suffix(".tmp").write_text(json.dumps(row, allow_nan=False))
    dest.with_suffix(".tmp").replace(dest)
    return [
        seed,
        row.get("rank"),
        row["pose"]["pass"],
        row["open"]["pass"],
        row.get("error"),
    ]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--jobs", type=int, default=3)
    args = ap.parse_args()
    out = args.folder
    out.mkdir(parents=True, exist_ok=True)
    jobs = [
        (i, out) for i, (s, _) in enumerate(TRIALS) if not (out / f"{s}.json").exists()
    ]
    with ProcessPoolExecutor(args.jobs) as pool:
        for data in pool.map(trial, jobs):
            print(*data, flush=True)
    rows = [json.loads((out / f"{s}.json").read_text()) for s, _ in TRIALS]
    (out / "scores.json").write_text(json.dumps(rows, indent=2, allow_nan=False) + "\n")
