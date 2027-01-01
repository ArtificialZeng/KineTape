"""Post-study event readout using only commanded position and encoder position/velocity."""

import argparse
import json
from pathlib import Path

import numpy as np

from .audit import scan


def inputs(qv, ref):
    # qv is time x 2 x ports. No drive effort channel enters this routine.
    q, v = qv[:-1].transpose(1, 0, 2)
    a = np.diff(qv[:, 1], axis=0) * 1000.0
    i, j = np.triu_indices(q.shape[1])
    x = np.column_stack(
        [
            np.ones(len(q)),
            q,
            v,
            a,
            (a[:, :, None] * q[:, None, :]).reshape(len(q), -1),
            v[:, i] * v[:, j],
        ]
    )
    return x, ref[:-1] - qv[1:, 0]


def learn(qv, ref):
    x, y = inputs(qv, ref)
    Q, R = np.linalg.qr(x, mode="reduced")
    co = np.linalg.solve(R, Q.T @ y)
    scale = np.percentile(np.linalg.norm(np.diff(y - x @ co, axis=0), axis=1), 99)
    return co, 1.8 * scale


def innovations(model, qv, ref):
    x, y = inputs(qv, ref)
    co, cut = model
    return np.r_[0.0, np.linalg.norm(np.diff(y - x @ co, axis=0), axis=1) / cut]


def inspect(row, folder):
    with np.load(folder / f"{row['seed']}.npz") as d:
        s = row["event"]
        log = d["load_probe"][:, :2]
        ref = d["load_references"][: len(log)]
        model = learn(log[:1760], ref[:1760])
        rec = {"seed": row["seed"]}
        for arm in ("load", "pull"):
            qv = log if arm == "load" else np.vstack([log[:s], d["pull_probe"][:, :2]])
            u = (
                ref
                if arm == "load"
                else np.vstack([ref[:s], d["pull_references"]])[: len(qv)]
            )
            signal = innovations(model, qv, u)
            alarm, t = scan(signal)
            rec[arm] = {
                "alarm": alarm,
                "estimate": t,
                "signal": np.round(signal[s - 20 : len(log) - 1], 5).tolist(),
            }
        return rec


def report(results, rows):
    shifts = [
        r["load"]["estimate"] - row["event"]
        if r["load"]["estimate"] is not None
        else None
        for r, row in zip(results, rows, strict=True)
    ]
    return {
        "not_exact": {
            str(v["seed"]): dt for dt, v in zip(shifts, rows, strict=True) if dt != 0
        },
        "pull_alarm": [r["seed"] for r in results if r["pull"]["alarm"] is not None],
        "same_alarm": sum(
            r["load"]["alarm"] == v["load"]["alarm"]
            for r, v in zip(results, rows, strict=True)
        ),
    }


if __name__ == "__main__":
    arg = argparse.ArgumentParser()
    arg.add_argument("path", type=Path)
    arg.add_argument("out", type=Path)
    args = arg.parse_args()
    data = json.loads(Path(__file__).with_name("scores.json").read_text())
    rows = [inspect(x, args.path) for x in data]
    print(json.dumps(report(rows, data), indent=2))
    args.out.write_text(json.dumps(rows, separators=(",", ":"), allow_nan=False) + "\n")
