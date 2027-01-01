"""Post-study audit of all constant effort resets on the recorded search prefixes."""

import argparse
import json
from pathlib import Path

import numpy as np

from .sense import Watch, features


def residuals(watch, log):
    X, y = features(log)
    z = np.linalg.norm(np.diff(y - X @ watch.coeff, axis=0), axis=1) / watch.eps
    return np.r_[0.0, z]


def scan(signal):
    """Recreate the two threshold comparisons with global sample indices."""
    for end in range(1815, len(signal) + 2, 55):
        lo = end - 87
        h = signal[lo : end - 1] > 1
        votes = np.convolve(h, np.ones(12), "valid")
        hit = np.flatnonzero(h[:-11] & (votes >= 7))
        if len(hit):
            point = int(hit[0]) + lo
            left = max(0, point - 225)
            back = np.flatnonzero(signal[left + 1 : point + 1] > 2)
            onset = left + 1 + int(back[0]) if len(back) else point
            return end, onset
    return None, None


def partition(signal, event):
    out = []
    for value in (0.0, 1.5, 3.0):
        x = signal.copy()
        x[event] = value
        alarm, t = scan(x)
        out.append([alarm - event, t - event] if alarm is not None else None)
    return out


def inspect(row, folder):
    e = row["event"]
    with np.load(folder / f"{row['seed']}.npz") as archive:
        load = archive["load_probe"]
        shadow = np.concatenate([load[:e], archive["pull_probe"]])
        watch = Watch(load[:1760])
        out = {"seed": row["seed"]}
        width = min(len(load), len(shadow)) - e - 1
        for arm, log in [("load", load), ("pull", shadow)]:
            s = residuals(watch, log)
            assert scan(s) == (row[arm]["alarm"], row[arm]["estimated"])
            out[arm] = partition(s, e)
            out[arm + "_signal"] = np.round(s[e - 20 : e + width], 5).tolist()
        states = archive.get("final_states")
        if states is not None:
            from scipy.spatial.transform import Rotation

            from plumb.rig import Machine

            r = Machine(row["seed"], row["axes"])
            start, U = r.pose(archive["switch_q"])
            wp = np.array(row["motion_mm"]) / 1000.0
            tip = Rotation.from_rotvec(
                0.65 * np.cross([0.0, 0.0, 1.0], row["v"])
            ).as_matrix()
            path = []
            for q in states[::15]:
                x, R = r.pose(q)
                path.append(
                    [*(1000 * (x - start)), *Rotation.from_matrix(R @ U.T).as_rotvec()]
                )
            out["trace"] = np.round(path, 6).tolist()
            pts, turns = zip(*(r.pose(q) for q in states[-200:]), strict=True)
            dt = 1000 * np.max(np.linalg.norm(np.array(pts) - start - wp, axis=1))
            dr = np.rad2deg(
                np.max(Rotation.from_matrix(np.array(turns) @ (tip @ U).T).magnitude())
            )
            assert np.allclose(
                [dt, dr], [row["final"]["mm"], row["final"]["deg"]], atol=1.0e-9, rtol=0
            )
        return out


def summary(rows):
    return {
        "load_triggered_by_logged_end_all_resets": sum(all(r["load"]) for r in rows),
        "load_unresolved": [r["seed"] for r in rows if not all(r["load"])],
        "load_exact_time_all_resets": sum(
            all(p is not None and p[1] == 0 for p in r["load"]) for r in rows
        ),
        "pull_quiet_all_resets": sum(not any(r["pull"]) for r in rows),
        "max_resolved_time_shift": max(abs(p[1]) for r in rows for p in r["load"] if p),
        "rescored": sum("trace" in r for r in rows),
    }


if __name__ == "__main__":
    arg = argparse.ArgumentParser()
    arg.add_argument("measurements", type=Path)
    arg.add_argument("out", type=Path)
    args = arg.parse_args()
    data = json.loads(Path(__file__).with_name("scores.json").read_text())
    records = [inspect(r, args.measurements) for r in data]
    print(json.dumps(summary(records), indent=2))
    args.out.write_text(
        json.dumps(records, allow_nan=False, separators=(",", ":")) + "\n"
    )
