"""Build a bilingual offline explorer of all held-out selection trials."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .select import MASKS

HERE = Path(__file__).parent


def pack(records):
    rows = json.loads((HERE / "selection.json").read_text())
    data = {
        "masks": ["".join(map(str, S)) for S in MASKS],
        "partial": [],
        "irregular": [],
    }
    for r in rows:
        if "partial" not in r:
            continue
        with np.load(records / f"{r['seed']}.npz", allow_pickle=False) as z:
            for name in ("irregular", "partial"):
                a = r[name]
                pre = name + "_"
                b = a["choose"]
                states = z[pre + "states"]
                tail = z[pre + "choose_states"]
                if len(tail):
                    states = np.vstack((states, tail))
                Q = Rotation.from_quat(states[:, 4:8], scalar_first=True)
                T = Rotation.from_matrix(z[pre + "goal"])
                trace = np.rad2deg((T.inv() * Q).magnitude())
                cuts = z[pre + "cuts"] / 600.0
                end = len(states) - 1
                mask = "".join(str(i) for i, v in enumerate(cuts) if v >= end)
                times = (
                    np.r_[z[pre + "times"], z[pre + "choose_times"]]
                    .astype(int)
                    .tolist()
                )
                assert all(mask in family for family in b["log"]["families"])
                for suffix, score in (("choose", b), ("repeat", a["repeat"])):
                    h = z[pre + suffix + "_hold"]
                    assert len(h) == 51
                    error = np.rad2deg(
                        (
                            T.inv() * Rotation.from_quat(h[:, 4:8], scalar_first=True)
                        ).magnitude()
                    )
                    idx = cuts >= a["slots"] + score["added"]
                    ok = (
                        error.max() <= 0.25
                        and abs(h[:, 14:]).max() <= 0.001
                        and abs(h[:, 8:14][:, idx]).max() <= 0.001
                    )
                    assert (
                        ok == score["success"]
                        and abs(error.max() - score["degrees"]) < 1e-9
                    )
                data[name].append(
                    {
                        "seed": r["seed"],
                        "choices": b["log"]["families"],
                        "pair": b["log"].get("pair", []),
                        "mask": mask,
                        "before": a["before"],
                        "after": b["degrees"],
                        "ok": b["success"],
                        "control": a["repeat"]["degrees"],
                        "cost": b["added"],
                        "other": a["repeat"]["added"],
                        "cuts": [
                            [i, round(float(t), 3)]
                            for i, t in enumerate(cuts)
                            if t < end
                        ],
                        "times": times,
                        "prefix": a["slots"],
                        "trace": np.rint(1000 * trace).astype(int).tolist(),
                    }
                )
    return data


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    data = pack(p.parse_args().folder)
    template = (HERE / "template.html").read_text()
    (HERE.parent / "results/blink.html").write_text(
        template.replace("__DATA__", json.dumps(data, separators=(",", ":")))
    )
