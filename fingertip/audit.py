"""Check the archived measurements against saved axes with no dynamics or simulator."""

import sys
from pathlib import Path

import numpy as np

from .exact import point
from .report import METHODS, load


def check(folder):
    seen = 0
    for r in load():
        for key in METHODS:
            file = folder / f"{r['seed']}-{key}.npz"
            d = r[key]
            if not file.exists() and key == "matched" and r["active"] == d:
                continue
            with np.load(file, allow_pickle=False) as data:
                allowed = {
                    "tip",
                    "pickup",
                    "destination",
                    "q",
                    "u",
                    "loaded_q",
                    "loaded_u",
                    "last_q",
                    "last_u",
                }
                assert set(data.files) <= allowed
                z = data["q"][::40]
                tip = data["tip"]
                assert len(data["u"]) + 1 == len(data["q"])
                assert len(tip) == len(z) == 111 + (len(d["attempts"]) - 1) * 70
                w, v = np.array(d["w"]), np.array(d["v"])
                c = np.cross(w, v) / np.sum(w * w, axis=1)[:, None]
                seq = d["attempts"][-1]["order"]
                # Reindex the observed port angles into base-to-tool order.
                poses = np.array(
                    [
                        point(np.array(d["home"]), range(len(seq)), w, c, q[seq])
                        for q in z
                    ]
                )
                rms = float(np.mean(np.sum((tip - poses) ** 2, axis=1)) ** 0.5)
                assert abs(rms - d["attempts"][-1]["tip"]) < 1e-10, (
                    r["seed"],
                    key,
                    rms,
                )
                seen += 1
    return seen


if __name__ == "__main__":
    print(check(Path(sys.argv[1])), "unique packets match the final tip errors")
