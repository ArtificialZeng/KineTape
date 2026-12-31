"""Fork only at the first changed decision. Share all other physics."""

import copy
import sys
from pathlib import Path

import numpy as np

from glide.audit import reference
from nameless.partial import score
from stranger.batch import dump
from sweep.run import trial

from .risk import screen


class Branch:
    def __init__(self):
        self.pending = None

    def capture(self, b, body, ids, indices, forces, path):
        if self.pending is None:
            saved = copy.copy(b)
            saved.d = copy.copy(b.d)
            saved.trace = list(b.trace)
            self.pending = (saved, body, ids, indices, forces, path)

    def result(self):
        b, body, ids, indices, forces, path = self.pending
        matched, tree = score(b, indices, {"ids": ids, "edges": body.labels})
        out = {
            "commit": float(b.d.time),
            "passed": False,
            "tree": tree,
            "points": matched,
        }
        try:
            arrival, hold, _ = b.run(forces, path)
            error = float(np.max(abs(reference(b, path) - forces)))
            out.update(
                stop="open-loop",
                arrival=arrival,
                hold=hold,
                maximum=error,
                passed=bool(tree and matched and hold <= 0.002 and error <= 0.055),
            )
        except (ValueError, RuntimeError) as e:
            out["stop"] = str(e)
        return out


def paired(root, i, seed, noise):
    branch = Branch()
    r, packet = trial(root, i, seed, noise, screen=screen, on_veto=branch.capture)
    r["changed"] = branch.pending is not None
    if r["changed"]:
        r["previous"] = branch.result()
    else:
        r["previous"] = {
            k: r[k]
            for k in ["commit", "stop", "passed", "hold", "maximum", "points", "tree"]
            if k in r
        }
    return r, packet


if __name__ == "__main__":
    out = Path(sys.argv[2])
    (out / "packets").mkdir(exist_ok=True, parents=True)
    with (out / "paired.jsonl").open("w") as f:
        for i in range(8):
            for j in range(6):
                seed = 96000 + i * 6 + j
                row, packet = paired(
                    Path(sys.argv[1]), i, seed, 3e-6 if j < 3 else 5e-6
                )
                print(dump(row), file=f, flush=True)
                np.savez_compressed(out / "packets" / str(seed), **packet)
                print(
                    seed,
                    row["changed"],
                    row["previous"]["stop"],
                    row["stop"],
                    row["passed"],
                    flush=True,
                )
