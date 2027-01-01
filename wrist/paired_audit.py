"""Replay all distinct continuations from the same measured pickup."""

import sys
from pathlib import Path

import numpy as np

from fulcrum.audit import identify, same

from .audit import replay
from .paired_score import METHODS, record
from .pairs import revise
from .score import ROOT, load


def audit(path):
    counts = np.zeros(3, dtype=int)
    for d in load(ROOT / "paired"):
        with np.load(path / f"{d['seed']}.npz", allow_pickle=False) as p:
            if not d["policies"]:
                assert "failure" in d
                continue
            body, initial = identify(d, p)
            for method in METHODS:
                entry = record(d, method)
                if not entry["reads"]:
                    assert entry["failure"]
                    continue
                current = {k: p[k] for k in ("approach_q", "approach_u", "empty_u")}
                current.update(
                    {
                        k[len(method) + 1 :]: p[k]
                        for k in p.files
                        if k.startswith(method + "_")
                    }
                )
                same(current["q0"], p["original_q0"])
                same(current["u0"], p["original_u0"])
                if method == "original":
                    fit = body, initial
                else:
                    law, first = revise(method, body, d["ports"], d["off"], p)
                    same(first.mass, entry["estimate"])
                    same(first.local, entry["local"])
                    fit = law.body, first
                counts += np.array([1, *replay(entry, current, fit)])
    return tuple(map(int, counts))


if __name__ == "__main__":
    print(audit(Path(sys.argv[1])), "branches, readings, commands")
