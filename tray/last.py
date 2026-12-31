"""Retrospective last-possible point update. Reuse matching branches."""

import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from glide.drive import DT
from stranger.batch import dump

from .bench import TEST, launch
from .compare import ROOT
from .moving import DURATION, adjust
from .policy import TOL, path
from .report import load
from .watch import CASES, CLOCK

END = CLOCK[-1]
INDEX = round(END * 0.001 / DT)


def evaluate(args):
    root, rows = args
    from copy import deepcopy

    out = []
    prefix = None
    seed = rows[0]["seed"]
    for row in rows:
        case = row["case"]
        last = row["windows"][-1]
        if last["change"] <= TOL:
            result = {**row["rules"]["nominal"], "source": "nominal"}
        elif row["rules"]["watch"]["at"] == END:
            result = {**row["rules"]["watch"], "source": "watch"}
        else:
            if prefix is None:
                prefix = launch(root, (seed - 109000) // 3, seed)
            session, body, tip, theta, first, meta, _ = prefix
            s = deepcopy(session)
            b = s.b
            if case == "late":
                b.impact = 0.93 + 0.30 * (b.impact - 0.1) / 0.36
            assert case != "quiet" or row["time"] is None
            kick = case != "quiet"
            goal = meta["destination"]
            motion = path(body, tip, theta, s.q[-1], goal, DURATION, first)
            s.execute(motion, INDEX, kick=kick)
            # Only fork if we reconstructed the archived physical observations.
            with np.load(ROOT / f"packets/{seed}.npz", allow_pickle=False) as p:
                qdiff = np.max(abs(p[case + "_q"][: INDEX + 1] - s.q[-INDEX - 1 :]))
                udiff = np.max(abs(p[case + "_u"][:INDEX] - s.u[-INDEX:]))
                if qdiff > 1e-9 or udiff > 1e-5:
                    raise RuntimeError((seed, case, qdiff, udiff))
            result = {
                "source": "new continuation",
                "at": END,
                "max_q_difference": qdiff,
                "max_u_difference": udiff,
                "passed": False,
            }
            try:
                motion = adjust(
                    body,
                    tip,
                    theta,
                    motion,
                    INDEX,
                    goal,
                    first,
                    np.array(last["local"]),
                )
                stop = len(motion.u) - 3
                s.execute(motion, stop, kick=kick, origin=INDEX)
                peak = s.execute(
                    motion, TEST + 1, stop, kick=kick, test=True, origin=INDEX
                )
                result.update(peak=peak, passed=bool(peak <= TOL and row["prefix_ok"]))
            except (ValueError, RuntimeError, np.linalg.LinAlgError) as e:
                result["error"] = str(e)
        out.append({"seed": seed, "case": case, **result})
    return out


if __name__ == "__main__":
    import sys
    from collections import Counter

    rows = load(ROOT)
    pairs = [(Path(sys.argv[1]), rows[i : i + 3]) for i in range(0, len(rows), 3)]
    with (
        ProcessPoolExecutor(max_workers=4) as pool,
        (ROOT / "last.jsonl").open("x") as f,
    ):
        for group in pool.map(evaluate, pairs):
            for item in group:
                print(dump(item), file=f, flush=True)
                print(
                    item["seed"],
                    item["case"],
                    item["source"],
                    item["passed"],
                    flush=True,
                )
    results = [
        json.loads(line) for line in (ROOT / "last.jsonl").read_text().splitlines()
    ]
    print(Counter(r["source"] for r in results))
    print([sum(r["passed"] for r in results if r["case"] == c) for c in CASES])
