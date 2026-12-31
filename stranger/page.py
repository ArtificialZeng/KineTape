"""Embed the six ten-port moving trials in a standalone browser viewer."""

import json
from pathlib import Path


def examples(root):
    for line in (root / "data/inflight.jsonl").read_text().splitlines():
        d = json.loads(line)
        if d["n"] != 10:
            continue
        a = d["active"]
        raw = json.loads((root / f"data/trace-{d['seed']}.json").read_text())
        o = a["observations"]
        yield {
            "seed": d["seed"],
            "shape": d["shape"],
            "frames": raw["frames"],
            "tips": o["tips"],
            "goal": o["goal"],
            "edges": a["labels"],
            "commit": a["probes"] * 0.285,
            "end": a["seconds"],
            "bounds": [s.get("bound") for s in a["actions"]],
            "held": a["hold"]["worst_goal"] * 1e3,
            "prior": a["prior_hold"]["worst_goal"] * 1e3,
            "lo": a["physical_lo"],
            "hi": a["physical_hi"],
        }


if __name__ == "__main__":
    root = Path(__file__).parent
    html = (root / "stage.in").read_text()
    data = list(examples(root))
    (root.parent / "results/stranger.html").write_text(
        html.replace("__DATA__", json.dumps(data, separators=(",", ":")))
    )
