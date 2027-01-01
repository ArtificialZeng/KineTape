"""Portable paired trial viewer. Render only logged outcomes."""

import json
import math
from pathlib import Path

D = Path(__file__).parent


def read(file):
    return json.loads((D / file).read_text())


def pack(table, audit):
    out = []
    for r, a in zip(read(table), read(audit), strict=True):
        assert r["seed"] == a["seed"]
        g = r.get("identified", {}).get("geometry")
        hits = (
            sum(
                x <= 1 and u <= 0.5
                for x, u in zip(g["point_mm"], g["angle_deg"], strict=True)
            )
            if g
            else None
        )
        turn = [-0.65 * r["v"][1], 0.65 * r["v"][0], 0.0]
        out.append(
            {
                "id": r["seed"],
                "n": r["n"],
                "m": r["axes"],
                "alarm": r["load"]["alarm"] - r["event"],
                "event": r["event"],
                "load": a["load_signal"],
                "pull": a["pull_signal"],
                "trace": a.get("trace"),
                "control": a.get("control"),
                "result": r["final"],
                "equal": r.get("equal", {}).get("result"),
                "commit": r["load"]["commit"],
                "passed": r["pair_pass"],
                "goal": r["motion_mm"] + turn,
                "tilt": math.degrees(math.hypot(*turn)),
                "hits": hits,
                "reason": r["load"]["stages"][-1]["reason"],
                "stages": len(r["load"]["stages"]),
                "gain": r.get("max_ratio_pct"),
            }
        )
    return out


def page():
    data = [pack("blind.json", "two_audit.json"), pack("scores.json", "audit.json")]
    return (
        (D / "template.html")
        .read_text()
        .replace("@@DATA@@", json.dumps(data, separators=(",", ":"), allow_nan=False))
    )


if __name__ == "__main__":
    (D.parent / "results" / "tare.html").write_text(page())
