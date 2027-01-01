"""One prefix and two goals. Use the analytically indistinguishable machines of #29."""

import json
import sys
from pathlib import Path

import numpy as np

from screw.order import diff
from screw.study import native
from screw.twins import Twin

from .action import design
from .drive import Station, transit
from .identify import bound
from .plan import execute
from .slabs import compact


def demonstrate(dest=None):
    machines = [Twin(False), Twin(True)]
    prefixes = []
    origin = np.zeros(3)
    cap = 0.001
    for rig in machines:
        rig.noise = cap
        _, X0, y = transit(rig, np.array([-0.22, 0.14, 0.15]), origin, 2.4, 800, False)
        _, X, z = transit(rig, origin, np.array([0.14, -0.18, 0.11]), 1.2, 800, True)
        prefixes.append((y, z))
    # The controller gets exactly the same readings on all four branches.
    y0, z0 = prefixes[0]
    arc = []
    body = bound(X0, y0, X, z0, cap, arc)
    goals = [machines[0].pose(np.array([0.044, 0.046, 0.035, 0.012])), machines[0].goal]
    out = {
        "difference": max(abs(y - y0).max(), abs(z - z0).max()),
        "samples": [len(y), len(z)],
        "cap": cap,
        "tasks": [],
    }
    raw = {"empty": y0, "loaded": z0, "X0": X0, "X": X, **compact(arc)}
    for i, goal in enumerate(goals):
        plan = design(body, goal, cap)
        task = {
            "target": goal,
            "direct": plan.direct,
            "before": len(plan.orders),
            "first": plan.first,
            "up": plan.up,
            "machines": [],
        }
        for j, r in enumerate(machines):
            station = Station(r, plan.up)
            obs = {}
            hold, ok = execute(station, body, plan, goal, cap, obs)

            def measure(q, r=r, goal=goal):
                d = diff(r.pose(q), goal)
                return [0.15 * np.linalg.norm(d[:3]), np.linalg.norm(d[3:])]

            errors = np.max([measure(q) for q in hold], axis=0)
            obs.update(actual=errors, track_ok=ok, initial=measure(np.zeros(4)))
            task["machines"].append(obs)
            raw[f"hold_{i}_{j}"] = hold
        out["tasks"].append(task)
    if dest:
        np.savez_compressed(dest / "twins.npz", **raw)
    return out


if __name__ == "__main__":
    print(
        json.dumps(
            demonstrate(Path(sys.argv[1]) if len(sys.argv) > 1 else None),
            default=native,
            indent=1,
            allow_nan=False,
        )
    )
