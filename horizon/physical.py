"""Run the support of the two extremal laws in a contact-enabled 64-cart world."""

import json
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from benchmarks.probe_native import cross_contacts, owners, world

from .plant import DATA, DRIVE, HORIZON, PERIOD, X0, N
from .separation import extremal, first


def replay(path, base=None):
    model = world(N)
    owner = owners(model, N)
    with np.load(DATA / "plant.npz") as z:
        h, q0, v0, warm = z["contact"], z["q"][0, 0], z["v"], z["warm"]
    previous = {}
    if base is None:
        low, high = extremal(h, 8)
    else:
        original = json.loads(Path(base).read_text())
        previous = {tuple(x["plan"]): x for rows in original.values() for x in rows}

        def changed(law):
            return [[row["plan"][0], 0, *row["plan"][2:]] for row in original[law]]

        low, high = changed("low"), changed("high")

    def trial(plan):
        d = mj.MjData(model)
        q = d.qpos.reshape(N, 9)
        q[:] = q0
        q[:, 0] += X0
        d.qvel.reshape(N, 8)[:] = v0
        d.qacc_warmstart.reshape(N, 8)[:] = warm
        d.ctrl[:] = DRIVE
        stop = PERIOD * np.array(plan)
        t_hit = -1
        edge = None
        for t in range(HORIZON + 1):
            if t == HORIZON:
                mj.mj_forward(model, d)
            else:
                d.ctrl.reshape(N, 2)[stop == t] = 0.0
                mj.mj_step(model, d)
            if cross_contacts(d, owner):
                t_hit = t
                edge = sorted(
                    next(
                        [int(a), int(b)]
                        for a, b in owner[d.contact.geom]
                        if a >= 0 and b >= 0 and a != b
                    )
                )
                break
        if d.warning.number.any():
            raise ValueError("solver")
        return dict(plan=plan, table=first(h, plan), native=t_hit, first_pair=edge)

    # One forward evaluation per distinct physical input.
    records = {tuple(p): None for p in low + high}
    for p in records:
        records[p] = previous[p] if p in previous else trial(list(p))
    print("new inputs", len(records.keys() - previous.keys()))
    out = {
        name: [records[tuple(p)] for p in rows]
        for name, rows in [("low", low), ("high", high)]
    }
    Path(path).write_text(json.dumps(out, separators=(",", ":")) + "\n")
    for name, rows in out.items():
        print(name, [(r["table"], r["native"]) for r in rows])


if __name__ == "__main__":
    replay(*sys.argv[1:])
