"""Check the stored policy inputs and the 400 Hz evaluation traces, without a simulator."""

import sys
from pathlib import Path

import numpy as np

from .motion import HZ
from .policy import ANGLE, GUARD, POSITION, approach, steer, survey
from .report import rows


def replay(row, packet):
    obs = packet["obs"]
    tick = 0

    def read(cmd):
        nonlocal tick
        old = tick
        tick += len(cmd)
        return obs[old:tick]

    log, e, q = survey(row["n"], complex(*row["goal"]), read)
    assert tick == len(obs)
    assert [(r["state"], r["t"]) for r in log] == [
        (r["state"], r["t"]) for r in row["history"]
    ]
    if "idle" not in row:
        assert e is None
        return
    assert (
        e.tip == row["estimated_tip"] and e.parent.tolist() == row["estimated_parent"]
    )
    np.testing.assert_allclose(e.mass, row["estimated_mass"], atol=1e-6, rtol=1e-6)
    np.testing.assert_allclose(q, row["end"], atol=1e-6, rtol=1e-6)
    yaw = approach(q, tick, lambda _: row["heading"])
    for name in ["idle", "null"]:
        if name not in row:
            continue
        item = row[name]
        readings = iter(packet[name + "_yaw"])
        route = steer(
            e, q, yaw, row["target"], lambda _, it=readings: next(it), name == "idle"
        )
        assert next(readings, None) is None and len(route) == item["turns"]
        np.testing.assert_allclose(
            [r["forecast"] for r in route],
            [r["forecast"] for r in item["route"]],
            atol=1.0e-6,
        )
        angle, shift, error = packet[name + "_trace"].T.astype(float)
        end = slice(-HZ // 4, None)
        values = [max(abs(angle[end] - row["target"])), max(shift), max(error[end])]
        np.testing.assert_allclose(
            values, [item["angle"], item["peak"], item["error"]], atol=1e-6
        )
        assert (
            bool(values[0] <= ANGLE and values[1] <= GUARD and values[2] <= POSITION)
            == item["pass"]
        )
        if "after_hold" in item:
            assert (
                abs(
                    abs(float(packet[name + "_coast"][-1]) - row["target"])
                    - item["after_hold"]
                )
                < 1.0e-6
            )


if __name__ == "__main__":
    data = rows()
    for row in data:
        with np.load(
            Path(sys.argv[1]) / f"{row['seed']}.npz", allow_pickle=False
        ) as packet:
            replay(row, packet)
    print(len(data), "decisions and all saved steering scores matched")
