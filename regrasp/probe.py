"""After commitment, replay independent home-state interventions. No feedback."""

import numpy as np

from spindle.policy import Wait, ancestry

from .plant import Pair
from .world import desired


def experiment(m, site, u):
    m.other = site
    m.shift = m.v * ancestry(m.parent)[site]
    m.tick = 1
    m.latch()
    m.grip()
    m.move(u)
    _, _, x, y = m.record[-1]
    return x, y - m.p


def challenge(row, body, packet):
    goal = 0.020 * np.exp(
        1j * np.random.default_rng(row["seed"] + 774).uniform(-np.pi, np.pi)
    )
    row["challenge"] = [goal.real, goal.imag]
    used = row["other_ref"] if "loss" in row["exchange"] else -1
    excluded = {used}
    tasks = []
    for site in range(row["n"]):
        if site in excluded:
            continue
        record = {"site": site}
        tasks.append(record)
        if body is not None:
            evaluate(record, row, body, goal, packet)
    row["unseen"] = tasks


def evaluate(result, row, body, goal, packet):
    site = result["site"]

    def assess(name, u, ref):
        m = Pair(row["seed"], row["kind"], row["noise"], row["layout"], row["mode"])
        x, z = experiment(m, site, u)
        err = float(max(abs(z - desired(goal))))
        yaw = float(max(abs(x[:, 0] - ref)))
        result[name] = {
            "error": err,
            "yaw": yaw,
            "success": err <= 0.001 and yaw <= 0.006,
        }
        if name == "active":
            result[name]["slide"] = float(np.max(abs(x[:, 1:] - prediction[:, 1:])))
        packet[f"{name}_{site}"] = np.column_stack([x[:, 0], z.real, z.imag]).astype(
            "f4"
        )

    try:
        u, pose, prediction = body.route(site, goal)
        packet[f"u_{site}"] = u
        packet[f"forecast_{site}"] = prediction.astype("f4")
        assess("active", u, prediction[:, 0])
        assess("pose", pose, prediction[:, 0])
    except Wait as e:
        result["reason"] = str(e)
    try:
        first, _, pred = body.route(-1, goal)
        assess("original", first, pred[:, 0])
    except Wait as e:
        result["original_reason"] = str(e)
    try:
        fixed, _ = body.invert(site, goal)
        assess("fixed", fixed, 0.0)
    except Wait as e:
        result["fixed_reason"] = str(e)
