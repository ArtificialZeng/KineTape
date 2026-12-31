"""Replay one policy from recorded sensor packets. No simulator import."""

import json
import sys
from pathlib import Path

import numpy as np

from .inflight import Moving
from .policy import Policy
from .sense import Frame, Limits


def read_packet(d):
    cls = Moving if "velocity" in d else Frame
    return cls(**{k: None if x is None else np.asarray(x) for k, x in d.items()})


def decide(observations, limits):
    """Use only the packet stream. No task seed, topology, or physics parameters."""
    tips = np.asarray(observations["tips"])
    goal = np.asarray(observations["goal"])
    pi = Policy(read_packet(observations["rest"]), tips, goal, limits)
    actions = []
    for packet in observations["samples"]:
        action = pi.next()
        if action.command is None or action.feed is not None:
            raise ValueError("unexpected data after stop")
        actions.append(action)
        pi.frames.append(read_packet(packet))
    actions.append(pi.next())
    return pi, actions


def record(seed):
    filename = "inflight" if seed >= 85000 else "episodes"
    path = Path(__file__).parent / "data" / (filename + ".jsonl")
    for line in path.open():
        d = json.loads(line)
        if d["seed"] == seed:
            return d
    raise KeyError(seed)


if __name__ == "__main__":
    row = record(int(sys.argv[1]))
    scale = 10 if row["noise"] == 10 else 1
    obs = row["active"]["observations"]
    pi, actions = decide(obs, Limits(rho=2e-6 * scale, alpha=1e-6 * scale))
    for j, a in enumerate(actions):
        print(j, a.info["phase"], a.info.get("bound", ""))
    if pi.body is not None:
        print("Inferred (parent, marker, motor, type)", pi.body.labels)
    if pi.fit is not None:
        low, high, _ = pi.fit.intervals(np.eye(2 * pi.n))
        print("Mass intervals in kg")
        print(np.column_stack((low[: pi.n], high[: pi.n])))
    print("Terminal motor targets", actions[-1].command)
    print("Holding command", actions[-1].feed)
