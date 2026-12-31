"""Stress the frozen adaptive protocols with heterogeneous gaps and changed physics.
No errors are injected. This is not an additional in-model guarantee.
"""

import json

import numpy as np

from examples.probe_motion import run, shared_schedule

from .check import ROOT
from .controller import diagnose, load


def evaluate(v, policy):
    def trial(h):
        def sensor(t, threshold, k):
            return int((v[h, t] > threshold).sum() < k)

        return diagnose(sensor, policy)

    return [trial(h) for h in range(65)]


def simulations():
    with np.load(ROOT / "results/shared_transfer.npz") as s:
        cases = list(zip(s["gaps"], s["caps"], s["scales"]))
    for gap, cap, scale in cases:
        states, _ = run(
            shared_schedule(), gap=gap, cap=cap, scale=scale, singles=True, workers=4
        )
        v = np.empty((65, 96, 64))
        for h in range(65):
            for lane in range(8):
                q = 1 + (h - 1) % 8 if h and (h - 1) // 8 == lane else 0
                v[h, :, 8 * lane : 8 * lane + 8] = states[lane, q, 11:, :, -1]
        yield v


def main():
    policies = [load(e) for e in range(4)]
    traces = []
    for i, v in enumerate(simulations()):
        traces.append([evaluate(v, p) for p in policies])
        print("layout", i + 1, flush=True)
    labels = np.array(traces)
    report = {
        "evaluations_per_budget": len(traces) * 65,
        "clean_successes": (labels == np.arange(65)).sum((0, 2)).tolist(),
        "abstentions": (labels < 0).sum((0, 2)).tolist(),
        "answers": traces,
    }
    import sys

    with open(sys.argv[1], "w") as out:
        json.dump(report, out, separators=(",", ":"))


if __name__ == "__main__":
    main()
