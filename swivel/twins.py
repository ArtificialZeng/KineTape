"""Change only the contact selector. Run the identical controller on six worlds."""

import copy
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from stranger.batch import dump
from tray.bench import SETTLE
from tray.policy import locate, path

from .bench import branch, sample
from .design import common
from .motion import shift
from .pickup import pickup
from .plant import Bearing

SEED = 119505
ARM = 7


class Parallel(Bearing):
    others = ()

    def step(self, u):
        super().step(u)
        for b in self.others:
            b.step(u)
            assert np.array_equal(self.d.qpos, b.d.qpos)
            assert np.array_equal(self.d.qvel, b.d.qvel)

    def sense(self, u):
        q, f = super().sense(u)
        for b in self.others:
            z, v = b.sense(u)
            assert np.array_equal(z, q) and np.array_equal(v, f)
        return q, f

    def raw(self):
        point = super().raw()
        for b in self.others:
            mj.mj_forward(b.m, b.d)
            assert np.array_equal(point[self.target], b.raw()[b.target])
        return point

    def deposit(self):
        self.others = ()
        super().deposit()


def receive(template, b, packet, law, tare):
    """Join the common controller history just before deposit."""
    s = copy.deepcopy(template)
    a = s.b
    a.p, a.m, a.d = b, b.m, b.d
    a.plate, a.block = b.plate, b.block
    a.trace = b.trace
    a.ticks -= SETTLE
    for history in (s.q, s.u, a.allq, a.allu):
        del history[-SETTLE:]
    a.rest = packet["reach_q"][-1]
    q, u = packet["approach_q"][:, a.ix], packet["approach_u"][:, a.ix]
    hold = path(law.body, a.n, law.theta, q[-1], b.goal, 0.9, v0=law.terminal(q, u))
    b.deposit()
    s.execute(hold, SETTLE, len(hold.u))
    Q, U = s.packet()
    first = locate(law.body, a.n, law.theta, Q, U - tare)
    plan = path(law.body, a.n, law.theta, s.q[-1], b.destination, 3.6, v0=np.zeros(a.n))
    a.rest = a.allq[-1].copy()
    b.start_readout()
    return s, first, plan


def run(root):
    b = Parallel(root, ARM, SEED, 0)
    others = [Bearing(root, ARM, SEED, k) for k in range(1, 6)]
    b.others = others
    core, packet = {}, {}
    session, law, initial, motion, tare = pickup(b, SEED, core, packet)
    worlds = []
    record = {
        "seed": SEED,
        "arm": ARM,
        "empty_ticks": b.ticks - SETTLE,
        "equal": True,
        "ports": core["off"],
        "order": core["order"],
        "turn": b.angle,
        "worlds": worlds,
    }
    for plant in [b, *others]:
        if plant is b:
            s, first, plan = copy.deepcopy(session), initial, motion
        else:
            s, first, plan = receive(session, plant, packet, law, tare)
        a = s.b
        a.begin = len(s.u)
        a.origin0 = a.ticks
        out = {
            "output": plant.wheel,
            "ratio": plant.gain[plant.wheel],
            "branches": {},
            "off": core["off"],
            "readings": [],
        }
        x = np.full(len(out["off"]), common(plant.angle))
        shift(s, plan, x * 0.0, x, 1440, 0.45)
        history = []
        sample(s, law, first, tare, x, history, out["readings"], packet, "first")
        branch(s, plan, law, first, tare, history, out, packet, "active")
        worlds.append(out)
    return record


if __name__ == "__main__":
    print(dump(run(Path(sys.argv[1]))))
