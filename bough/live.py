"""Forward dynamics on every motor after the single-port drive intervals."""

import mujoco as mj
import numpy as np

from fingertip.bench import acquire
from glide.drive import DT, LIMIT
from reach.flow import Sensitivity, reach, segment


class Part:
    def __init__(self, plant, vis, rest, t):
        self.p = plant
        self.ix = np.array(vis)
        self.rest = rest
        self.n = len(vis)
        self.ticks = 0
        self.positions = [rest[self.ix].copy()]
        self.efforts = []
        self.allq = [rest.copy()]
        self.allu = []
        self.target = self.p.target
        self.destination = plant.destination
        self.impact = plant.impact
        self.hit = plant.hit
        self.mass = plant.mass
        self.block = plant.block
        self.plate = plant.plate
        self.m = plant.m
        self.d = plant.d
        self.time0 = t
        self.aux = None
        self.hide = np.ones(len(rest), bool)
        self.hide[self.ix] = False
        self.trace = []
        self.p.ticks = round(t / DT)
        self.p.trace = self.trace
        mj.mj_forward(self.m, self.d)

    def raw(self):
        return self.p.raw()

    def step(self, u):
        old = self.allq[-2] if self.ticks else self.allq[-1]
        now = self.allq[-1]
        p = self.rest
        v = 0.0
        if self.aux is not None:
            shift, v = self.aux((self.ticks - self.origin) * DT)
            p = p + shift
        sent = np.clip(5300 * (p - now) + 165 * (v - (now - old) / DT), -LIMIT, LIMIT)
        sent[self.ix] = u
        self.p.step(sent)
        self.ticks += 1
        q, f = self.p.sense(sent)
        self.allq.append(q)
        self.allu.append(f)

    def sense(self, u):
        return self.allq[-1][self.ix], self.allu[-1][self.ix]

    def motion(self, action, sec):
        for _ in range(round(sec / DT)):
            p, v = action(self.ticks * DT)
            q = self.positions[-1]
            vel = (q - self.positions[-2]) / DT if self.ticks else 0.0
            u = np.clip(5300 * (p - q) + 165 * (v - vel), -LIMIT, LIMIT)
            self.step(u)
            a, b = self.sense(u)
            self.positions.append(a)
            self.efforts.append(b)
        mj.mj_forward(self.m, self.d)


def approach(a, identity, seed, out):
    goal = a.p.goal.copy()
    drop = a.destination.copy()
    gen = np.random.default_rng(1049 * seed)
    z = [a.raw()[a.target] + gen.uniform(-5e-5, 5e-5, 3)]
    start = a.positions[0].copy()
    attempts = out["attempts"] = []
    try:
        sense = Sensitivity(identity.guesses[0], identity.z, goal, drop)
    except ValueError:
        sense = None
    for j in range(32):
        end = reach(np.array(a.positions[::40]), np.array(z), goal, drop, j, sense)
        wave = segment(start, end, a.ticks * DT, 0.08)
        acquire(a, z, gen, wave, 4)
        if sense is not None:
            sense.update(np.array(a.positions[::40][-4:]))
        start = end
        if j + 1 not in [12, 20, 32]:
            continue
        q, u = np.array(a.positions), np.array(a.efforts)
        body, law, sense, d = identity.update(q, u, np.asarray(z), goal, drop)
        attempts.append(d)
        if d["ready"]:
            break
    out.update(
        ready=d["ready"],
        order=d["order"],
        parents=d["parents"],
        w=body.w,
        v=body.v,
        home=body.start.p[-1],
    )
    return body, law, np.array(z)
