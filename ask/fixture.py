"""A purpose-built free plate with two balanced support triangles per station."""

import itertools

import mujoco as mj
import numpy as np

from carried.batch import safe
from carried.trial import D, H, Meter, smooth
from carried.trial import M as TIP_MASS
from relay.experiment import DT
from transfer.trial import LEG

from .plant import SLOT, START, TOTAL, Plant
from .policy import ERR_U, ERR_X, HEIGHT, force_noise
from .route import CENTERS, DELTA, TOL, WEIGHT, M, P, Q, choose, route, scores

G0 = 1.8
X0 = 1.0
Y = 0.125


def geometry(q_table=Q):
    # Per station, two fallback contacts, two test contacts and a passive mate.
    xy = [(0.0, Y), (0.02, Y)]
    ground = [G0, G0]
    for a, q in zip(P, q_table, strict=True):
        y = -Y * a / (WEIGHT - a)
        xy.extend([(x, y) for x in [-0.185, 0.185, -0.15, 0.15, -0.13]])
        b = q - (WEIGHT - a) / 2
        ground.extend([b, 2.0, b - X0, 2.0, b - X0])
    for r in [0.199, 0.209]:
        xy.extend(itertools.product((-r, r), repeat=2))
        ground.extend([3.6] * 4)
    return np.asarray(xy), np.asarray(ground) / HEIGHT


def adapter(g, x, q_table=Q):
    xy, anchors = geometry(q_table)
    tips = np.r_[0, 4 + np.arange(M) * 5]
    mates = tips + np.r_[1, np.full(M, 2)]
    weights = np.r_[g - G0, x + X0] / HEIGHT
    seg = []
    for i, ((a, b), k) in enumerate(zip(xy, anchors, strict=True)):
        seg.append(
            f'<body pos="{a} {b} 0" gravcomp="1"><joint name="p{i}" type="slide" axis="0 0 1" damping="8" stiffness="{k}"/><geom type="sphere" pos="0 0 .006" size=".003" mass=".034" contype="1" conaffinity="2"/></body>'
        )
    links = "".join(
        f'<fixed stiffness="{w}"><joint joint="p{i}" coef="1"/><joint joint="p{j}" coef="-1"/></fixed>'
        for i, j, w in zip(tips, mates, weights, strict=True)
    )
    motors = "".join(f'<motor joint="p{i}"/>' for i in range(len(xy)))
    r = 0.22
    a = 1.2 * (r * r + 0.012**2) / 3
    c = 2 * 1.2 * r * r / 3
    plate = f'<body pos="0 0 .021"><freejoint/><inertial pos="0 0 0" mass="1.2" diaginertia="{a} {a} {c}"/><geom type="box" size="{r} {r} .012" contype="2" conaffinity="1"/></body>'
    xml = f'<mujoco><option timestep=".001" integrator="implicitfast" cone="elliptic" tolerance="1e-11"/><default><geom friction=".6 .005 .0001" solref=".004 1" solimp=".995 .999 .001"/></default><worldbody>{"".join(seg)}{plate}</worldbody><tendon>{links}</tendon><actuator>{motors}</actuator></mujoco>'
    return mj.MjModel.from_xml_string(xml), xy, anchors, tips, mates


def terminal(station, test, n):
    load = np.zeros(n)
    load[0] = P[station]
    i = 2 + 5 * station + 2 * int(test)
    load[i : i + 2] = (WEIGHT - P[station]) / 2
    return load


class Fixture(Plant):
    def __init__(self, g, x, seed, q_table=Q):
        self.m, xy, self.anchors, self.tips, self.partners = adapter(g, x, q_table)
        self.n = n = len(xy)
        self.b = np.arange(n) < n - 4
        self.p = np.zeros(n)
        self.p[-4:] = WEIGHT / 4
        self.next_p = np.zeros(n)
        self.next_p[:-8] = 0.04
        C = np.vstack((np.ones(n), xy.T))
        self.next_p[-8:-4] = np.linalg.lstsq(
            C[:, -8:-4], np.array([WEIGHT, 0.0, 0.0]) - C @ self.next_p, rcond=None
        )[0]
        assert self.next_p[self.b].min() > 0
        self.early = np.zeros(n, dtype=bool)
        self.d = mj.MjData(self.m)
        self.x = H * (~self.b)
        self.v = np.zeros(n)
        self.mem = (self.anchors - 200.0) * self.x
        self.d.qpos[:n] = self.x
        self.d.qpos[n + 2] = 0.021 + H - 2e-6
        self.pos = [self.x.copy()]
        self.ctrl = []
        self.tick = self.bad = 0
        self.work = self.path = self.max_speed = 0.0
        self.meter = Meter(n)
        rng = np.random.default_rng(seed)
        self.noise = rng.uniform(-ERR_X, ERR_X, (TOTAL + 1, n))
        self.effort = rng.uniform(-ERR_U, ERR_U, (2, n))
        self.run(START)

    def sense(self, slot, ix):
        start = START + SLOT * slot
        active = self.tips[ix]
        for _ in range(SLOT):
            self.step(active, start)
        self.early[active] = True
        X, U = self.read(self.tick, slot, ix)
        gap = X[active] - X[self.partners[ix]]
        if gap.min() <= 0:
            raise ValueError("positive gap required")
        f = HEIGHT * (U[active] - self.anchors[active] * X[active]) / gap
        # The ground plus twice the link weight is below the generic force
        # error budget even for the most heavily coupled gate.
        err = HEIGHT * force_noise() / (H * gap)
        return f, err

    def execute(self, pick, estimate, obs):
        quality = self.finish()
        load = terminal(*pick, self.n)
        drive = load > 0
        # Unmeasured links have identically zero reference strain. Compute
        # all feedforward commands using only the readings that matter.
        coeff = np.zeros(len(self.tips))
        coeff[0] = (estimate - G0) / HEIGHT
        if pick[1]:
            coeff[1 + pick[0]] = (obs[pick[0]] + X0) / HEIGHT
        meter = Meter(self.n)
        x = H * self.b
        v = np.zeros(self.n)
        z = H
        vz = 0.0
        p = self.next_p
        matches = []
        for k, (goal, h) in enumerate(
            [(x, H), (H * drive, H), (HEIGHT * drive, HEIGHT), (HEIGHT * drive, HEIGHT)]
        ):
            start = x
            level = z
            for j in range(1, LEG + 1):
                s = smooth(j / LEG)
                y = start + s * (goal - start)
                nv = (y - x) / DT
                zz = level + s * (h - level)
                nz = (zz - z) / DT
                pressure = (p + s * (load - p)) * (1 + (nz - vz) / DT / 9.81)
                u = self.anchors * x + pressure + D * nv + TIP_MASS * (nv - v) / DT
                strain = x[self.tips] - x[self.partners]
                if np.any(strain[coeff == 0] != 0.0):
                    raise ValueError("requested force depends on unread link")
                u[self.tips] += strain * coeff
                u[self.partners] -= strain * coeff
                u += 28000 * (x - self.d.qpos[: self.n]) + 34 * (
                    v - self.d.qvel[: self.n]
                )
                meter.step(self.m, self.d, u)
                meter.rows[-1][1] -= 1000 * (zz - H)
                x, v, z, vz = y, nv, zz, nz
            p = load
            if k:
                matches.append(meter.ids == set(np.flatnonzero(drive)))
        if self.d.warning.number.any() or not np.isfinite(self.d.qpos).all():
            raise RuntimeError("solver")
        outcome = meter.metrics()
        outcome.update(
            matches=matches, held_N=float(np.mean(np.array(meter.rows)[-50:, 4]))
        )
        success = bool(
            safe(quality)
            and quality["matched"]
            and not quality["contaminated"]
            and safe(outcome)
            and all(outcome["matches"])
        )
        return {"exchange": quality, "delivery": outcome, "passed": success}


def simulate(g, x, seed):
    z = Fixture(g, x, seed)
    gate, rad = z.sense(0, [0])
    estimate = float(np.clip(gate[0] + G0, CENTERS[0], CENTERS[-1]))
    k, test = route(estimate)
    common = z.save()
    actual = scores(g, x)
    row = {
        "g": float(g),
        "x": x.tolist(),
        "estimate": estimate,
        "seed": seed,
        "routed": test,
        "best_N": actual.min(),
        "arms": {},
    }
    for name, ix in [
        ("route", [] if test is None else [test]),
        ("all", list(range(M))),
    ]:
        z.restore(common)
        bound = float(rad[0])
        error = abs(estimate - g)
        obs = {}
        if ix:
            f, e = z.sense(1, np.array(ix) + 1)
            obs = dict(zip(ix, np.clip(f - X0, -DELTA, DELTA).tolist(), strict=True))
            bound = max(bound, float(e.max()))
            error = max(error, max(abs(obs[i] - x[i]) for i in ix))
        if name == "route":
            pick = choose(estimate, k, test, obs.get(test))
        else:
            a = scores(estimate, np.array(list(obs.values())))
            i, j = np.unravel_index(a.argmin(), a.shape)
            pick = int(i), bool(j)
        result = z.execute(pick, estimate, obs)
        result.update(
            queries=1 + len(ix),
            pick=pick,
            obs=obs,
            bound_N=2 * bound,
            worst_read_error_N=error,
            excess_N=actual[pick[0], int(pick[1])] - actual.min(),
            certified=2 * bound <= TOL,
        )
        row["arms"][name] = result
    return row
