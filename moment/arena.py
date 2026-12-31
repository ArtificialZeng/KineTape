"""Move arbitrarily mounted markers, then change gravity after commitment."""

import copy

import mujoco as mj
import numpy as np

from stranger.batch import fork
from stranger.sense import Limits
from stranger.sim import Bench, mount, unit

from .law import CAP, GRAVITY, UP, Contract, Navigator, law


def arbitrary(seed, n, shape):
    m, idx, g, s, tips, target, truth = mount(seed, n, shape)
    rng = np.random.default_rng(17123 * seed)
    offset = unit(rng, n) * rng.uniform(0.022, 0.064, (n, 1))
    m.site_pos[s] += offset
    m.dof_damping[:] *= rng.uniform(0.80, 1.16, n)
    m.dof_armature[:] *= rng.uniform(0.55, 1.62, n)
    m.body_inertia[1:] *= rng.uniform(0.5, 1.75, (n, 1))
    mj.mj_setConst(m, mj.MjData(m))
    truth["offset"] = offset
    truth["theta"] = np.r_[
        truth["mass"], (-truth["mass"][:, None] * offset).ravel(), truth["stiff"]
    ]
    return m, idx, g, s, tips, target, truth


class Arena(Bench):
    factory = staticmethod(arbitrary)

    def up(self, z):
        self.m.opt.gravity[:] = -GRAVITY * z

    def truth_table(self, q):
        # Scoring only. Gravity enters affinely. The zero-gravity row isolates
        # the motor springs and three differences give every direction.
        self.up(np.zeros(3))
        bias = self.exact(q)[1]
        cols = []
        for vec in np.eye(3):
            self.up(vec)
            cols.append(self.exact(q)[1] - bias)
        self.up(UP)
        return np.array([bias, *cols])


def worst_direction(delta):
    length = np.linalg.norm(delta[1:], axis=0)
    worst = abs(delta[0]) + length
    i = int(worst.argmax())
    z = delta[1:, i] / length[i] if length[i] > 0 else UP.copy()
    if delta[0, i] < 0:
        z = -z
    return z, worst


def evaluate(b, pi, contract):
    q = contract.q
    exact = b.truth_table(q)
    z, error = worst_direction(contract.chart - exact)
    p, vertical = b.exact(q)
    table = contract.chart
    modeled = pi.fit
    F, _ = law(pi.body, q, pi.body.forward(q))
    prior = F @ modeled.mid
    n = b.n
    low, high, _ = modeled.intervals(np.eye(5 * n)[:n])
    # Reach the specified marker positions with ordinary gravity. Freeze
    # estimates, change gravity once, issue the declared affine command.
    b.move(q, contract.holding(UP))
    b.up(z)
    applied = contract.holding(z)
    actual = np.r_[1.0, z] @ exact
    unadapted = b.coast(contract.holding(UP))
    initial = b.coast(np.r_[1.0, z] @ prior)
    result = b.coast(applied, True)
    emax = float(error.max())
    slack = float((contract.radius - error).min())
    return {
        "nominal": b.metric(p),
        "q": q,
        "up": z,
        "constant": table[0],
        "coefficients": table[1:],
        "radius": contract.radius,
        "error": error,
        "audit": exact,
        "max_error": emax,
        "slack": slack,
        "mass_lo": low,
        "mass_hi": high,
        "prior": initial,
        "unchanged": unadapted,
        "held": result,
        "vertical_error": max(abs(contract.holding(UP) - vertical)),
        "attained": bool(
            np.isclose(max(abs(applied - actual)), emax, rtol=1e-7, atol=1e-10)
        ),
        "valid": bool(
            emax <= CAP
            and slack >= -1e-8
            and b.metric(p) <= contract.reach + 1e-8
            and result["worst_goal"] <= b.limits.reach
            and b.maxq <= 1.05
            and b.peak <= 85.0
        ),
    }


def trial(seed, n, shape, modes=("active", "fixed", "cycle"), max_reads=9):
    b = Arena(seed, n, shape, Limits())
    pi = Navigator(b.sample(), b.goal.tips, b.goal.points, b.limits)
    # Reuse the common two movements and all their measured packets.
    try:
        for _ in range(2):
            packet = b.move(pi.choose())
            packet.up = UP
            pi.frames.append(packet)
    except (ValueError, RuntimeError) as exc:
        return {
            name: {
                "seed": seed,
                "n": n,
                "shape": shape,
                "stop": str(exc),
                "passed": False,
                "reads": len(pi.frames),
            }
            for name in modes
        }
    cases = {}
    for mode in modes:
        x = fork(b)
        x.m = copy.copy(b.m)
        player = copy.deepcopy(pi)
        player.mode = mode
        cases[mode] = continuation(x, player, max_reads)
    return cases


def vertical_trial(b, pi):
    # Shorter task on a clone, only physical vertical holding is requested.
    q = pi.last.q
    if pi.last.reach > b.limits.reach:
        return None
    F, d = law(pi.body, q, pi.body.forward(q))
    lo, hi, _ = pi.fit.intervals(F[0] + F[3])
    r = (hi - lo) / 2 + d
    if r.max() > CAP:
        return None
    v = fork(b)
    u = (lo + hi) / 2
    p, truth = v.exact(q)
    err = abs(u - truth)
    try:
        v.move(q, u)
        test = v.coast(u, True)
    except RuntimeError as exc:
        return {"stop": str(exc), "reads": len(pi.frames), "passed": False}
    return {
        "stop": "committed",
        "reads": len(pi.frames),
        "q": q,
        "feed": u,
        "bound": r,
        "error": err,
        "held": test,
        "seconds": v.d.time,
        "passed": bool(
            np.all(err <= r + 1e-8)
            and v.metric(p) <= pi.last.reach + 1e-8
            and test["worst_goal"] <= b.limits.reach
            and v.worst_static <= v.limits.hold
            and v.maxq <= 1.05
            and v.peak <= 85.0
            and set(pi.body.labels) == set(v.truth["edges"])
        ),
    }


def continuation(b, pi, max_reads):
    seed, n, shape = b.seed, b.n, b.shape
    trace = []
    out = {
        "seed": seed,
        "n": n,
        "shape": shape,
        "passed": False,
        "bounds": trace,
        "stop": "budget",
    }
    try:
        while True:
            motion = pi.choose()
            if hasattr(pi, "last"):
                trace.append([len(pi.frames), pi.last.radius.max(), pi.last.reach])
                if pi.mode == "fixed" and "vertical" not in out:
                    simpler = vertical_trial(b, pi)
                    if simpler is not None:
                        out["vertical"] = simpler
            if isinstance(motion, Contract):
                out["test"] = evaluate(b, pi, motion)
                out["stop"] = "committed"
                break
            if len(pi.frames) >= max_reads:
                break
            b.up(pi.next_up)
            packet = b.move(motion)
            packet.up = pi.next_up
            pi.frames.append(packet)
    except (ValueError, RuntimeError) as exc:
        out["stop"] = str(exc)
    out.update(
        reads=len(pi.frames),
        identified=pi.count,
        seconds=b.d.time,
        static_error=b.worst_static,
        work=b.work,
        travel=b.travel,
        positions=b.goal.points,
        tips=b.goal.tips,
        start=vars(pi.f0),
        inputs=[vars(x) for x in pi.frames],
        truth=b.truth,
        movement=b.movement,
    )
    if pi.fit is not None:
        theta = b.truth["theta"]
        out["ratio"] = float(np.max(abs(pi.fit.X @ theta - pi.fit.y) / pi.fit.d))
        out["graph"] = set(pi.body.labels) == set(b.truth["edges"])
        out["passed"] = bool(
            out["stop"] == "committed"
            and out["test"]["valid"]
            and out["test"]["attained"]
            and out["graph"]
            and b.worst_static <= b.limits.hold
            and out["ratio"] <= 1
        )
    return out
