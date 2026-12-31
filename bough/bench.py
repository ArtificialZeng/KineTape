"""Shared first contact and launch, then fork only when commands differ."""

import copy
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from fingertip.bench import ARMS, ERRORS
from glide.dynamics import regressor
from nameless.models import SOURCES
from stranger.batch import dump
from sweep.weak import difference
from tray.bench import SETTLE, TEST, Session
from tray.moving import DURATION, WINDOW, adjust
from tray.policy import locate, path

from .cut import ALLOW, AT, BUDGET, cut, infer
from .infer import Identity
from .live import Part, approach
from .plant import Grove
from .stroke import close, parent, strokes

START = 2000


class Scan:
    def __init__(self, n, active, omega, sign):
        self.scale = np.zeros(n)
        self.scale[active] = 0.14 * sign[: len(active)]
        self.w = np.zeros(n)
        self.w[active] = omega[: len(active)]

    def __call__(self, t):
        # Zero position and velocity at onset. Finish before the hold.
        T = 0.82
        if t >= T:
            return 0.0, 0.0
        a = np.pi * t / T
        h = np.sin(a) ** 2
        dh = np.pi * np.sin(2 * a) / T
        p = self.scale * np.sin(self.w * t)
        return h * p, dh * p + h * self.scale * self.w * np.cos(self.w * t)


def load(a, body, law, out, packet):
    q, u = np.array(a.positions), np.array(a.efforts)
    n = a.n
    theta = law.theta
    plan = path(body, n, theta, q[-1], a.p.goal, 0.9, v0=law.terminal(q, u))
    s = Session(a)
    s.execute(plan, len(plan.u) + SETTLE)
    out["pickup"] = a.p.error()
    packet["tare_q"], packet["tare_u"] = s.packet()
    # Subtract the mean effort residual at the unloaded pickup posture.
    Y = regressor(body, *difference(packet["tare_q"]))
    w = np.sin(np.pi * (np.arange(len(Y)) + 0.5) / len(Y)) ** 4
    tare = (w / w.sum()) @ (packet["tare_u"][1:] - Y @ theta)
    out["tare"] = tare
    a.p.deposit()
    s.execute(plan, SETTLE, len(plan.u))
    Q, U = s.packet()
    packet.update(loaded_q=Q, loaded_u=U)
    first = locate(body, n, theta, Q, U - tare)
    out["estimate"] = first.mass
    out["local"] = first.local
    out["location"] = np.linalg.norm(first.point - a.d.xpos[a.block, :2])
    plan = path(body, n, theta, s.q[-1], a.destination, DURATION, first)
    a.p.trace.clear()
    s.execute(plan, START, kick=True)
    return s, first, plan


def finish(s, plan, first, law, x):
    a = s.b
    theta = law.theta
    idx, origin = AT, 0
    if np.linalg.norm(x - first.local) > 0.001:
        plan = adjust(law.body, a.n, theta, plan, AT, a.destination, first, x)
        idx, origin = 0, AT
    last = len(plan.u) - 2
    s.execute(plan, last - idx - 1, idx, kick=True, origin=origin)
    error = s.execute(plan, TEST + 1, last - 1, test=True, kick=True, origin=origin)
    return error, np.asarray(a.trace)[::4]


def compare(a, h, body, law, seed, out, packet):
    s, first, plan = load(a, body, law, out, packet)
    off, depth, active, k, use, sigma = cut(body, first.mass, plan, h.vis, h.S)
    rng = np.random.default_rng(5767 * seed)
    omega = 2 * np.pi * rng.uniform(2.0, 3.5, len(a.rest))
    sign = rng.choice([-1.0, 1.0], len(a.rest))
    shuffle = np.sort(rng.choice(off, len(active), replace=False))
    weak = np.sort(off[np.argsort(h.strength[off])[: len(active)]])
    out.update(
        sufficient=bool(sigma[k] * ALLOW >= BUDGET),
        weak=weak,
        strength=h.strength,
        off=off,
        depth=depth,
        active=active,
        k=k,
        use=use,
        sigma=sigma,
        shuffle=shuffle,
        omega=omega,
        sign=sign,
    )
    branches = out["branches"] = {}
    seen = {}
    for name, mask in [
        ("cut", active),
        ("random", shuffle),
        ("weak", weak),
        ("all", off),
        ("quiet", off[:0]),
    ]:
        if tuple(mask) in seen:
            branches[name] = branches[seen[tuple(mask)]]
            continue
        seen[tuple(mask)] = name
        d = branches[name] = {"mask": mask, "packet": name}
        try:
            fork = copy.deepcopy(s)
            a2 = fork.b
            a2.aux = Scan(len(a.rest), mask, omega, sign)
            a2.origin = a2.ticks
            fork.execute(plan, AT - START, START, kick=True)
            Q = np.array(a2.allq[-WINDOW - 1 :])
            U = np.array(a2.allu[-WINDOW:])
            packet[name + "_q"] = Q
            packet[name + "_u"] = U
            x = infer(law, first, Q[:, a.ix], U[:, a.ix] - out["tare"], use)
            # Evaluator-only truth at the decision.
            R = a2.d.xmat[a2.plate].reshape(3, 3)
            truth = (R.T @ (a2.d.xpos[a2.block] - a2.d.xpos[a2.plate]))[:2]
            d.update(
                **x,
                truth=truth,
                travel=np.abs(
                    np.diff(np.array(a2.allq[-(AT - START + 1) :])[:, off], axis=0)
                ).sum(),
            )
            for key in ["x", "all", "trim"]:
                d[key + "_miss"] = np.linalg.norm(x[key] - truth)
            if name == "all" or len(mask) == len(off):
                try:
                    d["robust"], _ = finish(
                        copy.deepcopy(fork), plan, first, law, x["trim"]
                    )
                except ERRORS as e:
                    d["robust_failure"] = str(e)
            d["error"], d["trace"] = finish(fork, plan, first, law, x["x"])
            measured = (
                np.array(a2.allq[a2.origin : a2.origin + 1641])[:, mask] - a.rest[mask]
            )
            ref = np.array(
                [
                    a2.aux(t * 0.0005)[0] if t < 1640 else np.zeros(len(a.rest))
                    for t in range(1641)
                ]
            )[:, mask]
            rms = np.sqrt(np.mean((measured - ref) ** 2, axis=0))
            d["scan_rms"] = rms
            d["scan_range"] = np.ptp(measured, axis=0)
            d["side"] = measured[::20]
        except ERRORS as e:
            d["failure"] = str(e)


def trial(root, i, seed, folder=None):
    out = {"seed": seed, "source": list(SOURCES)[i]}
    packet = {}
    try:
        b = Grove(root, i, seed)
        b.impact = 0.93 + 0.30 * (b.impact - 0.10) / 0.36
        out.update(
            n=b.n,
            truth=b.parents,
            path=b.port[: b.spine],
            goal=b.goal,
            destination=b.destination,
            mass=b.mass,
            impact=b.impact,
        )
        raw = []

        def sensor(q, v, a, t):
            u, p = b.driven(q, v, a, t)
            raw.append(np.r_[t, q, v, a, u, p])
            return u, p

        rows, q, t = strokes(b.n, b.goal, sensor)
        packet["drive"] = np.array(raw)
        h = Identity(rows)
        a = Part(b, h.vis, q, t)
        out.update(
            seconds=t,
            peak=b.peak,
            ports=h.vis,
            seen=h.S,
            direct=h.D,
            delta=h.var,
            direct_parent=parent(close(h.D)),
            candidates=len(h.guesses),
        )
        body, law, p = approach(a, h, seed, out)
        packet.update(q=np.array(a.allq), u=np.array(a.allu), xyz=p)
        compare(a, h, body, law, seed, out, packet)
    except ERRORS as e:
        out["failure"] = str(e)
    if folder is not None:
        np.savez_compressed(folder / f"{seed}.npz", **packet)
        (folder / f"{seed}.json").write_text(dump(out) + "\n")
    return out


def job(args):
    out = trial(*args)
    print(
        out["seed"],
        out.get("ready"),
        np.array_equal(out.get("parents"), out.get("truth")),
        out.get("k"),
        out.get("depth"),
        out.get("failure", ""),
        [
            (
                key,
                round(1000 * d.get("error", -1), 2),
                round(1000 * d.get("x_miss", -1), 2),
            )
            for key, d in out.get("branches", {}).items()
        ],
        flush=True,
    )


if __name__ == "__main__":
    root, folder = map(Path, sys.argv[1:3])
    folder.mkdir(parents=True, exist_ok=True)
    args = [(root, i, 113000 + 5 * i + j, folder) for i in ARMS for j in range(5)]
    with ProcessPoolExecutor(max_workers=3) as pool:
        list(pool.map(job, args))
