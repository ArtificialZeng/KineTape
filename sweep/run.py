"""One first attempt with no velocity channel anywhere in the controller."""

from pathlib import Path

import mujoco as mj
import numpy as np

from glide.arena import Running
from glide.audit import reference
from glide.drive import DT, LIMIT, METER, acceptable, excursion, sense, steer
from glide.dynamics import Predictor
from nameless.models import SOURCES
from nameless.partial import score

from .weak import difference, propose, windows


class PositionRig(Running):
    def __init__(self, path, idx, seed, noise):
        super().__init__(path, list(SOURCES)[idx], seed, 5e-6)
        self.port_rng = np.random.default_rng(seed * 1103)
        self.noise_bound = noise
        self.positions = [np.zeros(self.n)]
        self.efforts = []

    def camera(self, k):
        from stranger.sim import unit

        indices = self.noise.permutation(np.flatnonzero(self.hidden.ravel() != k))
        cloud = self.raw()[indices] + unit(
            self.noise, len(indices)
        ) * self.noise.uniform(0, self.rho, (len(indices), 1))
        return (self.positions[-1], cloud), indices

    def motion(self, wave, seconds):
        for _ in range(round(seconds / DT)):
            t = self.ticks * DT
            p, r = wave(t)
            phase = min(1.0, t / 0.22)
            scale = phase**2 * (3 - 2 * phase)
            rate = 6 * phase * (1 - phase) / 0.22
            q = self.positions[-1]
            v = (q - self.positions[-2]) / DT if self.ticks else np.zeros(self.n)
            u = np.clip(
                5300 * (scale * p - q) + 165 * (rate * p + scale * r - v), -LIMIT, LIMIT
            )
            self.step(u)
            self.efforts.append(u + self.port_rng.uniform(-METER, METER, self.n))
            observed = (self.d.qpos[self.order] - self.home[self.order]) / self.gain
            self.positions.append(
                observed
                + self.port_rng.uniform(-self.noise_bound, self.noise_bound, self.n)
            )
        mj.mj_forward(self.m, self.d)


def audit(b, body, q, u, path, forces, actual):
    truth = reference(b, path)
    diff = abs(truth - forces)
    raw = Predictor(body, list(zip(*difference(q), u[1:], strict=True)), METER)
    baseline = raw.forces(*path)
    w = windows(len(q) - 2)
    smooth = Predictor(
        body, list(zip(*(w @ x for x in difference(q)), w @ u[1:], strict=True)), METER
    )
    earlier = smooth.forces(*path)
    return {
        "smooth_rms": float(np.mean((truth - earlier) ** 2) ** 0.5),
        "smooth_maximum": float(np.max(abs(truth - earlier))),
        "maximum": float(diff.max()),
        "rms": float(np.mean(diff**2) ** 0.5),
        "raw_rms": float(np.mean((truth - baseline) ** 2) ** 0.5),
        "raw_maximum": float(np.max(abs(truth - baseline))),
        "velocity_error": float(np.max(abs(path[1][0] - actual))),
        "backward_error": float(np.max(abs((q[-1] - q[-2]) / DT - actual))),
    }


def trial(root, idx, seed, noise=1e-6, verbose=False, *, screen=None, on_veto=None):
    b = PositionRig(Path(root), idx, seed, noise)
    home, k0 = b.camera(0)
    target = int(np.flatnonzero(k0 == b.target)[0])
    wave = excursion(np.random.default_rng(33 * seed), b.n)
    attempts = []
    row = {
        "seed": seed,
        "model": list(SOURCES)[idx],
        "goal": b.goal,
        "n": b.n,
        "start": b.start,
        "noise": noise,
        "passed": False,
        "stop": "refused",
        "attempts": attempts,
    }
    body = None
    views = []
    try:
        for i in range(4):
            if body is None:
                b.motion(wave, 0.16 if i == 0 else 0.19)
                first, k1 = b.camera(1)
                b.motion(wave, 0.16 if i == 0 else 0.19)
                second, k2 = b.camera(2)
                views.extend([first, second])
            else:
                b.motion(wave, 0.38)
            note = {"samples": b.ticks, "clouds": len(views) + 1}
            attempts.append(note)
            try:
                if body is None:
                    body, ids, tip, closure = sense(
                        [home, first, second], target, b.rho
                    )
                q, u = np.array(b.positions), np.array(b.efforts)
                fit, path, end, diag = propose(body, tip, b.goal, q, u)
                note.update(diag, closure=closure)
                if verbose:
                    print(note, flush=True)
                if not acceptable(note):
                    if "steer" not in row and diag["ik"] <= 0.0003:
                        wave = steer(wave, end, b.ticks * DT)
                        row["steer"] = b.ticks * DT
                    note["stop"] = "insufficient"
                    continue
                forces, full = fit.check_path(*path)
                note.update(full)
                if (
                    not acceptable(note)
                    or not np.isfinite(forces).all()
                    or np.max(abs(forces)) > LIMIT
                ):
                    note["stop"] = "launch gate"
                    continue
            except ValueError as e:
                note["stop"] = str(e)
                continue
            if screen is not None:
                assessment = screen(fit, tip, path, noise)
                note.update(assessment)
                if not assessment["allow"]:
                    note["stop"] = "task sensitivity"
                    if on_veto is not None:
                        on_veto(b, body, ids, [k0, k1, k2], forces, path)
                    continue
            note["stop"] = "commit"
            # All quantities below are for scoring or reporting only.
            matched, tree = score(b, [k0, k1, k2], {"ids": ids, "edges": body.labels})
            actual = b.qv()[1]
            row.update(
                remaining=b.error(),
                commit=b.ticks * DT,
                points=matched,
                tree=tree,
                endpoint=end,
            )
            arrival, hold, drift = b.run(forces, path)
            check = audit(b, body, q, u, path, forces, actual)
            row.update(
                **check,
                arrival=arrival,
                hold=hold,
                drift=drift,
                stop="open-loop",
                passed=bool(
                    matched and tree and hold <= 0.002 and check["maximum"] <= 0.055
                ),
            )
            break
    except (ValueError, RuntimeError) as e:
        row["stop"] = str(e)
    row.update(seconds=b.ticks * DT, work=b.work, peak=b.peak, trace=b.trace)
    packet = {
        "q": np.array(b.positions),
        "efforts": np.array(b.efforts),
        "home": home[1],
        "target": target,
        "goal": b.goal,
        "clouds": np.array([x for _, x in views]),
        "capture": np.array([x for x, _ in views]),
    }
    return row, packet
