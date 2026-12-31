"""A single live state from first motion through open-loop arrival and hold."""

from pathlib import Path

import mujoco as mj
import numpy as np

from nameless.models import SOURCES, Rig
from nameless.partial import score
from stranger.sim import unit

from .audit import audit
from .drive import DT, DURATION, LIMIT, METER, acceptable, excursion, plan, sense, steer


class Running(Rig):
    def __init__(self, path, name, seed, rho):
        super().__init__(path, name, seed)
        rng = np.random.default_rng(seed * 173)
        self.noise = np.random.default_rng(seed * 191)
        self.rho = rho
        m = self.m
        m.opt.integrator = mj.mjtIntegrator.mjINT_EULER
        m.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_EULERDAMP)
        m.opt.timestep = DT
        m.opt.gravity[:] = [0.0, 0.0, -9.81]
        m.dof_armature[:] += rng.uniform(0.075, 0.135, self.n)
        m.dof_damping[:] += rng.uniform(1.5, 4.0, self.n)
        m.jnt_stiffness[:] = rng.uniform(0.1, 4.0, self.n)
        m.qpos_spring[:] = self.home
        mj.mj_setConst(m, self.d)
        keep = np.flatnonzero(self.hidden.ravel() != 0)
        self.target = int(rng.choice(keep[keep // 6 == self.n - 1]))
        # Generate an attainable point on a detached state, once, before launch.
        live = self.d
        self.d = mj.MjData(m)
        self.goal = self.pose(rng.uniform(-0.40, 0.40, self.n), np.eye(3)[2])[0][
            self.target
        ]
        self.d = live
        self.d.qpos[:] = self.home
        mj.mj_forward(m, self.d)
        self.start = self.error()
        self.travel = 0.0
        self.work = 0.0
        self.peak = 0.0
        self.ticks = 0
        self.trace = []
        self.record()

    def qv(self):
        return (
            (self.d.qpos[self.order] - self.home[self.order]) / self.gain,
            self.d.qvel[self.order] / self.gain,
        )

    def error(self):
        return float(np.linalg.norm(self.raw()[self.target] - self.goal))

    def record(self):
        self.trace.append([round(self.d.time, 6), np.round(self.raw()[self.target], 7)])

    def read(self, mask):
        keep = self.noise.permutation(np.flatnonzero(self.hidden.ravel() != mask))
        points = self.raw()[keep] + unit(self.noise, len(keep)) * self.noise.uniform(
            0, self.rho, (len(keep), 1)
        )
        return (self.qv()[0], points), keep

    def step(self, u):
        m, d = self.m, self.d
        d.qfrc_applied[self.order] = u / self.gain
        mj.mj_step(m, d)
        self.ticks += 1
        dq = d.qvel[self.order] / self.gain * DT
        self.work += float(np.maximum(u * dq, 0).sum())
        self.travel += float(np.sum(abs(dq)))
        self.peak = max(self.peak, float(max(abs(u))))
        if d.warning.number.any() or d.nefc or not np.isfinite(d.qpos).all():
            raise ValueError("limit or unstable")
        if self.ticks % 40 == 0:
            mj.mj_kinematics(m, d)
            self.record()

    def explore(self, wave, seconds, rows):
        for _ in range(round(seconds / DT)):
            t = self.ticks * DT
            p, r = wave(t)
            phase = min(1.0, t / 0.22)
            scale = phase**2 * (3 - 2 * phase)
            rate = 6 * phase * (1 - phase) / 0.22
            q, v = self.qv()
            u = np.clip(
                5300 * (scale * p - q) + 165 * (rate * p + scale * r - v), -LIMIT, LIMIT
            )
            self.step(u)
            if self.ticks % 16 == 0:
                _, after = self.qv()
                if self.velocity_error:
                    dv = self.jitter.uniform(
                        -self.velocity_error, self.velocity_error, (2, self.n)
                    )
                    v = v + dv[0]
                    after = after + dv[1]
                rows.append(
                    (
                        q,
                        v,
                        (after - v) / DT,
                        u + self.noise.uniform(-METER, METER, self.n),
                    )
                )
        mj.mj_forward(self.m, self.d)

    def run(self, forces, path):
        n = round(DURATION / DT)
        worst = 0.0
        drift = 0.0
        for i, u in enumerate(forces):
            self.step(u)
            if i + 1 == n:
                mj.mj_kinematics(self.m, self.d)
                arrival = self.error()
            if i + 1 >= n:
                mj.mj_kinematics(self.m, self.d)
                worst = max(worst, self.error())
            if i + 1 < len(forces):
                drift = max(drift, float(np.max(abs(self.qv()[0] - path[0][i + 1]))))
        self.record()
        return arrival, worst, drift


def trial(path, idx, seed, rho=5e-6, verbose=False, velocity_error=0.0):
    name = list(SOURCES)[idx]
    b = Running(Path(path), name, seed, rho)
    b.velocity_error = velocity_error
    b.jitter = np.random.default_rng(seed * 1911)
    home, k0 = b.read(0)
    target = int(np.flatnonzero(k0 == b.target)[0])
    wave = excursion(np.random.default_rng(33 * seed), b.n)
    rows = []
    history = []
    case = {
        "seed": seed,
        "name": name,
        "n": b.n,
        "rho": rho,
        "velocity_error": velocity_error,
        "goal": b.goal,
        "start": b.start,
        "attempts": history,
        "passed": False,
    }
    body = None
    samples = []
    rejected = None
    try:
        for attempt in range(4):
            note = {}
            history.append(note)
            if body is None:
                b.explore(wave, 0.16 if attempt == 0 else 0.19, rows)
                first, k1 = b.read(1)
                b.explore(wave, 0.16 if attempt == 0 else 0.19, rows)
                second, k2 = b.read(2)
                samples.extend([first, second])
                note.update(time=b.ticks * DT, rows=len(rows), clouds=1 + len(samples))
                try:
                    body, ids, tip, closure = sense([home, first, second], target, rho)
                except ValueError as e:
                    note["stop"] = str(e)
                    if verbose:
                        print(note, flush=True)
                    continue
            else:
                b.explore(wave, 0.38, rows)
                note.update(time=b.ticks * DT, rows=len(rows), clouds=1 + len(samples))
            q, v = b.qv()
            end, path0, model, diag = plan(body, tip, b.goal, rows, q, v)
            note.update(diag, closure=closure)
            if verbose:
                print(note, flush=True)
            if not acceptable(diag):
                if rejected is None:
                    rejected = (body, list(rows), path0, model.forces(*path0))
                if "steer" not in case and diag["ik"] <= 0.0003:
                    case.update(steer=b.ticks * DT, before_steer=b.error())
                    wave = steer(wave, end, b.ticks * DT)
                note["stop"] = "insufficient motion"
                continue
            forces, full = model.check_path(*path0)
            note.update(full)
            if not acceptable(note):
                note["stop"] = "full path"
                continue
            if not np.isfinite(forces).all() or np.max(abs(forces)) > LIMIT:
                note["stop"] = "peak effort"
                continue
            note["stop"] = "commit"
            points, graph = score(b, [k0, k1, k2], {"ids": ids, "edges": body.labels})
            case.update(
                points=points,
                graph=graph,
                commit=b.ticks * DT,
                remaining=b.error(),
                speed=float(np.linalg.norm(v)),
                end=end,
                labels=body.labels,
                hold_effort=forces[-1],
                theta=model.theta,
                packet={
                    "frames": [home, first, second],
                    "target": target,
                    "rows": rows,
                    "velocity": v,
                    "q": q,
                },
            )
            arrival, hold, drift = b.run(forces, path0)
            check = audit(b, body, rows, path0, forces)
            case.update(
                **check,
                stop="open-loop",
                arrival=arrival,
                hold=hold,
                drift=drift,
                passed=bool(
                    points and graph and hold <= 0.002 and check["max_error"] <= 0.055
                ),
            )
            break
        else:
            case["stop"] = "refused"
    except (ValueError, RuntimeError) as e:
        case["stop"] = str(e)
    if rejected is not None:
        try:
            early = audit(b, *rejected)
            case["early_error"] = early["max_error"]
        except ValueError as e:
            case["early_error"] = str(e)
    case["sensors"] = {"home": home, "views": samples, "target": target, "rows": rows}
    if "packet" in case:
        case["sensors"].pop("rows")
    case.update(
        seconds=b.ticks * DT, travel=b.travel, work=b.work, peak=b.peak, trace=b.trace
    )
    return case
