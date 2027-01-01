"""A committed body predicts and inverts the dynamics of a never-used support."""

from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import linprog

from catfall.motion import HZ, smooth
from cove.paths import inverse, lift
from spindle.policy import Wait, ancestry

LEAD = 10
MOVE = 112
HOLD = 60
COUNT = LEAD + MOVE + HOLD


def unpack(z):
    a = np.asarray(z)
    return a[:, 0] + 1j * a[:, 1]


@dataclass
class Body:
    parent: np.ndarray
    v: np.ndarray
    L: np.ndarray
    p: complex
    m: np.ndarray
    x: float
    theta: float
    delay: np.ndarray
    servo: np.ndarray
    spin: float

    @classmethod
    def read(cls, log):
        return cls(
            np.array(log["parent"]),
            unpack(log["stroke"]),
            unpack(log["linear"]),
            complex(*log["home"]),
            np.array(log["mass"]) / log["h"],
            log["x"],
            1 / (1 + log["h"]),
            np.array(log["lags"]),
            np.array(log["drive"]),
            log["spin"],
        )

    def attach(self, site):
        P = ancestry(self.parent).astype(float)
        F = P.T @ self.m[:-1]
        z = self.v * ((P[site] if site != -1 else 0) - F)
        Z = (
            np.outer(self.v.conj(), self.v)
            * (P.T @ (self.m[:-1, None] * P) - np.outer(F, F))
            / self.x
        )
        L = self.L + self.theta / self.x * self.p.conjugate() * z
        Z += self.theta / self.x * np.outer(z.conj(), z)
        return (1 - self.theta) * z, L, Z

    def route(self, site, goal):
        gain, L, Z = self.attach(site)
        radius = (1 - self.theta) * self.p
        J = 1 + self.spin + self.theta / self.x * abs(self.p) ** 2
        law = SimpleNamespace(lin=L / J, z=Z / J, cargo=gain / radius)
        grid = np.linspace(0, 1, 161)
        W = 1 + smooth(grid) * goal / radius
        path, _ = lift(
            law, np.zeros((len(grid), len(gain))), W, 0.0, inverse(law.cargo)
        )
        yaw = np.unwrap(np.angle(W / (1 + path @ law.cargo)))
        f = CubicSpline(
            grid * MOVE / HZ, np.column_stack((yaw, path)), bc_type="clamped"
        )
        t = (np.arange(COUNT + 8) + 0.5 - LEAD) / HZ
        time = np.clip(t, 0, MOVE / HZ)
        pose = f(time)[:, 1:]
        vel, acc = f(time, 1), f(time, 2)
        acc[time != t] = 0.0
        rot = 1j * acc[:, :1] - vel[:, :1] ** 2
        field = acc[:, 1:] + 2j * vel[:, :1] * vel[:, 1:] + rot * pose
        force = (rot * L.conj() + field @ Z.T).real
        rotor, damping, spring = self.servo.T
        refs = pose + (force + rotor * acc[:, 1:] + damping * vel[:, 1:]) / spring
        j = np.arange(COUNT)[:, None] + self.delay
        i = np.arange(len(gain))
        u = refs[j, i]
        if max(np.max(abs(u)), np.max(abs(pose))) > 1 or not np.isfinite(u).all():
            raise Wait("range")
        predicted = f(np.clip((np.arange(1, COUNT + 1) - LEAD) / HZ, 0, MOVE / HZ))
        return u, pose[j, i], predicted

    def invert(self, site, goal):
        gain, L, Z = self.attach(site)
        # A straight, zero-yaw solution needs just one null momentum constraint.
        C = np.vstack([gain.real, gain.imag, L.imag])
        rhs = np.array([goal.real, goal.imag, 0.0])
        d = np.linalg.pinv(C) @ rhs
        if max(abs(d)) > 0.72:
            n = len(d)
            D = np.vstack((np.eye(n), -np.eye(n)))
            lp = linprog(
                np.r_[np.zeros(n), 1.0],
                A_ub=np.column_stack((D, -np.ones(2 * n))),
                b_ub=np.zeros(2 * n),
                A_eq=np.column_stack((C, np.zeros(3))),
                b_eq=rhs,
                bounds=[(-1.0, 1.0)] * n + [(0.0, 1.0)],
            )
            if not lp.success:
                raise Wait("stroke")
            d = lp.x[:n]
        if np.linalg.norm(C @ d - rhs) > 1.0e-8:
            raise Wait("rank")
        t = np.clip(
            (np.arange(COUNT)[:, None] + 0.5 + self.delay - LEAD) / MOVE, 0.0, 1.0
        )
        speed = 30 * (t * (1 - t)) ** 2 * HZ / MOVE
        accel = 60 * t * (1 - t) * (1 - 2 * t) * (HZ / MOVE) ** 2
        rotor, damping, spring = self.servo.T
        pose = smooth(t) * d
        u = pose + (speed * d * damping + accel * (Z.real @ d + rotor * d)) / spring
        if np.max(abs(u)) > 1 or not np.isfinite(u).all():
            raise Wait("command")
        return u, pose


def desired(goal):
    return smooth((np.arange(1, COUNT + 1) - LEAD) / MOVE) * goal
