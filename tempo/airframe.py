"""Random offset rotors on an asymmetric free hull. No true data in the controller."""

import mujoco as mj
import numpy as np

from .model import POWER, exp
from .plant import Trial


def draw(seed, n):
    rng = np.random.default_rng(seed)
    axis = rng.normal(size=3)
    target = exp(axis / np.linalg.norm(axis) * np.deg2rad(rng.uniform(25, 165)))

    def inertia(x):
        return (x @ x) * np.eye(3) - np.outer(x, x)

    while True:
        # A hull with visible rotational asymmetry. Rotor inertia is axisymmetric.
        hull = rng.uniform(0.0006, 0.0010, 3)
        xyz = rng.uniform(-0.019, 0.019, (n, 3))
        masses = rng.uniform(0.05, 0.09, n)
        J = rng.uniform(0.00014, 0.00022, n)
        cross = J * rng.uniform(0.56, 0.94, n)
        W = rng.normal(size=(n, 3))
        W /= np.linalg.norm(W, axis=1)[:, None]
        W = W.T
        d = rng.uniform(0.0108, 0.0176, n)
        gains = rng.uniform(0.72, 1.28, n)
        L = np.diag(hull) + np.eye(3) * cross.sum() + (W * (J - cross)) @ W.T
        center = masses @ xyz / (1.0 + masses.sum())
        L += inertia(center)
        L += sum(m * inertia(x - center) for m, x in zip(masses, xyz, strict=True))
        A = np.linalg.solve(L, W * J)
        M = np.diag(J) - (W * J).T @ A
        a = -A * (POWER * gains / d)
        rates = np.linalg.norm(a, axis=0)
        dots = (a / rates).T @ (a / rates)
        if (
            np.linalg.eigvalsh(M)[0] > 0.00004
            and np.linalg.norm(A, 2) < 0.4
            and rates.min() >= 6.5
            and rates.max() <= 27.1
            and abs(dots - np.eye(n)).max() <= 0.90
        ):
            return {
                "j": J,
                "cross": cross,
                "d": d,
                "gains": gains,
                "W": W,
                "xyz": xyz,
                "hull": hull,
                "mass": masses,
                "A": A,
                "M": M,
                "lock": L,
                "rates": rates,
                "goal": target,
            }


def xml(z, dt):
    def vec(x):
        return " ".join(map(str, x))

    bodies = motors = ""
    for j, v in enumerate(z["j"]):
        w = z["W"][:, j]
        k = z["cross"][j]
        bodies += f"""<body pos="{vec(z["xyz"][j])}">
         <inertial pos="0 0 0" mass="{z["mass"][j]}" diaginertia="{k} {k} {v}" zaxis="{vec(w)}"/>
         <joint name="r{j}" damping="{z["d"][j]}" axis="{vec(w)}"/></body>"""
        motors += f'<motor joint="r{j}" gear="{z["gains"][j]}"/>'
    return f"""<mujoco><option timestep="{dt}" integrator="RK4" gravity="0 0 0"/>
    <worldbody><body><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="{vec(z["hull"])}"/>
    {bodies}</body></worldbody><actuator>{motors}</actuator></mujoco>"""


class Airframe(Trial):
    def __init__(self, seed, n, dt=0.001):
        self.z = draw(seed, n)
        m = mj.MjModel.from_xml_string(xml(self.z, dt))
        super().__init__(seed, dt=dt, custom=(m, self.z["goal"]))
