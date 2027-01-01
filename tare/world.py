"""Private evaluator. Two occurrences that share a static field at every posture."""

import mujoco as mj
import numpy as np

from plumb.rig import Drive, Machine


def force(r, q, work):
    m = r.full
    work.qpos[:] = r.map @ q
    mj.mj_kinematics(m, work)
    mj.mj_comPos(m, work)
    jac = np.empty((3, m.nv))
    mj.mj_jacBodyCom(m, work, jac, None, r.cargo)
    return (9.81 * r.mass) * (jac[2] @ r.map)


class Stream:
    """No phase flag is returned to the controller."""

    def __init__(self, seed, axes, mode, noise=1.0):
        self.r = r = Machine(seed, axes)
        self.drive = Drive(r, seed + 22901, 0.003 * noise)
        self.extra = mj.MjData(r.full)
        self.noise = noise
        self.measure = np.random.default_rng(seed + 610003)
        self.mode = mode
        rng = np.random.default_rng(seed + 320050)
        self.time = int(rng.integers(2200, 4951))
        self.clock = 0
        self.change = np.zeros(r.n)
        self.start = None
        self.bias = rng.uniform(-0.35, 0.35, r.n)
        self.fp = None
        self.states = []
        self.commands = []

    def step(self, ref, kp=4200.0, kd=55.0):
        r, d = self.r, self.drive
        if self.clock == self.time:
            self.start = d.q.copy()
            self.velocity = d.v.copy()
            self.fp = force(r, d.q, self.extra)
            self.change = self.bias - self.fp
            if self.mode == "load":
                d.couple()
        weight = 0.0
        if self.clock >= self.time and self.mode == "pull":
            weight = force(r, d.q, self.extra)
        # Drive includes 'extra' on the RHS and in reported torque.
        # The externally imposed downward force is subtracted from the sensor.
        self.states.append(d.q.copy())
        self.commands.append(ref.copy())
        y = d.step(ref, extra=-weight, kp=kp, kd=kd)
        y[2] += weight + self.change
        self.clock += 1
        return y

    def fork(self):
        # Alternative continuation from a shared snapshot for evaluation.
        from copy import deepcopy

        z = Stream.__new__(Stream)
        z.__dict__.update(self.__dict__)
        z.drive = Drive(self.r, 0, self.drive.eps)
        if self.drive.m is self.r.full:
            z.drive.couple()
        z.drive.q = self.drive.q.copy()
        z.drive.v = self.drive.v.copy()
        z.drive.sensor = deepcopy(self.drive.sensor)
        z.measure = deepcopy(self.measure)
        z.states = []
        z.commands = []
        return z

    def observe(self, ref):
        y = np.stack([self.step(x) for x in ref])
        y[:, :2] += (
            self.measure.uniform(-1.0, 1.0, y[:, :2].shape)
            * np.array([1.0e-6, 1.0e-5])[:, None]
            * self.noise
        )
        return y


def pickup_velocity(r, q, dq):
    d = mj.MjData(r.full)
    d.qpos[:] = r.map @ q
    mj.mj_forward(r.full, d)
    jac = np.empty((3, r.full.nv))
    mj.mj_jacBodyCom(r.full, d, jac, None, r.cargo)
    return jac @ r.map @ dq
