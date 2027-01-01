"""Private evaluator. Keep MuJoCo state, time of failure and geometry out of policy."""

import mujoco as mj
import numpy as np
from mujoco.rollout import rollout
from scipy.spatial.transform import Rotation

from .policy import angle, gate, schedule, turn

I = 0.0002
ON = 0.20
SLOT = 0.60
N = 6


def body(seed):
    rng = np.random.default_rng(seed)
    while True:
        W = Rotation.random(2, random_state=rng).as_matrix().reshape(6, 3)
        if np.max(abs(W @ W.T - np.eye(6))) < 0.88:
            break
    W = W[rng.permutation(6)] * rng.choice([-1, 1], 6)[:, None]
    r = rng.uniform(2, 5)
    d = rng.uniform(0.012, 0.016)
    gains = rng.uniform(0.7, 1.3, N)
    axis = rng.normal(size=3)
    goal = turn(np.deg2rad(rng.uniform(25, 165)) * axis / np.linalg.norm(axis))
    cols = -ON * gains[:, None] * W / (d * (r + 6))
    return W, r, d, gains, goal, cols


def machine(config, dt, offset):
    W, r, d, gains, _, _ = config
    rotors = motors = ""
    for j, w in enumerate(W):
        xyz = " ".join(map(str, w))
        # A per-bearing variation breaks the common damping prior.
        visc = d * (1 + offset * (-1) ** j)
        rotors += f'<body><inertial pos="0 0 0" mass=".08" diaginertia="{I} {I} {I}"/><joint name="r{j}" damping="{visc}" axis="{xyz}"/></body>'
        motors += f'<motor joint="r{j}" gear="{gains[j]}"/>'
    J = I * r
    m = mj.MjModel.from_xml_string(f"""<mujoco>
    <option gravity="0 0 0" timestep="{dt}" integrator="RK4"/>
    <worldbody><body><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="{J} {J} {J}"/>
    {rotors}</body></worldbody><actuator>{motors}</actuator></mujoco>""")
    return m


def attack(seed, kind, config):
    """Times in slots. Generated before running any policy."""
    rng = np.random.default_rng(131072 + seed)
    times = np.full(6, np.inf)
    if kind == "clean":
        return times
    if kind == "random":
        times[rng.choice(6, 4, replace=False)] = rng.uniform(0, 35, 4)
        return times
    if kind == "prefix":
        times[rng.choice(6, 4, replace=False)] = rng.uniform(0, 1, 4) / 3
        return times
    if kind != "four":
        raise ValueError(kind)
    # Plan cuts in a potentially decisive gate in each nonfinal block.
    # Slot indices depend on geometry, never on observed gaps or actions.
    cols = config[-1]
    cursor = 0
    for left, right in list(schedule(6))[:-1]:
        if len(left) == 1:
            cursor += 2
        for i in left:
            for j in right:
                proto = gate(i, j, np.eye(3), cols)
                if np.isinf(times[[i, j]]).all():
                    # Pick a nontrivial, fixed conjugating rotation.
                    k = 1 if rng.random() < 0.5 else len(proto) // 4 + 1
                    port = proto[k][0]
                    times[port] = cursor + k + rng.uniform(0.1, 0.9) / 3
                cursor += len(proto)
        if len(left) == 1:
            cursor += 2
    assert np.isfinite(times).sum() == 4
    return times


class Flight:
    def __init__(self, seed, config, times, dt=0.001, offset=0, noise=1.0e-6):
        self.model = m = machine(config, dt, offset)
        self.data = mj.MjData(m)
        self.state = np.r_[0.0, m.qpos0, np.zeros(m.nv)]
        self.steps = round(SLOT / dt)
        self.on = round(ON / dt)
        self.cuts = np.rint(times * self.steps)
        self.config = config
        self.dt = dt
        self.noise = noise
        self.rng = np.random.default_rng(49000 + seed)
        self.commands = []
        self.history = [self.state.copy()]
        self.readings = []
        self.peak_speed = 0.0
        self.peak_torque = 0.0
        self.peak_state = 0.0
        self.hold = None

    def send(self, word):
        motor, amplitude = np.array(word).T
        motor = motor.astype(int)
        if not (np.isfinite(amplitude).all() and abs(amplitude).max() < 5):
            raise ValueError("Torque command range")
        x = np.zeros((len(word), self.steps, N))
        x[np.arange(len(word)), : self.on, motor] = amplitude[:, None]
        u = x.reshape(-1, 6)
        cursor = len(self.commands) * self.steps
        self.commands.extend(word)
        # Missing drive torque, including in the middle of a stroke.
        for j, k in enumerate(self.cuts):
            if k < cursor + len(u):
                u[max(0, int(k) - cursor) :, j] = 0.0
        path, _ = rollout(self.model, self.data, self.state, u)
        path = path[0]
        if not np.allclose(np.diff(path[:, 0]), self.dt, atol=1.0e-10, rtol=0.0):
            raise ArithmeticError("Integration interrupted")
        self.state = path[-1].copy()
        self.history.extend(path[self.steps - 1 :: self.steps].copy())
        self.hold = path[-1 - round(0.05 / self.dt) :].copy()
        self.peak_speed = max(self.peak_speed, float(np.max(abs(path[:, 20:26]))))
        self.peak_state = max(self.peak_state, float(np.max(abs(path[:, 8:14]))))
        self.peak_torque = max(self.peak_torque, float(np.max(abs(u * self.config[3]))))

    def read(self, kind):
        v = self.rng.normal(size=3)
        obs = Rotation.from_quat(self.state[4:8], scalar_first=True).as_matrix() @ turn(
            self.noise * v / np.linalg.norm(v)
        )
        self.readings.append((kind, len(self.commands), obs))
        return obs

    def metrics(self):
        R = Rotation.from_quat(self.hold[:, 4:8], scalar_first=True).as_matrix()
        err = np.rad2deg(Rotation.from_matrix(self.config[4].T @ R).magnitude())
        live = self.cuts >= len(self.commands) * self.steps
        closure = float(abs(self.hold[:, 8:14][:, live]).max())
        rate = float(abs(self.hold[:, 14:]).max())
        return {
            "degrees": float(err.max()),
            "closure": closure,
            "rate": rate,
            "success": bool(err.max() <= 0.25 and closure <= 0.001 and rate <= 0.001),
            "steps": len(self.commands),
            "seconds": round(len(self.commands) * SLOT, 4),
            "check": sum(t[0] == "check" for t in self.readings),
            "learn": sum(t[0] == "learn" for t in self.readings),
            "cuts": int((~live).sum()),
            "speed": self.peak_speed,
            "travel": self.peak_state,
            "torque": self.peak_torque,
            "endpoint": angle(self.config[4].T @ R[-1]),
        }
