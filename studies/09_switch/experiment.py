"""Physical-time simulator and numerical rivals. No imports from the controller."""
import math

import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import least_squares


LOW = np.array([0.025, 0.005, 0.93, 0.93] + [0.87] * 4 + [0.951] * 4)
HIGH = np.array([0.105, 0.045, 1.07, 1.07] + [0.98] * 4 + [0.999] * 4)
PROBES = ((9.0, 0.99), (0.99, 9.0))
ORIGIN = (0.1, 0.1)
LIMIT = 10.0


def shoot(plant, start, command, deadline):
    rate, time, gain_x, gain_y, *loss = plant.tolist()
    pos = list(start)
    vel = [command[0] * gain_x, command[1] * gain_y]
    times, walls = [], []
    while time < deadline:
        gaps = [((speed > 0) - coord) / speed if speed else math.inf
                for coord, speed in zip(pos, vel)]
        axis = int(gaps[1] < gaps[0])
        remaining = deadline - time
        final = gaps[axis] > -math.expm1(-rate * remaining) / rate
        step = remaining if final else -math.log1p(-rate * gaps[axis]) / rate
        distance = -math.expm1(-rate * step) / rate
        for dim in (0, 1):
            pos[dim] += vel[dim] * distance
            vel[dim] *= math.exp(-rate * step)
        if final:
            break
        time += step
        wall = 2 * axis + int(vel[axis] < 0)
        pos[axis] = 1 - wall % 2
        vel[axis] *= -loss[wall]
        vel[1 - axis] *= loss[wall + 4]
        times.append(time)
        walls.append(wall)
    return np.array(pos), np.array(times), np.array(walls, dtype=int)


def observe(plant):
    traces = []
    for axis, command in enumerate(PROBES):
        _, times, walls = shoot(plant, ORIGIN, command, 9.0)
        slow = np.flatnonzero(walls // 2 != axis)
        stop = slow[2] if len(slow) >= 3 else len(times)
        assert len(slow) >= 2 and stop > slow[1] + 1 and slow[0] >= 5
        traces.append((times[:stop], walls[:stop]))
    return traces


def fit(traces, seed=None):
    calls = 0

    def residual(params):
        nonlocal calls
        calls += 1
        rate, delay, gain_x, gain_y, *loss = params.tolist()
        errors = []
        for (times, walls), command in zip(traces, PROBES):
            speed = [gain_x * command[0], gain_y * command[1]]
            left = [0.9, 0.9]
            elapsed = 0.0
            for timestamp, wall in zip(times, walls):
                axis = wall // 2
                delta = left[axis] / speed[axis]
                elapsed += delta
                left[axis] = 1.0
                left[1 - axis] -= delta * speed[1 - axis]
                speed[axis] *= loss[wall]
                speed[1 - axis] *= loss[wall + 4]
                errors.append((elapsed + math.expm1(-rate * (timestamp - delay)) / rate)
                              * math.exp(rate * (timestamp - delay)))
        return errors

    if seed is not None:
        offset = np.asarray(residual(seed))
        columns = [(residual(seed + step) - offset) / 1e-7 for step in np.eye(12) * 1e-7]
        return seed - np.linalg.lstsq(np.transpose(columns), offset, rcond=None)[0], calls
    result = least_squares(residual, (LOW + HIGH) / 2, bounds=(LOW, HIGH),
                           x_scale='jac', ftol=1e-13, xtol=1e-13, gtol=1e-15, max_nfev=120)
    return result.x, calls


def unfolded(point, counts, signs):
    oriented = np.where(signs > 0, point, 1 - point)
    return counts + np.where(counts % 2 == 0, oriented, 1 - oriented)


def numerical(model, start, target, counts, signs, deadline):
    desired = unfolded(target, counts, signs)
    calls = 0

    def residual(magnitude):
        nonlocal calls
        calls += 1
        point, _, walls = shoot(model, start, magnitude * signs, deadline)
        actual = np.bincount(walls // 2, minlength=2)
        return unfolded(point, actual, signs) - desired

    drag = -math.expm1(-model[0] * (deadline - model[1])) / model[0]
    direct = desired - np.where(signs > 0, start, 1 - start)
    loss = np.mean(model[4:8]) ** (counts / 2) * np.mean(model[8:]) ** (counts[::-1] / 2)
    initial = np.minimum(direct / (drag * model[2:4] * loss), LIMIT)
    result = least_squares(residual, initial, bounds=(0, LIMIT),
                           ftol=1e-14, xtol=1e-14, gtol=1e-14, max_nfev=60)
    return result.x * signs, calls


def ode_replay(plant, start, command, deadline):
    def derivative(time, state):
        return np.r_[state[2:], -plant[0] * state[2:]]

    def boundary(wall):
        def contact(time, state):
            return state[wall // 2] if wall % 2 else 1 - state[wall // 2]
        contact.terminal = True
        contact.direction = -1
        return contact

    events = [boundary(wall) for wall in range(4)]
    state = np.r_[start, plant[2:4] * command]
    time, walls = plant[1], []
    while time < deadline:
        trajectory = solve_ivp(derivative, (time, deadline), state, events=events,
                               method='DOP853', rtol=2e-12, atol=1e-14)
        assert trajectory.success
        time, state = trajectory.t[-1], trajectory.y[:, -1].copy()
        if trajectory.status == 0:
            break
        wall = next(index for index, hits in enumerate(trajectory.t_events) if hits.size)
        walls.append(wall)
        state[2 + wall // 2] *= -plant[4 + wall]
        state[3 - wall // 2] *= plant[8 + wall]
    return state[:2], tuple(walls)
