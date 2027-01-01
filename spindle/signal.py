"""A smooth approach, a pickup at rest and an interruptible delivery turn."""

import numpy as np

HZ = 320
DURATION = 6.0
COUNT = int(HZ * DURATION)
TAPER = 0.45


def window(t):
    z = np.clip(t / TAPER, 0.0, 1.0)
    return np.stack(
        (
            z**3 * (10 - 15 * z + 6 * z * z),
            30 * z**2 * (1 - z) ** 2 / TAPER,
            60 * z * (1 - z) * (1 - 2 * z) / TAPER**2,
        )
    )


def reverse(x):
    return x * np.array([1.0, -1.0, 1.0])[:, None]


def product(a, b):
    return np.stack(
        (
            a[0] * b[0],
            a[1] * b[0] + a[0] * b[1],
            a[2] * b[0] + 2 * a[1] * b[1] + a[0] * b[2],
        )
    )


def stroke(n, loaded):
    """Return T x 3 x (n+1) positions, rates and accelerations including base yaw."""
    rng = np.random.default_rng(41711 + int(loaded))
    t = np.arange(COUNT + 1) / HZ
    r = t / DURATION
    # The small ripple supplies yaw acceleration while rotating to the next station.
    phase = 2 * np.pi * 21
    env = np.stack(
        (
            16 * r**2 * (1 - r) ** 2,
            32 * r * (1 - r) * (1 - 2 * r) / DURATION,
            32 * (1 - 6 * r + 6 * r * r) / DURATION**2,
        )
    )
    sine = np.stack(
        (np.sin(phase * t), phase * np.cos(phase * t), -(phase**2) * np.sin(phase * t))
    )
    base = (
        window(t * TAPER / DURATION)
        * np.array([1.0, TAPER / DURATION, (TAPER / DURATION) ** 2])[:, None]
        * np.pi
    )
    base += 0.001 * product(env, sine)
    base[0] += int(loaded) * np.pi
    fade = product(window(t), reverse(window(DURATION - t)))
    freq = 2 * np.pi * np.arange(3, 79) / DURATION
    a = rng.normal(size=(len(freq), n))
    b = rng.normal(size=a.shape)
    amp = 0.065 / np.sqrt(len(freq)) * (6 * 2 * np.pi / freq) ** 0.5
    a *= amp[:, None]
    b *= amp[:, None]
    sn, cs = np.sin(np.outer(t, freq)), np.cos(np.outer(t, freq))
    q = cs @ a + sn @ b
    v = (sn * freq) @ (-a) + (cs * freq) @ b
    acc = -(cs * freq**2) @ a - (sn * freq**2) @ b
    moves = product(fade[:, :, None], np.stack((q, v, acc)))
    return np.concatenate([base[:, :, None], moves], axis=2).swapaxes(0, 1)


def finish(full, tick, q):
    """Blend the unused part of the trajectory to the requested shape."""
    tail = full[tick:].copy()
    t = np.arange(len(tail)) / HZ
    blend = window(t)
    initial = tail[:, :, 1:].swapaxes(0, 1)
    rest = np.zeros_like(initial)
    rest[0] = q
    initial[:] += product(blend[:, :, None], rest - initial)
    return tail


def design(cmd):
    p, v, a = cmd.transpose(1, 0, 2)
    w, d = v[:, 0, None], a[:, 0, None]
    p, v, a = p[:, 1:], v[:, 1:], a[:, 1:]
    i, j = np.triu_indices(p.shape[1])
    r, s = np.triu_indices(p.shape[1], 1)
    return np.column_stack(
        [
            np.ones(len(w)),
            w,
            d,
            2 * (p * d + v * w),
            a,
            (p[:, i] * p[:, j] * d + (p[:, i] * v[:, j] + v[:, i] * p[:, j]) * w)
            * np.where(i == j, 1.0, 2.0),
            p[:, r] * a[:, s] - p[:, s] * a[:, r],
        ]
    )


def unpack(coef, n):
    m = 3 + 2 * n
    lin = coef[3 : 3 + n] + 1j * coef[3 + n : m]
    i, j = np.triu_indices(n)
    r, s = np.triu_indices(n, 1)
    z = np.zeros((n, n), complex)
    z[i, j] = coef[m : m + len(i)]
    z[r, s] += 1j * coef[m + len(i) :]
    z[j, i] = z[i, j].conj()
    return lin, z
