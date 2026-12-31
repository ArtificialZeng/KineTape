"""One directed gap relay, two equal-travel drives, one speed comparator."""

import numpy as np


def layout(order):
    digits = [0] * (order + 1)
    cycle = []

    def extend(at, period):
        if at > order:
            if order % period == 0:
                cycle.extend(digits[1:period + 1])
            return
        digits[at] = digits[at - period]
        extend(at + 1, period)
        if digits[at] == 0:
            digits[at] = 1
            extend(at + 1, at)

    extend(1, 1)
    return np.array(cycle, dtype=np.int8)


def relay(gap):
    return np.where(gap < 0.875, -1, np.where(gap > 1.125, 1, 0))


def speed(types, response, phase=0.5):
    pulse = np.sin(np.pi * phase) ** 2
    dither = pulse * (4 * pulse - 3)
    return 1 + 0.25 * (1 - types) * dither + 0.5 * response * pulse


def observe(velocities):
    return np.any(velocities < 0.625, axis=-1)


def decoder(types, ticks, healthy):
    word = 0
    index = {0: None} if healthy else {}
    for site in reversed(range(len(types))):
        word = (word >> 1) | (int(types[site]) << (ticks - 1))
        if word in index:
            raise ValueError('ambiguous code')
        index[word] = site

    def decode(bits):
        if len(bits) != ticks:
            raise ValueError('wrong observation length')
        key = 0
        for bit in bits:
            key = 2 * key + int(bit)
        return index[key]

    return decode
