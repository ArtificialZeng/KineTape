"""Offline exhaustive checks. All output stays next to this file."""

import json
import os
from pathlib import Path

import kinetape
import numpy as np
from kinetape import Edit, Tape

from wave import decoder, layout, observe, relay, speed


class Chain:
    radius = 1.375

    def step(self, tick, identity, state, action, ids, neighbors):
        position = state[0]
        ahead = [other[0] for other in neighbors if other[0] > position]
        assert len(ahead) <= 1
        gap = (ahead[0] if ahead else tick + 1) - position
        response = int(gap > 1.125) - int(gap < 0.875)
        if tick == 0:
            response -= 1 - action[1]
        velocity = 1 + (1 - action[0]) / 4 + response / 2
        return position + 1 + response / 4, 0, velocity


def check_tape(types, expected):
    size, ticks = len(types), expected.shape[1]
    start = np.zeros((size, 3))
    start[:, 0] = -np.arange(size)
    actions = np.ones((ticks, size, 2))
    actions[:, :, 0] = types
    tape = Tape(Chain(), start, actions)
    assert not observe(tape.states[1:, :, 2]).any()
    calls = 0
    for site in range(size):
        edits = [Edit(0, site, [types[site], 0])]
        branch = tape.fork(edits)
        calls += branch.evaluations
        np.testing.assert_array_equal(observe(branch.states[1:, :, 2]), expected[site])
        if site in {0, size // 2, size - 1}:
            assert branch.states.tobytes() == tape.rerun(edits).states.tobytes()
    return {'forks': size, 'fork_cell_updates': calls, 'full_reruns_byte_equal': 3}


def simulate(types, ticks, mode='clean'):
    size = len(types)
    streams = np.zeros((size + 1, ticks), dtype=bool)
    presence = np.zeros_like(streams)
    sites = np.arange(size)
    min_clearance = np.inf
    for begin in range(0, size + 1, 32):
        labels = np.arange(begin, min(begin + 32, size + 1))[:, None]
        position = np.broadcast_to(-sites, (len(labels), size)).astype(float)
        for tick in range(ticks):
            gap = np.empty_like(position)
            gap[:, 0] = tick + 1 - position[:, 0]
            gap[:, 1:] = position[:, :-1] - position[:, 1:]
            if mode == 'stress':
                gap += np.where(gap > 1, -1, 1) / 32
            response = relay(gap) if mode != 'no_relay' else np.zeros_like(gap)
            if tick == 0:
                response -= (sites == labels)
            velocity = speed(types, response, 0.625 if mode == 'stress' else 0.5)
            if mode == 'stress':
                velocity += np.where(velocity < 0.625, 1, -1) / 32
            if mode == 'blind_phase':
                velocity = 1 + 0.375 * response
            min_clearance = min(min_clearance, float(np.min(abs(velocity - 0.625))))
            rows = slice(begin, begin + len(labels))
            streams[rows, tick] = observe(velocity)
            presence[rows, tick] = np.any(velocity < 0.875, axis=1)
            position += 1 + response / 4
            if mode == 'stress':
                position += np.where((sites + labels) % 2, 1, -1) / 256
            if mode in ('clean', 'stress'):
                displacement = position + sites - (tick + 1)
                error = displacement + 0.25 * (sites == labels + tick)
                assert np.max(abs(error)) <= (tick + 1) / 256 * (mode == 'stress')
    return streams, presence, min_clearance


def distinct(streams):
    return len({row.tobytes() for row in streams})


def verify_profiles():
    phase = np.arange(16) / 16
    largest_error = 0.0
    for drive in (0, 1):
        for response in (-1, 0, 1):
            pulse = np.sin(np.pi * phase) ** 2
            reference = 1 + response * pulse / 2
            reference += (1 - drive) * (pulse - np.sin(2 * np.pi * phase) ** 2) / 4
            np.testing.assert_allclose(speed(drive, response, phase), reference, rtol=0, atol=1e-15)
            error = abs(float(np.mean(reference)) - (1 + response / 4))
            largest_error = max(error, largest_error)
    assert largest_error < 1e-15
    return largest_error


def homogeneous_pair(size):
    sites = np.arange(size)
    position = np.tile(-sites.astype(float), (2, 1))
    for tick in range(size):
        ahead = np.column_stack((np.full(2, tick + 1), position[:, :-1]))
        response = relay(ahead - position)
        if tick == 0:
            response[0, 0] = response[1, 1] = -1
        bits = observe(speed(1, response))
        assert bits[0] and bits[1] == (tick < size - 1)
        position += 1 + response / 4
    return tick + 1


def check(order):
    types = layout(order)
    size, ticks = 2 ** order, order + 1
    assert len(types) == size and types.sum() == size // 2
    assert not types[:order].any() and types[order] == 1 and types[-1] == 1
    padded = np.pad(types, (0, ticks))
    expected = np.lib.stride_tricks.sliding_window_view(padded, ticks).astype(bool)
    clean, presence, clearance = simulate(types, ticks)
    stressed, _, residual = simulate(types, ticks, 'stress')
    np.testing.assert_array_equal(clean, expected)
    np.testing.assert_array_equal(stressed, expected)
    assert clearance == 0.125 and residual > 0
    short = decoder(types, order, False)
    full = decoder(types, ticks, True)
    for site, row in enumerate(clean):
        if site < size:
            assert short(row[:order]) == site
        assert full(row) == (site if site < size else None)
        pair_guess = short(row[:order]) if presence[site, 0] else None
        assert pair_guess == (site if site < size else None)
    assert distinct(clean[:-1, :order - 1]) == size // 2
    assert distinct(clean[:, :order]) == size
    assert not clean[0, :order].any() and clean[0].sum() == clean[-2].sum() == 1
    homogeneous, _, _ = simulate(np.ones_like(types), ticks)
    isolated, _, _ = simulate(types, ticks, 'no_relay')
    blind, _, _ = simulate(types, ticks, 'blind_phase')
    assert distinct(homogeneous[:-1]) == ticks and distinct(isolated[:-1]) == 2
    assert not blind.any()
    assert np.array_equal(homogeneous, np.arange(size + 1)[:, None] + np.arange(ticks) < size)
    return {
        'n': size, 'ticks_known_one': order, 'ticks_with_healthy': ticks,
        'known_one_exact': size, 'with_healthy_exact': size + 1,
        'with_healthy_stress_exact': size + 1,
        'extra_presence_bit_at_tick_zero_exact_in_m_ticks': size + 1,
        'distinct_faults_at_m_minus_1': distinct(clean[:-1, :order - 1]),
        'distinct_including_healthy_at_m': distinct(clean[:, :order]),
        'min_distance_with_healthy': 1, 'speed_clearance_mps': clearance,
        'stress_residual_clearance_mps': residual,
        'homogeneous_distinct_faults_at_m_plus_1': distinct(homogeneous[:-1]),
        'homogeneous_ticks_required_analytic': size,
        'homogeneous_first_difference_sites_0_1': homogeneous_pair(size),
        'no_relay_distinct_faults': distinct(isolated[:-1]),
        'blind_phase_distinct_faults': distinct(blind[:-1]),
        'tape': check_tape(types, clean),
    }


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('run without -O to enable verification')
    root = Path(os.environ['KINETAPE_ROOT']).resolve()
    assert Path(kinetape.__file__).resolve().parent == root / 'kinetape'
    results = {
        'model': 'one missing boost at tick 0; healthy is an optional extra label',
        'max_displacement_quadrature_error_m': verify_profiles(),
        'stress': {'phase': 0.625, 'speed_read_error_mps': 1 / 32,
                   'gap_read_error_m': 1 / 32, 'endpoint_drift_per_tick_m': 1 / 256},
        'checks': [check(order) for order in (6, 8, 10)],
    }
    Path(__file__).with_name('result.json').write_text(json.dumps(results, indent=2) + '\n')
    for row in results['checks']:
        print(row['n'], row['with_healthy_exact'], row['stress_residual_clearance_mps'], row['tape'])
