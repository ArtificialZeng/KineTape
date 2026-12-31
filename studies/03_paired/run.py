import argparse
import json
import os
from fractions import Fraction
from pathlib import Path

import numpy as np
from scipy.spatial.distance import pdist

from echo import feedback, simulate, targets
from examples.probe_motion import H, L, ROWS, ROOT, readings, run_lane, shared_schedule, speeds

HERE = Path(__file__).resolve().parent
assert ROOT == Path(os.environ['KINETAPE_ROOT']).resolve()
BOOK = json.loads((ROOT / 'results/shared_book.json').read_text())
SCHEDULE = shared_schedule()
CHOICE = [1, 3, 6, 9, 12, 22, 33, 36, 43, 51, 57, 63, 70, 73, 81, 97, 100, 104, 108, 111, 121, 126, 130, 135]


def fleet(local):
    return local[np.arange(8), ROWS].sum(1)


def summary(table):
    distances = np.rint(pdist(table, 'hamming') * 24).astype(int)
    histogram = np.bincount(distances, minlength=25)
    assert histogram.sum() == 2164240
    first, second = np.triu_indices(len(table), 1)
    index = distances.argmin()
    witness = [first[index], second[index]]
    return dict(distinct=len(np.unique(table, axis=0)), minimum=int(distances[index]),
                histogram=histogram.tolist(), labels=[H[row] for row in witness],
                counts=table[witness].tolist())


def split_library(velocity):
    columns, metadata = [], []
    for slot in range(24):
        seen = set()
        for tick in (3, 2, 1, 0):
            data = velocity[:, :, slot, tick]
            values = np.unique(data)
            for low, high in zip(values[:-1], values[1:]):
                if Fraction(float(high)) - Fraction(float(low)) < Fraction(1, 50):
                    continue
                counts = fleet((data >= high).sum(-1))
                if counts[0] != 32 or counts.tobytes() in seen:
                    continue
                seen.add(counts.tobytes())
                columns.append(counts)
                metadata.append([slot, tick + 1, float((low + high) / 2)])
    return np.stack(columns, axis=1), np.array(metadata)


def original(fresh):
    cache = HERE / 'original.npz'
    if fresh or not cache.exists():
        lanes = [run_lane((lane, SCHEDULE, .70, .48, 1., 1., False))[0] for lane in range(8)]
        velocity = speeds(np.stack(lanes))
        np.savez_compressed(cache, velocity=velocity)
    velocity = np.load(cache)['velocity']
    reference = np.load(ROOT / 'results/shared_speeds.npz')['following']
    fixed = readings(velocity, BOOK['thresholds'], BOOK['sample_ticks'])
    assert np.array_equal(fixed[:65], BOOK['counts'])
    columns, meta = split_library(velocity)
    assert len(meta) == 139 and np.array_equal(meta[CHOICE, 0], np.arange(24))
    ticks = meta[CHOICE, 1].astype(int)
    threshold = meta[CHOICE, 2]
    tuned = readings(velocity, threshold, ticks)
    assert np.array_equal(tuned, columns[:, CHOICE])
    margin = abs(velocity[:, :, np.arange(24), ticks - 1] - threshold[:, None]).min()
    assert margin > .01
    tails = {SCHEDULE[:, rank].tobytes(): rank for rank in range(7, 64, 8)}
    pairs = []
    for leader in range(64):
        if leader % 8 == 7:
            continue
        tail = tails[SCHEDULE[:, leader].tobytes()]
        left, right = (leader, leader + 1), tuple(sorted((leader + 1, tail)))
        assert np.array_equal(columns[H.index(left)], columns[H.index(right)])
        pairs.append((left, right))
    assert len(set(sum((list(pair) for pair in pairs), []))) == 112
    fixed_report, tuned_report = summary(fixed), summary(tuned)
    assert fixed_report['distinct'] == 2007 and tuned_report['distinct'] == 2025
    assert tuned_report['histogram'][0] == 56
    return dict(frozen=fixed_report, best_distinct=tuned_report, unavoidable=pairs,
                max_single_speed_difference=float(abs(velocity[:, :9] - reference).max()),
                columns=len(meta), ticks=ticks.tolist(), thresholds=threshold.tolist(),
                clearance=float(margin))


def experiment(fresh):
    request = np.where(SCHEDULE.reshape(24, 8, 8).transpose(1, 0, 2)[:, None], .85, .35)
    limited = np.array([[rank in case for rank in range(8)] for case in L])[None, :, None, :]
    raw = targets(request, limited, False)
    commands = targets(request, limited, feedback(raw))
    cache = HERE / 'wheel.npz'
    if fresh or not cache.exists():
        speed, gap, count = simulate(commands, 1.20)
        np.savez_compressed(cache, speed=speed, gap=gap, count=count)
    data = np.load(cache)
    speed = data['speed']
    assert np.array_equal(commands, targets(request, limited, feedback(speed)))
    assert np.array_equal((speed > .42) & (speed < .51), commands == .48)
    assert np.array_equal(speed > .60, commands == .85)
    clearance = min(float(abs(speed - cut).min()) for cut in (.42, .51, .60))
    assert clearance > .02
    table = fleet((speed > .60).sum(-1))
    assert (table[0] == 32).all()
    report = summary(table)
    assert report['minimum'] == 5 and report['distinct'] == 2081
    report['double_only_minimum'] = round(24 * pdist(table[65:], 'hamming').min())
    np.savez_compressed(HERE / 'counts.npz', counts=table.astype(np.uint8),
                        labels=np.array([list(case) + [-1] * (2 - len(case)) for case in H]))
    controls = {}
    for front, rear in [(0, 0), (1, 0), (2, 0), (1, 1), (2, 2)]:
        ideal = targets(request, limited, feedback(raw, front, rear))
        rows = fleet((ideal > .60).sum(-1))
        controls[f'{front}_ahead_{rear}_behind'] = summary(rows)
    report.update(ideal_controls=controls, histories=int(data['count']), min_gap=float(data['gap']),
                  clearance=clearance, observer_clearance=float(abs(speed - .60).min()),
                  speed_ranges={str(value): [float(speed[commands == value].min()),
                                             float(speed[commands == value].max())]
                                for value in np.unique(commands)})
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--fresh', action='store_true')
    args = parser.parse_args()
    assert np.array_equal(SCHEDULE, BOOK['schedule'])
    assert (SCHEDULE.reshape(6, 4, 64).sum(1) == 2).all()
    assert (SCHEDULE.reshape(24, 8, 8).sum(2) == 4).all()
    assert np.array_equal(np.unique(SCHEDULE.T, axis=0, return_counts=True)[1], [8] * 8)
    result = dict(labels=len(H), pairs=2164240, original=original(args.fresh),
                  wheel=experiment(args.fresh))
    (HERE / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    for name, item in result['wheel']['ideal_controls'].items():
        print(name, item['distinct'], item['minimum'], item['labels'])
    print('wheel', result['wheel']['minimum'], result['wheel']['labels'])
