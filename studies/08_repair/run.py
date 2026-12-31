import json
import os
import random
import sys
from functools import cache
from pathlib import Path

import numpy as np
import kinetape.planning as reference
from repair import HORIZON, SCALE, bound, solve, witness


SLACKS = (116, 154, 178, 196, 209, 220, 232, 241, 256)
WORDS = np.arange(SCALE)
PAIR = frozenset([1])


def drive(mask, size):
    velocity = [256 + 512 * (mask >> index & 1) for index in range(size)]
    travel = [0] * size
    peak = [0] * size
    for tick in range(HORIZON):
        travel = [dist + speed for dist, speed in zip(travel, velocity)]
        for index in range(1, size):
            peak[index] = max(peak[index], travel[index] - travel[index - 1])
        velocity = [(speed + front) // 2 for speed, front in zip(velocity, [768] + velocity)]
    return peak


def rollout(job, mask):
    weights, gaps = job
    peaks = drive(mask, len(weights))
    failures = []
    slow = 0
    for index, gap in enumerate(gaps):
        if peaks[index] > 4 * gap:
            failures.append((slow, gap))
        slow = (2 * slow + 1 - (mask >> index & 1)) % SCALE
    return failures


@cache
def table(rules):
    prediction = np.zeros(SCALE, dtype=int)
    for support in rules:
        active = WORDS & support == support
        prediction[active] = np.maximum(prediction[active], bound(support))
    return prediction


def optimize(job, prediction):
    weights, gaps = job
    size = len(weights)
    scores = np.full(SCALE, -(1 << 61), dtype=np.int64)
    scores[0] = 0
    following = np.empty_like(scores)
    half = SCALE // 2
    for index, (weight, gap) in enumerate(zip(weights, gaps)):
        following[1::2] = np.maximum(scores[:half], scores[half:])
        moving = np.where(prediction <= gap, scores + (weight << size) + (1 << index), -(1 << 61))
        following[::2] = np.maximum(moving[:half], moving[half:])
        scores, following = following, scores
    return int(scores.max()) % (1 << size)


def plan(job, rules):
    return optimize(job, table(frozenset(rules)))


def jobs(seed, size, count, gaps=SLACKS):
    rng = random.Random(seed)
    for trial in range(count):
        yield ([rng.randint(1, 50) * rng.choice((-1, 1)) for index in range(size)],
               [SCALE] + [rng.choice(gaps) for index in range(size - 1)])


def calibrate(seed=8100):
    rules = set(PAIR)
    trace = [solve(job, rules, plan, rollout) for job in jobs(seed, 16, 96)]
    calls = sum(map(len, trace))
    batch = set(PAIR)
    batch_failures = batch_edges = 0
    for index, job in enumerate(jobs(seed, 16, calls)):
        if index == len(trace):
            same_jobs = sorted(batch)
        edges = rollout(job, plan(job, PAIR))
        batch.update(witness(*edge) for edge in edges)
        batch_failures += bool(edges)
        batch_edges += len(edges)
    stats = dict(adaptive_trace=trace, calls_each=calls, adaptive_failed=calls - len(trace),
                 same_jobs=same_jobs if calls > len(trace) else sorted(batch),
                 adaptive_edges=sum(row[1] for task in trace for row in task),
                 batch_failed=batch_failures, batch_edges=batch_edges)
    return frozenset(rules), frozenset(batch), stats


def audit():
    peaks = []
    for slow in range(SCALE):
        mask = 1 << HORIZON
        for lag in range(HORIZON):
            if not slow >> lag & 1:
                mask |= 1 << (HORIZON - lag - 1)
        physical = drive(mask, HORIZON + 1)
        assert physical[-1] == 4 * bound(slow)
        run = max(map(len, format(mask, '09b')[::-1].split('1')))
        assert max(physical) == 4 * (SCALE - (SCALE >> run))
        peaks.append(physical[-1] // 4)
    exact = np.array(peaks)
    primes = set()
    checks = 0
    for slow, peak in enumerate(peaks):
        for gap in SLACKS:
            if peak <= gap:
                continue
            support = witness(slow, gap)
            assert support & slow == support and peaks[support] > gap
            smallest = min(sub.bit_count() for sub in range(SCALE)
                           if sub & slow == sub and peaks[sub] > gap)
            assert support.bit_count() == smallest
            checks += 1
            if all(peaks[slow ^ (1 << lag)] <= gap for lag in range(HORIZON) if slow >> lag & 1):
                primes.add(slow)
    for gap in SLACKS:
        assert np.array_equal(table(frozenset(primes)) > gap, exact > gap)
    return exact, frozenset(primes), checks


def greedy(primes, budget):
    selected = set(PAIR)
    thresholds = np.array(SLACKS)[:, None]
    while len(selected) < budget:
        def coverage(extra):
            return np.count_nonzero(table(frozenset(selected | {extra})) > thresholds), -extra
        selected.add(max(primes - selected, key=coverage))
    return frozenset(selected)


def crosscheck(job, rules):
    weights, gaps = job
    size = len(weights)
    terms = [(1 << idx, 1 << idx, (weight << size) + (1 << idx))
             for idx, weight in enumerate(weights)]
    penalty = 1 + sum(abs(value) for care, on, value in terms)
    for idx, gap in enumerate(gaps):
        for support in rules:
            if support.bit_length() <= idx and bound(support) > gap:
                care = (1 << idx) | sum(1 << (idx - lag - 1) for lag in range(HORIZON)
                                        if support >> lag & 1)
                terms.append((care, 1 << idx, -penalty))
    mask, score, width = reference.optimize(size, terms)
    assert mask == plan(job, rules) and score % (1 << size) == mask
    return width


def test(cases, models, exact):
    data = {}
    targets = [optimize(job, exact) for job in cases]
    failed = {}
    for name, rules in models.items():
        first_misses = set()
        calls = failed_edges = worst = 0
        for index, (job, expected) in enumerate(zip(cases, targets)):
            trace = solve(job, set(rules), plan, rollout)
            assert trace[-1][0] == expected
            if len(trace) > 1:
                first_misses.add(index)
            calls += len(trace)
            failed_edges += sum(row[1] for row in trace)
            worst = max(worst, len(trace))
        failed[name] = first_misses
        data[name] = dict(first_failed=len(first_misses), failed_calls=calls - len(cases),
                          calls=calls, violated_edges=failed_edges, max_calls=worst)
    for name, misses in failed.items():
        data[name]['adaptive_only_pass'] = len(misses - failed['adaptive'])
        data[name]['adaptive_only_fail'] = len(failed['adaptive'] - misses)
    return dict(cases=len(cases), reference_dp_calls=len(cases), results=data)


def replicate(exact, primes):
    rows = []
    for seed in range(9000, 9016):
        adaptive, batch, log = calibrate(seed)
        models = dict(adaptive=adaptive, batch=batch, same_jobs=frozenset(log['same_jobs']),
                      greedy=greedy(primes, len(adaptive)), pair=PAIR)
        misses = dict.fromkeys(models, 0)
        for job in jobs(seed + 1000, 48, 64):
            expected = optimize(job, exact)
            for name, rules in models.items():
                mask = plan(job, rules)
                failed = bool(rollout(job, mask))
                assert failed == (mask != expected)
                misses[name] += failed
        rows.append(dict(seed=seed, calibration_calls_each=log['calls_each'],
                         adaptive_failed=log['adaptive_failed'], batch_failed=log['batch_failed'],
                         sizes={name: len(rules) for name, rules in models.items()}, misses=misses))
    totals = {name: sum(row['misses'][name] for row in rows) for name in misses}
    wins = {name: sum(row['misses']['adaptive'] < row['misses'][name] for row in rows) for name in misses}
    return dict(rows=rows, totals=totals, adaptive_strict_wins=wins, test_calls_each=1024,
                calibration_calls_each=sum(row['calibration_calls_each'] for row in rows))


def exhaustive(exact):
    count = 0
    for job in jobs(8104, 9, 8):
        weights, gaps = job
        feasible = []
        for mask in range(512):
            count += 1
            if not rollout(job, mask):
                feasible.append((sum(value for idx, value in enumerate(weights) if mask >> idx & 1), mask))
        assert optimize(job, exact) == max(feasible)[1]
    return count


def main():
    root = Path(os.environ['KINETAPE_ROOT']).resolve()
    assert Path(reference.__file__).resolve() == root / 'kinetape/planning.py'
    assert __debug__ and HORIZON == 8
    adaptive, batch, stats = calibrate()
    exact, primes, checks = audit()
    models = dict(pair=PAIR, radius5=frozenset(word for word in primes if word < 32),
                  run_only=frozenset((1 << length) - 1 for length in range(1, 9)),
                  batch=batch, greedy=greedy(primes, len(adaptive)), adaptive=adaptive, full=primes,
                  all_gaps=frozenset(word for word in range(SCALE) if bound(word) > 112 and
                                     all(bound(word ^ (1 << lag)) < bound(word)
                                         for lag in range(HORIZON) if word >> lag & 1)))
    assert np.array_equal(np.maximum(table(models['all_gaps']), 112), np.maximum(exact, 112))
    failures = rollout(([1] * 4, [256, 256, 256, 154]), 12)
    assert failures == [(6, 154)] and table(models['run_only'])[6] <= 154
    widths = [crosscheck(job, rules) for job in jobs(8103, 12, 4) for rules in models.values()]
    output = dict(python=sys.version.split()[0], numpy=np.__version__, calibration=stats,
                  rules={name: sorted(rules) for name, rules in models.items()},
                  audit=dict(local_rollouts=SCALE, min_support_checks=checks, brute_rollouts=exhaustive(exact),
                             kinetape_calls=len(widths), max_width=max(widths),
                             falsifier_mask=12, falsifier_peak=bound(6)),
                  heldout=test(list(jobs(8101, 48, 256)), models, exact),
                  shifted=test(list(jobs(8102, 48, 256, tuple(range(112, 257)))), models, exact),
                  replication=replicate(exact, primes))
    Path(__file__).with_name('result.json').write_text(json.dumps(output, indent=2) + '\n')
    print('calibration:', stats['calls_each'], stats['adaptive_failed'], stats['batch_failed'], checks)
    print({key: value for key, value in output['replication'].items() if key != 'rows'})
    for name, rules in models.items():
        print(name, len(rules), *[output[split]['results'][name] for split in ('heldout', 'shifted')])


if __name__ == '__main__':
    main()
