"""Offline deterministic study. Run with the supplied single-thread Python environment."""
import itertools
import json
import platform
from collections import defaultdict
from pathlib import Path
from time import perf_counter

import numpy as np
import scipy

from experiment import LOW, HIGH, LIMIT, fit, numerical, observe, ode_replay, shoot
from switch import identify, plan


def task_for(rng):
    return (rng.uniform(.08, .92, 2), rng.uniform(.08, .92, 2), rng.integers(4, 8, 2),
            rng.choice([-1, 1], 2), rng.uniform(2.5, 3.8))


def evaluate(plant, task, command, order=None):
    start, target, counts, signs, deadline = task
    assert np.max(abs(command)) <= LIMIT and np.all(command * signs > 0)
    point, times, walls = shoot(plant, start, command, deadline)
    matched = np.array_equal(np.bincount(walls // 2, minlength=2), counts)
    error = np.linalg.norm(point - target)
    if order is not None:
        assert matched and tuple(walls) == order and error < 1e-9
    return float(error), int(matched)


def summary(records):
    errors, match = np.array(records).T
    return dict(n=len(records), counts_correct=int(sum(match)),
                within_1mm_and_counts=int(sum((errors <= .001) * match)),
                median_m=float(np.median(errors)), p95_m=float(np.percentile(errors, 95)),
                max_m=float(max(errors)))


def main():
    rng = np.random.default_rng(901731)
    results, timings = defaultdict(list), defaultdict(list)
    calls, shooting, parameter_error, ode_errors = [], [], [], []
    trace_sizes, orders, speeds = [], set(), []
    for index in range(256):
        plant = rng.uniform(LOW, HIGH)
        task = task_for(rng)
        exact = observe(plant)
        trace_sizes.append(sum(len(times) for times, walls in exact))
        for precision in ([None, 6, 5] if index < 128 else [None]):
            label = {None: 'exact', 6: '1us', 5: '10us'}[precision]
            traces = exact if precision is None else [(times.round(precision), walls)
                                                       for times, walls in exact]
            started = perf_counter()
            model = identify(traces)
            command, order = plan(model, *task)
            timings['direct'].append(perf_counter() - started)
            results[label + '_direct'].append(evaluate(plant, task, command,
                                                        order if precision is None else None))
            if precision is None:
                orders.add(order)
                speeds.append(float(max(abs(command))))
                parameter_error.append(float(max(abs(model - plant))))
                ablation = model.copy()
                ablation[8:] = 1.0
                simple, _ = plan(ablation, *task)
                results['exact_ignore_tangent'].append(evaluate(plant, task, simple))
                if index < 24:
                    point, ode_order = ode_replay(plant, task[0], command, task[-1])
                    assert ode_order == order
                    ode_errors.append(float(np.linalg.norm(point - task[1])))
            else:
                updated, updates = fit(traces, model)
                assert updates == 13
                polished, _ = plan(updated, *task)
                results[label + '_one_step'].append(evaluate(plant, task, polished))
            started = perf_counter()
            estimate, fits = fit(traces)
            rival, shots = numerical(estimate, *task)
            timings['numerical'].append(perf_counter() - started)
            results[label + '_numerical'].append(evaluate(plant, task, rival))
            calls.append(fits)
            shooting.append(shots)
    assert max(ode_errors) < 1e-9 and max(parameter_error) < 1e-9
    corner_rng = np.random.default_rng(901732)
    worst = 0.0
    for flags in itertools.product((0, 1), repeat=12):
        plant = np.where(flags, HIGH, LOW)
        task = task_for(corner_rng)
        model = identify(observe(plant))
        worst = max(worst, float(max(abs(model - plant))))
        command, order = plan(model, *task)
        results['corners_direct'].append(evaluate(plant, task, command, order))
    assert worst < 1e-9
    report = dict(seed=901731, corner_seed=901732, python=platform.python_version(),
                  numpy=np.__version__, scipy=scipy.__version__,
                  tests={key: summary(data) for key, data in results.items()},
                  max_parameter_error=max(parameter_error), max_corner_parameter_error=worst,
                  ode_cases=len(ode_errors), ode_max_m=max(ode_errors),
                  distinct_orders=len(orders), max_command=max(speeds),
                  calibration_events_range=[min(trace_sizes), max(trace_sizes)],
                  median_fit_calls=float(np.median(calls)),
                  median_shooting_calls=float(np.median(shooting)))
    Path(__file__).with_name('result.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    print('Median compute ms:', {key: round(np.median(data).item() * 1000, 3)
                                 for key, data in timings.items()})


if __name__ == '__main__':
    main()
