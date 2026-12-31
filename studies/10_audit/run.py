import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np
import scipy
from kinetape.probe import decode

from decoder import certificate, compact, distances, score
from simulate import BOOK, ROOT, TABLE, THRESHOLDS, TIMES, replay, traces


OFFSETS = np.arange(-29, 21)
SEED = 317004
ORIGINAL = TABLE, np.arange(65), None


def window(words, advance):
    return words[abs(OFFSETS + advance) <= 20]


def boundary(words):
    scan = []
    for offset, group in zip(np.arange(-20, 21), window(words, 0)):
        rows = group.reshape(-1, 24)
        actual = np.repeat(np.arange(65), 64)
        matrix = distances(rows, TABLE)
        self_distance = matrix[np.arange(len(rows)), actual].copy()
        matrix[np.arange(len(rows)), actual] = 25
        scan.append(dict(ms=int(2 * offset), nearest_other=int(matrix.min()),
                         wrong=int((matrix <= 3).sum()), correct=int((self_distance <= 3).sum())))
    first = min(abs(item['ms']) for item in scan if item['wrong'])
    assert first == 32
    witness = words[OFFSETS == 16][0, 32, 4]
    assert decode(TABLE, witness, 7) == 23
    changed = np.flatnonzero(witness != TABLE[32])
    assert len(changed) == 4 and np.count_nonzero(witness != TABLE[23]) == 3
    return dict(first_abs_ms=first, scan=scan, true_cart=31, late_sensor=4,
                predicted_cart=22, slots_one_based=(changed + 1).tolist(),
                actual=TABLE[32].tolist(), observed=witness.tolist(), target=TABLE[23].tolist())


def design(words):
    candidates = []
    for advance in range(10):
        assert np.all(words[OFFSETS == -advance] == TABLE[:, None])
        book = compact(window(words, advance))
        check = certificate(book)
        candidates.append(dict(advance_ms=2 * advance, **check,
                               nominal_decoder=score(book, ORIGINAL, 3)))
    best = max(candidates, key=lambda entry: (entry['distance'], entry['nominal_decoder']['correct']))
    assert best['advance_ms'] == 16 and best['distance'] == 4
    return candidates, best['advance_ms'] // 2


def evaluate(words, advance, unshifted, corrected):
    before, after = (compact(window(words, shift)) for shift in (0, advance))
    scores = dict(original=score(before, ORIGINAL, 3), advance_alone=score(after, ORIGINAL, 3),
                  dictionary_alone=score(before, unshifted, 0), combined=score(after, corrected, 1))
    assert all(sum(group.values()) == 41 * 65 * 64 for group in scores.values())
    return scores


def fresh_world(gaps, cap, mass):
    speeds, minimum = replay(gaps, cap, mass)
    return traces(speeds, OFFSETS), minimum


def audit(velocities, spacing, world_source):
    assert BOOK['hypotheses'] == [[]] + [[cart] for cart in range(64)]
    with np.load(ROOT / 'results/shared_speeds.npz', allow_pickle=False) as frozen:
        fresh = velocities[:, :, 220:2121:20].reshape(8, 9, 24, 4, 8)
        delta = float(np.max(abs(fresh - frozen['following'])))
    assert delta < 1e-8 and certificate(ORIGINAL)['distance'] == 7
    words = traces(velocities, OFFSETS)
    attack = boundary(words)
    search, advance = design(words)
    unshifted = compact(window(words, 0))
    corrected = compact(window(words, advance))
    margin = float(abs(velocities[:, :, TIMES - advance] - THRESHOLDS[:, None]).min())
    nominal = evaluate(words, advance, unshifted, corrected)
    assert nominal['combined']['correct'] == 170560
    rng = np.random.default_rng(SEED)
    held = []
    for world in range(3):
        gaps = rng.uniform(.66, .74, (8, 7))
        cap, mass = rng.uniform(.46, .50), rng.uniform(.9, 1.1)
        held_words, minimum = world_source(gaps, cap, mass)
        scores = evaluate(held_words, advance, unshifted, corrected)
        held.append(dict(world=world, cap=cap, mass=mass, min_spacing=minimum, scores=scores))
    total = {name: {key: sum(entry['scores'][name][key] for entry in held) for key in values}
             for name, values in nominal.items()}
    files = {name: hashlib.sha256((ROOT / 'results' / name).read_bytes()).hexdigest()
             for name in ['shared_book.json', 'shared_speeds.npz']}
    result = dict(inputs=files, numpy=np.__version__, scipy=scipy.__version__, mujoco=mujoco.__version__,
                  max_speed_delta=delta, nominal_min_spacing=spacing, attack=attack, search=search,
                  selected_advance_ms=2 * advance, advanced_margin=margin, nominal=nominal,
                  holdout_seed=SEED, held=held, holdout_total=total)
    Path(__file__).with_name('result.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(dict(nominal=nominal, holdout=total, margin=margin)))


if __name__ == '__main__':
    audit(*replay(np.full((8, 7), .7)), fresh_world)
