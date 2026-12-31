import hashlib
import json
import os
import time
from collections import defaultdict
from pathlib import Path

import mujoco as mj
import numpy as np
from benchmarks import probe_native as native
from policy import guards, requests
from verify import verify


ROOT = Path(os.environ['KINETAPE_ROOT']).resolve()
SOURCE = (ROOT / 'results/shared_book.json').read_bytes()
BOOK = json.loads(SOURCE)
LABELS = BOOK['hypotheses']
COUNTS = np.array(BOOK['counts'])
LENGTH = 12
APPROACH, DELAY, BRAKE = 40, 12, 12
EVERY = tuple(index for index in range(64) if index % 8)
HOME = np.column_stack((-0.70 * (native.INDEX % 8), native.LANE_Y))
STATE = mj.mjtState.mjSTATE_INTEGRATION


def channel(clean):
    yield clean
    for slot, original in enumerate(clean):
        values = set(COUNTS[:, slot].tolist())
        values.add(next(value for value in range(65) if value not in values))
        for replacement in sorted(values - {original}):
            received = clean.copy()
            received[slot] = replacement
            yield received


def decisions(clean):
    variants = {}
    for received in channel(clean):
        robust = guards(received, COUNTS, LABELS)
        naive = guards(received, COUNTS, LABELS, nearest=True)
        variants.setdefault((robust, naive), received.tolist())
    return variants


class Rollout:
    def __init__(self, model, owner, state=None):
        self.model, self.owner = model, owner
        self.data = native.fresh(model, HOME)
        if state is not None:
            mj.mj_setState(model, self.data, state, STATE)
        self.pos = self.data.qpos.reshape(64, 9)
        self.vel = self.data.qvel.reshape(64, 8)
        self.first = self.pos[:, 0].copy()
        self.rows = np.zeros(8, dtype=int)
        self.frames = np.zeros(8, dtype=int)
        self.min_dx = np.full(8, np.inf)
        self.min_dy = np.full(8, np.inf)
        self.min_vx = np.full(8, np.inf)
        self.observe()

    def observe(self):
        longitudinal = self.pos[:, 0].reshape(8, 8)
        gaps = longitudinal[:, :-1] - longitudinal[:, 1:]
        self.min_dx = np.minimum(self.min_dx, gaps.min(axis=1))
        lateral = np.abs(self.pos[:, 1] - native.LANE_Y).reshape(8, 8).max(axis=1)
        self.min_dy = np.minimum(self.min_dy, 0.8 - 2 * lateral)
        self.min_vx = np.minimum(self.min_vx, self.vel[:, 0].reshape(8, 8).min(axis=1))

    def contacts(self):
        pairs = self.owner[self.data.contact.geom]
        hits = pairs[(pairs[:, 0] >= 0) & (pairs[:, 1] >= 0) & (pairs[:, 0] != pairs[:, 1])]
        if len(hits):
            assert np.all(hits[:, 0] // 8 == hits[:, 1] // 8)
            counts = np.bincount(hits[:, 0] // 8, minlength=8)
            self.rows += counts
            self.frames += counts > 0

    def tick(self, command=None):
        if command is not None:
            wheels = native.control(self.pos, command)
            assert np.max(np.abs(wheels[:, 0] - wheels[:, 1])) < 0.001
            assert np.ptp(self.pos[:, 0]) < 20
            self.data.ctrl[:] = wheels.ravel()
        for _ in range(native.SUBSTEPS):
            mj.mj_step(self.model, self.data)
            self.contacts()
            self.observe()

    def progress(self):
        return (self.pos[:, 0] - self.first).reshape(8, 8).sum(axis=1)

    def finish(self):
        mj.mj_forward(self.model, self.data)
        self.contacts()
        assert not self.data.warning.number.any()
        assert np.isfinite(self.pos).all() and np.isfinite(self.vel).all()
        assert self.min_dx.min() > 0 and self.min_dy.min() > 0.79999
        return dict(net_m=self.progress(), min_center_bound_m=np.minimum(self.min_dx, self.min_dy),
                    contact_rows=self.rows, contact_lane_frames=self.frames, min_vx=self.min_vx,
                    end_max_abs_vx=np.abs(self.vel[:, 0]).reshape(8, 8).max(axis=1))


def probe(model, owner, fault):
    sim = Rollout(model, owner)
    for _ in range(native.WARM):
        sim.tick(np.full(64, 0.60))
    counts = []
    for slot in range(LENGTH):
        speeds = np.where(BOOK['schedule'][slot], 0.85, 0.35)
        speeds[fault] = np.minimum(speeds[fault], 0.48)
        for tick in range(1, 5):
            sim.tick(speeds)
            if tick == BOOK['sample_ticks'][slot]:
                counts.append((sim.vel[:, 0] > BOOK['thresholds'][slot]).reshape(8, 8).sum(axis=1))
    snapshot = np.empty(mj.mj_stateSize(model, STATE))
    mj.mj_getState(model, sim.data, snapshot, STATE)
    return np.array(counts).T, snapshot, sim.finish()


def continuation(model, owner, snapshot, fault, mask):
    sim = Rollout(model, owner, snapshot)
    for _ in range(APPROACH):
        speeds = requests(sim.pos, mask)
        speeds[fault] = np.minimum(speeds[fault], 0.48)
        sim.tick(speeds)
    travel = sim.progress()
    pre_frames = sim.frames.copy()
    sim.data.ctrl.reshape(64, 2)[fault] = 0.0
    for _ in range(DELAY):
        sim.tick()
    for _ in range(BRAKE):
        sim.data.ctrl[:] = 0.0
        sim.tick()
    return dict(approach_m=travel, approach_contact_lane_frames=pre_frames, **sim.finish())


def lane_stats(stats, lane):
    return {key: values[lane].item() for key, values in stats.items()}


def combine(parts):
    totals = {}
    for key in parts[0]:
        operation = min if key.startswith('min_') else max if key.startswith('end_') else sum
        totals[key] = operation(part[key] for part in parts)
    return totals


def rank_of(fault, lane):
    return fault[0] % 8 if fault and fault[0] // 8 == lane else -1


def local(mask, lane):
    return tuple(cart for cart in mask if cart // 8 == lane)


def main():
    assert Path(native.__file__).resolve().parents[1] == ROOT
    assert LABELS == [[]] + [[index] for index in range(64)]
    model = native.world()
    owner = native.owners(model)
    rows = []
    start = time.monotonic()
    result = dict(book_sha256=hashlib.sha256(SOURCE).hexdigest(), mujoco=mj.__version__,
                  numpy=np.__version__, positive_control=native.positive_control(model, owner, HOME),
                  radius_m=native.cart_radius(model, owner), slots=LENGTH, approach=APPROACH,
                  delay=DELAY, brake=BRAKE, cases=rows)
    batches = {rank: ([] if rank == -1 else list(range(rank, 64, 8))) for rank in range(-1, 8)}
    history = {}
    for rank, faults in batches.items():
        history[rank] = probe(model, owner, faults)
    print('probes', round(time.monotonic()-start, 1), flush=True)
    needed = defaultdict(set)
    for index, fault in enumerate(LABELS):
        sources = [history[rank_of(fault, lane)] for lane in range(8)]
        clean = sum(source[0][lane] for lane, source in enumerate(sources))
        stats = combine([lane_stats(source[2], lane) for lane, source in enumerate(sources)])
        assert np.array_equal(clean, COUNTS[index, :LENGTH])
        variants = decisions(clean)
        masks = list(dict.fromkeys([(), EVERY] + [mask for pair in variants for mask in pair]))
        for mask in masks:
            for lane in range(8):
                needed[rank_of(fault, lane), lane].add(local(mask, lane))
        pairs = [dict(union=masks.index(robust), nearest=masks.index(naive), witness=received)
                 for (robust, naive), received in variants.items()]
        rows.append(dict(fault=fault, readings=clean.tolist(), probe=stats, masks=masks, pairs=pairs))
    cached = {}
    runs = 0
    for rank, faults in batches.items():
        actions = [sorted(needed[rank, lane]) for lane in range(8)]
        for column in range(max(map(len, actions))):
            masks = [options[column] if column < len(options) else () for options in actions]
            data = continuation(model, owner, history[rank][1], faults, sum(masks, ()))
            runs += 1
            for lane, mask in enumerate(masks):
                cached[rank, lane, mask] = lane_stats(data, lane)
        print('rank', rank, 'runs', runs, 'seconds', round(time.monotonic()-start, 1), flush=True)
    result['packed_runs'] = runs
    for row in rows:
        row['trials'] = []
        for mask in row.pop('masks'):
            parts = [cached[rank_of(row['fault'], lane), lane, local(mask, lane)] for lane in range(8)]
            row['trials'].append(dict(guard=list(mask), **combine(parts)))
    output = Path(__file__).with_name('result.json')
    checks = []
    for index in (9, 20):
        row = rows[index]
        counts, snapshot, _ = probe(model, owner, row['fault'])
        assert counts.sum(axis=0).tolist() == row['readings']
        biggest = max(pair['union'] for pair in row['pairs'])
        for choice in (0, 1, biggest):
            expected = row['trials'][choice]
            actual = continuation(model, owner, snapshot, row['fault'], expected['guard'])
            direct = combine([lane_stats(actual, lane) for lane in range(8)])
            differences = {key: abs(value - expected[key]) for key, value in direct.items()}
            checks.append(dict(fault=row['fault'], choice=choice, absolute_errors=differences))
            print(index, choice, 'contact rows', direct['contact_rows'], 'error', max(differences.values()), flush=True)
    result['full_world_checks'] = checks
    result['summary'] = verify(result)
    output.write_text(json.dumps(result, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
