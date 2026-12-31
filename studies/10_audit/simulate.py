import json
import os
from math import atan2, cos, sin
from pathlib import Path

import mujoco as mj
import numpy as np

from examples.mujoco_fleet import XML


ROOT = Path(os.environ['KINETAPE_ROOT']).resolve()
BOOK = json.loads((ROOT / 'results/shared_book.json').read_text())
TABLE = np.array(BOOK['counts'])
THRESHOLDS = np.array(BOOK['thresholds'])
TIMES = (10 + np.arange(24) * 4 + BOOK['sample_ticks']) * 20
REQUESTS = np.vstack([np.full((10, 64), .6),
                      np.where(BOOK['schedule'], .85, .35).repeat(4, axis=0)])


def replay(gaps, cap=.48, mass=1.):
    model = mj.MjModel.from_xml_string(XML)
    model.body_mass[1] *= mass
    model.body_inertia[1] *= mass
    mj.mj_setConst(model, mj.MjData(model))
    assert model.opt.timestep == .002
    controls = np.vstack([REQUESTS, REQUESTS[-1:]])
    length = 20 * len(controls)
    velocities = np.zeros((8, 9, length + 1, 8))
    positions = np.zeros_like(velocities)
    lateral = np.zeros_like(velocities)
    for lane in range(8):
        home = -np.cumsum(np.r_[0., gaps[lane]])
        for case in range(9):
            first = max(case - 1, 0)
            speeds = velocities[lane, case]
            path = positions[lane, case]
            side = lateral[lane, case]
            if first:
                speeds[:, :first] = velocities[lane, 0, :, :first]
                path[:, :first] = positions[lane, 0, :, :first]
                side[:, :first] = lateral[lane, 0, :, :first]
            for rank in range(first, 8):
                data = mj.MjData(model)
                data.qpos[:2] = home[rank], lane * .8
                path[0, rank] = home[rank]
                side[0, rank] = lane * .8
                for tick, speed in enumerate(controls[:, 8 * lane + rank]):
                    if tick >= 10 and rank == case - 1:
                        speed = min(speed, cap)
                    start = tick * 20
                    real, roll, pitch, turn = data.qpos[3:7]
                    yaw = atan2(2 * (real * turn + roll * pitch), 1 - 2 * (pitch**2 + turn**2))
                    steer = .106 * (-4 * yaw - 3 * (data.qpos[1] - lane * .8))
                    if rank:
                        headway = ((path[start, rank - 1] - path[start, rank]) * cos(yaw)
                                   + (side[start, rank - 1] - side[start, rank]) * sin(yaw))
                        speed = min(speed, max(0., 4 * (headway - .36)))
                    data.ctrl[:] = (speed - steer) / .065, (speed + steer) / .065
                    for index in range(start + 1, start + 21):
                        mj.mj_step(model, data)
                        speeds[index, rank] = data.qvel[0]
                        path[index, rank] = data.qpos[0]
                        side[index, rank] = data.qpos[1]
                assert not data.warning.number.any()
    spacing = float(np.min(-np.diff(positions, axis=-1)))
    assert spacing > .4 and np.max(abs(lateral - .8 * np.arange(8)[:, None, None, None])) < 1e-6
    return velocities, spacing


def traces(speeds, offsets):
    labels, lanes = np.arange(-1, 64)[:, None], np.arange(8)
    cases = np.where(labels // 8 == lanes, labels % 8 + 1, 0)
    samples = speeds[:, :, TIMES[:, None] + offsets, :]
    bits = (samples > THRESHOLDS[:, None, None])[lanes, cases]
    flags = bits.transpose(3, 0, 1, 4, 2).reshape(len(offsets), 65, 64, 24).astype('i1')
    baseline = flags[offsets.tolist().index(0)]
    return baseline.sum(1, dtype='i1')[None, :, None] + (flags - baseline)
