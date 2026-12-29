"""Platoon braking with MuJoCo wheel contact and local range control.

Run from the project root: python -m examples.mujoco_fleet
"""
from __future__ import annotations

import argparse
import json
import time
from math import cos, sin, atan2

import mujoco as mj
import numpy as np

# One free chassis, two driven wheels and two low-friction spherical skids.
# Each car has its own copy of the ground. There is no inter-car contact solver.
XML = """
<mujoco model="kinetape_cart">
  <option timestep="0.002" integrator="implicitfast" cone="elliptic"/>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.1"/>
    <body name="cart" pos="0 0 0.066">
      <freejoint/>
      <geom type="box" pos="0 0 0.015" size="0.15 0.082 0.030" mass="1.8"/>
      <geom type="sphere" pos="0.12 0 -0.045" size="0.02" mass="0.04"
            priority="1" friction="0.01 0.001 0.001"/>
      <geom type="sphere" pos="-0.12 0 -0.045" size="0.02" mass="0.04"
            priority="1" friction="0.01 0.001 0.001"/>
      <body name="left" pos="0 0.106 0">
        <joint name="l" type="hinge" axis="0 1 0" damping="0.001" armature="0.001"/>
        <geom type="cylinder" size="0.065 0.018" euler="90 0 0" mass="0.18"/>
      </body>
      <body name="right" pos="0 -0.106 0">
        <joint name="r" type="hinge" axis="0 1 0" damping="0.001" armature="0.001"/>
        <geom type="cylinder" size="0.065 0.018" euler="90 0 0" mass="0.18"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <velocity joint="l" kv="0.12" forcerange="-0.35 0.35"/>
    <velocity joint="r" kv="0.12" forcerange="-0.35 0.35"/>
  </actuator>
</mujoco>
"""
STATE = mj.mjtState.mjSTATE_INTEGRATION
SUBSTEPS = 20  # 25 Hz decisions, 500 Hz physics
LANE_WIDTH = 1.45
SPACING = 0.62
SPEED = 0.8
WHEEL_RADIUS = 0.065
HALF_TRACK = 0.106


class Fleet:
    """A deterministic, sequential KineTape model backed by one scratch MjData."""

    radius = 1.0

    def __init__(self):
        self.m = mj.MjModel.from_xml_string(XML)
        self.d = mj.MjData(self.m)
        self.size = mj.mj_stateSize(self.m, STATE)

    def pack(self, d):
        state = np.empty(2 + self.size)
        state[:2] = d.qpos[:2]
        mj.mj_getState(self.m, d, state[2:], STATE)
        return state

    def new_car(self, lane, rank):
        d = mj.MjData(self.m)
        d.qpos[:2] = -SPACING * rank, LANE_WIDTH * lane
        return d

    def advance(self, d, action, xy):
        # A forward range sensor limits speed. A heading servo keeps the lane.
        w, x, y, z = d.qpos[3:7]
        yaw = atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        speed, lane_y = action
        for px, py in xy:
            dx, dy = px - d.qpos[0], py - d.qpos[1]
            ahead = dx * cos(yaw) + dy * sin(yaw)
            lateral = dy * cos(yaw) - dx * sin(yaw)
            if ahead > 0 and abs(lateral) < 0.27:
                speed = min(speed, max(0., 4. * (ahead - 0.36)))
        steer = HALF_TRACK * (-4 * yaw - 3 * (d.qpos[1] - lane_y))
        d.ctrl[:] = (speed - steer) / WHEEL_RADIUS, (speed + steer) / WHEEL_RADIUS
        mj.mj_step(self.m, d, nstep=SUBSTEPS)

    def step(self, t, i, state, action, ids, neighbors):
        mj.mj_setState(self.m, self.d, state[2:], STATE)
        self.advance(self.d, action, neighbors[:, :2])
        return self.pack(self.d)


LANES, DEPTH, TICKS = 4, 6, 110
BRAKE = range(20, 45)
N = LANES * DEPTH


def schedule(brake=False, *, lanes=LANES, depth=DEPTH, ticks=TICKS):
    actions = np.empty((ticks, lanes * depth, 2))
    actions[:, :, 0] = SPEED
    actions[:, :, 1] = LANE_WIDTH * (np.arange(lanes * depth) // depth)
    if brake:
        actions[BRAKE.start:BRAKE.stop, 0, 0] = 0
    return actions


def fresh_fleet(model, count=N, depth=DEPTH):
    return [model.new_car(i // depth, i % depth) for i in range(count)]


def scenario(lanes=LANES, depth=DEPTH, ticks=TICKS):
    """Return the three arguments for Tape(*scenario())."""
    if min(lanes, depth, ticks) < 1:
        raise ValueError("lanes, depth and ticks must be positive")
    model = Fleet()
    cars = fresh_fleet(model, lanes * depth, depth)
    initial = np.stack([model.pack(car) for car in cars])
    return model, initial, schedule(lanes=lanes, depth=depth, ticks=ticks)


def brake_edits(lane=0, rank=0, start=20, duration=25, *, depth=DEPTH):
    """Stop a single cart for a block of control ticks. Rank 0 leads a lane."""
    from kinetape import Edit

    if not (lane >= 0 and 0 <= rank < depth and start >= 0 and duration > 0):
        raise ValueError("invalid braking interval or vehicle index")
    return [Edit(t, lane * depth + rank, np.array([0., LANE_WIDTH * lane]))
            for t in range(start, start + duration)]


def continuous(model, commands, depth=DEPTH):
    """No tape, no spatial index, no restore. One persistent MjData per robot."""
    ticks, count, _ = commands.shape
    cars = fresh_fleet(model, count, depth)
    states = np.empty((ticks + 1, count, model.size + 2))
    states[0] = [model.pack(car) for car in cars]
    wheel_ids = np.flatnonzero(model.m.geom_type == mj.mjtGeom.mjGEOM_CYLINDER)
    wheel_contact_samples = 0
    for t, actions in enumerate(commands):
        # Freeze positions first so iteration order cannot change observations.
        xy = np.array([car.qpos[:2] for car in cars])
        for i, car in enumerate(cars):
            mask = np.linalg.norm(xy - xy[i], axis=1) <= model.radius
            mask[i] = False
            model.advance(car, actions[i], xy[mask])
            if any(car.warning.number):
                raise RuntimeError(f"MuJoCo warning at tick {t}, car {i}")
            if all(wheel in car.contact.geom for wheel in wheel_ids):
                wheel_contact_samples += 1
            states[t+1, i] = model.pack(car)
    return states, wheel_contact_samples


def require(test, message):
    if not test:
        raise AssertionError(message)


def match(label, actual, expected):
    """First mismatch includes frame, vehicle and packed field, even for -0."""
    a = np.ascontiguousarray(actual)
    b = np.ascontiguousarray(expected)
    require(a.shape == b.shape and a.dtype == b.dtype == np.float64, label)
    require(np.isfinite(a).all(), f"{label}: non-finite state")
    mismatch = np.argwhere(a.view(np.uint64) != b.view(np.uint64))
    if len(mismatch):
        t, i, col = mismatch[0]
        raise AssertionError(f"{label}: tick {t}, car {i}, field {col}")


def summarize(model, base, branch):
    """Check the nontrivial causal and physical content of this scenario."""
    match("prefix", branch[:BRAKE.start+1], base[:BRAKE.start+1])
    match("unaffected lanes", branch[:, DEPTH:], base[:, DEPTH:])
    dt = model.m.opt.timestep * SUBSTEPS
    delta_v = np.diff(base[:, :DEPTH, 0] - branch[:, :DEPTH, 0], axis=0) / dt
    drops = delta_v > 0.1
    require(drops.any(axis=0).all(), "braking did not reach all followers")
    slowdown = np.argmax(drops, axis=0)
    require(np.all(np.diff(slowdown) > 0), "expected a delayed braking wave")
    xy = branch[:, :DEPTH, :2]
    distance = np.linalg.norm(xy[:, :, None, :] - xy[:, None, :, :], axis=-1)
    rows, cols = np.triu_indices(DEPTH, k=1)
    d = distance[:, rows, cols]
    within = d <= model.radius
    gained = np.count_nonzero(~within[:-1] & within[1:])
    lost = np.count_nonzero(within[:-1] & ~within[1:])
    require(gained > 0 and lost > 0, "expected changes in local connectivity")
    require(d.min() > 0.30, "center gap smaller than chassis length")
    return {
        "first_slowdown_tick": slowdown.tolist(),
        "minimum_sampled_center_gap_m": float(d.min()),
        "sensor_edges_gained": int(gained),
        "sensor_edges_lost": int(lost),
    }


def merge_case():
    """Make a sensor link that never existed anywhere on the base trajectory."""
    from kinetape import Edit, Tape

    depth = 3
    model, initial, base = scenario(lanes=2, depth=depth, ticks=152)
    base[:25, depth:, 0] = 0  # Stagger the second lane by one second.
    tape = Tape(model, initial, base)
    merge = base.copy()
    merge[37:, 0, 1] = LANE_WIDTH
    edits = [Edit(t, 0, merge[t, 0]) for t in range(37, len(merge))]
    branch = tape.fork(edits)
    family = tape.compile([edits])
    original, _ = continuous(model, base, depth)
    native, _ = continuous(model, merge, depth)
    match("merge base vs continuous", tape.states, original)
    match("merge fork vs continuous", branch.states, native)
    match("compiled base vs continuous", family.states(0), original)
    match("compiled merge vs continuous", family.states(1), native)

    def closest(states):
        diff = states[:, :depth, None, :2] - states[:, None, depth:, :2]
        return np.linalg.norm(diff, axis=-1).min(axis=(1, 2))

    gap_before = closest(original)
    gap_after = closest(native)
    require(gap_before.min() > model.radius, "base lanes already in range")
    require(0.30 < gap_after.min() < model.radius, "unexpected crossing gap")
    delay = original[:, depth:, 0] - native[:, depth:, 0]
    require((delay[-1] > 0.01).all(), "not all three vehicles responded")
    return {
        "mujoco": mj.__version__,
        "numpy": np.__version__,
        "ticks": len(base),
        "cars": 2 * depth,
        "first_cross_lane_sensor_frame": int(np.argmax(gap_after <= model.radius)),
        "minimum_cross_lane_gap_m": [float(gap_before.min()), float(gap_after.min())],
        "lane_1_first_frame_over_1mm_behind": np.argmax(delay > 0.001, axis=0).tolist(),
        "lane_1_final_loss_m": delay[-1].tolist(),
        "fork_evaluations": int(branch.evaluations),
        "full_evaluations": len(base) * 2 * depth,
        "base_and_fork_byte_equal_to_continuous": True,
        "both_compiled_masks_byte_equal_to_continuous": True,
    }


def main():
    from kinetape import Tape

    model, initial, actions = scenario()
    edited = schedule(brake=True)
    edits = brake_edits()

    start = time.perf_counter()
    tape = Tape(model, initial, actions)
    record = time.perf_counter()
    branch = tape.fork(edits)
    fork = time.perf_counter()
    rerun = tape.rerun(edits)
    replay = time.perf_counter()

    # Stronger comparison when a practitioner knows the isolated lane a priori.
    # This example is time/ID-independent and the first lane retains its IDs.
    first = BRAKE.start
    suffix = Tape(model, tape.states[first, :DEPTH], edited[first:, :DEPTH])
    lane_replay = time.perf_counter()

    original, contacts = continuous(model, schedule())
    changed, edited_contacts = continuous(model, edited)
    require(min(contacts, edited_contacts) > 0, "no double-wheel contacts")
    match("base vs continuous", tape.states, original)
    match("fork vs full replay", branch.states, rerun.states)
    match("fork vs continuous", branch.states, changed)
    match("known lane suffix vs continuous", suffix.states, changed[first:, :DEPTH])
    require(rerun.evaluations == N * TICKS, "full replay did not run every step")
    require(0 < branch.evaluations < rerun.evaluations, "no sparse work saved")

    print(json.dumps({
        "mujoco": mj.__version__,
        "numpy": np.__version__,
        "cars": N,
        "lanes": LANES,
        "ticks": TICKS,
        "seconds_per_tick": model.m.opt.timestep * SUBSTEPS,
        "mujoco_substeps_per_evaluation": SUBSTEPS,
        "action_edits": len(edits),
        "snapshots_compared_per_pair": (TICKS + 1) * N,
        "float64_per_snapshot": int(model.size + 2),
        "both_wheels_touching_samples": [contacts, edited_contacts],
        "base_vs_continuous_byte_equal": True,
        "fork_vs_continuous_byte_equal": True,
        "fork_vs_rerun_byte_equal": True,
        "known_lane_suffix_vs_continuous_byte_equal": True,
        "fork_evaluations": int(branch.evaluations),
        "rerun_evaluations": int(rerun.evaluations),
        "known_lane_suffix_evaluations": DEPTH * (TICKS - first),
        "single_run_seconds": {
            "record": record - start, "fork": fork - record, "rerun": replay - fork,
            "known_lane_suffix_record": lane_replay - replay,
        },
        **summarize(model, original, branch.states),
    }, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--merge", action="store_true",
                        help="test a lane change that creates a new dependency")
    if parser.parse_args().merge:
        print(json.dumps(merge_case(), indent=2))
    else:
        main()
