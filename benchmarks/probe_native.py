"""Continuous, single-world MuJoCo replay for the anonymous fleet probe.

Run from the checkout after creating the corresponding codebooks:
    python -m benchmarks.probe_native > results/probe_native.json
    python -m benchmarks.probe_native --shared > results/shared_native.json
The decoder receives a count vector. Ground truth is used for evaluation.
The default protocol samples the two-fault book. The shared protocol sweeps
the complete healthy and single-fault domain with tighter initial spacing.
"""

from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import math
import xml.etree.ElementTree as ET
from copy import deepcopy
from pathlib import Path

import mujoco as mj
import numpy as np

from examples.mujoco_fleet import XML, Fleet

ROOT = Path(__file__).resolve().parents[1]
N, SIDE = 64, 8
WARM, SLOTS, TICKS, SUBSTEPS = 10, 24, 4, 20
INDEX = np.arange(N)
LANE_Y = 0.8 * (INDEX // SIDE)
PAIR_I, PAIR_J = np.triu_indices(N, 1)


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def world(count=N):
    """Identical cart XML, one common ground, unmodified collision masks."""
    root = ET.fromstring(XML)
    body = root.find("worldbody")
    cart = body.find("body")
    body.remove(cart)
    act = root.find("actuator")
    motors = list(act)
    act.clear()
    for i in range(count):
        item = deepcopy(cart)
        for node in item.iter():
            if "name" in node.attrib:
                node.set("name", f"{node.get('name')}_{i}")
        body.append(item)
        for motor in motors:
            copy = deepcopy(motor)
            copy.set("joint", f"{motor.get('joint')}_{i}")
            act.append(copy)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    require(
        (model.nq, model.nv, model.nu) == (9 * count, 8 * count, 2 * count),
        "unexpected cart layout",
    )
    require(model.opt.timestep == 0.002, "physics timestep mismatch")
    return model


def owners(model, count=N):
    labels = np.full(model.nbody, -1)
    for i in range(count):
        labels[model.body(f"cart_{i}").id] = i
    owner = labels[model.body_rootid[model.geom_bodyid]]
    require(np.count_nonzero(owner < 0) == 1 and owner[0] == -1, "unexpected ground")
    return owner


def cross_contacts(data, owner):
    """Number of contact rows between different carts at this state."""
    pairs = owner[data.contact.geom]
    return int(
        np.count_nonzero(
            (pairs[:, 0] >= 0) & (pairs[:, 1] >= 0) & (pairs[:, 0] != pairs[:, 1])
        )
    )


def fresh(model, home):
    data = mj.MjData(model)
    data.qpos.reshape(N, 9)[:, :2] = home
    return data


def positive_control(model, owner, home):
    # A deliberately overlapping pair makes a disabled collision path obvious.
    d = fresh(model, home)
    d.qpos[9] = -0.27
    mj.mj_forward(model, d)
    hits = cross_contacts(d, owner)
    require(hits > 0, "overlapping boxes did not generate inter-cart contacts")
    return hits


def cart_radius(model, owner):
    # Every geom stays at a fixed distance from the cart frame. Wheels rotate
    # around their centers. Use MuJoCo's bounding spheres for arbitrary tilt.
    ids = np.flatnonzero(owner >= 0)
    body = model.geom_bodyid[ids]
    root = model.body_rootid[body]
    wheels = body != root
    joints = model.body_jntadr[body[wheels]]
    require(
        (model.body_parentid[body[wheels]] == root[wheels]).all()
        and (model.body_jntnum[body[wheels]] == 1).all()
        and (model.jnt_type[joints] == mj.mjtJoint.mjJNT_HINGE).all()
        and (model.jnt_pos[joints] == 0).all(),
        "unexpected wheel linkage",
    )
    offsets = np.linalg.norm(model.geom_pos[ids], axis=1)
    offsets[wheels] += np.linalg.norm(model.body_pos[body[wheels]], axis=1)
    return float(np.max(offsets + model.geom_rbound[ids]))


def control(q, desired, lane_y=LANE_Y):
    """Full ordered observer set, independently implemented range feedback."""
    w, x, y, z = q[:, 3:7].T
    yaw = np.array(
        [
            math.atan2(2 * (a * d + b * c), 1 - 2 * (c * c + d * d))
            for a, b, c, d in zip(w, x, y, z)
        ]
    )
    co = np.array(list(map(math.cos, yaw)))[:, None]
    si = np.array(list(map(math.sin, yaw)))[:, None]
    dx = q[None, :, 0] - q[:, None, 0]
    dy = q[None, :, 1] - q[:, None, 1]
    ahead, lateral = dx * co + dy * si, dy * co - dx * si
    see = (ahead > 0) & (np.abs(lateral) < 0.27)
    bound = np.where(see, np.maximum(0.0, 4 * (ahead - 0.36)), np.inf)
    speed = np.minimum(desired, bound.min(axis=1))
    steer = 0.106 * (-4 * yaw - 3 * (q[:, 1] - lane_y))
    return np.stack((speed - steer, speed + steer), axis=1) / 0.065


def single_world(model, owner, commands, home):
    data = fresh(model, home)
    q, v = data.qpos.reshape(N, 9), data.qvel.reshape(N, 8)
    samples = np.empty((len(commands), N, 6))
    rows = frames = 0
    initial = np.sum((home[PAIR_I] - home[PAIR_J]) ** 2, axis=1)
    pair = np.argmin(initial)
    closest = (float(initial[pair]), 0, int(PAIR_I[pair]), int(PAIR_J[pair]))
    for tick, speeds in enumerate(commands):
        data.ctrl[:] = control(q, speeds).ravel()
        for sub in range(SUBSTEPS):
            mj.mj_step(model, data)
            hits = cross_contacts(data, owner)
            rows += hits
            frames += int(hits > 0)
            delta = q[PAIR_I, :2] - q[PAIR_J, :2]
            dist2 = delta[:, 0] ** 2 + delta[:, 1] ** 2
            pair = np.argmin(dist2)
            if dist2[pair] < closest[0]:
                closest = (
                    float(dist2[pair]),
                    tick * SUBSTEPS + sub + 1,
                    int(PAIR_I[pair]),
                    int(PAIR_J[pair]),
                )
        samples[tick] = np.concatenate((q[:, :3], v[:, :3]), axis=1)
    # Previous contacts are for the beginning of each 2 ms integration. Add
    # the final state explicitly.
    mj.mj_forward(model, data)
    hits = cross_contacts(data, owner)
    rows += hits
    frames += int(hits > 0)
    require(
        not data.warning.number.any() and np.isfinite(samples).all(),
        "solver warning or NaN",
    )
    return samples, dict(
        inter_cart_contact_rows=rows,
        instants_with_inter_cart_contact=frames,
        min_projected_center_m=math.sqrt(closest[0]),
        closest_substep=closest[1],
        closest_pair=list(closest[2:]),
    )


def separate_worlds(commands, home):
    """Continuous persistent MuJoCo state for each cart. No cached tape."""
    fleet = Fleet()
    cars = [mj.MjData(fleet.m) for _ in range(N)]
    for d, xy in zip(cars, home):
        d.qpos[:2] = xy
    samples = np.empty((len(commands), N, 6))
    for tick, speeds in enumerate(commands):
        pos = np.stack([d.qpos[:2] for d in cars])
        for i, d in enumerate(cars):
            fleet.advance(d, (speeds[i], LANE_Y[i]), pos[INDEX != i])
            samples[tick, i, :3] = d.qpos[:3]
            samples[tick, i, 3:] = d.qvel[:3]
    require(
        not any(d.warning.number.any() for d in cars) and np.isfinite(samples).all(),
        "independent cart warnings or NaN",
    )
    return samples


def replay(model, owner, schedule, thresholds, fault, sample_ticks, home):
    desired = np.where(schedule == 1, 0.85, 0.35)
    if fault:
        desired[:, list(fault)] = np.minimum(desired[:, list(fault)], 0.48)
    commands = np.vstack((np.full((WARM, N), 0.60), np.repeat(desired, TICKS, axis=0)))
    native, stats = single_world(model, owner, commands, home)
    solo = separate_worlds(commands, home)
    delta = np.abs(native - solo)
    # samples[0] is recorded after the first control tick, so offsets 1..4
    # refer to indices 10..13 in slot zero, 14..17 in slot one and so on.
    slots = WARM + TICKS * np.arange(SLOTS) + sample_ticks - 1
    velocities = native[slots, :, 3]
    y = (velocities > thresholds[:, None]).sum(axis=1)
    reference = (solo[slots, :, 3] > thresholds[:, None]).sum(axis=1)
    stats.update(
        max_abs_center_coordinate_error_m=float(delta[:, :, :3].max()),
        max_abs_vx_error_mps=float(delta[:, :, 3].max()),
        max_abs_slot_vx_error_mps=float(delta[slots, :, 3].max()),
        minimum_slot_threshold_margin_mps=float(
            np.abs(velocities - thresholds[:, None]).min()
        ),
        single_world_counts=y.tolist(),
        separate_world_counts=reference.tolist(),
        differing_slots_vs_separate=np.flatnonzero(y != reference).tolist(),
    )
    return y, stats


def decode(y, counts):
    dist = np.count_nonzero(counts != y[None, :], axis=1)
    winners = np.flatnonzero(dist == dist.min())
    return winners, int(dist.min())


def nearest_pair(counts):
    # Exact count-space closest pair, deterministic lexicographic tie-breaking.
    closest = (SLOTS + 1, None, None)
    for i in range(len(counts) - 1):
        d = np.count_nonzero(counts[i + 1 :] != counts[i], axis=1)
        j = int(np.argmin(d))
        if d[j] < closest[0]:
            closest = (int(d[j]), i, i + j + 1)
    return closest


def choose(hypotheses, closest):
    chosen = [(), (19, 36)]
    chosen.extend((9 * i,) for i in range(SIDE))
    for lane in range(SIDE):
        a = lane * 8
        chosen.append((a, a + 1) if lane % 2 == 0 else (a + 1, a + 7))
    chosen.extend((i, 56 + i) for i in range(SIDE))
    chosen.extend(hypotheses[i] for i in closest[1:])
    return list(dict.fromkeys(chosen))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--shared", action="store_true", help="sweep all 65 shared book cases"
    )
    shared = parser.parse_args().shared
    gap_m = 0.70 if shared else 0.85
    home = np.stack((-gap_m * (INDEX % SIDE), LANE_Y), axis=1)
    book_name = "shared_book.json" if shared else "probe_book.json"
    source = (ROOT / "results" / book_name).read_bytes()
    book = json.loads(source)
    schedule = np.array(book["schedule"])
    thresholds = np.array(book["thresholds"], dtype=float)
    sample_ticks = np.array(book.get("sample_ticks", [TICKS] * SLOTS))
    hypotheses = [tuple(sorted(x)) for x in book["hypotheses"]]
    counts = np.array(book["counts"])
    expected = [
        mask
        for k in range(2 if shared else 3)
        for mask in itertools.combinations(range(N), k)
    ]
    require(
        len(hypotheses) == len(expected) and set(hypotheses) == set(expected),
        "invalid domain",
    )
    require(
        schedule.shape == (SLOTS, N) and np.isin(schedule, [0, 1]).all(),
        "invalid schedule",
    )
    require(
        thresholds.shape == (SLOTS,) and np.isfinite(thresholds).all(),
        "invalid thresholds",
    )
    require(
        sample_ticks.shape == (SLOTS,)
        and sample_ticks.dtype.kind in "iu"
        and np.isin(sample_ticks, np.arange(1, TICKS + 1)).all(),
        "invalid sample ticks",
    )
    require(
        counts.shape == (len(expected), SLOTS)
        and np.isin(counts, np.arange(N + 1)).all(),
        "invalid count table",
    )
    closest = nearest_pair(counts)
    chosen = hypotheses if shared else choose(hypotheses, closest)
    model = world()
    owner = owners(model)
    positive = positive_control(model, owner, home)
    radius = cart_radius(model, owner)
    rows = []
    for fault in chosen:
        y, row = replay(model, owner, schedule, thresholds, fault, sample_ticks, home)
        winners, best = decode(y, counts)
        prediction = hypotheses[int(winners[0])] if len(winners) == 1 else None
        target = counts[hypotheses.index(fault)]
        row.update(
            faults=list(fault),
            nearest_unique_faults=prediction,
            correct_unique_diagnosis=(prediction == fault),
            nearest_hamming=best,
            differing_slots_vs_book=np.flatnonzero(y != target).tolist(),
        )
        rows.append(row)
    gap = min(r["min_projected_center_m"] for r in rows)
    report = dict(
        mujoco=mj.__version__,
        numpy=np.__version__,
        source_sha256=hashlib.sha256(source).hexdigest(),
        protocol="One ground plane, shared contacts, 64 carts. Per-cart oracle uses independent continuous states.",
        observation="Number of carts above slot threshold. Unweighted Hamming nearest unique signature.",
        solver_jacobian=mj.mjtJacobian(model.opt.jacobian).name,
        slots=SLOTS,
        control_ticks=WARM + SLOTS * TICKS,
        sample_ticks=sample_ticks.tolist(),
        contact_instants_per_case=1 + (WARM + SLOTS * TICKS) * SUBSTEPS,
        contact_positive_control_rows=positive,
        cases=len(rows),
        full_hypothesis_count=len(hypotheses),
        closest_count_signatures=[hypotheses[i] for i in closest[1:]],
        minimum_book_hamming=closest[0],
        correct_unique_diagnoses=sum(r["correct_unique_diagnosis"] for r in rows),
        slots_different_vs_book=sum(len(r["differing_slots_vs_book"]) for r in rows),
        slots_different_vs_separate=sum(
            len(r["differing_slots_vs_separate"]) for r in rows
        ),
        inter_cart_contact_rows=sum(r["inter_cart_contact_rows"] for r in rows),
        min_projected_center_m=gap,
        cart_radius_upper_bound_m=radius,
        sampled_surface_clearance_lower_bound_m=max(0.0, gap - 2 * radius),
        max_abs_center_coordinate_error_m=max(
            r["max_abs_center_coordinate_error_m"] for r in rows
        ),
        max_abs_vx_error_mps=max(r["max_abs_vx_error_mps"] for r in rows),
        max_abs_slot_vx_error_mps=max(r["max_abs_slot_vx_error_mps"] for r in rows),
        minimum_slot_threshold_margin_mps=min(
            r["minimum_slot_threshold_margin_mps"] for r in rows
        ),
        rows=rows,
    )
    if shared:
        measured = np.array([row["single_world_counts"] for row in rows])
        distance, i, j = nearest_pair(measured)
        report.update(
            initial_spacing_m=gap_m,
            minimum_native_hamming=distance,
            closest_native_signatures=[chosen[i], chosen[j]],
        )
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
