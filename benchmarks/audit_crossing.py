"""Audit the 64-switch native Crossing program using a Python controller.

Run from the repository root after cargo build --release --bin crossing.
The verifier and queries are shared KineTape Python code. The local model,
reward, all-pairs replay and Möbius expansion below do not invoke Rust.
"""
import hashlib
import json
import subprocess
import sys
from collections import Counter, defaultdict
from fractions import Fraction
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from kinetape import Edit, Tape
from kinetape.family import Family
from kinetape.verify import verify

N, SEED, PITCH, H = 64, 71, 555, 21
ALL = (1 << N) - 1


def manifest(i):
    """Unsigned tag arithmetic for the seeded route manifest."""
    x = (SEED + 0x9E3779B9 * (i+1)) % 2**32
    for shift, multiplier in [(16, 0x7FEB352D), (15, 0x846CA68B)]:
        x = ((x ^ (x >> shift)) * multiplier) % 2**32
    return x ^ (x >> 16)


TAGS = tuple(map(manifest, range(N)))
DIRECTION = (1.0, -1.0) * (N//2)


class Crossing:
    radius = 0.81

    def step(self, t, i, s, action, ids, neighbors):
        x, y, vx, vy = map(float, s)
        direction = DIRECTION[i]
        count = 0
        conflict = False
        for j, other in zip(ids, neighbors):
            u, v, du, dv = map(float, other)
            dx, dy = u-x, v-y
            count += dx*dx + dy*dy < 0.695*0.695
            if direction != DIRECTION[j] and direction * dy > 0:
                a, b = dx + 0.16*(du-vx), dy + 0.16*(dv-vy)
                conflict |= a*a + b*b < 0.42*0.42
        speed = (0.72 if direction > 0 else 0.22) if conflict else 1.0
        if count >= 2:
            speed *= 0.73
        side = (TAGS[i] + int(action[0])) % 2
        lateral = (-0.365, 0.365)[side] if t < 7 else 0.0
        vx = 0.25*vx + 0.75*lateral
        vy = 0.35*vy + 0.65*speed*direction
        return [x + 0.1*vx, y + 0.1*vy, vx, vy]


def reward(t, i, s, action, ids, neighbors, new):
    # All possible speed magnitudes here are <= 1. Round nonnegative
    # losses using Rust's nearest, ties away from zero rule.
    loss = 100.0 * (1.0 - abs(float(new[3])))
    cost = int(loss) + int(loss - int(loss) >= 0.5)
    if t == 0 and action[0]:
        cost += 60 + (TAGS[i] >> 7) % 120
    for j, other in zip(ids, neighbors):
        if i < j:
            dx = float(other[0]) - float(s[0])
            dy = float(other[1]) - float(s[1])
            d2 = dx*dx + dy*dy
            cost += 1200 * (d2 < 0.40*0.40) + 8000 * (d2 < 0.28*0.28)
    return -cost


def replay(tape, mask):
    """Direct simultaneous all-pairs rollout, independent of any stored rows."""
    frames = np.empty((H + 1, N, 4))
    frames[0] = tape.states[0]
    choices = np.array([[(mask >> i) & 1] for i in range(N)], dtype=np.float64)
    score = 0
    for t in range(H):
        frame = frames[t]
        dx, dy = (np.subtract.outer(v, v) for v in frame[:, :2].T)
        visible = dx*dx + dy*dy <= tape.r*tape.r
        np.fill_diagonal(visible, False)
        for i in range(N):
            ids = np.flatnonzero(visible[i])
            act = choices[i] if t < 7 else tape.actions[t, i]
            args = (t, i, frame[i], act, ids, frame[ids])
            frames[t+1, i] = tape.model.step(*args)
            score += reward(*args, frames[t+1, i])
    return frames, score


def subsets(mask):
    part = mask
    while part:
        yield part
        part = (part - 1) & mask
    yield 0


def coefficients(program):
    # Expand each indicator as the product of x_i on required ones and
    # (1-x_j) on required zeros. Combine across all ticks and robots.
    mu = defaultdict(int)
    for tick in program["rewards"]:
        for cell in tick:
            for care, on, value in cell:
                for extra in subsets(care ^ on):
                    mu[on | extra] += (-1)**extra.bit_count() * value
    return {m: v for m, v in mu.items() if v}


def bits(mask):
    return [i for i in range(N) if (mask >> i) & 1]


def components(mu):
    """Components of the interaction graph after all cancellations."""
    groups = [1 << i for i in range(N)]
    for term in mu:
        if term.bit_count() >= 2:
            merged = sum(g for g in groups if g & term)
            groups = [g for g in groups if not (g & term)] + [merged]
    return sorted((g.bit_count() for g in groups), reverse=True)


def audit():
    cmd = ["target/release/crossing", str(N), str(SEED), str(PITCH)]
    raw = subprocess.check_output(cmd, cwd=ROOT)
    program = json.loads(raw)
    native = json.loads(subprocess.check_output(cmd + ["--plan"], cwd=ROOT))
    initial = [[i*PITCH / 1000, -d*(0.98 + ((TAGS[i] >> 3) % 7)*0.01), 0.0, d]
               for i, d in enumerate(DIRECTION)]
    tape = Tape(Crossing(), initial, np.zeros((H, N, 1)))
    switches = [[Edit(t, i, np.ones(1)) for t in range(7)] for i in range(N)]
    calls = verify(tape, switches, reward, program)
    family = Family(program)
    x, best, width = family.optimize()
    rust = int(native["mask"])
    greedy = int(native["greedy"])
    if best != native["best"] or family.score(x) != best or family.score(rust) != best:
        raise ValueError("optimizer disagreement")
    if family.score(0) != native["baseline"] or family.score(greedy) != native["greedy_score"]:
        raise ValueError("baseline or greedy score mismatch")

    mu = coefficients(program)
    counts = Counter(m.bit_count() for m in mu)
    degree = max(counts)
    top = sorted(m for m in mu if m.bit_count() == degree)
    witness = max(top, key=lambda m: abs(mu[m]))
    # A monomial of degree d contributes its coefficient divided by d
    # to each participating bit's Shapley value.
    shares = [Fraction() for _ in range(N)]
    for m, v in mu.items():
        for i in bits(m):
            shares[i] += Fraction(v, m.bit_count())
    delta = family.score(ALL) - family.score(0)
    if shares != family.shapley() or sum(shares) != delta:
        raise ValueError("exact Shapley mismatch")

    # Check all highest-degree terms by direct mixed finite differences,
    # with every bit outside it off. Check all selected trajectories in full.
    checked = {}
    masks = {m for term in top for m in subsets(term)}
    for mask in sorted(masks | {0, ALL, x, rust, greedy}):
        states, score = replay(tape, mask)
        if states.tobytes() != family.states(mask).tobytes() or score != family.score(mask):
            raise ValueError(f"all-pairs replay mismatch for mask {mask}")
        checked[mask] = score
    mixed = {}
    for term in top:
        mixed[term] = sum((-1)**(degree - m.bit_count()) * checked[m] for m in subsets(term))
        if mixed[term] != mu[term]:
            raise ValueError(f"mixed finite difference mismatch for mask {term}")

    return {
        "command": " ".join(cmd), "plan_command": " ".join(cmd + ["--plan"]),
        "spec": {"n": N, "seed": SEED, "pitch_mm": PITCH, "ticks": H},
        "program_stdout_sha256": hashlib.sha256(raw).hexdigest(),
        "represented_masks": str(1 << N),
        "verification": {
            "method": "Shared kinetape.verify with an independently coded Python controller and reward",
            "coverage": "All local input assignments and compatible output rows by induction",
            "local_model_calls": calls,
            "state_row_count": sum(len(cell) for tick in program["frames"] for cell in tick),
            "reward_row_count": sum(len(cell) for tick in program["rewards"] for cell in tick),
            "all_state_bytes_and_integer_rewards_match": True,
            "direct_all_pairs_replay_masks": len(checked),
            "all_selected_trajectories_match": True,
        },
        "scores": {"baseline": checked[0], "all_edits": checked[ALL], "greedy": checked[greedy]},
        "rust_plan": {"mask": str(rust), "score": checked[rust], "width": native["width"]},
        "python_plan": {"mask": str(x), "score": checked[x], "width": width},
        "shapley": {
            "definition": "All edits minus baseline. Each player is one seven-tick route switch.",
            "values_by_bit": list(map(str, shares)),
            "sum": str(sum(shares)), "all_edits_minus_baseline": delta,
            "mobius_matches_shared_family_shapley": True,
        },
        "mobius": {
            "nonzero_coefficients_by_degree_after_cancellation": dict(sorted(counts.items())),
            "interaction_component_sizes": components(mu),
            "highest_degree": degree, "highest_degree_count": counts[degree],
            "witness_zero_based_bits": bits(witness), "witness_coefficient": mu[witness],
            "independent_mixed_difference": mixed[witness], "witness_replays": 1 << degree,
            "unique_masks_for_all_top_terms": len(masks),
            "highest_degree_terms": [
                {"bits": bits(m), "coefficient": mu[m], "mixed_difference": mixed[m]}
                for m in top
            ],
        },
    }


if __name__ == "__main__":
    output = json.dumps(audit(), indent=2) + "\n"
    (ROOT / "results/audit_crossing.json").write_text(output, encoding="utf-8")
    print(output, end="")
