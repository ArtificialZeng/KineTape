import json
from itertools import combinations
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from blink import compare, outcomes, report
from blink.plant import Flight, body
from blink.policy import angle, gate, product_matrix, run, schedule, turn
from blink.select import MASKS, possible, usable
from blink.trim import short

HERE = Path(__file__).parents[1] / "blink"


def load(s):
    return json.loads((HERE / (s + ".json")).read_text())


def test_schedule():
    for n in range(2, 20):
        nodes = list(schedule(n))
        assert len(nodes) == n - 1
        pairs = [(i, j) for a, b in nodes for i in a for j in b]
        assert sorted(pairs) == list(combinations(range(n), 2))


def test_gates_and_erasure():
    C = body(354)[-1]
    for vec in ([0, 0, 0], [0, 0, np.pi], [0.3, 2.3, -0.1]):
        target = turn(vec)
        for i, j in combinations(range(6), 2):
            cmd = gate(i, j, target, C)
            assert len(cmd) in (20, 36)
            assert angle(product_matrix(C, cmd).T @ target) < 1e-6
            for k in (i, j):
                lone = [p for p in cmd if p[0] == k]
                assert abs(sum(x for _, x in lone)) < 1e-12
                assert angle(product_matrix(C, lone)) < 1e-8


def test_exact_turn_all_57_static_sets_and_midstroke_outages():
    C = body(722)[-1]
    rng = np.random.default_rng(911)
    for s in range(105):
        cuts = np.full(6, np.inf)
        if s < len(MASKS):
            cuts[[j for j in range(6) if j not in MASKS[s]]] = 0.0
        else:
            cuts[rng.choice(6, size=4, replace=False)] = rng.uniform(0, 120, 4)
        goal = Rotation.random(random_state=rng).as_matrix()
        for known in (None, C):
            simulate_cut(C, goal, known, cuts)


def simulate_cut(C, goal, known, cuts):
    Q = np.eye(3)
    count = 0
    debt = np.zeros(6)
    reads = []

    def send(cmd):
        nonlocal Q, count
        for j, u in cmd:
            a = u * np.clip(cuts[j] - count, 0.0, 1.0)
            debt[j] += a
            Q = Q @ turn(a * C[j])
            count += 1

    def read(kind):
        reads.append(kind)
        return Q.copy()

    run(6, goal, send, read, known)
    assert reads.count("check") <= 4
    assert reads.count("learn") <= (6 if known is None else 0)
    assert abs(debt[cuts >= count]).max() < 1e-9
    # The implemented policy is allowed to stop at 0.15 degrees.
    assert angle(goal.T @ Q) <= 0.150000001


def test_passive_response_at_a_partial_stroke():
    c = body(362)
    for j in range(6):
        times = np.full(6, np.inf)
        times[j] = 0.1 / 0.6
        f = Flight(362, c, times)
        f.send([(j, 0.4)])
        R = Rotation.from_quat(f.state[4:8], scalar_first=True).as_matrix()
        assert angle(turn(c[-1][j] * 0.2).T @ R) < 0.00001
        assert abs(f.state[14:]).max() < 1e-6
        assert abs(f.state[8 + j]) > 0.1
        assert abs(np.delete(f.state[8:14], j)).max() < 1e-6


def test_retraced_brackets_and_small_turns():
    # Finite differences of the three variations in THEORY, after anisotropic scaling.
    a = np.array([1.0, 0.0, 0.0])
    b = np.array([0.6, 0.8, 0.0])
    C = np.stack([a, b])
    z = np.cross(a, b)
    F = np.stack([z, np.cross(a, z), np.cross(b, z)], axis=1)
    h = 0.001
    q = np.array([0.0, 1.0, 1.0, -1.0, 0.0, 1.0, -1.0, -1.0])
    d = np.eye(8)[:3] - np.eye(8)[2:5]

    def fun(w):
        pts = list(zip([0, 1] * 4, h * w, strict=True))
        rv = Rotation.from_matrix(product_matrix(C, pts)).as_rotvec()
        return np.linalg.solve(F, rv) / [h**2, h**3, h**3]

    J = np.stack([(fun(q + 0.001 * x) - fun(q - 0.001 * x)) / 0.002 for x in d])
    np.testing.assert_allclose(
        J, [[1.0, 0.0, 0.5], [-1.0, -0.5, -1.0], [-1.0, -1.0, -0.5]], atol=0.001
    )
    for eps in [1e-3, 1e-5, 1e-7]:
        T = turn(eps * a)
        w = short(0, 1, T, C)
        assert len(w) == 8 and angle(T.T @ product_matrix(C, w)) < 1.0e-6
        assert max(abs(t) for _, t in w) < 12 * np.cbrt(eps)


def test_common_pair_can_precede_identification():
    C = body(711)[-1]
    p = [(i, 0.4) for i in [0, 2, 4]]
    S = (0, 3, 4)
    obs = product_matrix(C, [w for w in p if w[0] in S])
    retained = possible(MASKS, C, p, obs)
    assert len(retained) == 8 and S in retained and usable(retained, C) == (0, 4)
    assert usable(MASKS, C) is None


def test_predeclared_denominators_and_holds():
    raw = load("scores")
    old = load("extra")
    new = load("selection")
    assert len({z["seed"] for z in raw}) == 64
    assert len({z["seed"] for z in old}) == 112
    assert len({z["seed"] for z in new}) == 96
    assert report.summarize(raw) == load("report")
    assert compare.summarize(old) == load("comparison")
    summary = outcomes.summarize(new)
    assert summary == load("outcomes")
    assert (summary["n"], summary["choose"], summary["repeat"]) == (48, 47, 1)
    for z in new:
        for tag in ("irregular", "partial"):
            if tag not in z:
                continue
            r = z[tag]
            for arm in ("choose", "repeat"):
                a = r[arm]
                assert a["reads"] <= 5
                assert a["success"] == (
                    a["degrees"] <= 0.25
                    and a["rate"] <= 0.001
                    and a["closure"] <= 0.001
                )
            log = r["choose"]["log"]
            if "pair" in log:
                assert all(
                    set(map(str, log["pair"])).issubset(mask)
                    for mask in log["families"][-1]
                )
