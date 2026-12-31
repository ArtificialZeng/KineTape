"""Embed both diagnosis tables and the no-following comparison in an offline page."""

import itertools
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESULTS = HERE.parent / "results"
N, STEPS = 64, 24


def validate(book, max_faults):
    ids = book["hypotheses"]
    expected = {
        s for k in range(max_faults + 1) for s in itertools.combinations(range(N), k)
    }
    if (
        len(ids) != len(expected)
        or any(type(i) is not int for row in ids for i in row)
        or {tuple(sorted(s)) for s in ids} != expected
    ):
        raise ValueError(f"Expected each case up to {max_faults} faults exactly once")
    for name, rows, cols, maximum in [
        ("schedule", STEPS, N, 1),
        ("counts", len(ids), STEPS, N),
    ]:
        data = book[name]
        if len(data) != rows or any(len(row) != cols for row in data):
            raise ValueError(f"Invalid shape for {name}")
        if any(
            type(v) is not int or not 0 <= v <= maximum for row in data for v in row
        ):
            raise ValueError(f"Invalid values for {name}")
    if len(book["thresholds"]) != STEPS or not all(
        type(x) in (int, float) and math.isfinite(x) for x in book["thresholds"]
    ):
        raise ValueError("Invalid speed thresholds")


def closest(counts):
    """Exact minimum over all pairs. A nonzero 7-bit XOR sets its byte's top bit."""
    packed = [int.from_bytes(bytes(row), "little") for row in counts]
    bias = int.from_bytes(b"\x7f" * STEPS, "little")
    high = int.from_bytes(b"\x80" * STEPS, "little")
    minimum, pair = STEPS + 1, None
    for i, left in enumerate(packed):
        for j in range(i + 1, len(packed)):
            dist = (((left ^ packed[j]) + bias) & high).bit_count()
            if dist < minimum:
                minimum, pair = dist, [i, j]
    return minimum, pair


def prepare(book, max_faults):
    validate(book, max_faults)
    data = {
        key: book[key] for key in ("schedule", "thresholds", "hypotheses", "counts")
    }
    ticks = book.get("sample_ticks", [4] * STEPS)
    if len(ticks) != STEPS or any(type(t) is not int or not 1 <= t <= 4 for t in ticks):
        raise ValueError("Invalid within-slot sample ticks")
    data["sample_ticks"] = ticks
    data["minimum"], data["pair"] = closest(data["counts"])
    return data


def shared_data(book, solo):
    data = prepare(book, 1)
    validate(dict(book, counts=solo), 1)
    commands = list(zip(*data["schedule"]))
    distinct = list(dict.fromkeys(commands))
    groups = [distinct.index(cmd) for cmd in commands]
    if len(distinct) != 8 or any(groups.count(i) != 8 for i in range(8)):
        raise ValueError("Expected eight sets of eight carts with shared commands")
    neighbors = [
        (g, groups[i + 1] if i % 8 != 7 else None) for i, g in enumerate(groups)
    ]
    if len(set(neighbors)) != N:
        raise ValueError("Duplicate (own, follower) command pair")
    cases = [(ids[0], j) for j, ids in enumerate(book["hypotheses"]) if ids]
    responses = [{tuple(solo[j]) for i, j in cases if groups[i] == g} for g in range(8)]
    if any(len(rows) != 1 for rows in responses) or len(set.union(*responses)) != 8:
        raise ValueError(
            "No-following counts no longer distinguish exactly the eight groups"
        )
    if data["minimum"] == 0:
        raise ValueError("Following no longer distinguishes every cart")
    data.update(groups=groups, solo=solo)
    return data


def render(single, solo, double):
    data = {"single": shared_data(single, solo), "double": prepare(double, 2)}
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace(
        "<", "\\u003c"
    )
    template = (HERE / "probe.html").read_text(encoding="utf-8")
    if template.count("KINETAPE_BOOK") != 1:
        raise ValueError("Invalid book placeholder")
    return template.replace("KINETAPE_BOOK", payload)


if __name__ == "__main__":
    sources = [
        json.loads((RESULTS / name).read_text(encoding="utf-8"))
        for name in ("shared_book.json", "shared_solo.json", "probe_book.json")
    ]
    (RESULTS / "probe.html").write_text(render(*sources), encoding="utf-8")
