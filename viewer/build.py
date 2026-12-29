"""Build an offline KineTape replay with only Python's standard library."""
import argparse
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent


def check(valid, where):
    if not valid:
        raise ValueError(f"Invalid replay data at {where}")


def number(x):
    return type(x) in (float, int) and math.isfinite(x)


def pair(x):
    return isinstance(x, list) and len(x) == 2 and all(map(number, x))


def validate(data):
    for key in ("dt", "radius"):
        check(number(data[key]) and data[key] > 0, key)
    bounds = data["bounds"]
    check(len(bounds) == 4 and all(map(number, bounds)), "bounds")
    x0, y0, x1, y1 = bounds
    check(x0 < x1 and y0 < y1, "bounds order")
    base = data["base"]
    check(isinstance(base, list) and len(base) > 1, "base")
    frames, robots = len(base), len(base[0])
    check(robots > 0, "robot count")
    full = data["full_evals"]
    check(type(full) is int and full == robots * (frames - 1), "full_evals")

    def matrix(m, test, key):
        check(isinstance(m, list) and len(m) == frames, key)
        for t, row in enumerate(m):
            check(isinstance(row, list) and len(row) == robots
                  and all(map(test, row)), f"{key}[{t}]")

    matrix(base, pair, "base")
    physics = data.get("physics")
    if physics is not None:
        check(isinstance(physics, dict) and physics.get("name") == "MuJoCo", "physics")
        check(type(physics["depth"]) is int and 0 < physics["depth"] <= robots
              and robots % physics["depth"] == 0, "physics.depth")
        check(number(physics["lane_width_m"]) and physics["lane_width_m"] > 0,
              "physics.lane_width_m")
        for key in ("offset_ticks", "substeps"):
            check(type(physics[key]) is int and physics[key] >= 0, "physics." + key)
        check(isinstance(physics["version"], str), "physics.version")
        matrix(physics["yaw"], number, "physics.yaw")
    check(isinstance(data["cases"], list) and data["cases"], "cases")
    for i, case in enumerate(data["cases"]):
        pre = f"cases[{i}]."
        check(isinstance(case["label"], str), pre + "label")
        for key in ("agent", "t", "end", "evals"):
            check(type(case[key]) is int, pre + key)
        check(0 <= case["agent"] < robots, pre + "agent")
        check(0 <= case["t"] < case["end"] < frames, pre + "t/end")
        check(0 <= case["evals"] <= full, pre + "evals")
        if physics is not None:
            check(isinstance(case["title"], str), pre + "title")
            check(case["fork_vs_rerun_byte_equal"] is True, pre + "fork_vs_rerun_byte_equal")
            check(number(case["minimum_substep_gap_m"]) and case["minimum_substep_gap_m"] > 0,
                  pre + "minimum_substep_gap_m")
            matrix(case["yaw"], number, pre + "yaw")
        matrix(case["states"], pair, pre + "states")
        matrix(case["changed"], lambda x: type(x) is bool, pre + "changed")


def build(data):
    validate(data)
    # In a script data block, HTML parsing still recognises closing tags.
    body = json.dumps(data, ensure_ascii=True, separators=(",", ":"), allow_nan=False)
    body = body.replace("<", r"\u003c").replace(">", r"\u003e").replace("&", r"\u0026")
    return ((HERE / "index.template.html").read_text(encoding="utf-8")
            .replace("/* REPLAY_CSS */", (HERE / "replay.css").read_text(encoding="utf-8"))
            .replace("/* REPLAY_JS */", (HERE / "replay.js").read_text(encoding="utf-8"))
            .replace("REPLAY_DATA", body))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.input.resolve() == args.output.resolve():
        parser.error("input and output must be different files")
    page = build(json.loads(args.input.read_text(encoding="utf-8")))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(page, encoding="utf-8")
