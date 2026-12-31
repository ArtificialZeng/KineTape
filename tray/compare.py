"""Paired evaluation for the timing challenge, including no-launch cases."""

import json
from pathlib import Path

from .report import load, stats
from .watch import CASES, RULES

ROOT = Path(__file__).with_name("watch_data")


def ok(r, key):
    return r["rules"].get(key, {}).get("passed", False)


def summary(rows):
    triples = [rows[i : i + 3] for i in range(0, len(rows), 3)]
    for group in triples:
        assert tuple(r["case"] for r in group) == CASES
        assert len({r["seed"] for r in group}) == 1
    answer = {}
    for rule in RULES:
        info = answer[rule] = {
            "triples": sum(all(ok(r, rule) for r in group) for group in triples),
            "passed": sum(ok(r, rule) for r in rows),
            "missed": [[r["seed"], r["case"]] for r in rows if not ok(r, rule)],
        }
        for case in CASES:
            rr = [r for r in rows if r["case"] == case]
            outcomes = [r["rules"][rule] for r in rr if rule in r["rules"]]
            info[case] = {
                "passed": sum(ok(r, rule) for r in rr),
                "peak_mm": stats(1000 * p["peak"] for p in outcomes if "peak" in p),
                "intervention_ms": stats(
                    p["at"] for p in outcomes if p["at"] is not None
                ),
                "watch_only": [
                    r["seed"] for r in rr if ok(r, "watch") and not ok(r, rule)
                ],
                "control_only": [
                    r["seed"] for r in rr if not ok(r, "watch") and ok(r, rule)
                ],
            }
    answer["failed_runs"] = [
        [
            r["seed"],
            r["case"],
            r.get("error", r["rules"].get("watch", {}).get("error", "delivery")),
        ]
        for r in rows
        if not ok(r, "watch")
    ]
    answer["earlier_keep"] = {}
    for case in CASES:
        group = [r for r in rows if r["case"] == case and "watch" in r["rules"]]
        committed = [r for r in group if r["rules"]["watch"]["at"] is not None]
        answer["earlier_keep"][case] = sum(
            any(
                z["clock"] < r["rules"]["watch"]["at"] and z["action"] == "keep"
                for z in r["windows"]
            )
            for r in committed
        )
    answer["unresolved_at_end"] = [
        [r["seed"], r["case"]]
        for r in rows
        if "watch" in r["rules"]
        and r["rules"]["watch"]["at"] is None
        and r["windows"][-1]["action"] == "wait"
    ]
    answer["before_hit"] = [
        [r["seed"], r["case"]]
        for r in rows
        if r.get("time")
        and (r["rules"].get("watch", {}).get("at") or 1e9) < 1000 * r["time"]
    ]
    return answer


if __name__ == "__main__":
    rows = load(ROOT)
    assert len(rows) == 63
    a = summary(rows)
    (ROOT / "summary.json").write_text(json.dumps(a, indent=2) + "\n")
    for key in RULES:
        print(
            key,
            *(a[key][t]["passed"] for t in CASES),
            a[key]["triples"],
            a[key]["passed"],
        )
    for k in ("failed_runs", "earlier_keep", "unresolved_at_end", "before_hit"):
        print(k, a[k])
