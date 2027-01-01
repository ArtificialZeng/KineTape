"""Account for every intervention and compare policies on common bodies."""

import json
from collections import Counter

from .report import compare, read

POLICIES = ("legacy", "switch", "simple", "home", "active")


def tally(rows, name):
    action = [r[name] for r in rows]
    sent = [a for a in action if a.get("accepted")]
    return {
        "pass": sum(a["pass"] for a in action),
        "sent": len(sent),
        "wrong": [
            r["seed"]
            for r in rows
            if r[name].get("accepted") and not r[name]["forced"]["ok"]
        ],
        "decline": len(rows) - len(sent),
        "available": sum("forced" in a for a in action),
        "forced": sum(a.get("forced", {}).get("ok", False) for a in action),
        "selected": dict(Counter(a["key"] for a in sent)),
    }


def summary(rows):
    result = {
        "n": len(rows),
        "exact_event": sum(r["estimated"] == r["event"] for r in rows),
        "exact_order": sum(r["path"] == r.get("order") for r in rows),
        "pull_alarm": sum(r["pull"] is not None for r in rows),
        "error": dict(Counter(r["error"] for r in rows if "error" in r)),
        "stop": dict(Counter(r.get("stop", "unknown") for r in rows)),
        "visit_ms": 720 * sum(r.get("stop") == "visit" for r in rows),
        "visit_pass": [
            r["seed"] for r in rows if r.get("stop") == "visit" and r["active"]["pass"]
        ],
    }
    result.update({name: tally(rows, name) for name in POLICIES})
    for a, b in (
        ("active", "home"),
        ("home", "simple"),
        ("active", "legacy"),
        ("active", "switch"),
        ("simple", "legacy"),
    ):
        result[a + "_vs_" + b] = compare(rows, a, b, "pass")
    return result


def followup(rows):
    assert [r["seed"] for r in rows] == list(range(901600, 901672))
    return {
        key: summary([r for r in rows if r["family"] == key])
        for key in ("aligned", "natural")
    }


if __name__ == "__main__":
    print(json.dumps(followup(read("duel")), indent=2, allow_nan=False))
