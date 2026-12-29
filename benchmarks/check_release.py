"""Offline, standard-library checks against the distributed evidence.

Recompute dispatch optima from the exported table by solving back-to-front.
This checks the release, not the underlying physics. For that see edge.export.
"""
from pathlib import Path
import base64
import hashlib
import json
import re
import statistics
import struct

ROOT = Path(__file__).resolve().parents[1]


def evidence(name):
    return json.loads((ROOT/"results"/(name+".json")).read_text(encoding="utf-8"))


def check(condition, detail):
    if not condition:
        raise ValueError(detail)


def minimize(table, goals):
    # Sum one cart factor at a time from the tail to the lead. Prefix states
    # encode the two earlier choices that can affect the remaining suffix.
    suffix = {k: (0, 0) for k in range(4)}
    for i in range(63, -1, -1):
        prefix_count = 1 << min(i, 2)
        current = {}
        for prefix in range(prefix_count):
            trials = []
            for slow in [False, True]:
                k = prefix + int(slow) * prefix_count
                advance, penalty = table[i][k]
                rest, mask = suffix[k >> max(0, min(i, 2)-1)]
                loss = penalty + 12*abs(goals[i]-advance) + rest
                trials.append((loss, mask | (int(slow) << i)))
            current[prefix] = min(trials)
        suffix = current
    return suffix[0]


def main():
    # Validate all release-local links. Network links are intentionally ignored.
    for path in ROOT.rglob("*.md"):
        if any(part in (".git", "target", ".venv", ".pytest_cache") for part in path.parts):
            continue
        for url in re.findall(r'\]\(([^)]+)\)', path.read_text(encoding="utf-8")):
            if not url.startswith(("https://", "http://", "#")):
                check((path.parent / url.split("#")[0]).exists(), f"missing {url} in {path.name}")
    raw = (ROOT/"edge/platoon.bin").read_bytes()
    page = (ROOT/"results/dispatch.html").read_text(encoding="utf-8")
    check(base64.b64decode(re.search(r'table=decode\("([^"]+)"', page)[1])==raw,"HTML table mismatch")
    check(len(raw)==4016 and hashlib.sha256(raw).hexdigest()==evidence("edge_export")["sha256"],
          "wrong edge data")
    it = iter(struct.iter_unpack("<ii", raw))
    table = [[next(it) for _ in range(1<<min(3,i+1))] for i in range(64)]
    records = evidence("dispatch")["records"]
    check([r["seed"] for r in records]==list(range(3000,3100)), "missing profiles")
    for r in records:
        loss, mask = minimize(table,r["advances_um"])
        check(loss==r["plans"]["optimum"]["integer_loss"] and mask==int(r["native_dp_mask_hex"],16),
              f'bad dispatch {r["seed"]}')
    for label in ("independent_flips","best_of_three_local_searches"):
        ratios = [100*(1-r["plans"]["optimum"]["integer_loss"]/r["plans"][label]["integer_loss"])
                  for r in records]
        check(min(ratios)>=0, "optimum worse than baseline")
        print(f'{label} wins over baseline {sum(v>0 for v in ratios)}/100, mean reduction {statistics.mean(ratios):.2f}%')
    pilot = evidence("mujoco64")
    check(minimize(table,pilot["target_advances_um"])==(pilot["independent_dp_loss"],
          int(pilot["independent_dp_best_mask_hex"],16)), "reference mismatch")
    arch=evidence("architectures")["rows"]
    web=evidence("wasm")["rows"]
    check(len(arch)==len(web)==8, "architecture runs")
    for a,w in zip(arch,web):
        check((a["k"],a["seed"],a["pitch_mm"])==(w["n"],w["seed"],w["pitch"]) and
              a["same_plan"] and w["native_plan_match"] and w["positions_scores_and_risks_match"],
              "portability records")
    audit=evidence("audit_crossing")
    check(arch[4]["program_sha256"]==audit["program_stdout_sha256"],"audit hash")
    for case in evidence("native")["rows"]:
        check(statistics.median(case["compile_and_optimize_ns"])==case["median_compiled_ns"],
              "native median")
        if case["specialized_exhaustive_ns"]:
            check(statistics.median(case["specialized_exhaustive_ns"])==case["median_exhaustive_ns"],
                  "direct median")
    routes=evidence("route_sweep")["rows"]
    check(len(routes)==50 and len({(r["seed"],r["pitch_mm"]) for r in routes})==50,
          "route configurations")
    check(all(r["split_loss"]==r["best_loss"]<r["three_start_loss"] for r in routes),
          "strong split-rule baseline")
    print("Verified 101 plans from 4,016 bytes, packaged links, benchmark medians and portability records.")


if __name__=="__main__":
    main()
