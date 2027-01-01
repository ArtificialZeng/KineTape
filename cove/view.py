"""Embed measured trajectories and exact full-rate scores in a portable viewer."""

import argparse
import base64
import json
from pathlib import Path

import numpy as np

from .report import BASE, MODES, reason, rows


def compact(trace, r):
    u = complex(*r["goal"])
    p = (trace[:, 1] + 1j * trace[:, 2] - complex(*r["start"])) * (
        1000 * u.conjugate() / abs(u)
    )
    d = abs(p - np.clip(p.real, 0, 20))
    # One position every 100 ms and the peak in the preceding bin, in 0.01 mm.
    idx = np.r_[np.arange(0, len(p) - 1, 40), len(p) - 1]
    peaks = np.maximum.reduceat(d, np.r_[0, idx[:-1] + 1])
    a = np.rint(100 * np.column_stack((p.real[idx], p.imag[idx], peaks)))
    assert np.max(abs(a)) < 32768
    return base64.b64encode(a.astype("<i2").tobytes()).decode()


def collect(directory):
    tracks = []
    for r in rows():
        variants = {}
        with np.load(
            directory / f"{r['seed']}-{r['kind']}.npz", allow_pickle=False
        ) as z:
            if "early" in z:
                head = z["early"]
                variants["early"] = compact(head.astype(float), r)
                for m in MODES:
                    if m in z:
                        variants[m] = compact(np.vstack((head, z[m])).astype(float), r)
        tracks.append(variants)
    (BASE / "frames.json").write_text(json.dumps(tracks, separators=(",", ":")) + "\n")


def render():
    data = []
    for r in rows():
        item = {
            k: r[k]
            for k in (
                "seed",
                "kind",
                "layout",
                "noise",
                "n",
                "site_ref",
                "event",
                "decision",
                "clips",
                "discovery",
                "theta",
                "turn",
                "early",
            )
            if k in r
        }
        item["structure"] = (
            r.get("site") == r["site_ref"] and r.get("parent") == r["true_parent"]
        )
        for m in MODES:
            if m in r:
                v = r[m]
                a = {
                    k: v[k]
                    for k in (
                        "success",
                        "queries",
                        "h",
                        "range",
                        "query_frame",
                        "split",
                        "seconds",
                    )
                    if k in v
                }
                a.update(
                    reason=reason(r, m),
                    tube=v.get("tube", v.get("partial_tube", r.get("early"))),
                )
                if "placement" in v:
                    a.update(
                        place=v["placement"]["error"],
                        end=v["turn"]["error"],
                        peak=v["turn"]["peak"],
                    )
                item[m] = a
        data.append(item)
    tpl = (BASE / "viewer.html").read_text()
    html = tpl.replace("/*DATA*/", json.dumps(data, separators=(",", ":"))).replace(
        "/*TAPES*/", (BASE / "frames.json").read_text().strip()
    )
    (BASE.parent / "results" / "cove.html").write_text(html)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--records", type=Path)
    args = parser.parse_args()
    if args.records:
        collect(args.records)
    render()
