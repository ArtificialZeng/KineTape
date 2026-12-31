"""Package a standalone forensic viewer. It replays measured bits, never simulated CSS physics."""

import json
from pathlib import Path

import numpy as np

from .check import ROOT, replies
from .controller import DATA, load

policy, queries = load()
with np.load(DATA / "physical.npz") as f:
    answers, _ = replies(f["v"], queries)
rows = json.loads((DATA / "stop.json").read_text())["rows"]
source = dict(
    tree=policy,
    q=queries,
    bits=["".join(map(str, row)) for row in answers.tolist()],
    trials=[x["trials"] for x in rows],
)
template = Path(__file__).with_name("page.html").read_text()
(ROOT / "results/one-bit.html").write_text(
    template.replace("/*MEASUREMENTS*/", json.dumps(source, separators=(",", ":")))
)
