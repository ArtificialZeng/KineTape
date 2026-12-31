"""Update the evidence block only. The HTML is itself the editable template."""

import json
from pathlib import Path

base = Path(__file__).parent
page = base.parent / "results/local-risk.html"
html = page.read_text()
rows = [
    json.loads((base / "data" / name).read_text())
    for name in ("witness.json", "override.json")
]
page.write_text(
    html.split("/*BEGIN*/")[0]
    + "/*BEGIN*/"
    + json.dumps(rows, separators=(",", ":"))
    + "/*END*/"
    + html.split("/*END*/")[1]
)
