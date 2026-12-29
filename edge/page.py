"""Build the browser dispatch lab from captured targets, a 4016-byte table and C."""
from pathlib import Path
import json, base64
ROOT=Path(__file__).resolve().parents[1]
results=ROOT/"results"
def encoded(path):
    return base64.b64encode(path.read_bytes()).decode()
sweep=json.loads((results/"dispatch.json").read_text())
targets={r["seed"]:r["advances_um"] for r in sweep["records"]}
targets[2028]=json.loads((results/"mujoco64.json").read_text())["target_advances_um"]
page=(ROOT/"edge/template.html").read_text().replace("TABLE_DATA",encoded(ROOT/"edge/platoon.bin"))
page=page.replace("WASM_DATA",encoded(ROOT/"target/edge/dispatch.wasm"))
page=page.replace("TARGETS_DATA",json.dumps(targets,separators=(",",":")))
(results/"dispatch.html").write_text(page)
