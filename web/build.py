"""Embed the Rust / Wasm kernel into a self-contained offline app."""
from base64 import b64encode
from pathlib import Path
root = Path(__file__).resolve().parents[1]
wasm = (root/"target/wasm32-unknown-unknown/release/kinetape.wasm").read_bytes()
template = (root/"web/lab.html").read_text(encoding="utf-8")
assert template.count("KINETAPE_BINARY")==1
(root/"results").mkdir(exist_ok=True)
(root/"results/lab.html").write_text(template.replace("KINETAPE_BINARY", b64encode(wasm).decode()), encoding="utf-8")
