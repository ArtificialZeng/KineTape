"""Typeset the four promotional layouts with Chrome and local Cycles renders."""

import argparse
import json
from pathlib import Path

from playwright.sync_api import sync_playwright

here = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument("renders", type=Path)
parser.add_argument("--out", type=Path, required=True)
parser.add_argument("--scale", type=int, default=3)
args = parser.parse_args()
args.out.mkdir(exist_ok=True, parents=True)
book = json.loads((here.parent / "results/shared_book.json").read_text())
counts = book["counts"][book["hypotheses"].index([19])]
with sync_playwright() as p:
    browser = p.chromium.launch(channel="chrome")
    for portrait in (False, True):
        suffix = "Portrait" if portrait else ""
        path = args.renders.resolve() / f"KineTape-Shared{suffix}.png"
        for lang in ("ZH", "EN"):
            page = browser.new_page(
                viewport=dict(
                    width=720 if portrait else 1280, height=1280 if portrait else 720
                ),
                device_scale_factor=args.scale,
            )
            page.goto((here / "poster.html").as_uri())
            page.evaluate(
                "params=>typeset(params)",
                dict(
                    portrait=portrait,
                    en=lang == "EN",
                    source=path.as_uri(),
                    counts=counts,
                ),
            )
            page.evaluate("document.fonts.ready")
            page.screenshot(path=args.out / f"KineTape-Poster{suffix}-{lang}.png")
            page.close()
    browser.close()
