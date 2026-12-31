"""A portable comparison of shaft orders before and after loading."""

from .score import ROOT

if __name__ == "__main__":
    page = (ROOT / "template.html").read_text()
    for key in ("records", "twins"):
        page = page.replace(
            "/*" + key + "*/", (ROOT / f"{key}.json").read_text().strip()
        )
    (ROOT.parent / "results" / "arbor.html").write_text(page)
