"""Package all sampled rigid transforms. No graphics assets or trajectories invented."""

import json

from .report import DATA, read


def build():
    path = DATA.parent / "viewer.in"
    records = json.dumps(read(), separators=(",", ":"))
    (DATA.parents[1] / "results/turn.html").write_text(
        path.read_text().replace("@DATA@", records)
    )


if __name__ == "__main__":
    build()
