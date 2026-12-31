"""Common-floor check of the observed transfer failure. Bias changes are post hoc."""

import json
import sys
from pathlib import Path

from .common_floor import trial

if __name__ == "__main__":
    runs = [
        trial(59, local=True, layout=34, bias=x)
        for x in [0.56, 0.54, 0.52, 0.50, 0.48, 0.46, 0.44]
    ]
    Path(sys.argv[1]).write_text(json.dumps(runs, indent=2) + "\n")
    for r in runs:
        print(r["bias"], r["first_contacts"], r["trials"][1])
