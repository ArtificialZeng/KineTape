"""Re-run each independent study in a scratch directory. Keep the original files."""

import argparse
import json
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
TASKS = [x["study"] for x in json.loads((HERE / "workers.json").read_text())]


def reproduce(name):
    dest = ROOT / "build" / "studies" / name
    shutil.copytree(HERE / name, dest, dirs_exist_ok=True)
    record = dest / "result.json"
    record.unlink(missing_ok=True)
    env = dict(
        os.environ,
        KINETAPE_ROOT=str(ROOT),
        PYTHONPATH=str(ROOT),
        OPENBLAS_NUM_THREADS="1",
        VECLIB_MAXIMUM_THREADS="1",
        OMP_NUM_THREADS="1",
        MKL_NUM_THREADS="1",
    )
    cmds = [["run.py"]]
    if name.startswith("03"):
        cmds[0].append("--fresh")
    if name.startswith("05"):
        cmds.insert(0, ["test_decoder.py"])
    if name.startswith("06"):
        cmds.append(["verify.py"])
    log = dest / "reproduce.log"
    with log.open("w") as out:
        for cmd in cmds:
            p = subprocess.run(
                [sys.executable, "-B", *cmd],
                env=env,
                cwd=dest,
                stdout=out,
                stderr=subprocess.STDOUT,
            )
            if p.returncode:
                raise RuntimeError(f"{name} failed, see {log}")
    same = json.loads(record.read_bytes()) == json.loads(
        (HERE / name / "result.json").read_bytes()
    )
    print(
        name,
        "finished, exact JSON match"
        if same
        else "finished, JSON differs; compare records",
        flush=True,
    )
    return same


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("names", nargs="*")
    p.add_argument("--jobs", type=int, default=2)
    args = p.parse_args()
    names = args.names or TASKS
    if len(set(names)) != len(names) or not set(names) <= set(TASKS):
        p.error("use unique valid study names")
    with ThreadPoolExecutor(args.jobs) as pool:
        status = list(pool.map(reproduce, names))
    if not all(status):
        sys.exit(1)
