"""Compare native Apple Silicon and translated x86-64 JSON, byte for byte."""
from pathlib import Path
import json
import subprocess as sp
import hashlib


def invoke(exe, args):
    return sp.check_output([str(exe), *map(str, args)])


def run():
    arm=Path("target/release/crossing")
    intel=Path("target/x86_64-apple-darwin/release/crossing")
    files=[sp.check_output(["file",str(f)], text=True).strip() for f in (arm,intel)]
    if "arm64" not in files[0] or "x86_64" not in files[1]:
        raise ValueError("this check requires an arm64 native and a translated x86_64 executable")
    rows=[]
    for k,seed,mm in [(4,77,500),(8,118,760),(16,2041,640),(32,71,555),
                      (64,71,555),(64,9,500),(64,33547,610),(64,4294967295,680)]:
        args=(k,seed,mm)
        a,b=[invoke(f,args) for f in (arm,intel)]
        plan,other=[invoke(f,(*args,"--plan")) for f in (arm,intel)]
        if a != b or plan != other:
            raise AssertionError(f"disagreement for {args}")
        rows.append(dict(k=k,seed=seed,pitch_mm=mm,identical_program_bytes=len(a),
                         program_sha256=hashlib.sha256(a).hexdigest(),same_plan=True))
    print(json.dumps(dict(files=files,host="Apple Silicon, Rosetta 2 for x86_64",rows=rows),indent=2))


if __name__=="__main__":
    run()
