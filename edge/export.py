"""Export a verified fixed-physics, variable-goal dispatch model."""
from pathlib import Path
import struct, json, hashlib
import numpy as np
import mujoco
from kinetape import Tape, Edit
from kinetape.verify import verify
from examples.mujoco_fleet import scenario
from examples.dispatch_sweep import gap_only, native_cover, independent_dp
from examples.mujoco_64 import N, WARM, SLOW, TICKS, MICRONS, BUDGET, FRONTIER, SPAN
from examples.mujoco_family import Meter
ROOT=Path(__file__).resolve().parents[1]


def export():
    model,initial,actions=scenario(lanes=1,depth=N,ticks=TICKS)
    tape=Tape(Meter(model),initial,actions)
    starts=np.rint(tape.states[WARM,:,0]*MICRONS).astype(np.int64).tolist()
    commands=[[Edit(t,i,np.array([SLOW,0.])) for t in range(WARM,TICKS)] for i in range(N)]
    family=tape.compile(commands,gap_only,frontier=FRONTIER,calls=BUDGET)
    calls=verify(tape,commands,gap_only,family.program,max_calls=BUDGET)
    checked,cover=native_cover(family)
    raw=bytearray()
    for i in range(N):
        scope=((1<<min(i+1,SPAN))-1)<<max(0,i+1-SPAN)
        for choice in range(1<<min(i+1,SPAN)):
            mask=choice<<max(0,i+1-SPAN)
            def selected(rows):
                if any(c & ~scope for c,b,v in rows):
                    raise ValueError("factor outside three-cart contract")
                value,=[v for c,b,v in rows if mask & c == b]
                return value
            end=round(selected(family.program["frames"][-1][i])[0]*MICRONS)
            cost=-sum(selected(frame[i]) for frame in family.program["rewards"])
            if (end,cost) != checked[i][choice]:
                raise RuntimeError(f"native oracle disagrees at {i}, {choice}")
            raw.extend(struct.pack("<ii",end-starts[i],cost))
    if len(raw) != 4016:
        raise RuntimeError("wrong table length")
    sweep=json.loads((ROOT/"results/dispatch.json").read_text())
    for row in sweep["records"]:
        optimum,_=independent_dp(checked,[x+y for x,y in zip(starts,row["advances_um"])])
        if optimum!=row["plans"]["optimum"]["integer_loss"]:
            raise RuntimeError("dispatch score mismatch")
    (ROOT/"edge/platoon.bin").write_bytes(raw)
    out=dict(bytes=len(raw),rows=len(raw)//8,sha256=hashlib.sha256(raw).hexdigest(),
             mujoco=mujoco.__version__,physics_calls=tape.model.calls,verifier_calls=calls,
             native_cover_masks=len(cover),checked_profiles=len(sweep["records"]),
             terminal_and_cost_rows_match_native=True)
    (ROOT/"results/edge_export.json").write_text(json.dumps(out,indent=2)+"\n")
    print(out)


if __name__=="__main__":
    export()
