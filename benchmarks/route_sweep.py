"""Vary the actual kinematic scene, not just the dispatch target vector."""
import json
from pathlib import Path
from collections import defaultdict
from statistics import mean
from subprocess import check_output
from kinetape.family import Family
from . import audit_crossing as reference

BIN=Path(__file__).resolve().parents[1]/"target/release/crossing"


def search(f, start):
    # Maintain the exact score difference by indexing only incident factors.
    at=defaultdict(list)
    for c,b,v in f.terms:
        remaining=c
        while remaining:
            bit=remaining & -remaining
            remaining^=bit
            at[bit].append((c,b,v))
    x=start
    before=f.score(x)
    while True:
        chosen=0
        gain=0
        for bit,terms in at.items():
            y=x^bit
            delta=sum(v*(((y&c)==b)-((x&c)==b)) for c,b,v in terms)
            if delta>gain or (delta==gain and bit<chosen):
                gain,chosen=delta,bit
        if gain==0:
            if before!=f.score(x):
                raise ArithmeticError("local-search accounting")
            return before,x
        before+=gain
        x^=chosen


def run(n,seed,pitch):
    command=[str(BIN),str(n),str(seed),str(pitch)]
    f=Family(json.loads(check_output(command)))
    plan=json.loads(check_output([*command,"--plan"]))
    x,best,width=f.optimize(max_width=16)
    if f.score(x)!=best or plan["best"]!=best or f.score(int(plan["mask"]))!=best:
        raise ValueError("independent planner disagreement")
    greedy=int(plan["greedy"])
    value,mask=max(search(f,s) for s in (0,(1<<n)-1,greedy))
    if best<value or value<plan["greedy_score"]:
        raise ValueError("objective ordering")
    # An informed competitor can exploit this particular crossing geometry.
    # Cars left of a dividing line veer west. All others veer east.
    reference.SEED=seed
    west=sum((reference.manifest(i)&1)<<i for i in range(n))
    splits=[west ^ (((1<<n)-1)^((1<<j)-1)) for j in range(n+1)]
    split_value,split_mask=max((f.score(y),y) for y in splits)
    if best<split_value:
        raise ValueError("informed split exceeds optimum")
    return dict(n=n,seed=seed,pitch_mm=pitch,transitions=f.stats["evaluations"],
                split_loss=-split_value,split_mask=str(split_mask),
                peak_context_bits=f.stats["max_transition_bits"],python_width=width,
                rust_width=plan["width"],best_loss=-best,greedy_loss=-plan["greedy_score"],
                three_start_loss=-value,optimal_mask=str(x),local_mask=str(mask))


def summarize(rows):
    out={}
    for name in ("greedy_loss","three_start_loss","split_loss"):
        gains=[(r[name]-r["best_loss"])/r[name]*100 if r[name] else 0 for r in rows]
        out[name]=dict(wins=sum(g>0 for g in gains),ties=gains.count(0),minimum=min(gains),
                       maximum=max(gains),mean_percent=mean(gains))
    return out


if __name__=="__main__":
    # The full Cartesian product, including the sparsest specified pitch.
    results=[run(64,seed,pitch) for pitch in [500,555,610,680,760] for seed in range(100,110)]
    print(json.dumps(dict(summary=summarize(results),
          by_pitch={p:summarize([r for r in results if r["pitch_mm"]==p])
                    for p in sorted(set(r["pitch_mm"] for r in results))},
          rows=results),indent=2))
