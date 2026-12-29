"""Exact queries on a compiled family. All decisions use integer scoring."""
from collections import defaultdict
from fractions import Fraction
from math import comb
from operator import index
import json
import numpy as np
from .planning import optimize
from .tape import close


class Family:
    """In-memory conditional rows. The program must be from a trusted compiler."""
    def __init__(self, program):
        self.program = program
        self.stats = program["stats"]
        self.k = program["k"]
        totals = defaultdict(int)
        for frame in program["rewards"]:
            for cell in frame:
                for care,on,value in cell:
                    totals[care,on] += value
        self.terms = [(care,on,v) for (care,on),v in totals.items() if v]

    def _mask(self, x):
        x = index(x)
        if x < 0 or x >= (1 << self.k):
            raise ValueError("mask outside intervention set")
        return x

    def states(self, mask):
        mask = self._mask(mask)
        return np.array([[next(s for c,b,s in cell if mask & c == b)
                          for cell in frame] for frame in self.program["frames"]],dtype=np.float64)

    def score(self, mask):
        mask = self._mask(mask)
        return sum(v for c,b,v in self.terms if mask & c == b)

    def shapley(self):
        """Exact permutation average, using linearity on partial assignments."""
        out = [Fraction(0) for _ in range(self.k)]
        for c,b,v in self.terms:
            width, ones = c.bit_count(), b.bit_count()
            zeros = width - ones
            scale = comb(width,ones)
            while c:
                bit = c & -c
                out[bit.bit_length()-1] += (Fraction(v,scale*ones) if b & bit
                                             else Fraction(-v,scale*zeros))
                c ^= bit
        return out

    def optimize(self, max_width=18):
        return optimize(self.k,self.terms,max_width)


def compile_model(tape, switches, reward=None, *, frontier=4096, calls=10_000_000, fold=True):
    from . import _core
    groups = [tape._edits(g) for g in switches]
    alts = {key:a for g in groups for key,a in g.items()}
    req = dict(initial=tape.states[0].tolist(),radius=tape.r,steps=tape.h,
               switches=[list(g) for g in groups],
               limits=dict(frontier=frontier,calls=calls,fold=fold))
    physical = 0
    def callback(t,i,s,alt,ids,near):
        nonlocal physical
        a = alts[t,i] if alt else tape.actions[t,i]
        frame = tape.states[t]
        state = np.asarray(s,dtype=np.float64)
        neighbors = np.asarray(near,dtype=np.float64).reshape(-1,tape.d)
        who = np.asarray(ids,dtype=np.intp)
        for array in (state, neighbors, who):
            array.setflags(write=False)
        # Reuse the tape only when *every* step input is identical.
        hit = not alt and state.tobytes() == frame[i].tobytes()
        if hit:
            original = sorted(j for j in tape.grids[t].near(frame[i])
                              if j!=i and close(frame[i],frame[j],tape.r))
            hit = ids == original and neighbors.tobytes() == frame[who].tobytes()
        if hit:
            new = tape.states[t+1,i]
        else:
            physical += 1
            new = np.asarray(tape.model.step(t,i,state,a,who,neighbors),dtype=np.float64)
            if new.shape != (tape.d,) or not np.isfinite(new).all():
                raise ValueError("invalid local transition")
        out = None if reward is None else reward(t,i,state,a,who,neighbors,new)
        if isinstance(out,(bool,np.bool_)):
            raise TypeError("reward must be an integer, not a boolean")
        u = 0 if out is None else index(out)
        return new.tolist(),u

    out = json.loads(_core.build(json.dumps(req,allow_nan=False),callback))
    out["stats"].update(record_calls=tape.n*tape.h, additional_calls=physical,
                        total_physics_calls=tape.n*tape.h+physical)
    return Family(out)
