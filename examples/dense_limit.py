"""Negative control. A dense sensor network exposes every switch to every robot."""
import json
import numpy as np
from kinetape import Tape, Edit


class AllVisible:
    radius = 1.
    def step(self,t,i,state,action,ids,neighbors):
        # Each robot broadcasts a private bit. At t=1 even the numeric output
        # distinguishes every assignment, so state equality cannot help.
        if t == 0:
            return [state[0], 0., action[0]]
        x = (1 << i) * int(state[2])
        for j, s in zip(ids,neighbors):
            x += (1 << int(j))*int(s[2])
        return [state[0], 0., float(x)]


def main():
    rows = []
    for k in (2, 4, 6, 8, 10):
        initial = np.zeros((k,3))
        initial[:,0] = np.arange(k)/k
        tape = Tape(AllVisible(),initial,np.zeros((2,k,1)))
        switches = [[Edit(0,b,[1.])] for b in range(k)]
        try:
            family = tape.compile(switches,frontier=256)
        except ValueError as exc:
            if "frontier" not in str(exc) or k <= 8:
                raise
            rows.append(dict(k=k,error=str(exc)))
        else:
            if family.stats["max_state_rows"] != 1<<k or k>8:
                raise RuntimeError("expected exponential growth")
            rows.append(dict(k=k,max_state_rows=family.stats["max_state_rows"]))
    print(json.dumps(rows,indent=2))


if __name__ == "__main__":
    main()
