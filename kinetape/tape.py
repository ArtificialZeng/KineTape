"""Deterministic, synchronous local systems. All state is explicit."""
from dataclasses import dataclass
import math
from operator import index
import numpy as np


@dataclass(frozen=True)
class Edit:
    t: int
    i: int
    action: np.ndarray


@dataclass(frozen=True)
class Run:
    states: np.ndarray
    evaluations: int


def _frozen(array):
    result = np.ascontiguousarray(array, dtype=np.float64).copy()
    if not np.isfinite(result).all():
        raise ValueError("non-finite values")
    result.setflags(write=False)
    return result


def _cell(p, r):
    return math.floor(p[0]/(2*r)), math.floor(p[1]/(2*r))


class Grid:
    def __init__(self, states, radius):
        self.cells = {}
        self.radius = radius
        for i, p in enumerate(states):
            self.cells.setdefault(_cell(p, radius), []).append(i)

    def near(self, p):
        x,y = _cell(p,self.radius)
        for dx in (-1,0,1):
            for dy in (-1,0,1):
                yield from self.cells.get((x+dx, y+dy), ())


def close(p,q,r):
    x, y = float(p[0])-float(q[0]), float(p[1])-float(q[1])
    return x*x + y*y <= r*r


class Tape:
    """Record once, fork an open-loop action sequence under a local feedback model.

    A pure step must only use the supplied inputs, time, identity and constants.
    Randomness, if used, must be keyed by (time, robot). See docs/contract.md.
    """
    def __init__(self, model, initial, actions):
        self.model = model
        self.r = float(model.radius)
        if not 1e-100 <= self.r <= 1e100:
            raise ValueError("radius outside [1e-100,1e100]")
        start = _frozen(initial)
        self.actions = _frozen(actions)
        if start.ndim != 2 or start.shape[1] < 2 or not len(start):
            raise ValueError("initial must be [N,D] with D>=2 and N>=1")
        if np.max(np.abs(start[:,:2])) > 1e12*self.r:
            raise ValueError("coordinates must be within 1e12 radii")
        self.n,self.d = start.shape
        if self.actions.ndim != 3 or self.actions.shape[1] != self.n:
            raise ValueError("actions must be [T,N,A]")
        self.h = len(self.actions)
        self.grids = []
        self.states = self._full(start, {}, True).states

    def _edits(self, edits):
        out = {}
        for e in edits:
            t,i = index(e.t),index(e.i)
            if not (0 <= t < self.h and 0 <= i < self.n):
                raise IndexError((t,i))
            a = _frozen(e.action)
            if a.shape != self.actions.shape[2:]:
                raise ValueError("action dimension mismatch")
            if (t,i) in out:
                raise ValueError("ambiguous repeated edit")
            out[t,i] = a
        return out

    def _step(self, t, i, frame, a, candidates):
        ids = np.array(sorted(j for j in candidates if i != j and close(frame[i],frame[j],self.r)),
                       dtype=np.intp)
        out = np.asarray(self.model.step(t,i,frame[i],a,ids,frame[ids]),dtype=np.float64)
        if out.shape != (self.d,) or not np.isfinite(out).all() or max(abs(out[0]),abs(out[1])) > 1e12*self.r:
            raise ValueError(f"invalid state at tick {t} agent {i}")
        return out

    def _full(self, start, edits, record=False):
        frames = np.empty((self.h+1,self.n,self.d))
        frames[0] = start
        for t in range(self.h):
            frame = frames[t]
            frame.setflags(write=False)
            grid = Grid(frame,self.r)
            if record:
                self.grids.append(grid)
            for i in range(self.n):
                a = edits.get((t,i),self.actions[t,i])
                frames[t+1,i] = self._step(t,i,frame,a,grid.near(frame[i]))
        frames.setflags(write=False)
        return Run(frames,self.h*self.n)

    def rerun(self, edits):
        return self._full(self.states[0],self._edits(edits))

    def fork(self, edits):
        changes = self._edits(edits)
        todo = {}
        for t,i in changes:
            todo.setdefault(t,set()).add(i)
        frames = self.states.copy()
        dirty = set()
        calls = 0
        for t in range(self.h):
            if not dirty and t not in todo:
                continue
            old = self.states[t]
            frame = frames[t]
            frame.setflags(write=False)
            grid = self.grids[t]
            active = dirty | todo.get(t,set())
            # A mover can leave one neighbourhood and enter a different one.
            # All other movers are already active, including new/new pairs.
            for j in dirty:
                for pos in (old[j],frame[j]):
                    active.update(i for i in grid.near(pos) if close(old[i],pos,self.r))
            changed = set()
            for i in sorted(active):
                ids = set(grid.near(frame[i])) | dirty
                a = changes.get((t,i),self.actions[t,i])
                new = self._step(t,i,frame,a,ids)
                frames[t+1,i] = new
                if new.tobytes() != self.states[t+1,i].tobytes():
                    changed.add(i)
            calls += len(active)
            dirty = changed
        frames.setflags(write=False)
        return Run(frames,calls)

    def compile(self, switches, reward=None, **limits):
        """Compile groups of edits into one exact binary decision family."""
        from .family import compile_model
        return compile_model(self,switches,reward,**limits)
