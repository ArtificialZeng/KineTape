"""Complete depth-two test for finite menus of max-affine actions.

Use integer input in any common units. Each row is {item: offset}.
Singleton intervals are deterministic. No geometry, motion or station IDs.
"""

import itertools
from dataclasses import dataclass


def samples(cuts):
    pts = sorted(cuts)
    return sorted(cuts | {(a + b) // 2 for a, b in itertools.pairwise(pts)})


@dataclass
class Menu:
    rows: list
    box: list
    eps: int = 0
    require_terms: bool = False
    defer: int = 0

    def __post_init__(self):
        numbers = (
            [self.eps]
            + [a for interval in self.box for a in interval]
            + [v for r in self.rows for v in r.values()]
        )
        if not all(isinstance(x, int) for x in numbers) or self.eps < 0:
            raise ValueError("use integer units and nonnegative tolerance")
        if not self.rows or not all(self.rows) or any(a > b for a, b in self.box):
            raise ValueError("empty domain")
        self.rows = [{i: 4 * v for i, v in row.items()} for row in self.rows]
        self.box = [(4 * a, 4 * b) for a, b in self.box]
        self.eps *= 4
        self.unknown = [i for i, (a, b) in enumerate(self.box) if a < b]
        if any(not 0 <= i < len(self.box) for r in self.rows for i in r):
            raise ValueError("invalid item index")
        self.need = [
            set(r).intersection(self.unknown) if self.require_terms else set()
            for r in self.rows
        ]
        self.offset = [
            {r[i] for r in self.rows if i in r} for i in range(len(self.box))
        ]

    def winner(self, observed):
        # All values, including observations, are in internal quarter units.
        lo = [observed.get(i, a) for i, (a, b) in enumerate(self.box)]
        hi = [observed.get(i, b) for i, (a, b) in enumerate(self.box)]

        def peak(r, v):
            return max(v[i] + p for i, p in r.items())

        bottom = [peak(r, lo) for r in self.rows]
        m = min(bottom)
        rivals = [m] * len(lo)
        for i in self.rows[bottom.index(m)]:
            v = lo.copy()
            v[i] = hi[i]
            rivals[i] = min(peak(r, v) for r in self.rows)
        return next(
            (
                a
                for a, r in enumerate(self.rows)
                if len(self.need[a].difference(observed)) <= self.defer
                and all(hi[i] + p <= rivals[i] + self.eps for i, p in r.items())
            ),
            None,
        )

    def cuts(self, i, j=None):
        """Verticals, horizontals, diagonals. Diagonals have x-y constant."""
        constants = {
            z + p
            for k, interval in enumerate(self.box)
            if k not in (i, j)
            for z in interval
            for p in self.offset[k]
        }
        shifts = {0, self.eps, -self.eps}

        def axis(k):
            l, h = self.box[k]
            return {l, h} | {
                c - p + e
                for c in constants
                for p in self.offset[k]
                for e in shifts
                if l <= c - p + e <= h
            }

        if j is None:
            return axis(i)
        return (
            axis(i),
            axis(j),
            {q - p + e for p in self.offset[i] for q in self.offset[j] for e in shifts},
        )

    def branch(self, i, x):
        """At first observation x return stop, a sufficient second item, or fail."""
        pick = self.winner({i: x})
        if pick is not None:
            return "stop", pick
        for j in self.unknown:
            if j == i:
                continue
            _, horizontal, diagonal = self.cuts(i, j)
            l, h = self.box[j]
            ys = horizontal | {x - d for d in diagonal if l <= x - d <= h}
            if all(self.winner({i: x, j: y}) is not None for y in samples(ys)):
                return "read", j
        return "fail", None

    def compile(self, i):
        """Synthesize all cells for a proposed first item, including singletons."""
        l, h = self.box[i]
        cuts = self.cuts(i)
        for j in self.unknown:
            if j != i:
                v, u, d = self.cuts(i, j)
                cuts.update(v)
                cuts.update(b + a for b in u for a in d if l <= a + b <= h)
        table = []
        for x in samples(cuts):
            action, idx = self.branch(i, x)
            if action == "fail":
                return None
            table.append((x, action, idx))
        return table

    def solve(self):
        winner = self.winner({})
        if winner is not None:
            return {"depth": 0, "pick": winner}
        two = []
        for i in self.unknown:
            table = self.compile(i)
            if table is None:
                continue
            if all(row[1] == "stop" for row in table):
                return {"depth": 1, "first": i, "table": table}
            two.append({"depth": 2, "first": i, "table": table})
        return two[0] if two else None


def lookup(plan, x):
    """x is four times the measurement in input units. Clamp before calling."""
    table = plan["table"]
    if not table[0][0] <= x <= table[-1][0]:
        raise ValueError("outside first interval")
    for k in range(0, len(table), 2):
        if x == table[k][0]:
            return table[k][1:]
        if x < table[k][0] and k:
            return table[k - 1][1:]
    raise ValueError("outside first interval")
