from itertools import accumulate
from core import ALL


def seven_bound(options):
    masks = sorted({min(mask, ALL ^ mask) for mask, _ in options},
                   key=lambda mask: (-min(mask.bit_count(), 65 - mask.bit_count()), mask))
    sizes = [min(mask.bit_count(), 65 - mask.bit_count()) for mask in masks]
    costs = [list(accumulate(sorted(word.bit_count() for word in range(1 << bits)), initial=0))
             for bits in range(8)]
    calls = [0] * 8

    def visit(groups, start, bits):
        calls[bits] += 1
        if not groups:
            raise ValueError('found separating set')
        need = sum(costs[bits][group.bit_count()] for group in groups)
        limit = 1 << (bits - 1)
        for index in range(start, len(masks) - bits + 1):
            if sizes[index] * bits < need:
                break
            parts = []
            for group in groups:
                yes = group & masks[index]
                no = group ^ yes
                if yes.bit_count() > limit or no.bit_count() > limit:
                    break
                if yes.bit_count() > 1:
                    parts.append(yes)
                if no.bit_count() > 1:
                    parts.append(no)
            else:
                visit(parts, index + 1, bits - 1)
    visit([ALL], 0, 7)
    return calls
