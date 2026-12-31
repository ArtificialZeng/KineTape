"""No learner, simulator, or fault ID in the deployed decision loop."""

import json
from pathlib import Path

DATA = Path(__file__).with_name("data")


def load(errors=3):
    if errors not in (0, 1, 2, 3):
        raise ValueError("supported budgets are 0, 1, 2, 3")
    return (
        json.loads((DATA / f"policy-{errors}.json").read_text()),
        json.loads((DATA / "queries.json").read_text()),
    )


def diagnose(ask, policy):
    """ask(tick, speed, cutoff) returns the delivered bit [count(vx > speed) < cutoff].
    A leaf 0 is healthy, 1..64 are cart IDs plus one, -1 is an impossible prefix.
    An answer outside the guaranteed error budget can still reach a valid leaf.
    """
    node, queries = policy
    while isinstance(node, list):
        bit = ask(*queries[node[0]])
        if bit not in (0, 1):
            raise ValueError("expected a single bit")
        node = node[1 + int(bit)]
    return node


def guard(label):
    """Return zero for no intervention or 1..56 for a single guarded follower."""
    if label < 0:
        raise ValueError("unreachable under the assumed channel")
    lane, rank = divmod(label, 8)
    return lane * 7 + rank if rank else 0


def local_guard(gap_m, requested_fast):
    """Independent local choice at the end of the eighth command slot."""
    return gap_m < 0.550 + 0.032 * requested_fast
