import numpy as np


def minimal_widths(H, *, return_model=False):
    """Return widths at cuts 0..n, optionally with dense transitions and final labels."""
    H = np.asarray(H)
    if H.ndim != 3 or H.shape[1] != H.shape[2] or H.shape[1] == 0:
        raise ValueError("Expected shape (n-1, D, D) with D >= 1")

    domain = H.shape[1]
    transitions = [None] * (len(H) + 1)
    classes = np.ones(domain + 1, dtype=np.intp)
    classes[0] = 0
    rows = np.empty((domain + 1, domain), dtype=np.intp)
    for cut in range(len(H), 0, -1):
        rows[0] = classes[0]
        rows[1:] = np.where(H[cut - 1] < 0, classes[1:], classes[0])
        transitions[cut], inverse = np.unique(rows, axis=0, return_inverse=True)
        classes = inverse.reshape(-1)
    transitions[0] = classes[None, 1:]

    reachable = np.array([0], dtype=np.intp)
    for cut, table in enumerate(transitions):
        active = table[reachable]
        reachable, inverse = np.unique(active, return_inverse=True)
        transitions[cut] = inverse.reshape(active.shape)
    terminal = reachable.astype(bool)
    widths = [len(table) for table in transitions] + [len(terminal)]
    return (widths, transitions, terminal) if return_model else widths


def distinguishing_suffix(transitions, cut, left, right):
    """Separate two state IDs at the same cut; None iff they coincide."""
    if left == right:
        return None
    suffix = []
    for table in transitions[cut:]:
        action = int(np.flatnonzero(table[left] != table[right])[0])
        suffix.append(action)
        left, right = table[left, action], table[right, action]
    return tuple(suffix)
