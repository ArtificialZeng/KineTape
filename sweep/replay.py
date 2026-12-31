"""Reconstruct the candidate command sequence from a sensor archive alone."""

import sys
from pathlib import Path

import numpy as np

from glide.drive import LIMIT, acceptable, sense

from .weak import propose


def reconstruct(packet):
    q = packet["q"]
    z = packet["clouds"]
    capture = packet["capture"]
    frames = [(q[0], packet["home"]), (capture[-2], z[-2]), (capture[-1], z[-1])]
    body, _, tip, _ = sense(frames, int(packet["target"]), 5e-6)
    fit, path, end, diag = propose(body, tip, packet["goal"], q, packet["efforts"])
    if not acceptable(diag):
        raise ValueError("insufficient")
    program, full = fit.check_path(*path)
    diag.update(full)
    if (
        not acceptable(diag)
        or not np.isfinite(program).all()
        or np.max(abs(program)) > LIMIT
    ):
        raise ValueError("launch gate")
    return body, end, program, diag


if __name__ == "__main__":
    file = (
        Path(__file__).resolve().parent
        / "data"
        / "packets"
        / (str(int(sys.argv[1])) + ".npz")
    )
    with np.load(file, allow_pickle=False) as data:
        try:
            body, q, program, diag = reconstruct(data)
        except ValueError as e:
            print("Declined", str(e))
        else:
            print("Edges", body.labels)
            print("Endpoint", q)
            print("Program", program.shape)
            print("Diagnostics", diag)
