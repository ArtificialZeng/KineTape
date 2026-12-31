"""Reconstruct the sensitivity score using an archived sensor prefix."""

import sys
from pathlib import Path

import numpy as np

from glide.drive import sense
from sweep.weak import propose

from .risk import screen

DATA = Path(__file__).resolve().parent / "data"


def at_tick(packet, tick, noise):
    q = packet["q"][: tick + 1]
    u = packet["efforts"][:tick]
    allowed = 2 + 2 * ((tick - 640) // 760)
    seen = packet["clouds"][:allowed]
    coords = packet["capture"][:allowed]
    frames = [(q[0], packet["home"]), *zip(coords[-2:], seen[-2:], strict=True)]
    body, _, tip, _ = sense(frames, int(packet["target"]), 5e-6)
    model, path, _, _ = propose(body, tip, packet["goal"], q, u)
    return screen(model, tip, path, noise)


if __name__ == "__main__":
    seed = int(sys.argv[1])
    tick = int(sys.argv[2])
    noise = 3e-6 if (seed - 96000) % 6 < 3 else 5e-6
    with np.load(DATA / "packets" / f"{seed}.npz", allow_pickle=False) as packet:
        if tick not in (640, 1400, 2160, 2920) or tick > len(packet["efforts"]):
            raise ValueError("no such decision time")
        print(at_tick(packet, tick, noise))
