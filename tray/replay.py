"""Reconstruct the entire motion decision from sensor windows and goals only."""

from .moving import CLOCK, DURATION, adjust, decide, observations
from .policy import discover_arm, locate, path


def replay(p, case):
    body, _, tip, theta, _ = discover_arm(p)
    first = locate(body, tip, theta, p["first_q"], p["first_u"])
    nominal = path(body, tip, theta, p["start"], p["destination"], DURATION, first)
    history = []
    for j, t in enumerate(CLOCK):
        key = f"case{case}_"
        z, y = observations(body, tip, theta, p[key + f"q{j}"], p[key + f"u{j}"])
        d = decide(z, y, first.local)
        history.append(d)
        if d.status == "keep":
            return history, nominal
        if d.status == "correct":
            from glide.drive import DT

            return history, adjust(
                body,
                tip,
                theta,
                nominal,
                round(t / DT),
                p["destination"],
                first,
                d.offset,
            )
    return history, None
