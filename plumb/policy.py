"""The policy has access only to the motor interface, time and a height."""

from dataclasses import dataclass

import numpy as np

from .algebra import Frame, decode, inverse, predicted
from .control import plan
from .infer import Jet, code, fit
from .tree import related


@dataclass
class Proposal:
    local: dict
    jet: Jet
    model: Frame | None
    q: np.ndarray | None
    controls: tuple
    reason: str


def propose(empty, data, height, controls=False):
    loaded = fit(data)
    q0 = data[0, 0]
    p = plan(empty, loaded, height, q0)
    local = Proposal(p, loaded, None, None, (), "rank")
    ids = p["active"]
    if p["rank"] < 6:
        return local
    try:
        anc = related(p["parent"])
        order = ids[np.argsort(anc.sum(axis=0)[ids])]
        args = (
            loaded.mass - empty.mass,
            loaded.derivative - empty.derivative,
            (loaded.static - empty.static) / 9.81,
            order,
            (loaded.stiffness - empty.stiffness) / 9.81,
        )
        decoded = decode(*args, controls=controls)
        if controls:
            model, *baselines = decoded
            local.controls = tuple(baselines)
        else:
            model = decoded
        local.model = model
        initial = q0 + p["first"] + p["bend"]
        local.q = inverse(model, height, initial[order], q0)
        residual = predicted(model, local.q, q0, height)
        inertia = np.linalg.eigvalsh(model.I)
        if model.rank < 90:
            local.reason = "bracket"
        elif (
            inertia[0] < 1.0e-5
            or inertia[-1] > 1.1 * sum(inertia[:2])
            or np.max(np.linalg.norm(model.W, axis=1)) > 2.0
        ):
            local.reason = "physics"
        elif (
            np.linalg.norm(residual[0]) > 0.0002 or np.linalg.norm(residual[1]) > 0.002
        ):
            local.reason = "reach"
        else:
            local.reason = "candidate"
    except (ValueError, np.linalg.LinAlgError, FloatingPointError):
        local.reason = "fit"
    return local


def agree(before, now, start, height):
    if now.reason != "candidate":
        return now.reason, None
    if before.model is None or before.model.rank != 90:
        return "previous", None
    error = predicted(before.model, now.q, start, height)
    gap = [float(np.linalg.norm(x)) for x in error]
    if gap[0] > 0.00018 or gap[1] > 0.0018:
        return "unstable", gap
    return "commit", gap


def smooth(t):
    t = np.clip(t, 0.0, 1.0)
    return t**3 * (10.0 - 15.0 * t + 6.0 * t**2)


def encounter(n, height, observe, attach):
    """Simultaneous excitation. The early goal-directed bias comes from holding effort."""
    probe = code(n, 2100, 0.003)
    empty_data = observe(probe)
    empty = fit(empty_data)
    observe(np.zeros((420, n)))
    attach()
    initial = observe(np.zeros((120, n)))
    q, _v, u = initial[-25:].mean(axis=0)
    h = u - empty.static - empty.stiffness @ q
    ref = probe + 0.009 * np.outer(
        smooth(np.arange(len(probe)) / 520.0), h / max(np.linalg.norm(h), 1.0e-9)
    )
    data = initial
    history = []
    before = None
    a = 0
    for b in (760, 1260, 2100):
        data = np.concatenate([data, observe(ref[a:b])])
        now = propose(empty, data, height, controls=b > 760)
        status, gap = (
            agree(before, now, data[0, 0], height) if before else ("pending", None)
        )
        history.append(
            {
                "ticks": len(data),
                "fit": now.reason,
                "decision": status,
                "disagreement": gap,
            }
        )
        if status == "commit":
            break
        before = now
        a = b
    return empty_data, data, now, history


def transport(q, goal, loaded):
    """Interpolate with stationary endpoints. The actuator also compensates holding effort."""
    for u in smooth(np.arange(1, 1451) / 900.0):
        ref = q + (goal - q) * u
        yield ref, loaded.static + loaded.stiffness @ ref
