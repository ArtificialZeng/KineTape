"""No model file or velocity measurement is needed in these tests."""

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from glide.drive import DT
from sweep.replay import reconstruct
from sweep.weak import Windowed, windows

DATA = Path(__file__).resolve().parents[1] / "sweep" / "data"


def test_window_dual_suppresses_position_error():
    w = windows(640).toarray()
    np.testing.assert_allclose(w.sum(1), 1.0, atol=1e-14)
    adj = np.diff(np.pad(w, ((0, 0), (2, 2))), n=2, axis=1)
    # Compare one-dimensional constant-inertia rows, same position bounds.
    assert np.max(abs(adj).sum(1)) / 4 < 0.001


def test_terminal_identity_correct_for_arbitrary_accelerations():
    rng = np.random.default_rng(129)
    acc = rng.normal(0, 43, (39, 4))
    v = np.vstack([np.ones(4), 1 + np.cumsum(acc, axis=0) * DT])
    history = np.vstack([np.zeros(4), np.cumsum(v, axis=0) * DT])
    fit = SimpleNamespace(body=SimpleNamespace(n=4), acceleration=lambda q, s, u: acc)
    est = Windowed.terminal(fit, history, np.zeros_like(v))
    np.testing.assert_allclose(est, v[-1], atol=1e-12)


def test_first_position_packet_replays_offline():
    row = json.loads((DATA / "results.jsonl").read_text().splitlines()[0])
    with np.load(DATA / "packets" / "94000.npz", allow_pickle=False) as p:
        assert set(p.files) == {
            "q",
            "efforts",
            "home",
            "target",
            "goal",
            "clouds",
            "capture",
        }
        b, end, program, diag = reconstruct(p)
    assert program.shape == (1900, b.n)
    assert len(b.labels) == row["n"]
    np.testing.assert_allclose(end, row["endpoint"], atol=1.0e-6)
    assert diag["width"] < 0.055
