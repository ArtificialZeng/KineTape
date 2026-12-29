"""Small hand-written certificates, independent of the compiler."""

import numpy as np
import pytest

from kinetape.tape import Edit, Tape
from kinetape.verify import verify


class Move:
    radius = 1.0

    def step(self, t, i, state, action, ids, neighbors):
        assert neighbors.shape == (len(ids), 2)
        assert list(ids) == sorted(ids)
        return [state[0] + action[0], state[1] + len(ids)]


def reward(t, i, state, action, ids, neighbors, new):
    return -len(ids)


def constant(value):
    return [[0, 0, value]]


def branch(bit, off, on):
    return [[bit, 0, off], [bit, bit, on]]


def example(k=2):
    # A switch makes a new contact exactly at the inclusive range boundary.
    bit = 1 << (k - 1)
    tape = Tape(Move(), [[0, 0], [2, 0]], np.zeros((2, 2, 1)))
    switches = [[] for _ in range(k-1)] + [[Edit(0, 0, np.array([1.0]))]]
    program = {
        "k": k,
        "frames": [
            [constant([0, 0]), constant([2, 0])],
            [branch(bit, [0, 0], [1, 0]), constant([2, 0])],
            [branch(bit, [0, 0], [1, 1]), branch(bit, [2, 0], [2, 1])],
        ],
        "rewards": [
            [constant(0), constant(0)],
            [branch(bit, 0, -1), branch(bit, 0, -1)],
        ],
        "stats": {"evaluations": -100},  # not an input to verification
    }
    return tape, switches, program


def test_64_bits_and_exact_call_budget():
    tape, switches, p = example(64)
    assert verify(tape, switches, reward, p, max_calls=7) == 7
    with pytest.raises(ValueError, match="max_calls"):
        verify(tape, switches, reward, p, max_calls=6)


def test_zero_edits_and_missing_reward():
    tape = Tape(Move(), [[0, 0]], np.zeros((1, 1, 1)))
    p = {"k": 0, "frames": [[constant([0, 0])], [constant([0, 0])]],
         "rewards": [[constant(0)]]}
    assert verify(tape, [], None, p) == 1
    assert verify(tape, [], lambda *args: None, p) == 1
    with pytest.raises(ValueError):
        verify(tape, [], lambda *args: 0.3, p)


def test_invalid_high_bit_only_in_output():
    tape, switches, p = example(64)
    # The actual input of agent 1 at tick 0 is constant. Taking the all-zero
    # completion alone would incorrectly accept this forged second row.
    p["frames"][1][1] = branch(1 << 63, [2, 0], [2, 6])
    with pytest.raises(ValueError, match="state/1/1"):
        verify(tape, switches, reward, p)


def test_irrelevant_reward_bit():
    tape, switches, p = example()
    p["rewards"][1][0] = [[2, 0, 0], [3, 2, -1], [3, 3, -1]]
    assert verify(tape, switches, reward, p) == 7
    p["rewards"][1][0][-1][-1] = 10
    with pytest.raises(ValueError, match="reward/1/0"):
        verify(tape, switches, reward, p)


def test_new_neighbor_omitted():
    tape, switches, p = example()
    p["frames"][2][1] = constant([2, 0])
    with pytest.raises(ValueError, match="state/2/1"):
        verify(tape, switches, reward, p)


@pytest.mark.parametrize("bad", [
    [[1, 0, 0]],  # incomplete
    [[1, 0, 0], [2, 2, 0]],  # correct volume yet overlap and hole
    [[1, 0, 0], [1, 0, 0]],  # duplicate
    [[1, 2, 0], [1, 1, 0]],  # invalid on-mask
    [[4, 0, 0], [4, 4, 0]],  # out of range
    [[-1, 0, 0]], [[0.0, 0, 0]], [[0, 0, 0.0]], [[0, 0, 2**63]],
])
def test_partition_errors(bad):
    tape, switches, p = example()
    p["rewards"][0][0] = bad
    with pytest.raises(ValueError):
        verify(tape, switches, reward, p)


@pytest.mark.parametrize("bad", [[-0.0, 0], [0, np.nan], [0], [np.inf, 0]])
def test_bad_state_or_wrong_sign_bit(bad):
    tape, switches, p = example()
    p["frames"][0][0] = branch(1, [0, 0], bad)
    with pytest.raises(ValueError):
        verify(tape, switches, reward, p)


def test_overlapping_edits_and_wrong_dimensions():
    tape, switches, p = example()
    with pytest.raises(ValueError):
        verify(tape, [switches[1], switches[1]], reward, p)
    with pytest.raises(ValueError):
        verify(tape, switches, reward, {**p, "k": 65})
    with pytest.raises(ValueError):
        verify(tape, switches, reward, {**p, "frames": []})
    p["frames"][1].pop()
    with pytest.raises(ValueError):
        verify(tape, switches, reward, p)


def test_rejects_overwide_support_without_global_enumeration():
    tape, switches, p = example(64)
    # A valid 65-row partition whose care masks cover all 64 bits.
    p["frames"][0][1] = [[2**(i+1) - 1, 1 << i, [2, 0]] for i in range(64)]
    p["frames"][0][1].append([2**64-1, 0, [2, 0]])
    with pytest.raises(ValueError, match="max_calls"):
        verify(tape, switches, reward, p)


def test_all_pairs_rounded_boundary():
    tape = Tape(Move(), [[-1e-17, 0], [1, 0]], np.zeros((1, 2, 1)))
    p = {"k": 0,
         "frames": [[constant([-1e-17, 0]), constant([1, 0])],
                    [constant([-1e-17, 1]), constant([1, 1])]],
         "rewards": [[constant(-1), constant(-1)]]}
    assert verify(tape, [], reward, p) == 2
