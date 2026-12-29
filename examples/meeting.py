"""Two independent route changes can create an entirely new neighbor pair."""
import numpy as np
from kinetape import Tape, Edit
from kinetape.verify import verify


class Corridor:
    radius = 1.0

    def step(self, t, i, state, action, ids, neighbors):
        return [state[0] + action[0], state[1]]


def reward(t, i, state, action, ids, neighbors, new_state):
    return int(action[0] != 0) - 3 * len(ids)


def main():
    tape = Tape(Corridor(), [[-2, 0], [2, 0]], np.zeros((2, 2, 1)))
    moves = [[Edit(0, 0, [1.5])], [Edit(0, 1, [-1.5])]]
    program = tape.compile(moves, reward)
    print("local verifier calls", verify(tape, moves, reward, program.program))
    print("neither / left / right / both", [program.score(i) for i in range(4)])
    mask, value, width = program.optimize()
    print("best mask, value, peak bucket", mask, value, width)
    print("Shapley credit", *program.shapley())
    # Sending both carts produces a proximity penalty that cannot be seen
    # in either isolated route change.
    if [program.score(i) for i in range(4)] != [0, 1, 1, -4]:
        raise RuntimeError("unexpected joint score")


if __name__ == "__main__":
    main()
