import numpy as np


def feedback(speed, forward=2, backward=2, delays=(1, 2)):
    band = (speed > 0.42) & (speed < 0.51)
    brake = np.zeros_like(band)
    for step in range(1, forward + 1):
        brake[..., delays[0]:, step:] |= band[..., :-delays[0], :-step]
    for step in range(1, backward + 1):
        brake[..., delays[1]:, :-step] |= band[..., :-delays[1], step:]
    return brake


def targets(request, limited, brake):
    return np.minimum(np.minimum(request, np.where(limited, 0.48, 0.85)),
                      np.where(brake, 0.55, 0.85))


def simulate(commands, gap):
    import mujoco as mj
    from examples.mujoco_fleet import Fleet

    fleet = Fleet()
    speed = np.empty_like(commands)
    position = np.empty((*commands.shape[:2], 107, 8))
    histories = 0
    for lane in range(8):
        for rank in range(8):
            paths, inverse = np.unique(commands[lane, :, :, rank], axis=0, return_inverse=True)
            for index, path in enumerate(paths):
                histories += 1
                state = mj.MjData(fleet.m)
                state.qpos[:2] = -gap * rank, 0.8 * lane
                track = [state.qpos[0]]
                samples = []
                for tick, target in enumerate(np.r_[[0.6] * 10, path.repeat(4)], 1):
                    fleet.advance(state, (target, 0.8 * lane), ())
                    track.append(state.qpos[0])
                    if tick > 10 and (tick - 10) % 4 == 0:
                        samples.append(state.qvel[0])
                speed[lane, inverse == index, :, rank] = samples
                position[lane, inverse == index, :, rank] = track
    return speed, float((-np.diff(position, axis=-1)).min()), histories
