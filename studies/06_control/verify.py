import json
from pathlib import Path
from statistics import mean

import numpy as np


def verify(result):
    rows = result['cases']
    assert len(rows) == 65 and result['positive_control'] > 0
    assert len(result['full_world_checks']) == 6
    checks = result['full_world_checks']
    discrepancy = max(max(test['absolute_errors'].values()) for test in checks)
    assert discrepancy < 1e-7
    words = np.array([row['readings'] for row in rows])
    length = words.shape[1]
    assert length == 12 and len(np.unique(words, axis=0)) == 65
    assert [row['fault'] for row in rows] == [[]] + [[cart] for cart in range(64)]
    size = 1 + length * 64
    triple = None
    summary = {'count_messages_per_truth': size, 'max_replay_discrepancy': discrepancy,
               'min_probe_center_bound_m': min(row['probe']['min_center_bound_m'] for row in rows),
               'mean_probe_travel_m': mean(row['probe']['net_m'] for row in rows),
               'unique_truth_action_trials': sum(len(row['trials']) for row in rows)}
    for truth, row in enumerate(rows):
        assert not row['probe']['contact_rows']
        assert not any(trial['approach_contact_lane_frames'] for trial in row['trials'])
        clean = words[truth]
        messages = np.tile(clean, (size, 1))
        for slot in range(length):
            messages[1+slot*64:1+(slot+1)*64, slot] = np.delete(np.arange(65), clean[slot])
        distances = (messages[:, None] != words[None]).sum(axis=-1)
        choices = set()
        for possible, first in zip(distances <= 1, distances.argmin(axis=1)):
            union = tuple(int(index) for index in np.flatnonzero(possible) if index % 8)
            naive = (int(first),) if first % 8 else ()
            choices.add((union, naive))
        def mask(choice):
            return tuple(row['trials'][choice]['guard'])
        assert mask(0) == () and mask(1) == tuple(index for index in range(64) if index % 8)
        assert choices == {(mask(pair['union']), mask(pair['nearest'])) for pair in row['pairs']}
        assert row['pairs'][0]['witness'] == clean.tolist()
        for pair in row['pairs']:
            witness = pair['witness']
            distance = (words != witness).sum(axis=1)
            assert distance[truth] <= 1
            compatible = np.flatnonzero(distance <= 1)
            assert mask(pair['union']) == tuple(index for index in compatible if index % 8)
            if triple is None and len(mask(pair['union'])) == 3:
                triple = dict(received=witness, faults=[rows[index]['fault'] for index in compatible],
                              guard=mask(pair['union']))
    summary['triple_witness'] = triple
    for name in ('none', 'uniform', 'nearest', 'union', 'clean_union'):
        sets = []
        for row in rows:
            if name in ('none', 'uniform'):
                selected = {int(name == 'uniform')}
            elif name == 'clean_union':
                selected = {row['pairs'][0]['union']}
            else:
                selected = {pair[name] for pair in row['pairs']}
            sets.append([row['trials'][index] for index in selected])
        flat = [trial for group in sets for trial in group]
        losses = [row['trials'][0]['approach_m'] - min(trial['approach_m'] for trial in group)
                  for row, group in zip(rows, sets)]
        summary[name] = dict(
            distinct_truth_masks=len(flat), max_guards=max(len(trial['guard']) for trial in flat),
            truths_with_possible_contact=sum(any(trial['contact_rows'] for trial in group) for group in sets),
            trials_with_contact=sum(bool(trial['contact_rows']) for trial in flat),
            min_center_bound_m=min(trial['min_center_bound_m'] for trial in flat),
            max_end_abs_vx=max(trial['end_max_abs_vx'] for trial in flat),
            mean_worst_approach_m=mean(min(trial['approach_m'] for trial in group) for group in sets),
            mean_worst_through_stop_m=mean(min(trial['net_m'] for trial in group) for group in sets),
            mean_worst_loss_m=mean(losses), max_worst_loss_m=max(losses),
            min_approach_gain_vs_uniform_m=min(min(trial['approach_m'] for trial in group)
                                              - row['trials'][1]['approach_m'] for row, group in zip(rows, sets)))
    summary['mean_loss_reduction_fraction'] = 1 - summary['union']['mean_worst_loss_m'] / summary['uniform']['mean_worst_loss_m']
    return summary


if __name__ == '__main__':
    path = Path(__file__).with_name('result.json')
    result = json.loads(path.read_text())
    result['summary'] = verify(result)
    print(json.dumps(result['summary'], indent=2))
    path.write_text(json.dumps(result, allow_nan=False) + '\n')
