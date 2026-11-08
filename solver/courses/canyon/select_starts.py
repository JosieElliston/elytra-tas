#!/usr/bin/env python3
"""Pick a few distinct Canyon startbox exits from completed and incomplete runs.

python3 solver/courses/canyon/select_starts.py

Uses local, contiguous, contact-free poses at the first exit from the measured
startbox. Displacement on that tick is the gliding end velocity. Excludes probes
using partition.py's existing census. Four clusters summarize position/velocity;
the existing two entry experiments cover two clusters, and two incomplete-run
medoids supply the other two. New entries are conditional snapshots, not startup
input reconstructions.
"""
import gzip
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
SCALES = np.array([1.5, 1.5, 3.0, 0.12, 0.12, 0.12])


def candidate(r, bounds):
    if not r['local'] or not r['head_seen']:
        return None
    inside = lambda p: all(a <= v <= b for a, v, b in zip(bounds['min'], p, bounds['max']))
    t = r['timer_i']
    k = next((i for i in range(max(2, t - 10), min(len(r['xyz']) - 3, t + 2))
              if inside(r['xyz'][i - 1]) and not inside(r['xyz'][i])), None)
    if k is None or any(r['t'][i] - r['t'][i - 1] != 1 or not r['glide'][i] or r['ground'][i]
                        for i in range(k - 1, k + 3)):
        return None
    state = r['xyz'][k] + [r['xyz'][k][j] - r['xyz'][k - 1][j] for j in range(3)]
    if not (0.3 < state[3] < 2 and -0.2 < state[5] < 1):
        return None
    return dict(id=r['id'], player=r['player'], outcome=r['outcome'], kind=r['kind'],
                cut_index=k, cut_tick=r['t'][k], state=state, yaw=r['yaw'][k], pitch=r['pitch'][k],
                source=r['source'], xyz=r['xyz'][k:r['end_i'] + 1], t=r['t'][k:r['end_i'] + 1],
                yaw_path=r['yaw'][k:r['end_i'] + 1], pitch_path=r['pitch'][k:r['end_i'] + 1])


def main():
    bounds = json.load(open(ROOT / 'course.json'))['regions']['start_area']['working']
    runs = [json.loads(line) for kind in ['completed', 'incomplete']
            for line in gzip.open(ROOT / f'runs/partition/{kind}.jsonl.gz', 'rt')]
    cs = [c for r in runs if (c := candidate(r, bounds)) is not None]
    x = np.array([c['state'] for c in cs]); y = x / SCALES
    centers = [y[np.argmax(x[:, 3])]]
    for _ in range(3):
        centers.append(y[np.argmax(np.linalg.norm(y[:, None] - np.array(centers)[None, :], axis=2).min(1))])
    centers = np.array(centers)
    for _ in range(30):
        labels = np.linalg.norm(y[:, None] - centers[None, :], axis=2).argmin(1)
        centers = np.array([y[labels == k].mean(0) for k in range(4)])
    previous = [json.load(open(ROOT / p))['x'][0] for p in
                ['runs/routes/baseline.plan.json', 'runs/fullmap-entry/baseline.plan.json']]
    covered = set(np.linalg.norm(np.array(previous)[:, None] / SCALES - centers[None, :], axis=2).argmin(1).tolist())
    selected = []
    completed = [c for c in cs if c['kind'] == 'completed']
    for k in range(4):
        inds = np.where(labels == k)[0]
        incomplete = [i for i in inds if cs[i]['kind'] == 'incomplete']
        i = min(incomplete or inds, key=lambda i: np.linalg.norm(y[i] - centers[k]))
        c = dict(cs[i]); c['name'] = f'sample_{k}'; c['cluster_size'] = len(inds)
        c['cluster_incomplete'] = len(incomplete); c['selected_for_routing'] = k not in covered
        c['reference'] = min(completed, key=lambda r: np.linalg.norm((np.array(r['state']) - x[i]) / SCALES))
        selected.append(c)
        print(c['name'], 'new' if c['selected_for_routing'] else 'covered', len(inds), c['id'], np.round(x[i], 3))
    out = ROOT / 'runs/fullmap-starts'; out.mkdir(exist_ok=True)
    json.dump(dict(eligible=len(cs), scales=SCALES.tolist(), existing_cluster_ids=sorted(covered),
                   note='Conditional snapshots from local contiguous gliding poses; no startup optimization.',
                   entries=selected), open(out / 'selected.json', 'w'))


if __name__ == '__main__':
    main()
