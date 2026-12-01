#!/usr/bin/env python3
"""Build the interactive Canyon exit-state/value plot from current saved results.

Run start_value_scene first, then this script from any directory.
"""
import collections
import gzip
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
RUNS = ROOT / 'runs'
OUT = RUNS / 'start-values/visualization'


def boundary(state, bounds):
    end = state[:3]
    point = [end[j] - state[j + 3] for j in range(3)]
    order = [1] + ([2, 0] if abs(state[3]) < abs(state[5]) else [0, 2])
    for axis in order:
        before = point.copy()
        point[axis] = end[axis]
        face = None
        if point[axis] < bounds['min'][axis]:
            face = ['back', 'bottom', 'side -z'][axis]
            at = bounds['min'][axis]
        elif point[axis] > bounds['max'][axis]:
            face = ['front', 'top', 'side +z'][axis]
            at = bounds['max'][axis]
        if face:
            before[axis] = at
            return before, face
    return end, 'unknown'


def path_info(poses, ground, cut):
    last = next((j for j in range(cut - 1, -1, -1) if ground[j]), None)
    if last is None:
        return dict(path=[], hop=None, air_ticks=None, launch_y=None)
    a, b = poses[last], poses[cut]
    return dict(path=poses[last:cut + 1], hop=((b[0] - a[0]) ** 2 + (b[2] - a[2]) ** 2) ** .5,
                air_ticks=cut-last, launch_y=a[1])


def trajectory_info(path, tick=None):
    rows = [json.loads(line) for line in path.open()]
    states = [rows[1]['initial']] + [r['state'] for r in rows[3:]]
    cut = len(states)-1 if tick is None else tick
    return path_info([s['position'] for s in states], [s['on_ground'] for s in states], cut)


def main():
    bounds = json.loads((ROOT/'course.json').read_text())['regions']['start_area']['working']
    originals = {r['id']: r for kind in ['completed', 'incomplete']
                 for line in gzip.open(RUNS/f'partition/{kind}.jsonl.gz', 'rt') if (r := json.loads(line))}
    points = []
    for sample in json.loads((RUNS/'start-values/observed.json').read_text()):
        rec = originals[sample['id']]
        anchor, face = boundary(sample['state'], bounds)
        points.append(dict(id=sample['id'], state=sample['state'], anchor=anchor, face=face,
                           kind=sample['kind'], provenance='Observed', ticks=None, trials=0,
                           **path_info(rec['xyz'], rec['ground'], sample['cut_index'])))

    def matching(state):
        # This is only round-off matching, never neighborhood interpolation.
        return next((p for p in points if max(abs(p['state'][j]-state[j]) for j in range(3)) < 2e-6
                     and max(abs(p['state'][j]-state[j]) for j in range(3, 6)) < 5e-7), None)

    for sample in json.loads((RUNS/'start-values/samples.json').read_text()):
        if sample.get('provenance') != 'contact_relative_rotation_repair':
            continue
        p = matching(sample['state'])
        if p is None:
            anchor, face = boundary(sample['state'], bounds)
            p = dict(id=sample['id'], state=sample['state'], anchor=anchor, face=face,
                     kind='augmented', provenance='Rotation repair', ticks=None, trials=0,
                     **trajectory_info(Path(sample['trajectory'])))
            points.append(p)
        p.setdefault('aliases', []).append(sample['id'])
        p['delays'] = sample['delays']

    audit = json.loads((RUNS/'start-values/audit.json').read_text())
    for row in audit['rows']:
        if row.get('best_timed_ticks') is None:
            continue
        p = next((p for p in points if row['id'] == p['id'] or row['id'] in p.get('aliases', [])), None)
        if p is None:
            raise ValueError(f"valued sample missing: {row['id']}")
        value = row['best_timed_ticks']
        p['ticks'] = value if p['ticks'] is None else min(p['ticks'], value)
        p['trials'] += row['verified_trials']

    bank = json.loads((RUNS/'fullmap-bank.json').read_text())
    for row in bank['flights']:
        if not row.get('verified'):
            continue
        state = row['entry']['state']
        p = matching(state)
        if p is None:
            anchor, face = boundary(state, bounds)
            p = dict(id=row['entry']['cohort'], state=state, anchor=anchor, face=face,
                     kind='bank', provenance='Verified route bank', ticks=None, trials=0,
                     **trajectory_info(RUNS/row['trajectory'], row['entry']['start_tick']))
            points.append(p)
        p['ticks'] = row['timed_ticks'] if p['ticks'] is None else min(p['ticks'], row['timed_ticks'])
        p['trials'] += 1

    for i, p in enumerate(points):
        p['index'] = i
        p['speed'] = sum(v*v for v in p['state'][3:])**.5
        for key in ['state', 'anchor']:
            p[key] = [round(v, 7) for v in p[key]]
        p['path'] = [[round(v, 5) for v in xyz] for xyz in p['path']]
        if p['hop'] is not None:
            p['hop'] = round(p['hop'], 4)
    data = dict(points=points, bounds=bounds,
                boxes=json.loads((OUT/'room.json').read_text()),
                observed_faces=dict(collections.Counter(p['face'] for p in points if p['provenance']=='Observed')),
                valued=sum(p['ticks'] is not None for p in points),
                note='Best verified optimized times. Unknown values are gray. Axis-ordered boundary points; values belong to the associated tick-end states.')
    (OUT/'exit-values-data.json').write_text(json.dumps(data, separators=(',', ':'))+'\n')
    template = (ROOT/'start-values.html').read_text()
    fragment = template.replace('__START_VALUES_DATA__', json.dumps(data, separators=(',', ':')))
    (OUT/'exit-values-fragment.html').write_text(fragment)
    html = '<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"></head><body>'+fragment+'</body></html>'
    (OUT/'exit-values.html').write_text(html)
    print(json.dumps(dict(states=len(points), valued=data['valued'], observed_faces=data['observed_faces'], html_bytes=len(html))))


if __name__ == '__main__':
    main()
