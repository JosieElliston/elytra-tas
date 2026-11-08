#!/usr/bin/env python3
"""Pack the forward-population world renders and projected geometry for T3."""
import base64
import gzip
import json
import sys
from pathlib import Path
from PIL import Image

def simplify(points, eps=0.65):
    if len(points) < 3:
        return points
    a, b = points[0], points[-1]
    dx, dy = b[0]-a[0], b[1]-a[1]
    den = dx*dx+dy*dy
    def distance(p):
        t = max(0, min(1, ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/den)) if den else 0
        return ((p[0]-a[0]-t*dx)**2+(p[1]-a[1]-t*dy)**2)**0.5
    i = max(range(1, len(points)-1), key=lambda i: distance(points[i]))
    if distance(points[i]) <= eps:
        return [a,b]
    return simplify(points[:i+1],eps)[:-1]+simplify(points[i:],eps)


ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'runs' / (sys.argv[1] if len(sys.argv) > 1 else 'population')
data = json.loads((OUT / 'viewer-data.json').read_text())
if (OUT / 'summary.json').exists():
    data['summary'] = json.loads((OUT / 'summary.json').read_text())
if (OUT / 'best-result.json').exists():
    data['best'] = json.loads((OUT / 'best-result.json').read_text())
else:
    data['best'] = None
# A display-only comparison against the preceding searches. Route generation
# does not read these experiments.
nodes = json.loads((OUT / 'nodes.json').read_text())
data['method'] = json.loads((OUT / 'method.json').read_text()) if (OUT / 'method.json').exists() else {'method': 'coverage'}
dense = data['method']['method'] == 'value-density'
data['previous_best'] = json.loads((ROOT / 'runs/population/best-result.json').read_text()) if dense else None
data['previous_summary'] = json.loads((ROOT / 'runs/population/summary.json').read_text()) if dense else []
for entry in data['stages']:
    entry['report']['entrance_roots'] = [nodes[i]['root'] for i in entry['report']['entrances']]

data['comparison'] = []
for index in (10, 12):
    if index >= len(data['stages']):
        continue
    report = data['stages'][index]['report']
    current = [nodes[i]['plan']['x'][-1] for i in report['retained']]
    previous = []
    for experiment in ('fullmap-wide', 'fullmap-entry', 'fullmap-sample_1', 'fullmap-sample_2'):
        directory = ROOT / 'runs' / experiment
        if not (directory / 'construction.json').exists():
            continue
        stage = json.loads((directory / 'construction.json').read_text())[index]
        for row in stage['paths']:
            if not row['anchor']:
                previous.append(json.loads((directory / (row['name'] + '.plan.json')).read_text())['x'][-1])
    if dense:
        old_nodes = json.loads((ROOT / 'runs/population/nodes.json').read_text())
        old_report = json.loads((ROOT / 'runs/population/construction.json').read_text())[index]
        previous = [old_nodes[i]['plan']['x'][-1] for i in old_report['retained']]
    cells = lambda points: len({(int(p[1] // 2), int(p[2] // 2)) for p in points})
    if previous:
        data['comparison'].append({'at': report['to'], 'old': cells(previous), 'new': cells(current), 'old_n': len(previous), 'new_n': len(current)})
geometry = []
for stage in data['stages']:
    views = []
    for mode, view in enumerate(stage['views']):
        if mode:
            view['paths'] = []
        else:
            for path in view['paths']:
                path['points'] = simplify(path['points'], 1.3)
        path = Path(view['image'])
        jpg = path.with_suffix('.jpg')
        Image.open(path).convert('RGB').save(jpg, quality=87)
        view['image'] = str(jpg)
        views.append({'cloud': view.pop('cloud'), 'paths': view.pop('paths')})
    geometry.append(views)
data['geometry'] = base64.b64encode(gzip.compress(json.dumps(geometry, separators=(',', ':')).encode())).decode()
template = (ROOT / 'src/bin/routes/population.html').read_text()
html = template.replace('__DATA__', json.dumps(data, separators=(',', ':')))
(OUT / 'explorer.html').write_text(html)
print(f'{OUT / "explorer.html"}: {len(html):,} characters')
