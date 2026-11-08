#!/usr/bin/env python3
"""Package routes full-cuts as a compact interactive cut-by-cut pool viewer."""
import base64
import gzip
import json
from pathlib import Path
from PIL import Image

root = Path(__file__).resolve().parent
dir = root / 'runs/cut-pool'
data = json.loads((dir / 'data.json').read_text())
geometry = data.pop('geometry')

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

for cut in geometry:
    for mode, panel in enumerate(cut):
        for track in panel['tracks']:
            track['line'] = [[round(2*x), round(2*y)] for x,y in simplify(track['line'])] if mode == 0 else []
            points = track['line']
            track['line'] = points[:1] + [[b[0]-a[0], b[1]-a[1]] for a,b in zip(points,points[1:])]
            if track['crossing'] is not None:
                track['crossing'] = [round(2*x) for x in track['crossing']]
        panel['outline'] = [[[round(2*x), round(2*y)] for x,y in line] for line in panel['outline']]
for route in data['routes']:
    route.pop('entry', None)
    route.pop('name', None)
for cut in data['cuts']:
    for panel in cut['panels']:
        original = Path(panel['image'])
        small = original.with_suffix('.jpg')
        Image.open(original).convert('RGB').save(small, quality=88, optimize=True)
        panel['image'] = str(small)
data['deltas'] = True
data['packed'] = base64.b64encode(gzip.compress(json.dumps(geometry, separators=(',', ':')).encode())).decode()
html = (root / 'src/bin/routes/cutview.html').read_text().replace('__DATA__', json.dumps(data, separators=(',', ':')))
(dir / 'explorer.html').write_text(html)
print(dir / 'explorer.html', len(html), 'bytes')
