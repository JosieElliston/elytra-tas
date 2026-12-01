#!/usr/bin/env python3
"""Combine view-crate DDP projections with linked per-run time improvements."""
import base64
import gzip
import json
from pathlib import Path

DIR = Path(__file__).resolve().parent
OUT = DIR / 'runs/bounce_ddp_views'
data = json.loads((OUT / 'projection.json').read_text())
summary = json.loads((DIR / 'runs/bounce_ddp/summary.json').read_text())
assert len(summary['results']) == 78
assert {r['index'] for r in summary['results']} == {r['index'] for r in data['panels'][0]['paths']}
# The presentation needs timing fields, not optimizer logs and verification metadata.
summary = {'results': [{k: r[k] for k in ('index', 'before', 'after')} for r in summary['results']]}
images = {p['name']: str(OUT / (p['name'] + '_background.png')) for p in data['panels']}
html = (DIR / 'templates/bounce-view.html').read_text()
packed = base64.b64encode(gzip.compress(json.dumps(dict(data=data, summary=summary, images=images), separators=(',', ':')).encode())).decode()
html = html.replace('REPLACE_PACKED', packed)
for panel in data['panels']:
    name = panel['name']
    image = f'<img src="{images[name]}" width="{panel["width"]}" height="{panel["height"]}" alt="{name.replace("_", " ")} course geometry">'
    html = html.replace(f'<div id="{name}" class="plot"></div>', f'<div id="{name}" class="plot">{image}</div>')
(OUT / 'gallery.html').write_text(html)
print(OUT / 'gallery.html')
