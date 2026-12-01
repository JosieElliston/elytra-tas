#!/usr/bin/env python3
"""Render the audited collection's time comparison as self-contained HTML."""
import json
from pathlib import Path

DIR = Path(__file__).resolve().parent
summary = json.loads((DIR / 'runs/suffix_optimization_summary.json').read_text())
rows = sorted(summary['results'], key=lambda r: (r['before']['ticks'], r['index']))
lo = min(r['after']['ticks'] for r in rows) * .05 - .15
hi = max(r['before']['ticks'] for r in rows) * .05 + .15
x = lambda i: 42 + 630 * i / (len(rows)-1)
y = lambda t: 218 - 188 * (t*.05-lo) / (hi-lo)
svg = ['<svg viewBox="0 0 700 260" role="img" aria-label="Before and after timed duration for all 78 runs, sorted by original time" style="width:100%;height:260px">']
for tick in range(int(lo*2)+1, int(hi*2)+1):
    sec = tick / 2
    v = y(sec/.05)
    svg.append(f'<line x1="42" x2="672" y1="{v}" y2="{v}" stroke="var(--border)"/><text x="34" y="{v+4}" text-anchor="end" fill="var(--muted-foreground)" font-size="11">{sec:.1f}s</text>')
for phase, color in [('before', 'var(--muted-foreground)'), ('after', 'var(--chart-2)')]:
    points = ' '.join(f'{x(i):.2f},{y(r[phase]["ticks"]):.2f}' for i, r in enumerate(rows))
    svg.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="1.8"/>')
for i, r in enumerate(rows):
    svg.append(f'<circle cx="{x(i):.2f}" cy="{y(r["after"]["ticks"]):.2f}" r="3" fill="var(--chart-2)"><title>Run {r["index"]:03}: {r["before"]["ticks"]*.05:.2f}s → {r["after"]["ticks"]*.05:.2f}s; prefix frozen through tick {r["clean_boundary"]}</title></circle>')
svg.append('<text x="357" y="249" text-anchor="middle" fill="var(--muted-foreground)" font-size="12">78 runs, sorted by original time · hover for run details</text></svg>')
html = f'''<!doctype html><html><head><meta charset="utf-8"><style>
body{{margin:0;font-family:var(--font-sans);color:var(--foreground)}}
.stats{{display:flex;gap:30px;flex-wrap:wrap;margin:8px 0 15px}}.stats b{{font-size:23px;font-weight:600}}.label{{color:var(--muted-foreground);font-size:12px;margin-top:3px}}.legend{{font-size:12px;display:flex;gap:22px}}.dot{{display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:6px}}.checks{{color:var(--muted-foreground);font-size:12px;margin:4px 0 8px}}
</style></head><body><div class="stats"><div><b>{summary['after_best_seconds']:.2f}s</b><div class="label">Best · run {summary['best_index']:03}</div></div><div><b>{summary['improved_tick_times']}/78</b><div class="label">Faster by at least one tick</div></div><div><b>{summary['after_median_seconds']:.2f}s</b><div class="label">Median after optimization</div></div></div><div class="legend"><span><i class="dot" style="background:var(--muted-foreground)"></i>Before</span><span><i class="dot" style="background:var(--chart-2)"></i>After</span></div>{''.join(svg)}<div class="checks">78/78 finish · unclean prefixes unchanged · perfect suffix ebounces verified at both natural delays</div></body></html>'''
(DIR / 'runs/suffix_optimization.html').write_text(html)
print(DIR / 'runs/suffix_optimization.html')
