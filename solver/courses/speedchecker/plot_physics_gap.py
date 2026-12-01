#!/usr/bin/env python3
"""Plot the fixed-horizon position-error distributions from physics_gap."""
import json
import math
from pathlib import Path

DIR = Path(__file__).resolve().parent / 'runs'
data = json.loads((DIR / 'physics_gap.json').read_text())
experiments = [e for e in data['experiments'] if e['jump_policy'] == 'actual_landings' and e['model'] != 'faithful']
parts = ['''<!doctype html><html><head><meta charset="utf-8"><style>
body{margin:0;font-family:var(--font-sans);color:var(--foreground)}
svg{width:100%;height:270px;display:block}text{fill:var(--muted-foreground);font-size:12px}
.legend{display:flex;gap:20px;flex-wrap:wrap;font-size:13px;margin:8px 0}.key{display:inline-block;width:20px;height:3px;vertical-align:middle;margin-right:5px}
p{font-size:12px;color:var(--muted-foreground)}
</style></head><body><div class="legend"><span><i class="key" style="background:var(--chart-1)"></i>Smooth vanilla</span><span><i class="key" style="background:var(--chart-2)"></i>Lift exponent 0.99</span></div>''']
for final in (False, True):
    parts.append(f'<div>{"At saved finish tick · 78 runs" if final else "All suffix ticks pooled · 15,161 samples"}</div>')
    parts.append('<svg viewBox="0 0 700 270" role="img" aria-label="Cumulative distribution of Euclidean position error in blocks">')
    def x(v): return 60 + (math.log10(max(.0001, v))+4)/math.log10(200/.0001)*610
    for tick,label in [(0.0001,'0.0001'),(.001,'0.001'),(.01,'0.01'),(.1,'0.1'),(1,'1'),(10,'10'),(100,'100')]:
        px=x(tick);parts.append(f'<path d="M{px},15V220" stroke="var(--border)"/><text x="{px}" y="240" text-anchor="middle">{label}</text>')
    for q in (0,25,50,75,100):
        py=220-q*2;parts.append(f'<path d="M60,{py}H670" stroke="var(--border)"/><text x="50" y="{py+4}" text-anchor="end">{q}%</text>')
    for j,e in enumerate(experiments):
        vals=sorted([r['final_error'] for r in e['runs']] if final else [v for r in e['runs'] for v in r['position_errors']])
        points=[]
        for q in range(201):
            idx=round(q/200*(len(vals)-1));points.append(f'{x(vals[idx]):.2f},{220-q:.2f}')
        parts.append(f'<polyline points="{" ".join(points)}" fill="none" stroke="var(--chart-{j+1})" stroke-width="2"/>')
    parts.append('<text x="365" y="263" text-anchor="middle">Position error (blocks, logarithmic axis)</text></svg>')
parts.append('<p>Same saved yaw/pitch, jump on actual grounded ticks, faithful collisions and jump mechanics. Final means each recording’s saved finish tick, whether the altered path finishes or misses gates. Faithful control: zero error throughout.</p></body></html>')
(DIR/'physics-gap.html').write_text(''.join(parts))
print(DIR/'physics-gap.html')
