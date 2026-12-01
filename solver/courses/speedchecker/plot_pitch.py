#!/usr/bin/env python3
"""Plot commanded pitch at each tick's starting course position, without smoothing."""
import csv
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.colors as colors
import matplotlib.patheffects as effects
from matplotlib.cm import ScalarMappable

DIR = Path(__file__).resolve().parent
OUT = DIR / 'runs/suffix_views'
summary = json.loads((DIR / 'runs/suffix_optimization_summary.json').read_text())
knots = [(6.45, '#1565c0'), (6.7, '#00a6a6'), (7.0, '#53a548'),
         (7.5, '#e6a319'), (8.5, '#d74b42'), (12.0, '#8c1c44')]
cmap = colors.LinearSegmentedColormap.from_list('finish_time',
    [((t-6.45)/(12-6.45), c) for t,c in knots], N=4096)
norm = colors.Normalize(6.45, 12.0)
fig, axes = plt.subplots(2, 1, figsize=(15, 8.8), gridspec_kw={'height_ratios': [1.3, 1]})
fig.subplots_adjust(left=.065, right=.985, top=.93, bottom=.17, hspace=.36)
all_rows = []
for run in sorted(summary['results'], key=lambda r:r['after']['ticks'], reverse=True):
    index, clean, finish = run['index'], run['clean_boundary'], run['after']['finish']
    lines = [json.loads(l) for l in (DIR / f'runs/suffix_optimize/{index:03}.traj.jsonl').read_text().splitlines()]
    rows = [r for r in lines if 't' in r]
    states = [lines[1]['initial']] + [r['state'] for r in rows]
    reset = max((a['tick'] for a in lines[2]['arrivals'] if a['event']['kind']=='teleport'), default=0)
    seconds = run['after']['ticks']*.05
    color = cmap(norm(seconds))
    for a,b,frozen in [(reset,clean,True),(clean,finish,False)]:
        z = [states[k]['position'][2] for k in range(a,b)]
        pitch = [rows[k]['input']['pitch'] for k in range(a,b)]
        for k, zz, pp in zip(range(a,b),z,pitch):
            all_rows.append((index,k+1,zz,pp,seconds,not frozen))
        for ax in axes:
            ax.plot(z,pitch,color=color,lw=.65 if frozen else .8,
                    alpha=.15 if frozen else .30,ls='--' if frozen else '-',rasterized=False)
    if index == summary['best_index']:
        for ax in axes:
            line, = ax.plot([states[k]['position'][2] for k in range(clean,finish)],
                           [rows[k]['input']['pitch'] for k in range(clean,finish)],
                           color=color,lw=1.6,zorder=20,label=f'Best: run {index:03} · {seconds:.2f}s')
            line.set_path_effects([effects.Stroke(linewidth=2.5,foreground='white',alpha=.8),effects.Normal()])
for ax,limits,title in zip(axes,[(-8,150),(-8,16)],['Whole course','Start close-up']):
    ax.set_xlim(*limits)
    ax.set_ylim(-92,92)
    ax.set_yticks([-90,-60,-30,0,30,60,90])
    ax.axhline(0,color='#444444',lw=.6,alpha=.4)
    ax.axvline(3,color='#5a6573',lw=.8,ls=':',alpha=.8)
    ax.set_xlabel('Course position z (blocks)')
    ax.set_ylabel('Pitch (degrees)')
    ax.set_title(title,loc='left',fontsize=12,pad=9)
    ax.grid(alpha=.15)
    ax.spines[['top','right']].set_visible(False)
axes[0].legend(loc='upper right',framealpha=.95,fontsize=9)
axes[0].annotate('Start area forward face',xy=(3,90),xytext=(10,100),fontsize=8,
                color='#5a6573',annotation_clip=False)
fig.suptitle('Pitch vs. course position · all 78 optimized runs',fontsize=16,x=.065,ha='left')
cax = fig.add_axes([.27,.075,.52,.018])
bar = fig.colorbar(ScalarMappable(norm=norm,cmap=cmap),cax=cax,orientation='horizontal')
bar.set_ticks([6.45,6.7,7.0,7.5,8.5,10,12])
bar.set_ticklabels(['6.45','6.70','7.00','7.50','8.50','10.00','12.00'])
bar.set_label('Finish time (seconds) · blue = faster',fontsize=9)
bar.ax.tick_params(labelsize=8)
fig.text(.065,.015,'Positive pitch = looking down; negative = looking up. Solid: clean suffix. Faint dashed: frozen setup. No smoothing; each input is placed at its tick-start z.',fontsize=9,color='#555555')
fig.savefig(OUT/'pitch_vs_distance.png',dpi=180)
fig.savefig(OUT/'pitch_vs_distance.svg')
with (OUT/'pitch_vs_distance.csv').open('w') as f:
    writer=csv.writer(f);writer.writerow(['index','tick','z_blocks','pitch_degrees','finish_seconds','clean_suffix']);writer.writerows(all_rows)
print(f'Saved {len(all_rows)} pitch samples from 78 runs to {OUT}')
