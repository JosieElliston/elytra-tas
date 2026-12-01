#!/usr/bin/env python3
"""Compare the original and pitch-regularized controls, with nose-up plotted up."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap, Normalize
from matplotlib.cm import ScalarMappable
import matplotlib.patheffects as pe

DIR=Path(__file__).resolve().parent
summary=json.loads((DIR/'runs/suffix_regularization_summary.json').read_text())
knots=[(6.45,'#1565c0'),(6.7,'#00a6a6'),(7.,'#53a548'),(7.5,'#e6a319'),(8.5,'#d74b42'),(12.,'#8c1c44')]
cmap=LinearSegmentedColormap.from_list('finish_time',[((s-6.45)/5.55,c)for s,c in knots],N=4096)
norm=Normalize(6.45,12.)
fig,axes=plt.subplots(2,1,figsize=(15,8.5),sharex=True,sharey=True)
fig.subplots_adjust(left=.065,right=.985,top=.89,bottom=.19,hspace=.23)
for ax,folder,field,title in [(axes[0],'suffix_optimize','baseline_ticks','Before · time-only objective'),(axes[1],'suffix_regularized','optimized_ticks','After · time + pitch curvature penalty')]:
 for meta in sorted(summary['results'],key=lambda r:r[field],reverse=True):
  i,clean=meta['index'],meta['clean_boundary']
  lines=[json.loads(l)for l in (DIR/f'runs/{folder}/{i:03}.traj.jsonl').read_text().splitlines()]
  rows=[r for r in lines if 't'in r];states=[lines[1]['initial']]+[r['state']for r in rows]
  finish=(meta['before']if field=='baseline_ticks'else meta['after'])['finish']
  x=[states[k]['position'][2]for k in range(clean,finish)]
  y=[rows[k]['input']['pitch']for k in range(clean,finish)]
  color=cmap(norm(meta[field]*.05))
  ax.plot(x,y,color=color,lw=.8,alpha=.23)
  if i==61:
   line,=ax.plot(x,y,color=color,lw=1.65,alpha=1,zorder=20,label=f'Run 061 · {meta[field]*.05:.2f}s')
   line.set_path_effects([pe.Stroke(linewidth=2.6,foreground='white',alpha=.85),pe.Normal()])
 ax.set_title(title,loc='left',fontsize=12)
 ax.set_ylabel('Pitch (degrees)')
 ax.set_xlim(-8,150);ax.set_ylim(92,-92)
 ax.set_yticks([-90,-60,-30,0,30,60,90]);ax.axhline(0,color='#777',lw=.6)
 ax.axvline(3,color='#777',lw=.7,ls=':');ax.grid(alpha=.15)
 ax.spines[['top','right']].set_visible(False);ax.legend(loc='lower right',fontsize=9)
axes[1].set_xlabel('Course position z (blocks)')
fig.suptitle('Pitch-only regularization · all 78 clean suffixes',x=.065,ha='left',fontsize=16)
fig.text(.065,.93,f"Best time {summary['best_before_seconds']:.2f}s → {summary['best_after_seconds']:.2f}s    |    Pitch curvature cost −{summary['pitch_curvature_reduction_percent']:.1f}%    |    Yaw unpenalized",fontsize=11,color='#555')
cax=fig.add_axes([.27,.085,.52,.017]);bar=fig.colorbar(ScalarMappable(norm=norm,cmap=cmap),cax=cax,orientation='horizontal');bar.set_ticks([6.45,6.7,7.,7.5,8.5,10.,12.]);bar.set_ticklabels(['6.45','6.70','7.00','7.50','8.50','10.00','12.00']);bar.ax.tick_params(labelsize=8);bar.set_label('Finish time (seconds)',fontsize=9)
fig.text(.065,.012,'Unsmoothed inputs at their tick-start positions. All 78 runs finish; frozen setup unchanged; every suffix bounce remains perfect.',fontsize=9,color='#555')
out=DIR/'runs/suffix_views';fig.savefig(out/'pitch_regularized_comparison.png',dpi=180);fig.savefig(out/'pitch_regularized_comparison.svg');print(out/'pitch_regularized_comparison.png')
