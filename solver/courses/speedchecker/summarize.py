"""Compare verified optimization artifacts with recorded completion times."""
import csv
import json
import re
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
DIR=Path(__file__).resolve().parent

def main():
    recorded=json.loads((DIR/'runs/completed.json').read_text())
    results=[json.loads(p.read_text()) for p in sorted((DIR/'runs/optimize').glob('[0-9][0-9][0-9].json'))]
    by_id={r['index']:r for r in results}
    baseline={int(m[1]):int(m[2]) for line in (DIR/'runs/flights.log').read_text().splitlines()
              if (m:=re.match(r'(\d+)_.*timed (\d+)',line))}
    rows=[]
    for r in recorded:
        o=by_id.get(r['index'])
        rows.append(dict(index=r['index'],player=r['player'],recorded_seconds=r['time'],baseline_ticks=baseline[r['index']],baseline_seconds=baseline[r['index']]*.05,optimized_seconds=o['seconds'] if o else '',saved_seconds=round((baseline[r['index']]-o['ticks'])*.05,3) if o else '',variant=o['variant'] if o else 'pending',trajectory=o['trajectory'] if o else ''))
    with (DIR/'runs/optimized.tsv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]),delimiter='\t');writer.writeheader();writer.writerows(rows)
    if not results:return
    old=np.array([baseline[r['index']]*5 for r in results])/100;new=np.array([r['ticks']*5 for r in results])/100
    fig,ax=plt.subplots(1,2,figsize=(12,4.5),layout='constrained',facecolor='#fafaf8')
    bins=np.arange(640,911,10)/100
    assert np.histogram(old,bins)[0].sum()==len(results)
    assert np.histogram(new,bins)[0].sum()==len(results)
    ax[0].hist(old,bins=bins,color='#b3b8c4',alpha=.6,label='Recorded (modeled ticks)')
    ax[0].hist(new,bins=bins,histtype='step',lw=2.2,color='#0089b5',label='Optimized / verified')
    ax[0].set(xlabel='Completion time (seconds)',ylabel='Runs',title=f'{len(results)} of 81 runs processed');ax[0].legend(frameon=False)
    colors={'lqmbda':'#ed4771','sonicpineapple':'#00a6cf','deftenvy':'#d59e00'}
    ax[1].plot([6,9],[6,9],color='#aaa',lw=1,ls='--')
    for who,color in colors.items():
        part=[r for r in results if r['player']==who]
        ax[1].scatter([baseline[r['index']]*.05 for r in part],[r['seconds'] for r in part],s=28,color=color,label=who,alpha=.8)
    ax[1].set(xlabel='Recorded flight (modeled seconds)',ylabel='Optimized time (seconds)',title='Below the line is faster');ax[1].legend(frameon=False)
    for a in ax:a.grid(axis='y',alpha=.15);a.spines[['top','right']].set_visible(False)
    best=min(results,key=lambda r:(r['ticks'],r['secant_seconds']))
    fig.suptitle("Speedchecker • recorded versus optimized flights",fontsize=15,fontweight='bold')
    fig.supxlabel('Recorded takeoff states • final redeploy delay searched • start prefix not yet a reset-to-finish TAS',fontsize=9,color='#555')
    fig.savefig(DIR/'runs/plots/optimized_times.png',dpi=180)
    fig.savefig(DIR/'runs/plots/optimized_times.svg')
    summary=dict(processed=len(results),total=81,best=best,median_seconds=float(np.median(new)),median_saved_seconds=float(np.median(old-new)),improved=sum(r['ticks']<baseline[r['index']] for r in results),unchanged=sum(r['ticks']==baseline[r['index']] for r in results),results=results)
    (DIR/'runs/optimization_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({k:v for k,v in summary.items() if k!='results'},indent=2))
if __name__=='__main__':main()
