#!/usr/bin/env python3
"""Independently audit pitch-only regularization against the time-only collection."""
import concurrent.futures
import csv
import datetime
import importlib.util
import json
import math
from pathlib import Path
import statistics
import subprocess

DIR = Path(__file__).resolve().parent
RUNS = DIR / 'runs'
OUT = RUNS / 'suffix_regularized'
spec = importlib.util.spec_from_file_location('suffix_audit', DIR / 'summarize_suffix.py')
base = importlib.util.module_from_spec(spec)
spec.loader.exec_module(base)
base.OUT = OUT


def load(path):
    return json.loads(path.read_text())


def stats(rows, clean, finish):
    p = [r['input']['pitch'] for r in rows[clean:finish]]
    d = [b-a for a,b in zip(p,p[1:])]
    d2 = [b-a for a,b in zip(d,d[1:])]
    return {'curvature': sum(x*x/4 for x in d2),
            'rms': math.sqrt(sum(x*x for x in d2)/max(1,len(d2))),
            'reversals': sum(a*b<0 and abs(a)>2 and abs(b)>2 for a,b in zip(d,d[1:]))}


def audit(i):
    meta = load(OUT / f'{i:03}.json')
    oldmeta = load(RUNS / f'suffix_optimize/{i:03}.json')
    initial, arrivals, rows = base.trajectory(OUT / f'{i:03}.traj.jsonl')
    previous, old_arrivals, oldrows = base.trajectory(RUNS / f'suffix_optimize/{i:03}.traj.jsonl')
    clean = oldmeta['clean_boundary']
    assert meta['clean_boundary'] == clean, (i,'clean boundary changed')
    assert (initial,arrivals,rows[:clean]) == (previous,old_arrivals,oldrows[:clean]), (i,'frozen setup changed')
    assert meta['pitch_penalty_shape'] == 'l2:2' and meta['pitch_penalty_mu'] == .0001, (i,'unexpected penalty')
    p = initial if clean==0 else rows[clean-1]['state']
    for row in rows[clean:]:
        assert row['state']['fall_flying'], (i,'lost glide',row['t'])
        assert ('J' in row['input']['keys']) == p['on_ground'], (i,'imperfect bounce policy',row['t'])
        p = row['state']
    raw = subprocess.run([str(base.ETAS),'verify',str(OUT/f'{i:03}.traj.jsonl'),'--course',str(DIR/'course.json'),'--json'],capture_output=True,text=True)
    report=json.loads(raw.stdout)
    assert not raw.returncode and not report['failures'], (i,report['failures'])
    assert not any(k['damage']>0 and clean<k['tick']<report['finish']['tick'] for k in report['contacts']), (i,'damaging suffix contact')
    for b in report['bounces']:
        if clean<=b['landing']<report['finish']['tick']:
            assert b['jump']==b['landing']+1 and all(b['landing']+d in b['rescuable'] for d in (3,4)),(i,'unrescuable bounce',b)
    (OUT/f'{i:03}.verify.json').write_text(json.dumps(report,indent=2)+'\n')
    timed,reset=base.replay_after_reset(OUT/f'{i:03}.traj.jsonl',i,'optimized')
    oldtimed,_=base.replay_after_reset(RUNS/f'suffix_optimize/{i:03}.traj.jsonl',i,'baseline')
    ticks=timed['finish']['tick']-timed['timer']['tick']
    oldticks=oldtimed['finish']['tick']-oldtimed['timer']['tick']
    assert ticks==meta['after']['ticks'] and oldticks==meta['before']['ticks'],(i,'wrong clock')
    old=stats(oldrows,clean,oldmeta['after']['finish'])
    new=stats(rows,clean,meta['after']['finish'])
    for part,s in [('before',old),('after',new)]:
        assert math.isclose(meta[part]['pitch_curvature'],s['curvature'],rel_tol=1e-10,abs_tol=1e-8),(i,'wrong pitch price')
        assert math.isclose(meta[part]['pitch_d2_rms'],s['rms'],rel_tol=1e-10,abs_tol=1e-8),(i,'wrong pitch RMS')
        assert meta[part]['pitch_reversals']==s['reversals'],(i,'wrong reversals')
    objective=lambda score:score['ticks']+meta['pitch_penalty_mu']*score['pitch_curvature']
    assert objective(meta['after'])<=objective(meta['before'])+1e-8,(i,'regularized regression')
    assert meta['stages'][-1]['freeze']==clean,(i,'incomplete continuation')
    assert all(a['freeze']>b['freeze'] for a,b in zip(meta['stages'],meta['stages'][1:])),(i,'prefix did not shrink')
    assert all(objective(s['after'])<=objective(s['before'])+1e-8 for s in meta['stages']),(i,'stage regressed')
    return {**meta,'measured_before':old,'measured_after':new,'baseline_ticks':oldticks,'optimized_ticks':ticks,
            'suffix_bounces':sum(clean<=b['landing']<report['finish']['tick'] for b in report['bounces']),
            'clock_reset_tick':reset,'audit_passed':True}


def main():
    ids=[r['index'] for r in load(RUNS/'suffix_optimization_summary.json')['results']]
    missing=[i for i in ids if not (OUT/f'{i:03}.json').exists()]
    if missing: raise SystemExit(f'Missing {len(missing)} searches: {missing}')
    with concurrent.futures.ThreadPoolExecutor(4) as pool:results=list(pool.map(audit,ids))
    before=[r['baseline_ticks']*.05 for r in results]
    after=[r['optimized_ticks']*.05 for r in results]
    oldcost=sum(r['measured_before']['curvature'] for r in results)
    newcost=sum(r['measured_after']['curvature'] for r in results)
    summary={'generated_at':datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
        'runs':78,'all_finish':True,'all_prefixes_unchanged':True,'all_suffix_bounces_perfect_at_delays':[3,4],
        'yaw_penalty':0,'pitch_penalty_mu':.0001,'pitch_penalty_shape':'l2:2',
        'best_before_seconds':min(before),'best_after_seconds':min(after),
        'median_before_seconds':statistics.median(before),'median_after_seconds':statistics.median(after),
        'faster':sum(a<b for a,b in zip(after,before)),
        'same_ticks':sum(a==b for a,b in zip(after,before)),
        'slower':sum(a>b for a,b in zip(after,before)),
        'pitch_curvature_before':oldcost,'pitch_curvature_after':newcost,
        'pitch_curvature_reduction_percent':100*(1-newcost/oldcost),
        'median_pitch_d2_rms_before':statistics.median(r['measured_before']['rms'] for r in results),
        'median_pitch_d2_rms_after':statistics.median(r['measured_after']['rms'] for r in results),
        'pitch_reversals_before':sum(r['measured_before']['reversals'] for r in results),
        'pitch_reversals_after':sum(r['measured_after']['reversals'] for r in results),
        'suffix_bounces':sum(r['suffix_bounces'] for r in results),'results':results}
    (RUNS/'suffix_regularization_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    with (RUNS/'suffix_regularized.tsv').open('w') as f:
        writer=csv.writer(f,delimiter='\t');writer.writerow(['index','before_seconds','after_seconds','before_pitch_rms','after_pitch_rms','before_pitch_reversals','after_pitch_reversals'])
        for r in results:writer.writerow([r['index'],r['baseline_ticks']*.05,r['optimized_ticks']*.05,r['measured_before']['rms'],r['measured_after']['rms'],r['measured_before']['reversals'],r['measured_after']['reversals']])
    print(json.dumps({k:v for k,v in summary.items() if k!='results'},indent=2))


if __name__=='__main__':main()
