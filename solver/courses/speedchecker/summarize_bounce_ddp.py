#!/usr/bin/env python3
"""Independently replay and audit course-local bounce DDP outputs."""
import argparse
import concurrent.futures
import datetime
import importlib.util
import json
import math
from pathlib import Path
import statistics
import subprocess

DIR = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('suffix_audit', DIR / 'summarize_suffix.py')
base = importlib.util.module_from_spec(spec)
spec.loader.exec_module(base)
OUT = DIR / 'runs/bounce_ddp'


def load(path):
    return json.loads(path.read_text())


def audit(index):
    meta = load(OUT / f'{index:03}.json')
    initial, arrivals, rows = base.trajectory(OUT / f'{index:03}.traj.jsonl')
    original, original_arrivals, source = base.trajectory(DIR / f'runs/suffix_regularized/{index:03}.traj.jsonl')
    clean = meta['clean_boundary']
    assert initial == original and arrivals == original_arrivals and rows[:clean] == source[:clean], (index, 'frozen setup changed')
    assert not any(a['tick'] > clean for a in arrivals), (index, 'event in suffix')
    before = initial if clean == 0 else rows[clean-1]['state']
    for row in rows[clean:]:
        assert row['state']['fall_flying'], (index, 'lost glide', row['t'])
        assert ('J' in row['input']['keys']) == before['on_ground'], (index, 'jump policy', row['t'])
        before = row['state']
    raw = subprocess.run([str(base.ETAS), 'verify', str(OUT / f'{index:03}.traj.jsonl'), '--course', str(DIR / 'course.json'), '--json'], capture_output=True, text=True)
    report = json.loads(raw.stdout)
    assert not raw.returncode and not report['failures'], (index, report['failures'])
    finish = report['finish']['tick']
    assert not any(k['damage'] > 0 and clean < k['tick'] < finish for k in report['contacts']), (index, 'suffix damage')
    for bounce in report['bounces']:
        if clean <= bounce['landing'] < finish:
            assert bounce['jump'] == bounce['landing']+1, (index, 'late jump')
            assert all(bounce['landing']+d in bounce['rescuable'] for d in (3, 4)), (index, 'reaction not reproducible')
    (OUT / f'{index:03}.verify.json').write_text(json.dumps(report, indent=2)+'\n')
    timed, reset = base.replay_after_reset(OUT / f'{index:03}.traj.jsonl', index, 'optimized')
    oldtimed, oldreset = base.replay_after_reset(DIR / f'runs/suffix_regularized/{index:03}.traj.jsonl', index, 'baseline')
    assert reset == oldreset
    for part, replay, data in [('before', oldtimed, source), ('after', timed, rows)]:
        measured = meta[part]
        ticks = replay['finish']['tick']-replay['timer']['tick']
        secant = replay['finish']['secant']-replay['timer']['secant']
        assert ticks == measured['ticks'] and abs(secant-measured['secant_ticks']) < 1e-6, (index, part, 'wrong clock')
        assert replay['finish']['tick']+reset == measured['finish'], (index, part, 'wrong finish')
        p = [r['input']['pitch'] for r in data[clean:measured['finish']]]
        curvature = sum((c-2*b+a)**2/4 for a,b,c in zip(p,p[1:],p[2:]))
        assert math.isclose(curvature, measured['pitch_curvature'], rel_tol=1e-10, abs_tol=1e-8), (index, part, 'wrong curvature')
        assert abs(secant+meta['pitch_penalty_mu']*curvature-measured['objective']) < 1e-6, (index, part, 'wrong objective')
    assert meta['after']['objective'] <= meta['before']['objective']+1e-8, (index, 'objective regression')
    for p in meta['passes']:
        assert p['after']['objective'] <= p['before']['objective']+1e-8, (index, 'pass regression')
    oldreport = load(DIR / f'runs/suffix_regularized/{index:03}.verify.json')
    oldlandings = [b['landing'] for b in oldreport['bounces'] if clean <= b['landing'] < meta['before']['finish']]
    newlandings = [b['landing'] for b in report['bounces'] if clean <= b['landing'] < finish]
    oldtimer = meta['before']['timer']
    start_changed = any(a['input'] != b['input'] for a,b in zip(source[clean:oldtimer], rows[clean:oldtimer]))
    return {**meta, 'audit_passed': True, 'clock_reset_tick': reset,
            'suffix_bounces': len(newlandings), 'before_landings': oldlandings,
            'after_landings': newlandings, 'landing_schedule_changed': oldlandings != newlandings,
            'pre_timer_inputs_changed': start_changed}


def main():
    global OUT
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('indices', nargs='*', type=int)
    parser.add_argument('--output', type=Path, default=OUT)
    args = parser.parse_args()
    OUT = args.output.resolve()
    base.OUT = OUT
    ids = args.indices or [i for i in range(1, 82) if i not in (68,71,78)]
    with concurrent.futures.ThreadPoolExecutor(4) as pool:
        results = list(pool.map(audit, ids))
    before = [r['before']['ticks']*.05 for r in results]
    after = [r['after']['ticks']*.05 for r in results]
    summary = dict(generated_at=datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
        runs=len(results), all_audits_passed=True,
        objective='fractional_timed_ticks_plus_pitch_curvature',
        best_before_seconds=min(before), best_after_seconds=min(after),
        median_before_seconds=statistics.median(before), median_after_seconds=statistics.median(after),
        fractional_faster=sum(r['after']['secant_ticks'] < r['before']['secant_ticks'] for r in results),
        objective_improved=sum(r['after']['objective'] < r['before']['objective'] for r in results),
        timed_ticks_faster=sum(a < b for a,b in zip(after,before)),
        timed_ticks_equal=sum(a == b for a,b in zip(after,before)),
        timed_ticks_slower=sum(a > b for a,b in zip(after,before)),
        suffix_bounces=sum(r['suffix_bounces'] for r in results),
        landing_schedules_changed=sum(r['landing_schedule_changed'] for r in results),
        pre_timer_inputs_changed=sum(r['pre_timer_inputs_changed'] for r in results), results=results)
    path = OUT / 'summary.json'
    path.write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({k:v for k,v in summary.items() if k != 'results'},indent=2))


if __name__ == '__main__':
    main()
