#!/usr/bin/env python3
"""Independently replay and audit the backward-continuation collection."""
import concurrent.futures
import datetime
import json
from pathlib import Path
import statistics
import subprocess

ROOT = Path(__file__).resolve().parents[3]
DIR = Path(__file__).resolve().parent
RUNS = DIR / 'runs'
OUT = RUNS / 'suffix_optimize'
ETAS = ROOT / 'solver/target/release/etas'


def load(path):
    return json.loads(path.read_text())


def trajectory(path):
    lines = [json.loads(line) for line in path.read_text().splitlines()]
    return lines[1]['initial'], lines[2]['arrivals'], [r for r in lines if 't' in r]


def replay_after_reset(path, index, kind):
    lines = [json.loads(line) for line in path.read_text().splitlines()]
    rows = [r for r in lines if 't' in r]
    reset = max((a['tick'] for a in lines[2]['arrivals']
                 if a['event']['kind'] == 'teleport'), default=0)
    if reset:
        header = {**lines[0], 'objective': 'audit_clock_after_checkpoint_reset'}
        cropped = [header, {'initial': rows[reset-1]['state']},
                   {'arrivals': [{**a, 'tick': a['tick']-reset}
                                 for a in lines[2]['arrivals'] if a['tick'] > reset]}]
        cropped += [{**r, 't': r['t']-reset} for r in rows[reset:]]
        directory = OUT / 'audit'
        directory.mkdir(exist_ok=True)
        path = directory / f'{index:03}.{kind}.after_reset.traj.jsonl'
        path.write_text(''.join(json.dumps(r, separators=(',', ':'))+'\n' for r in cropped))
    result = subprocess.run([str(ETAS), 'verify', str(path), '--course',
                             str(DIR / 'course.json'), '--json'], capture_output=True, text=True)
    report = json.loads(result.stdout)
    permitted_baseline_contacts = kind == 'baseline' and report['stopped'] is None and report['mismatch'] is None and report['finish'] is not None and all('wall hit, predicted damage' in f for f in report['failures'])
    if (result.returncode or report['failures']) and not permitted_baseline_contacts:
        raise ValueError(f'{index}: {kind} reset-clock replay failed: {report["failures"]}')
    return report, reset


def audit(index):
    meta = load(OUT / f'{index:03}.json')
    initial, arrivals, rows = trajectory(OUT / f'{index:03}.traj.jsonl')
    original, original_arrivals, source = trajectory(RUNS / f'repair/height/{index:03}.traj.jsonl')
    freeze = meta['clean_boundary']
    failures = []
    if initial != original or arrivals != original_arrivals or rows[:freeze] != source[:freeze]:
        failures.append('unclean prefix changed')
    if any(a['tick'] > freeze for a in arrivals):
        failures.append('server event after clean boundary')
    before = initial if freeze == 0 else rows[freeze - 1]['state']
    for row in rows[freeze:]:
        if not row['state']['fall_flying']:
            failures.append(f"lost glide at {row['t']}")
        if ('J' in row['input']['keys']) != before['on_ground']:
            failures.append(f"imperfect jump policy at {row['t']}")
        before = row['state']
    stages = meta['stages']
    if not stages or stages[-1]['freeze'] != freeze:
        failures.append('search did not reach clean boundary')
    if any(a['freeze'] <= b['freeze'] for a, b in zip(stages, stages[1:])):
        failures.append('frozen prefix did not shrink monotonically')
    if any(s['after']['ticks'] > s['before']['ticks'] for s in stages):
        failures.append('stage regressed')
    result = subprocess.run([str(ETAS), 'verify', str(OUT / f'{index:03}.traj.jsonl'),
                             '--course', str(DIR / 'course.json'), '--json'],
                            capture_output=True, text=True)
    report = json.loads(result.stdout)
    (OUT / f'{index:03}.verify.json').write_text(json.dumps(report, indent=2) + '\n')
    if result.returncode or report['failures'] or not report['finish']:
        failures.append('independent course replay failed')
    for bounce in report['bounces']:
        if freeze <= bounce['landing'] < report['finish']['tick']:
            if bounce['jump'] != bounce['landing'] + 1:
                failures.append(f"late jump at {bounce['landing']}")
            if any(bounce['landing'] + d not in bounce['rescuable'] for d in (3, 4)):
                failures.append(f"unrescuable bounce at {bounce['landing']}")
    timed_report, reset = replay_after_reset(OUT / f'{index:03}.traj.jsonl', index, 'optimized')
    original_timed, original_reset = replay_after_reset(RUNS / f'repair/height/{index:03}.traj.jsonl', index, 'baseline')
    ticks = timed_report['finish']['tick'] - timed_report['timer']['tick']
    baseline_ticks = original_timed['finish']['tick'] - original_timed['timer']['tick']
    departure = load(RUNS / f'repair/height/{index:03}.json')['freeze']
    setup = next(r['setup_end'] for r in load(RUNS / 'perfect_bounces_after_alignment.json') if r['index'] == index)
    states = [original] + [r['state'] for r in source]
    deploy = max((k+1 for k in range(departure) if not states[k]['fall_flying']), default=0)
    alignment = max((k['tick']+original_reset for k in original_timed['contacts']
                     if k['tick']+original_reset <= departure and (k['horizontal'] or k['ceiling'])), default=0)
    setup_event = max((a['tick'] for a in original_arrivals if a['tick'] <= departure), default=0)
    if freeze != max(setup, deploy, alignment, setup_event):
        failures.append('incorrect clean boundary')
    if baseline_ticks != meta['before']['ticks']:
        failures.append('baseline clock includes poses before reset')
    secant = timed_report['finish']['secant'] - timed_report['timer']['secant']
    if abs(secant - meta['after']['secant_ticks']) > 1e-6:
        failures.append('incorrect fractional timing')
    if ticks != meta['after']['ticks'] or ticks > meta['before']['ticks']:
        failures.append('incorrect time or regression')
    return {**meta, 'audit_failures': failures, 'clock_reset_tick': reset,
            'suffix_bounces': sum(freeze <= b['landing'] < report['finish']['tick'] for b in report['bounces']),
            'suffix_damaging_contacts': [k for k in report['contacts'] if freeze < k['tick'] < report['finish']['tick'] and k['damage'] > 0]}


def main():
    ids = [i for i in range(1, 82) if load(RUNS / f'repair/height/{i:03}.json')['finish']]
    assert len(ids) == 78, f'pool changed: {len(ids)}'
    missing = [i for i in ids if not (OUT / f'{i:03}.json').exists()]
    if missing:
        raise SystemExit(f'Missing {len(missing)} completed searches: {missing}')
    with concurrent.futures.ThreadPoolExecutor(4) as executor:
        results = list(executor.map(audit, ids))
    failures = [(r['index'], r['audit_failures']) for r in results if r['audit_failures']]
    if failures:
        raise SystemExit(f'Audit failed: {failures}')
    before = [r['before']['ticks'] * .05 for r in results]
    after = [r['after']['ticks'] * .05 for r in results]
    best = min(results, key=lambda r: (r['after']['ticks'], r['after']['secant_ticks']))
    summary = {
        'generated_at': datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
        'runs': len(results), 'all_finish': True, 'all_prefixes_unchanged': True,
        'all_suffix_bounces_perfect_at_delays': [3, 4],
        'all_stages_reach_clean_boundary': True,
        'improved_tick_times': sum(a < b for a, b in zip(after, before)),
        'before_best_seconds': min(before), 'after_best_seconds': min(after),
        'before_median_seconds': statistics.median(before),
        'after_median_seconds': statistics.median(after),
        'stages': sum(len(r['stages']) for r in results),
        'exact_port_trials': sum(s['trials'] for r in results for s in r['stages']),
        'suffix_bounces': sum(r['suffix_bounces'] for r in results),
        'suffix_damaging_contacts': sum(len(r['suffix_damaging_contacts']) for r in results),
        'best_index': best['index'], 'total_ticks_saved': sum(r['before']['ticks']-r['after']['ticks'] for r in results),
        'results': results,
    }
    (RUNS / 'suffix_optimization_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    with (RUNS / 'suffix_optimized.tsv').open('w') as f:
        f.write('index\tclean_boundary\tbefore_seconds\tafter_seconds\tsaved_ticks\tsecant_seconds\tsuffix_bounces\n')
        for r in results:
            f.write(f"{r['index']:03}\t{r['clean_boundary']}\t{r['before']['ticks']*.05:.2f}\t{r['after']['ticks']*.05:.2f}\t{r['before']['ticks']-r['after']['ticks']}\t{r['after']['secant_ticks']*.05:.6f}\t{r['suffix_bounces']}\n")
    print(json.dumps({k: v for k, v in summary.items() if k != 'results'}, indent=2))


if __name__ == '__main__':
    main()
