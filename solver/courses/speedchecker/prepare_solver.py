"""Extract every completed seed and fit Speedchecker's timer regions from logs/replays."""
import json
import bisect
import dataclasses
import math
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'tools'))
import extract_run as er
import flashback as fb
import fit_course as fc
DIR = Path(__file__).resolve().parent

def main():
    if '--fit-only' not in sys.argv:
        extract_seeds()
    if "--extract-only" not in sys.argv:
        fit()

def extract_seeds():
    runs = json.loads((DIR/'runs/completed.json').read_text())
    sources = {Path(s['path']).name: Path(s['path']) for s in json.loads((DIR/'runs/sources.json').read_text())['sources']}
    full = '--full-prefix' in sys.argv
    seeds = DIR/('runs/seeds_full' if full else 'runs/seeds')
    seeds.mkdir(exist_ok=True)
    index=[]
    for source in dict.fromkeys(r['source'] for r in runs):
        replay = fb.Replay.load(sources[source])
        for r in (r for r in runs if r['source']==source):
            run = er.Run(r['t'][0], r['timer_tick'] if r['evidence']=='chat' else None, r['t'][-1],f"Course complete! Your time: {r['time']:.2f} seconds",from_last_rest=not full)
            header, lines, problems, warnings = er.extract(replay, run)
            name=f"{r['index']:03d}_{r['player']}_{r['time']:.2f}"
            (seeds/f'{name}.tas').write_text('\n'.join(header+lines)+'\n')
            index.append(dict(index=r['index'],name=name,problems=problems,warnings=warnings))
            print(name,len(problems),'key problems',len(warnings),'glide mismatches',flush=True)
    (DIR/('runs/extraction_full.json' if full else 'runs/extraction.json')).write_text(json.dumps(index,indent=2)+'\n')

def fit():
    fc.COURSES['speedchecker']=dict(dimension='minecraft:cespeedchecker',
        tape='solver/courses/speedchecker/runs/seeds/001_lqmbda_8.28.tas',
        world='solver/courses/speedchecker/speedchecker.world.gz',world_extract='see README.md',
        replays=[],
        logs={'2026-11-04_00-44-05.tsv.gz':'2026-11-04T01_16_56_speedchecker.zip',
              '2026-11-04_01-43-09.tsv.gz':'2026-11-04T02_15_57_speedchecker.zip',
              '2026-11-04_02-42-31.tsv.gz':'2026-11-04T03_24_31.zip',
              '2026-11-06_02-40-30.tsv.gz':'2026-11-06T03_28_02.zip'},excluded={})
    # Missing timer chats cannot establish start-area membership. Use only
    # reset-to-reset attempts with an observed timer start for the boundary fit.
    collect = fc.collect
    def timed_attempts(session, evidence):
        keys = [o.key for o in session.obs]
        for a, b in zip(session.resets, session.resets[1:] + [math.inf]):
            chats = [c for c in session.chats if a <= c.key < b]
            if not any(c.text == 'Timer started!' for c in chats):
                continue
            obs = session.obs[bisect.bisect_left(keys,a):bisect.bisect_left(keys,b)]
            collect(dataclasses.replace(session,obs=obs,chats=chats,resets=[a]),evidence)
    fc.collect = timed_attempts
    fc.main(['speedchecker','-o',str(DIR/'course.json')])
if __name__=='__main__': main()
