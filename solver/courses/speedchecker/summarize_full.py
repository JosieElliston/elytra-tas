"""Summarize reset-to-finish results; conditional-flight results are separate."""
import datetime
import json
from pathlib import Path

DIR = Path(__file__).resolve().parent

def main():
    out = DIR / 'runs/full_optimize'
    results = [json.loads(p.read_text()) for p in out.glob('[0-9][0-9][0-9].json')]
    results.sort(key=lambda r: (r['ticks'], r['secant_seconds'] or float('inf')))
    successes = {r['index'] for r in results}
    errors = {int(p.stem): p.read_text() for p in out.glob('*.error') if int(p.stem) not in successes}
    summary = dict(
        generated_at=datetime.datetime.now().astimezone().isoformat(),
        scope='Exact checkpoint at rest through finish; bounded prefix beam and continuous flight search',
        successful=len(results), failed=len(errors),
        best=results[0] if results else None, results=results, errors=errors,
    )
    (DIR / 'runs/full_optimization_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps({k: v for k, v in summary.items() if k not in ('results', 'errors')}, indent=2))

if __name__ == '__main__':
    main()
