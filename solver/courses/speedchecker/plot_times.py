"""Histogram of recorded completions: python3 solver/courses/speedchecker/plot_times.py."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import MaxNLocator

DIR = Path(__file__).resolve().parent
rows = list(csv.DictReader((DIR / 'runs/completed.tsv').open(), delimiter='\t'))
players = ['sonicpineapple', 'lqmbda', 'deftenvy']
colors = ['#00a6cf', '#ed4771', '#e6ad00']
# Bin integer hundredths to keep exact boundary times in the intended bin.
edges = np.arange(640, 901, 10)
counts = [np.histogram([round(float(r['seconds']) * 100) for r in rows if r['player'] == p], bins=edges)[0] for p in players]
assert sum(c.sum() for c in counts) == len(rows) == 81
fig, ax = plt.subplots(figsize=(10, 5), constrained_layout=True)
fig.patch.set_facecolor('#fafbfc')
ax.set_facecolor('#fafbfc')
bottom = np.zeros(len(edges)-1)
for p, c, color in zip(players, counts, colors):
    ax.bar(edges[:-1]/100, c, width=.1, align='edge', bottom=bottom, color=color,
           edgecolor='#fafbfc', linewidth=.7, label=f'{p} (n={int(c.sum())})')
    bottom += c
ax.set(title='Speedchecker — completed run times', xlabel='Completion time (seconds)', ylabel='Completed runs', xlim=(6.4, 9.0))
ax.set_xticks(np.arange(6.4, 9.01, .2))
ax.yaxis.set_major_locator(MaxNLocator(integer=True))
ax.set_axisbelow(True)
ax.grid(axis='y', alpha=.2)
ax.spines[['top', 'right']].set_visible(False)
ax.legend(frameon=False)
fig.text(.99, .01, '81 completions · 0.10 s bins · stacked by player', ha='right', fontsize=9, color='#555')
fig.savefig(DIR / 'runs/plots/times.png', dpi=180)
fig.savefig(DIR / 'runs/plots/times.svg')
print('Wrote times.png and times.svg; all 81 runs counted.')
