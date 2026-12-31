#!/usr/bin/env python3
"""One robot with a passing battery load, the same scenario with Phase 5's rules and with the corrected ones: battery, load, forecasts, states, recharges. Everything comes from the logs of two Gazebo runs.
usage: plot_recovery.py OLD_RUN NEW_RUN ROBOT OUT.png        runs below results/; writes the picture and OUT.md with every state change, forecast and recharge"""
import csv
import json
import sys

import numpy as np

from drain_study import healthy
from plots import HUE, INK, LINE, SOFT, law, plt
from routes import ROOT

COLOUR = {'Phase 5 rules': HUE[1], 'corrected rules': HUE[0]}
STATES = [('busy', ('BUSY', 'TOWING', 'RESERVED', 'OFFERED'), HUE[2]), ('going home', ('RETURNING',), HUE[3]), ('recharging', ('CHARGING',), HUE[4]), ('free in its bay', ('IDLE', 'BIDDING'), LINE)]


def read(run, k):
    d = f'{ROOT}/results/{run}'; ev = [json.loads(ln) for ln in open(d+'/events.jsonl')]; t0 = next(e['t'] for e in ev if e['event'] == 'READY'); own = [{**e, 't': e['t']-t0} for e in ev if e['robot'] == k]; rows = [r for r in csv.DictReader(open(d+'/belief.csv')) if r['robot'] == k]
    return {'t': np.array([float(r['t'])-t0 for r in rows]), 'pct': np.array([float(r.get('real_pct') or r['pct']) for r in rows]), 'load': np.array([float(r['extra_W']) for r in rows]) if 'extra_W' in rows[0] else None, 'state': [r['state'] for r in rows], 'own': own, 'scene': json.load(open(d+'/scenario.json')), 'end': next((e['t'] for e in ev if e['event'] == 'END'), ev[-1]['t'])-t0,
            'told': [(e['t'], e['raw']['worst_pct'], e['event'] == 'BID', e['raw']) for e in own if e['event'] in ('BID', 'PASS') and 'raw' in e]}


def used(q):
    """The load Phase 5 reckoned with, from its two forecasts (they differ only in the seconds of waiting)."""
    w = q['worst_wait_s']-q['waiting_s']; return max(0.0, ((q['after_pct']-q['worst_pct'])*400-800)/w-40) if w > 1 else np.nan


def draw(old, new, k, out):
    runs = {'Phase 5 rules': read(old, k), 'corrected rules': read(new, k)}; d = runs['corrected rules']['scene']['trouble'][k]['drain']; d = d if isinstance(d, list) else [d]; end = max(r['end'] for r in runs.values())
    fig, ax = plt.subplots(4, 1, figsize=(13, 11.5), sharex=True, gridspec_kw={'height_ratios': [3, 2, 3, 1.5], 'hspace': .42})
    for a in ax:
        [a.axvspan(x['from_s'], min(x.get('until_s', end), end), color='#f3f3f0', lw=0) for x in d]
    a = ax[0]; a.set_title(f'Battery of {k} ({law(k)})', pad=24); a.axhline(20, color=INK, lw=1); a.text(end, 21.5, '20 % reserve', color=SOFT, ha='right', fontsize=10)
    for n, r in runs.items():
        a.plot(r['t'], r['pct'], color=COLOUR[n], lw=2, label=n)
        for e in r['own']:
            if e['event'] == 'DONE':
                y = float(np.interp(e['t'], r['t'], r['pct'])); a.plot(e['t'], y, 'o', ms=9, color=COLOUR[n], mec='white', mew=2); a.annotate(f"{e['task']} done", (e['t'], y), (-4, -20), textcoords='offset points', color=INK, fontsize=10)
    a.set_ylim(0, 100); a.set_ylabel('%'); a.grid(axis='y'); a.legend(loc='lower left', bbox_to_anchor=(0, 1.0), ncol=2, frameon=False, borderaxespad=0.1); a.text((d[0]['from_s']+d[0].get('until_s', end))/2, 5, f"injected: {d[0]['W']} W more", ha='center', color=SOFT, fontsize=10)
    a = ax[1]; a.set_title('Extra load the robot reckons with'); a.set_ylabel('W'); a.grid(axis='y')
    q = runs['Phase 5 rules']['told']; a.plot([t for t, *_ in q], [used(x[3]) for x in q], 'o', ms=8, mfc='white', mec=COLOUR['Phase 5 rules'], mew=2); r = runs['corrected rules']; a.plot(r['t'], r['load'], color=COLOUR['corrected rules'], lw=2); a.set_ylim(0, max(x['W'] for x in d)*1.25)
    a = ax[2]; a.set_title('Forecast for each task it was asked about: battery at home after long waiting (filled: it bids, open: it refuses)'); a.axhline(20, color=INK, lw=1); a.set_ylabel('%'); a.grid(axis='y')
    for n, r in runs.items():
        [a.plot(t, max(-100, y), 'o', ms=8, mfc=COLOUR[n] if bid else 'white', mec=COLOUR[n], mew=2) for t, y, bid, _ in r['told']]
    a.set_ylim(-108, 100); a = ax[3]; a.set_title('What it does'); a.set_yticks([0, 1], ['corrected rules', 'Phase 5 rules']); a.set_ylim(-.6, 1.6)
    for y, n in ((1, 'Phase 5 rules'), (0, 'corrected rules')):
        r = runs[n]; b = [0]+[i for i in range(1, len(r['state'])) if r['state'][i] != r['state'][i-1]]+[len(r['state'])]
        for i, j in zip(b, b[1:]):
            c = next(c for _, s, c in STATES if r['state'][i] in s); a.barh(y, r['t'][min(j, len(r['t'])-1)]-r['t'][i], left=r['t'][i], height=.5, color=c, lw=0)
        c = [e for e in r['own'] if e['event'] == 'CHARGE']; full = [e for e in c if e['pct'] >= 80]; a.plot([e['t'] for e in full], [y+.36]*len(full), '|', color=INK, ms=7); a.text(end*1.005, y, f"sent to charge {len(c)} time{'s'*(len(c) != 1)},\n{len(full)} of them when full", va='center', fontsize=10, color=INK)
    a.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=c, label=n) for n, _, c in STATES], loc='upper left', bbox_to_anchor=(0, -.42), ncol=4, frameon=False); a.set_xlabel('seconds simulated'); a.set_xlim(0, end); fig.savefig(out); print(out)
    L = [f'# {k} ({law(k)}): the same scenario with the old and the corrected rules', '', f"Written by `scripts/plot_recovery.py` from `results/{old}/` and `results/{new}/`. Injected: "+', '.join(f"{x['W']} W more from {x['from_s']} s to {x.get('until_s', 'the end')} s" for x in d)+'. Battery and power meter are simulated.', '']; pct = lambda r, t: float(np.interp(t, r['t'], r['pct']))
    for n, r in runs.items():
        L += [f'## {n}', '', '| second | what happened | battery, % | extra load it reckons with, W | forecast at home, % (normal / long waiting) |', '|---|---|---|---|---|']; many = [e for e in r['own'] if e['event'] == 'CHARGE' and e['pct'] >= 80]
        for e in r['own']:
            if e['event'] in ('BAY', 'WAIT', 'GO', 'ACK', 'BID', 'PASS') and 'raw' not in e or e['event'] in ('BAY', 'WAIT', 'GO') or len(many) > 3 and (e in many[2:] or e['event'] == 'CHARGED' and e['t'] > many[1]['t']):
                continue
            q = e.get('raw'); w = '' if q is None else f"{used(q):.0f}" if r['load'] is None else f"{float(np.interp(e['t'], r['t'], r['load'])):.0f}"; text = {'BID': 'bids for', 'PASS': 'refuses'}.get(e['event'], e['event'].lower()); told = '' if q is None else f"{q['after_pct']:.0f} / {q['worst_pct']:.0f}"; L.append(f"| {e['t']:.1f} | {text} {e.get('task') or ''} {'('+e['why']+')' if e.get('why') else ''} | {pct(r, e['t']):.1f} | {w} | {told} |")
        c = [e for e in r['own'] if e['event'] == 'CHARGE']; L += ['', f"Sent to charge {len(c)} times, {len(many)} of them with 80 % or more"+(f" (only the first two of these are listed, the last was at {many[-1]['t']:.0f} s)" if len(many) > 3 else '')+'.', '']
    open(out.rsplit('.', 1)[0]+'.md', 'w').write('\n'.join(L))
    for n, r in runs.items():
        no = [x for x in r['told'] if not x[2]]; print(n, {'asked': len(r['told']), 'refused': len(no), 'refused although possible without the load': sum(healthy(x[3], True) >= 20 and x[0] > d[-1].get('until_s', 1e9) for x in no), 'done': [(round(e['t'], 1), e['task']) for e in r['own'] if e['event'] == 'DONE'], 'charges': sum(e['event'] == 'CHARGE' for e in r['own']), 'when full': sum(e['event'] == 'CHARGE' and e['pct'] >= 80 for e in r['own'])})


if __name__ == '__main__':
    draw(*sys.argv[1:5])
