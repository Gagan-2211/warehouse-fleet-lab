#!/usr/bin/env python3
"""Plays single point-robot runs and says how every task ended, and why. For the runs that failed in Phase 6.
usage: cases.py OUTDIR RUN...      RUN: mixed_617:cost, congested_3:nearest or random_428      PROCS (default 4), CODE (another folder with scripts/ and config/, default this one)
OUTDIR/RUN.json: the whole log. OUTDIR/summary.json: ends of the tasks, robots out of order or given up, broken rules."""
import json
import os
import sys

ROOT = os.path.abspath(os.environ.get('CODE') or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); sys.path.insert(0, ROOT+'/scripts')


def one(job):
    import scenarios
    import sim
    kept = []; play = sim.play
    if job.startswith('random_'):
        sim.play = lambda jobs, pct, *a, **kw: (kept.append((jobs, play(jobs, pct, *a, **kw))), kept[0][1])[1]; sim.rough(int(job.split('_')[1])); sim.play = play; tasks, (ev, wrong, sums) = kept[0]
    else:
        name, policy = job.split(':'); c = scenarios.load(name); of = lambda what: {k: v[what] for k, v in c['trouble'].items() if what in v}; tasks = c['tasks']
        ev, wrong, sums = play(tasks, c['battery'], policy, c['closed'], seed=int(name.split('_')[1]), drain=of('drain'), no_meter=of('no_meter'), site=c.get('site'), clear=c.get('clear', ()), limit=c['limit_s'])
    ends = {}
    for q in tasks:
        last = next((e for e in reversed(ev) if e.get('task') == q['id'] and e['event'] in ('DONE', 'FAILED', 'CANCELLED', 'UNREACHABLE', 'TASK', 'REQUEUE', 'HELD', 'AWARD')), None); tries = sum(e['event'] == 'AWARD' and e['task'] == q['id'] for e in ev)
        end = last['event'] if last and last['event'] in ('DONE', 'FAILED', 'CANCELLED', 'UNREACHABLE') else 'OPEN' if last else 'NEVER ANNOUNCED'; ends[q['id']] = {'end': end, 't': last and round(last['t'], 1), 'by': last and last['robot'], 'code': last and last.get('code'), 'why': last and last.get('why'), 'awards': tries, 'station': q['station'], **({'pair': q['pair']} if q['pair'] else {})}
    return {'run': job, 'tasks': ends, 'stopped': [[round(e['t'], 1), e['robot'], e['place'], e['cause'], e['pct']] for e in ev if e['event'] == 'DISABLED'], 'out': [[round(e['t'], 1), e['robot'], e['cause']] for e in ev if e['event'] == 'FAULT'], 'healthy': [[round(e['t'], 1), e['robot']] for e in ev if e['event'] == 'HEALTHY'], 'broken_rules': wrong, 'end_s': round(ev[-1]['t'], 1), 'lowest_pct': sums['lowest_pct'], 'low_m': sums['low_m'], 'closest_m': sums['closest_m']}, ev


if __name__ == '__main__':
    from multiprocessing import Pool
    out, jobs = sys.argv[1], sys.argv[2:]; os.makedirs(out, exist_ok=True); rows = []
    with Pool(int(os.environ.get('PROCS', 4))) as p:
        for r, ev in p.imap(one, jobs, chunksize=1):
            json.dump(ev, open(f"{out}/{r['run'].replace(':', '_')}.json", 'w')); rows.append(r); n = [q['end'] for q in r['tasks'].values()]
            print(f"{r['run']}: {n.count('DONE')}/{len(n)} done, end {r['end_s']} s, lowest {r['lowest_pct']} %, rules {'broken: '+'; '.join(r['broken_rules'])[:200] if r['broken_rules'] else 'kept'}", *(f"  {k} {q['end']} {q['t']} {q['why']}" for k, q in r['tasks'].items() if q['end'] != 'DONE'), *(f"  stopped {x}" for x in r['stopped']), *(f"  out {x}" for x in r['out']), sep='\n')
    json.dump(rows, open(out+'/summary.json', 'w'), indent=1)
