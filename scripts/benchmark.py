#!/usr/bin/env python3
"""The matched comparison: controller-aware cost auction against the nearest eligible robot, on the same streams (config/benchmark.yaml, declared before the first run).
usage: benchmark.py plan                  the native runs as arguments for launch.sh, one per line (native_run.sh reads them). The rule that goes first changes from seed to seed
       benchmark.py points [PROCESSES]    the point-robot runs, results/benchmark/points.jsonl; runs already there are not played again
       benchmark.py table                 results/benchmark/table.md and summary.json from everything there is
       benchmark.py --selftest
Every declared run is in the table: failed, broken off and missing ones too. Point robots and Gazebo are never mixed. All differences are cost minus nearest."""
import json
import os
import sys

import numpy as np
import yaml

from compare_auction import choices, spread, table
from routes import ROOT

C = yaml.safe_load(open(ROOT+'/config/benchmark.yaml')); OUT = ROOT+'/results/benchmark/'; RUNS = ROOT+'/results/bench/'
# name of the figure, what it is, which way is better (-1 less, 1 more, 0 neither), only fair if both runs did the same work
SHOW = [('done', 'tasks done', 1, 0), ('open', 'tasks failed or not reachable', -1, 0), ('late', 'deadlines missed', -1, 0), ('goals_missed', 'motion goals missed', -1, 0), ('contacts', 'contacts', -1, 0), ('solid_m', 'nearest solid, m', 0, 0), ('pair_m', 'closest two robots, m', 0, 0),
        ('loads_placed', 'real loads set down', 1, 0), ('loads_bad', 'loads badly placed, slipped or handled while moving', -1, 0), ('load_touches', 'touches of loads with anything else', -1, 0), ('below_m', 'driven below 20 % battery, m', -1, 0), ('lowest_pct', 'lowest battery, %', 0, 0),
        ('award_s', 'wait for an award, s', -1, 1), ('floor_s', 'waiting for floor, s', -1, 1), ('took_s', 'mean time to done, s', -1, 1), ('longest_s', 'longest time to done, s', -1, 1), ('settled_s', 'all settled after, s', -1, 1), ('per_hour', 'tasks per hour', 1, 1), ('busy', 'share of time a robot is on a mission', 0, 1),
        ('driven_m', 'driven, m', -1, 1), ('energy_kJ', 'energy PROXY (calculated), kJ', -1, 1), ('reroutes', 'exchanged routes', 0, 0), ('wrong_way_m', 'against a one-way lane, m', -1, 0), ('lateral_rms_cm', 'lateral error, rms, cm', -1, 0), ('lateral_max_cm', 'lateral error, largest, cm', -1, 0), ('heading_rms_deg', 'heading error, rms, deg', -1, 0),
        ('disabled', 'robots broken down', 0, 0), ('repaired', 'of these back in service', 0, 0), ('decision_ms', 'auction decision, median ms', 0, 0), ('cpu', 'processor, %', 0, 0), ('memory_mb', 'most memory, MB', 0, 0), ('rtf', 'real-time factor', 0, 0), ('clean', 'clean end of all programs', 1, 0)]
name = lambda k, s, p: f'{k}_{s}_{p}'


def plan():
    out = []
    for k in C['kinds']:
        for s in C['native_seeds']:
            out += [f'--headless --scenario {k}_{s} --policy {p} --seed {s} --name bench/{name(k, s, p)}' for p in (C['rules'] if s % 2 else C['rules'][::-1])]
    return out


def native(k, s, p, top=RUNS, stops_path=None):
    """One declared Gazebo run, including incomplete/malformed evidence; never infer a pass."""
    d = os.path.join(top, name(k, s, p)); row = {'kind': k, 'seed': s, 'rule': p}
    if not os.path.exists(d):
        return {**row, 'state': 'NOT RUN', 'why': 'no run folder'}
    missing = [f for f in ('result.json', 'scenario.json', 'events.jsonl') if not os.path.isfile(os.path.join(d, f))]
    if missing:
        return {**row, 'state': 'BROKEN OFF', 'why': 'missing '+', '.join(missing)}
    try:
        return _native_read(k, s, p, d, row, ROOT+'/results/stops.jsonl' if stops_path is None else stops_path)
    except (OSError, ValueError, KeyError, TypeError, IndexError, ZeroDivisionError, AssertionError, AttributeError) as e:
        return {**row, 'state': 'INVALID EVIDENCE', 'why': f'{type(e).__name__}: {e}'[:300]}


def _native_read(k, s, p, d, row, stops_path):
    import metrics
    r, scene = (json.load(open(f'{d}/{f}.json')) for f in ('result', 'scenario'))
    if scene['policy'] != p or scene['name'] != f'{k}_{s}':
        return {**row, 'state': 'WRONG FOLDER', 'why': 'scenario or policy does not match declared run'}
    if r['result'] not in ('PASS', 'FAIL'):
        return {**row, 'state': 'INVALID EVIDENCE', 'why': f"unexpected scorer result: {r['result']!r}"}
    w = r['work']; ev = [json.loads(ln) for ln in open(d+'/events.jsonl')]
    if r['result'] == 'PASS' and not any(e.get('event') == 'END' for e in ev):
        return {**row, 'state': 'INVALID EVIDENCE', 'why': 'scorer PASS but no terminal END event'}
    if not os.path.exists(d+'/metrics.json'):
        metrics.run(d)
    m = [v for v in json.load(open(d+'/metrics.json'))['robots'].values() if v['driving_s'] > 0]; T = sum(v['driving_s'] for v in m); mean = lambda key: round(float(np.sqrt(sum(v[key]**2*v['driving_s'] for v in m)/T)), 2) if T else None; load = r.get('payload') or {}; stops = [json.loads(ln) for ln in open(stops_path)] if os.path.exists(stops_path) else []; stop = next((x for x in reversed(stops) if x['run'] == 'bench/'+name(k, s, p)), None)
    state, reasons = r['result'], list(r['why'])
    # A clean end is required by the existing acceptance criteria, separate
    # from the motion scorer. Missing cleanup evidence is not an overall pass.
    if stop is None:
        reasons.append('clean-end evidence missing')
        if state == 'PASS':
            state = 'CLEAN END UNVERIFIED'
    elif stop['clean'] is not True:
        reasons.append('unclean end recorded')
        state = 'FAIL'
    return {**row, 'state': state, 'score_state': r['result'], 'why': '; '.join(reasons), 'scene': {**scene, 'policy': None}, 'tasks': w['tasks'], 'done': w['done'], 'cancelled': w['cancelled'], 'open': w['tasks']-w['done']-w['cancelled'], 'late': w['late'], 'goals_missed': r['goals_attempted']-r['goals_reached'], 'contacts': r['contacts'], 'solid_m': r['transit_clearance_m'], 'pair_m': r['closest_pair']['gap_m'], 'loads_placed': w.get('loads', {}).get('placed'), 'loads_bad': sum(not x['ok'] for x in load['moves']) if load else None, 'load_touches': load.get('number_of_touches'),
            'below_m': r['driven_below_reserve_m'], 'lowest_pct': r['lowest_pct'], 'award_s': w['wait_for_award_s'], 'floor_s': w['floor_wait_s'], 'took_s': (w['completion_s'] or {}).get('mean'), 'longest_s': (w['completion_s'] or {}).get('max'), 'settled_s': w['all_settled_s'], 'per_hour': w['tasks_per_hour'], 'busy': round(float(np.mean(list(w['utilisation'].values()))), 3), 'driven_m': w['distance_m'], 'energy_kJ': w['energy_proxy_kJ'], 'reroutes': w['reroutes'], 'wrong_way_m': r['wrong_way_m'],
            'lateral_rms_cm': mean('lateral_rms_cm'), 'lateral_max_cm': max((v['lateral_max_cm'] for v in m), default=None), 'heading_rms_deg': mean('heading_rms_deg'), 'disabled': w['disabled'], 'repaired': w['reentries'], 'decision_ms': (w['decision_ms'] or {}).get('median'), 'cpu': r['mean_cpu_percent'], 'memory_mb': r['peak_memory_mb'], 'rtf': r['real_time_factor'], 'clean': stop and int(stop['clean']), 'choices': choices(ev)}


def settled_time(events, task_ids):
    # UNREACHABLE is also a terminal task outcome, even if a hazard later
    # reopens it. The last terminal record determines the all-settled time.
    return max((e['t'] for e in events if e['event'] in ('DONE', 'FAILED', 'CANCELLED', 'UNREACHABLE') and e['task'] in task_ids), default=0)


def point(a):
    """One run with point robots. No physics: contacts, clearance to solids, tracking, processor and clean ends do not exist here and stay empty."""
    import scenarios
    import sim
    from market import B
    k, s, p = a; row = {'kind': k, 'seed': s, 'rule': p}; c = scenarios.load(f'{k}_{s}'); of = lambda w: {r: v[w] for r, v in c['trouble'].items() if w in v}
    try:
        ev, wrong, z = sim.play(c['tasks'], c['battery'], p, c['closed'], seed=s, site=c['site'], clear=c['clear'], drain=of('drain'), dock=c.get('dock'), loads=c.get('loads'), fork_faults=c.get('fork_faults'), limit=c['limit_s'])
    except Exception as e:
        return {**row, 'state': 'FAIL', 'why': f'{type(e).__name__}: {e}'[:300]}
    ids = {q['id'] for q in c['tasks']}; done = [e for e in ev if e['event'] == 'DONE' and e['task'] in ids]; n = lambda w: sum(e['event'] == w for e in ev); settled = settled_time(ev, ids); use = 0.0
    for i, h in enumerate(ev):
        if h['event'] == 'HOME':
            b = next((b for b in reversed(ev[:i]) if b['event'] == 'BID' and b['robot'] == h['robot'] and b['task'].split('+')[0] == h['task'].split('+')[0]), None); use += (b['raw']['before_pct']-h.get('real_pct', h['pct']))/100*B['capacity_kJ'] if b else 0
    first = {}; [first.setdefault(e['task'], e['t']) for e in ev if e['event'] == 'ACCEPT']; at = {q['id']: q['at'] for q in c['tasks']}; award = [first[q]-at[q] for q in at if q in first]
    return {**row, 'state': 'FAIL' if wrong else 'PASS', 'why': '; '.join(wrong)[:300], 'scene': {**c, 'policy': None}, 'tasks': len(at), 'done': z['done'], 'cancelled': z['cancelled'], 'open': len(at)-z['done']-z['cancelled'], 'late': z['late_tasks'], 'loads_placed': n('PLACED') if c.get('loads') else None, 'pair_m': None, 'below_m': z['low_m'], 'lowest_pct': z['lowest_pct'], 'award_s': round(float(np.mean(award)), 1) if award else None, 'floor_s': z['waited_s'], 'took_s': z['mean_took_s'], 'longest_s': max((e['took_s'] for e in done), default=None), 'settled_s': round(settled, 1), 'per_hour': round(3600*len(done)/settled, 1) if settled else None,
            'driven_m': z['driven_m'], 'energy_kJ': round(use, 2), 'reroutes': z['reroutes'], 'disabled': z['disabled'], 'repaired': z['repaired'], 'choices': choices(ev)}


def points(n):
    from multiprocessing import Pool
    os.makedirs(OUT, exist_ok=True); f = OUT+'points.jsonl'; had = {(r['kind'], r['seed'], r['rule']) for r in map(json.loads, open(f))} if os.path.exists(f) else set(); a, b = C['point_seeds']; jobs = [j for s in range(a, b+1) for k in C['kinds'] for p in C['rules'] if (j := (k, s, p)) not in had]
    with Pool(n) as pool, open(f, 'a', buffering=1) as out:
        for r in pool.imap_unordered(point, jobs, chunksize=1):
            out.write(json.dumps(r)+'\n'); r['state'] == 'PASS' or print(r['kind'], r['seed'], r['rule'], r['why'], flush=True)
    print(f'{len(jobs)} runs played')


def compare(rows, least):
    """One kind of stream. Returns (lines, figures). rows: one per declared run, also those that are missing."""
    by = {(r['seed'], r['rule']): r for r in rows}; seeds = sorted({r['seed'] for r in rows}); there = [s for s in seeds if all(by.get((s, p), {}).get('scene') for p in C['rules'])]; odd = [s for s in there if by[s, 'cost']['scene'] != by[s, 'nearest']['scene']]; pair = [s for s in there if s not in odd]; even = [s for s in pair if by[s, 'cost']['done'] == by[s, 'nearest']['done']]; fig, out = {}, []
    for k, what, way, fair in SHOW:
        use = [s for s in (even if fair else pair) if all(by[s, p].get(k) is not None for p in C['rules'])]
        if not use:
            fig[k] = {'pairs': 0, 'verdict': 'not measured'}; out.append([what, '-', '-', '-', '-', 0, 'not measured']); continue
        a, b = (np.array([by[s, p][k] for s in use], float) for p in C['rules']); d = a-b; m, lo, hi = spread(d) if len(use) >= least else (round(float(d.mean()), 2), None, None)
        said = 'too few pairs' if lo is None else 'no clear difference' if lo <= 0 <= hi else ('differs' if not way else 'cost auction better' if m*way > 0 else 'cost auction WORSE'); fig[k] = {'pairs': len(use), 'cost': round(float(a.mean()), 3), 'nearest': round(float(b.mean()), 3), 'change': m, 'low': lo, 'high': hi, 'verdict': said}
        out.append([what, f'{a.mean():.2f}', f'{b.mean():.2f}', f'{m:+.2f}', '-' if lo is None else f'{lo:+.2f} to {hi:+.2f}', len(use), said])
    note = [f"{len(pair)} of {len(seeds)} declared pairs are complete."]+[f"Not compared, because their scenario files differ: {odd}."]*bool(odd)+[f"Times, ways and energy only from the {len(even)} pairs in which both rules finished the same number of tasks; left out: {[s for s in pair if s not in even]}. A rule that leaves work undone would look faster."]*(len(even) < len(pair))
    same = sum(all(by[s, 'cost'].get(k) == by[s, 'nearest'].get(k) for k in ('done', 'took_s', 'driven_m', 'settled_s')) for s in pair); q = [by[s, 'cost']['choices'] for s in pair]; note += [f"In {same} pairs both rules gave the same figures. Of {sum(n for n, _ in q)} awards of the cost auction with two or more bids, the cheapest robot was also the nearest in {sum(x for _, x in q)}."]*bool(pair)
    return [' '.join(note), '', *table(['mean per run', 'cost', 'nearest', 'change', '95 % interval', 'pairs', ''], out)], {'declared': len(seeds), 'pairs': len(pair), 'figures': fig}


def write(blocks, out=OUT, least=C['min_pairs']):
    """blocks: {'Gazebo': rows, 'Point robots, no physics': rows}"""
    L = ['# Phase 9: cost auction against nearest eligible robot', '', 'Written by `scripts/benchmark.py`. Both rules played the same streams (`config/benchmark.yaml`). Change = cost minus nearest. Interval: 95 %, from resampling the streams; if it contains zero there is no clear difference. Energy is a calculated proxy, battery and repair are simulated. Different seeds are different task lists in the same hall.', '']; keep = {}
    for title, rows in blocks.items():
        count = lambda x: sum(r['state'] == x for r in rows); states = sorted({r['state'] for r in rows}); keep[title] = {'runs': {x: count(x) for x in states}, 'kinds': {}}; L += [f'## {title}', '', f"{len(rows)} declared runs: "+', '.join(f'{count(x)} {x}' for x in states)+'.', '']; # Inventory every declared run, even when every one is missing or passed.
        safe = lambda v: str(v).replace('|', r'\|').replace('\r', ' ').replace('\n', ' ')
        L += table(['stream', 'seed', 'rule', 'state', 'why'], [[r['kind'], r['seed'], r['rule'], r['state'], safe(r.get('why', ''))] for r in rows])
        for k in C['kinds']:
            q = [r for r in rows if r['kind'] == k]
            if any(r.get('scene') for r in q):
                lines, keep[title]['kinds'][k] = compare(q, least); L += [f'### {title}: {k}', '', *lines]
    os.makedirs(out, exist_ok=True); open(out+'/table.md', 'w').write('\n'.join(L)+'\n'); json.dump(keep, open(out+'/summary.json', 'w'), indent=1); return '\n'.join(L), keep


def everything():
    f = OUT+'points.jsonl'; had = {(r['kind'], r['seed'], r['rule']): r for r in map(json.loads, open(f))} if os.path.exists(f) else {}; a, b = C['point_seeds']
    return {'Gazebo': [native(k, s, p) for k in C['kinds'] for s in C['native_seeds'] for p in C['rules']], 'Point robots, no physics': [had.get((k, s, p), {'kind': k, 'seed': s, 'rule': p, 'state': 'NOT RUN'}) for k in C['kinds'] for s in range(a, b+1) for p in C['rules']]}


def selftest():
    """Made-up rows: what is missing, failed, unmatched or bad for the cost auction has to be shown as such."""
    import tempfile
    row = lambda s, p, took, **kw: {'kind': 'light', 'seed': s, 'rule': p, 'state': 'PASS', 'why': '', 'scene': {'tasks': s}, 'done': 9, 'took_s': took, 'driven_m': took, 'settled_s': 300, 'choices': (5, 3), **kw}; go = lambda rows, least=5: write({'Made up': rows}, tempfile.mkdtemp(), least)
    good = [row(s, p, 100+s%7+(4+s%3)*(p == 'cost')) for s in range(8) for p in C['rules']]; text, k = go(good); f = k['Made up']['kinds']['light']['figures']; assert f['took_s']['verdict'] == 'cost auction WORSE' and f['took_s']['pairs'] == 8 and f['contacts']['verdict'] == 'not measured', f['took_s']
    f = go([row(s, p, 100+(s % 2*2-1)*5*(p == 'cost')) for s in range(8) for p in C['rules']])[1]['Made up']['kinds']['light']['figures']; assert f['took_s']['verdict'] == 'no clear difference'
    f = go(good[:6])[1]['Made up']['kinds']['light']['figures']; assert f['took_s']['verdict'] == 'too few pairs' and f['took_s']['low'] is None
    text, k = go(good[:-1]+[{'kind': 'light', 'seed': 7, 'rule': 'nearest', 'state': 'NOT RUN'}]); assert '1 NOT RUN' in text and k['Made up']['kinds']['light']['pairs'] == 7
    text, k = go(good[:-1]+[row(7, 'nearest', 50, state='FAIL', why='contact', done=8)]); z = k['Made up']['kinds']['light']; assert 'contact' in text and z['figures']['done']['pairs'] == 8 and z['figures']['took_s']['pairs'] == 7      # the failed run counts, but not for the times
    text, k = go(good[:-1]+[row(7, 'nearest', 50, scene={'tasks': 'others'})]); assert 'scenario files differ: [7]' in text and k['Made up']['kinds']['light']['pairs'] == 7
    text, _ = go([{'kind': 'light', 'seed': 1201, 'rule': 'cost', 'state': 'NOT RUN'}, {'kind': 'light', 'seed': 1201, 'rule': 'nearest', 'state': 'BROKEN OFF'}])
    assert '| light | 1201 | cost | NOT RUN |' in text and '| light | 1201 | nearest | BROKEN OFF |' in text
    text, _ = go(good)
    assert '| light | 0 | cost | PASS |' in text and '| light | 7 | nearest | PASS |' in text
    with tempfile.TemporaryDirectory() as d:
        sub = os.path.join(d, name('light', 1201, 'cost')); os.mkdir(sub)
        assert native('light', 1201, 'cost', d)['state'] == 'BROKEN OFF'
        with open(sub+'/result.json', 'w') as f: f.write('{}')
        r = native('light', 1201, 'cost', d); assert r['state'] == 'BROKEN OFF' and 'scenario.json' in r['why']
        with open(sub+'/scenario.json', 'w') as f: f.write('{')
        with open(sub+'/events.jsonl', 'w') as f: f.write('')
        assert native('light', 1201, 'cost', d)['state'] == 'INVALID EVIDENCE'
    assert settled_time([{'event': 'DONE', 'task': 'T01', 't': 10}, {'event': 'UNREACHABLE', 'task': 'T02', 't': 20}], {'T01', 'T02'}) == 20
    assert len(plan()) == len(set(plan())) == len(C['kinds'])*len(C['native_seeds'])*2 and native('light', 1, 'cost', tempfile.mkdtemp()+'/')['state'] == 'NOT RUN'; print('self-test passed: a missing, a failed and an unmatched run, too few pairs, no clear difference, and a result against the cost auction are all shown as such')


if __name__ == '__main__':
    what = sys.argv[1] if len(sys.argv) > 1 else ''
    if what == 'plan':
        print('\n'.join(plan()))
    elif what == 'points':
        points(int(sys.argv[2]) if len(sys.argv) > 2 else 4)
    elif what == 'table':
        print(write(everything())[0])
    elif what == '--selftest':
        selftest()
    else:
        sys.exit(__doc__)
