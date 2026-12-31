#!/usr/bin/env python3
"""Cost auction against "nearest free robot": same tasks, stations, batteries, controllers, start places, faults and seeds for both rules. Every run there is goes in, failed ones too.
usage: compare_auction.py       writes results/comparison/table.md and summary.json from the Gazebo runs in results/heldout/ and results/regression/ and historical point-robot blocks in results/comparison/*.csv (earlier private reference inputs are not bundled in this public snapshot)
Gazebo and point robots are never mixed, and neither are blocks with a different history (results/phase6_declared.txt)."""
import collections
import csv
import glob
import json
import os

import numpy as np

from routes import ROOT

R = ROOT+'/results/'; OUT = R+'comparison/'; PHASE5 = os.environ.get('WAREHOUSE_PHASE5_RESULTS', ROOT+'/historical/phase5/results/comparison/'); LAWS = {'pure_pursuit': 'Pure Pursuit', 'stanley': 'Stanley', 'lqr': 'LQR', 'mpc': 'MPC'}
SHOW = [('mean_took_s', 'mean time to done, s'), ('longest_s', 'longest time to done, s'), ('end_s', 'until the last robot is home, s'), ('per_hour', 'tasks per hour'), ('late', 'deadlines missed'), ('open', 'tasks not done'), ('driven_m', 'driven, m'), ('waited_s', 'waiting for floor, s'), ('energy_kJ', 'energy proxy, kJ'), ('recharges', 'recharges'), ('handovers', 'handovers')]
FILES = {'heldout': ('phase5_light_congested_501_525.csv', 'heldout_a_light_congested_526_540.csv', 'heldout_a_mixed.csv'), 'fresh_b': ('heldout_b_mixed.csv',), 'regression': ('regression.csv',)}
NAME = {'heldout': 'Block A: the matrix that Phase 5 declared and left open', 'fresh_b': 'Block B: fresh streams for the battery correction (mixed 601 to 640)', 'regression': 'Regression: the streams on which Phase 4 had failed'}


def pairs(rows, key):
    """cost minus nearest for the same stream: the change that the cost auction brings."""
    by = {(r['seed'], r['policy']): r[key] for r in rows}; return np.array([by[s, 'cost']-by[s, 'nearest'] for s in sorted({s for s, _ in by}) if (s, 'cost') in by and (s, 'nearest') in by], float)


def spread(d):
    """Mean difference and a 95 % interval from 4,000 resamplings of the streams."""
    rng = np.random.default_rng(1); m = d[rng.integers(0, len(d), (4000, len(d)))].mean(1); return round(float(d.mean()), 2), round(float(np.percentile(m, 2.5)), 2), round(float(np.percentile(m, 97.5)), 2)


def gazebo(group):
    out = []
    for f in sorted(glob.glob(f'{R}{group}/*/result.json'))+(sorted(glob.glob(PHASE5.replace('comparison', 'heldout')+'*/result.json')) if group == 'heldout' else []):      # the one open fresh run that Phase 5 had finished
        r = json.load(open(f)); w = r['work']; load, seed = r['scenario'].rsplit('_', 1); ev = [json.loads(ln) for ln in open(os.path.dirname(f)+'/events.jsonl')]; home = [e.get('real_pct', e['pct']) for e in ev if e['event'] == 'HOME']; n, same = choices(ev)
        out.append({'run': os.path.dirname(f), 'load': load, 'seed': int(seed), 'policy': r['policy'], 'result': r['result'], 'why': '; '.join(r['why']), 'tasks': w['tasks'], 'done': w['done'], 'failed': w['failed'], 'unreachable': len(w['unreachable']), 'open': w['tasks']-w['done']-w['cancelled'], 'late': w['late'], 'late_of': w['with_deadline'], 'mean_took_s': w['completion_s']['mean'], 'longest_s': w['completion_s']['max'], 'settled_s': w['all_settled_s'], 'travel_s': travel(ev), 'waited_s': w['floor_wait_s'], 'driven_m': w['distance_m'], 'energy_kJ': w['energy_proxy_kJ'], 'recharges': w['recharges'], 'handovers': w['handovers'],
                    'helpers': w['helpers'], 'towed': w['recoveries'], 'back_in_service': w['reentries'], 'reroutes': w['reroutes'], 'came_home': len(home), 'below_reserve': sum(p < 20 for p in home), 'lowest_home_pct': min(home), 'driven_below_reserve_m': r['driven_below_reserve_m'], 'contacts': r['contacts'], 'wrong_way_m': r['wrong_way_m'], 'goals': f"{r['goals_reached']}/{r['goals_attempted']}", 'solid_m': r['transit_clearance_m'], 'pair_m': r['closest_pair']['gap_m'], 'decision_ms': w['decision_ms']['median'], 'end_s': r['simulated_s'], 'rtf': r['real_time_factor'], 'awards_2_bids': n, 'cheapest_is_nearest': same})
    return sorted(out, key=lambda r: (r['load'], r['seed'], r['policy']))


def travel(ev):
    """Seconds on the road without waiting for floor and without the work at the station, over all trips that ended at home."""
    t = 0.0; start, there, work = {}, {}, collections.Counter()
    for e in ev:
        k = e['robot']
        if e['event'] == 'START':
            start[k] = e['t']; work[k] = 0
        elif e['event'] == 'ARRIVED':
            there[k] = e['t']
        elif e['event'] in ('SERVED', 'SKIPPED', 'RELEASED') and k in there:
            work[k] += e['t']-there.pop(k)
        elif e['event'] == 'HOME' and k in start:
            t += e['t']-start.pop(k)-e['waited_s']-work[k]
    return round(t, 1)


def choices(ev):
    """Awards of the hub with at least two bids, and in how many of them the cheapest robot was also the nearest one."""
    from blocks import choices as f
    return f(ev)


POL = ('cost', 'nearest')


def twins(q):
    """Streams that both rules played exactly the same, from the first award to the last arrival."""
    by = {}
    for r in q:
        by.setdefault(r['seed'], []).append({k: v for k, v in r.items() if k not in ('policy', 'cheapest_is_nearest') and not k.startswith('x_')})
    return sum(len(v) == 2 and v[0] == v[1] for v in by.values())


def num(v):
    try:
        return float(v or 0)
    except ValueError:
        return v


def blocks(group):
    return [{k: v if k in ('load', 'policy', 'what', 'x_robot', 'x_broken_down_at_s') else num(v) for k, v in r.items()} for f in FILES[group] if os.path.exists(OUT+f) for r in csv.DictReader(open(OUT+f))]


def table(head, rows):
    return ['| '+' | '.join(head)+' |', '|'+'---|'*len(head)]+['| '+' | '.join(str(c) for c in r)+' |' for r in rows]+['']


def tracking(G):
    """Per controller and rule: what the four families really drove in these Gazebo runs (metrics.json of each run)."""
    S = collections.defaultdict(lambda: collections.defaultdict(list))
    for g in G:
        f = g['run']+'/metrics.json'
        if not os.path.exists(f):
            continue
        res = json.load(open(g['run']+'/result.json'))['robots']
        for k, m in json.load(open(f))['robots'].items():
            if m['driving_s'] > 0:
                s = S[m['controller'], g['policy']]; s['rms'].append((m['lateral_rms_cm'], m['driving_s'])); s['max'].append(m['lateral_max_cm']); s['head'].append((m['heading_rms_deg'], m['driving_s'])); s['m'].append(res[k]['distance_m']); s['trips'].append(res[k]['trips']); s['goal'] += [v['error_m'] for v in res[k]['visits']]; s['ok'] += [v['ok'] for v in res[k]['visits']]
    w = lambda q: (sum(a*a*b for a, b in q)/sum(b for _, b in q))**.5
    return [[LAWS[c], p, sum(s['trips']), f"{sum(s['m']):.0f}", f"{w(s['rms']):.2f}", f"{max(s['max']):.2f}", f"{w(s['head']):.2f}", f"{100*max(s['goal']):.1f}", f"{sum(s['ok'])}/{len(s['ok'])}"] for c in LAWS for p in ('cost', 'nearest') if (s := S.get((c, p)))]


if __name__ == '__main__':
    L = ['# Cost auction against nearest free robot', '', 'Written by `scripts/compare_auction.py`. Same tasks, stations, deadlines, batteries, controllers, start places, faults and seeds for both rules. Every run is in, failed ones too. Change = cost minus nearest; the interval is the 95 % range from resampling the streams. An interval that contains zero shows no clear difference.', '']; keep, said = {}, []
    old = {(g['load'], g['seed'], g['policy']): g for g in json.load(open(PHASE5+'summary.json'))['regression']['gazebo']}; allG = []
    for group in NAME:
        P, G = blocks(group), gazebo(group) if group != 'fresh_b' else []; allG += G; keep[group] = {'gazebo': [{k: v for k, v in g.items() if k != 'run'} for g in G], 'points': {}}
        if P or G:
            L += [f'## {NAME[group]}', '']
        if G:
            L += ['### In Gazebo', '', *table(['stream', 'winner by', 'result', 'done', 'failed or unreachable', 'deadlines missed', 'mean time to done, s', 'longest, s', 'all settled after, s', 'driving, s', 'waiting for floor, s', 'driven, m', 'energy proxy, kJ', 'recharges', 'handovers', 'below 20 % at home', 'lowest at home, %', 'contacts', 'wrong way, m', 'nearest solid, m', 'closest pair, m', 'goals', 'awards with 2 or more bids: nearest is cheapest', *(['Phase 5: mean time, s', 'Phase 5: lowest, %'] if group == 'regression' else []), 'why not'],
                [[f"{r['load']} {r['seed']}", r['policy'], r['result'], f"{r['done']}/{r['tasks']}", r['open'], f"{r['late']} of {r['late_of']}", r['mean_took_s'], r['longest_s'], r['settled_s'], r['travel_s'], r['waited_s'], r['driven_m'], r['energy_kJ'], r['recharges'], r['handovers'], f"{r['below_reserve']} of {r['came_home']}", r['lowest_home_pct'], r['contacts'], r['wrong_way_m'], r['solid_m'], r['pair_m'], r['goals'], f"{r['cheapest_is_nearest']} of {r['awards_2_bids']}", *([o['mean_took_s'], o['lowest_home_pct']] if group == 'regression' and (o := old.get((r['load'], r['seed'], r['policy']))) else ['', ''] if group == 'regression' else []), r['why']] for r in G])]
            two = [s for s in sorted({(g['load'], g['seed']) for g in G}) if sum((g['load'], g['seed']) == s for g in G) == 2]
            if two:
                d = {k: [next(g[k] for g in G if (g['load'], g['seed'], g['policy']) == (*s, 'cost'))-next(g[k] for g in G if (g['load'], g['seed'], g['policy']) == (*s, 'nearest')) for s in two] for k in ('mean_took_s', 'settled_s', 'travel_s', 'driven_m', 'waited_s', 'energy_kJ', 'late')}
                L += [f'Paired in Gazebo, cost minus nearest, {len(two)} pair(s) ('+', '.join(f'{a} {b}' for a, b in two)+'). Too few pairs for an interval; one run each, and Gazebo is not repeatable to the second.', '', *table(['', *(f'{a} {b}' for a, b in two), 'mean'], [[name, *(f'{x:+.1f}' for x in d[k]), f'{np.mean(d[k]):+.1f}'] for k, name in (('mean_took_s', 'mean time to done, s'), ('settled_s', 'all settled after, s'), ('travel_s', 'driving, s'), ('driven_m', 'driven, m'), ('waited_s', 'waiting for floor, s'), ('energy_kJ', 'energy proxy, kJ'), ('late', 'deadlines missed'))])]; keep[group]['gazebo_pairs'] = {'streams': [f'{a} {b}' for a, b in two], **d}
        for load in sorted({r['load'] for r in P}):
            q = [r for r in P if r['load'] == load]; have = {(r['seed'], r['policy']) for r in q}; q = [r for r in q if {(r['seed'], 'cost'), (r['seed'], 'nearest')} <= have]; n = len({r['seed'] for r in q}); by = {p: [r for r in q if r['policy'] == p] for p in ('cost', 'nearest')}; m, lo, hi = spread(pairs(q, 'mean_took_s')); keep[group]['points'][load] = {'streams': n, 'same': twins(q), **{k: dict(zip(('mean', 'low', 'high'), spread(pairs(q, k)))) for k, _ in SHOW}}
            verdict = 'no clear difference' if lo <= 0 <= hi else 'cost auction faster' if hi < 0 else 'cost auction slower'; tag = {'heldout': 'block A', 'fresh_b': 'block B', 'regression': 'old'}[group]; said += [f"{tag} {load} ({n} streams): mean time to done {m:+.1f} s ({lo:+.1f} to {hi:+.1f}), {verdict}, exactly the same run in {twins(q)}"]; care = ''
            did = {(r['seed'], r['policy']): r['done'] for r in q}; odd = sorted(z for z in {r['seed'] for r in q} if did[z, 'cost'] != did[z, 'nearest'])
            if odd:                                                              # an unfinished task has no time to done: the way that leaves more undone looks faster
                m2 = spread(pairs([r for r in q if r['seed'] not in odd], 'mean_took_s')); keep[group]['points'][load]['equal_work'] = {'left_out': odd, 'streams': n-len(odd), **dict(zip(('mean', 'low', 'high'), m2))}
                care = f"**Careful:** the mean time to done counts finished tasks only. The two ways did not finish the same number in {', '.join(f'{load} {z:.0f} (cost {a:.0f}, nearest {b:.0f})' for z in odd for a, b in [(did[z, POL[0]], did[z, POL[1]])])}. Without these, {n-len(odd)} streams: {m2[0]:+.2f} s ({m2[1]:+.2f} to {m2[2]:+.2f})."; said[-1] += f' (without {len(odd)} streams in which one way finished fewer tasks: {m2[0]:+.1f} s, {m2[1]:+.1f} to {m2[2]:+.1f})'
            two = [r for r in q if r.get('awards_2_bids')]
            L += [f'### {load}, point robots: {n} streams, {q[0]["tasks"]:.0f} tasks each', '',
                  *table(['mean per stream', 'cost', 'nearest', 'change', '95 % interval', ''], [[name, *(f"{np.mean([r[k] for r in by[p]]):.2f}" for p in by), f'{s[0]:+.2f}', f'{s[1]:+.2f} to {s[2]:+.2f}', '' if s[1] <= 0 <= s[2] else 'interval without zero'] for k, name in SHOW for s in [spread(pairs(q, k))]]),
                  *table(['all streams together', 'cost', 'nearest'], [[t, *(f(by[p]) for p in by)] for t, f in (('tasks done', lambda x: f"{sum(r['done'] for r in x):.0f} of {sum(r['tasks'] for r in x):.0f}"), ('home below 20 %', lambda x: f"{sum(r['below_reserve'] for r in x):.0f} of {sum(r['came_home'] for r in x):.0f}"), ('lowest battery at home, %', lambda x: min(r['lowest_home_pct'] for r in x)),
                      ('driven below 20 %, m', lambda x: f"{sum(r['driven_below_reserve_m'] for r in x):.2f}"), ('robots out of order / towed to repair / back in service', lambda x: ' / '.join(f"{sum(r[k] for r in x):.0f}" for k in ('disabled', 'towed_to_repair', 'back_in_service'))), ('helpers', lambda x: f"{sum(r['helpers'] for r in x):.0f}"), ('new routes', lambda x: f"{sum(r['reroutes'] for r in x):.0f}"), ('streams with a broken rule', lambda x: sum(r['problems'] > 0 for r in x)))]),
                  f"Both rules played exactly the same run in {twins(q)} of {n} streams."+(f" Of {sum(r['awards_2_bids'] for r in two):.0f} awards with at least two bids, the nearest robot was also the cheapest in {sum(r['cheapest_is_nearest'] for r in two):.0f} ({len(two)} runs in which this was counted)." if two else ''), '', *([care, ''] if care else [])]
    a = [r for g in ('heldout', 'fresh_b') for r in blocks(g) if r['load'] == 'mixed']
    if a:
        L += ['## The battery correction in the mixed streams (point robots)', '', 'Every mixed stream has one robot with an injected power drain that ends at 260 s. "Without a reason" = refused because of a load that is no longer there, although the trip was possible without it.', '']; rows = []
        for name, q in (('block A, 501 to 540', [r for r in a if r['seed'] < 600]), ('block B, 601 to 640 (fresh)', [r for r in a if r['seed'] > 600])):
            if q:
                ok = [r for r in q if not r['x_broken_down_at_s']]; ask = [r for r in ok if r['x_asked_after']]; s = {'runs': len(q), 'out_of_order': len(q)-len(ok), 'asked': len(ask), 'bid': sum(r['x_bids_after'] > 0 for r in ask), 'worked': sum(r['x_done_after'] > 0 for r in ask), 'requests': sum(r['x_asked_after'] for r in ok), 'groundless': sum(r['x_groundless_after'] for r in ok), 'groundless_60': sum(r['x_groundless_later_than_60_s'] for r in ok), 'margin': sum(r['x_refused_for_the_margin_after'] for r in ok), 'charges': sum(r['x_recharges'] for r in q), 'full': sum(r['x_fleet_recharges_when_full'] for r in q), 'below': sum(r['below_reserve'] for r in q), 'home': sum(r['came_home'] for r in q), 'lowest': min(r['lowest_home_pct'] for r in q), 'broken_rules': sum(r['problems'] > 0 for r in q), 'held': sum(r['x_held_for_check'] > 0 for r in q)}; keep.setdefault('recovery', {})[name] = s
                rows.append([name, s['runs'], s['out_of_order'], s['asked'], s['bid'], s['worked'], f"{s['requests']:.0f}", f"{s['groundless']:.0f}", f"{s['groundless_60']:.0f}", f"{s['margin']:.0f}", f"{s['charges']:.0f}", f"{s['full']:.0f}", f"{s['below']:.0f} of {s['home']:.0f}", s['lowest'], s['broken_rules']])
        L += table(['', 'runs', 'drained robot out of order for another reason', 'asked again after the drain', 'bid again', 'did a task again', 'requests', 'refused without a reason', 'of these later than 60 s', 'refused only for the margin', 'recharges of the drained robot', 'recharges of a full robot (whole fleet)', 'home below 20 %', 'lowest at home, %', 'runs with a broken rule'], rows)
        f = OUT+'phase5_mixed_501_525_old_rules.csv'; before = {(num(r['seed']), r['policy']): {k: num(v) for k, v in r.items() if k not in ('load', 'policy', 'what')} for r in csv.DictReader(open(f))}; same = [(before[r['seed'], r['policy']], r) for r in a if (r['seed'], r['policy']) in before]
        if same:
            one = lambda k: spread(np.array([np.mean([y[k]-x[k] for x, y in same if y['seed'] == s]) for s in sorted({y['seed'] for _, y in same})]))      # both runs of a stream together count once: they are often the same run
            L += [f'The same {len(same)} runs with the old and the corrected rules (block A, 501 to 525). The interval comes from resampling the streams; the two runs of one stream count as one:', '', *table(['mean per run', 'Phase 5 rules', 'corrected rules', 'change, mean of the streams', '95 % interval'], [[name, f'{np.mean([x[k] for x, _ in same]):.2f}', f'{np.mean([y[k] for _, y in same]):.2f}', f'{s[0]:+.2f}', f'{s[1]:+.2f} to {s[2]:+.2f}'] for k, name in (*SHOW, ('lowest_home_pct', 'lowest battery at home, %')) for s in [one(k)]])]; keep['old_new_mixed'] = {k: one(k) for k, _ in SHOW}
        f = R+'gate1/before/drained_601_640_old_rules.csv'; before = {(num(r['seed']), r['policy']): r for r in csv.DictReader(open(f))} if os.path.exists(f) else {}; both = [(before[r['seed'], r['policy']], r) for r in a if (r['seed'], r['policy']) in before]
        if both:                                                                 # the fresh block, old rules beside the corrected ones: what the drained robot does afterwards
            fine = [(x, y) for x, y in both if not x['broken_down_at_s'] and num(x['asked_after'])], [(x, y) for x, y in both if not y['x_broken_down_at_s'] and y['x_asked_after']]; n = lambda v: f'{sum(v):.0f}'
            diff = lambda i, j: spread(np.array([np.mean([y[j]-num(x[i]) for x, y in both if y['seed'] == s]) for s in sorted({y['seed'] for _, y in both})])); keep['old_new_b'] = {'runs': len(both), 'old': {'asked': len(fine[0]), 'worked': sum(num(x['done_after']) > 0 for x, _ in fine[0]), 'charges': sum(num(x['recharges']) for x, _ in both), 'full': sum(num(x['recharges_when_full']) for x, _ in both)}, 'new': {'asked': len(fine[1]), 'worked': sum(y['x_done_after'] > 0 for _, y in fine[1]), 'charges': sum(y['x_recharges'] for _, y in both), 'full': sum(y['x_recharges_when_full'] for _, y in both)}, 'mean_took_s': diff('mean_took_s', 'mean_took_s'), 'end_s': diff('end_s', 'end_s')}; k = keep['old_new_b']
            L += [f'The same {len(both)} fresh runs with the old and the corrected rules (block B):', '', *table(['', 'Phase 5 rules', 'corrected rules', 'change, mean of the streams', '95 % interval'], [
                ['drained robot asked again after the drain (and not out of order for another reason), runs', k['old']['asked'], k['new']['asked'], '', ''], ['of these: it did a task again', k['old']['worked'], k['new']['worked'], '', ''], ['recharges of the drained robot, all runs', f"{k['old']['charges']:.0f}", f"{k['new']['charges']:.0f}", '', ''], ['of these with 80 % or more', f"{k['old']['full']:.0f}", f"{k['new']['full']:.0f}", '', ''],
                *([name, f'{np.mean([num(x[i]) for x, _ in both]):.1f}', f'{np.mean([y[i] for _, y in both]):.1f}', f'{q[0]:+.1f}', f'{q[1]:+.1f} to {q[2]:+.1f}'] for i, name in (('mean_took_s', 'mean time to done, s'), ('end_s', 'until the last robot is home, s'), ('lowest_home_pct', 'lowest battery at home, %')) for q in [diff(i, i)])])]
    rows = tracking(allG)
    if rows:
        L += ['## The four controllers in these Gazebo runs', '', 'Forward lane driving only. All four drive through the same shared code; they differ in the steering law. Which robot drives which way depends on the auction, so this is no fair race between controllers.', '', *table(['controller', 'winner by', 'trips', 'driven, m', 'lateral error rms, cm', 'largest, cm', 'heading error rms, deg', 'worst stop, cm off', 'goals reached'], rows)]; keep['controllers'] = rows
    text = 'Point robots, cost minus nearest: '+'; '.join(said) if said else ''; L[4:4] = [f'**In short.** {text}.', ''] if said else []
    open(OUT+'table.md', 'w').write('\n'.join(L)+'\n'); json.dump({'text': text, **keep}, open(OUT+'summary.json', 'w'), indent=1); print('\n'.join(L))
