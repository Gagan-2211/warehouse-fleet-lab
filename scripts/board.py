#!/usr/bin/env python3
"""What the hub knew at a given moment, read from the files it writes while running (events.jsonl, states.jsonl). The film panel and the live dashboard both show exactly this.
usage: board.py RUN_DIR [SECONDS]   prints it as text"""
import bisect
import collections
import json
import os
import sys

NAME = {'pure_pursuit': 'Pure Pursuit', 'stanley': 'Stanley', 'lqr': 'LQR', 'mpc': 'MPC'}
PARTS = [('travel', 'Travel'), ('completion', 'Service + way home'), ('waiting', 'Waiting'), ('tracking', 'Tracking error'), ('energy', 'Energy'), ('battery', 'Low battery')]
OVER = 'DONE', 'FAILED', 'CANCELLED'
SAYS = {'READY': 'Hub: all robots are ready', 'AWARD': '{task} goes to {robot}, bids: {bids}', 'NOBODY': 'Nobody can take {task} now', 'SKIP': '{robot} is passed over for {task}: {why}', 'WITHDRAWN': '{task} is taken back from {robot}: {why}', 'START': '{robot} drives to {station} for {task}',
        'CANNOT': '{robot} cannot finish {task}: {why}', 'LOW': '{robot} wants to hand over {task}: {why}', 'REQUEUE': '{task} is open again: {why}', 'REOPENED': '{task} is open again: {why}', 'UNREACHABLE': '{task} is put aside ({code}): {why}', 'FAILED': '{task} has failed: {why}', 'CANCELLED': '{task} is cancelled',
        'DOCKED': '{robot} is docked at {station}', 'DOCK FAILED': '{robot} could not dock at {station}: {why}', 'DOCK STOPPED': '{robot} stopped docking at {station}: {why}', 'LOADED': '{robot} has {load} on its deck, weighed {kg} kg', 'PLACED': '{robot} has set down {load} at {at}', 'LOAD REFUSED': 'The books refuse a message of {robot} about {load}: {why}', 'LOAD LOST': '{load} is lost at {place}: {why}',
        'JOINT WORK': '{robot} and {helper} work together on {task}', 'HAZARD': '{kind} at {place}: {state} (source: {source})', 'REROUTE': '{robot} gets another way: {why}', 'NO REROUTE': '{robot} gets no other way: {why}', 'SHELTER': '{robot} waits off the lanes at {place}', 'CHARGE': '{robot} charges in bay {bay}, battery {pct} %', 'CHARGED': '{robot} is charged, battery {pct} %',
        'DISABLED': '{robot} cannot drive any more at {place}: {cause}', 'COUPLED': '{robot} has coupled to {other}', 'TOW BROKE': '{robot} has lost {other} while towing: {why}', 'REPAIR': '{robot} is in repair', 'CHECK FAILED': '{robot} has failed its test drive', 'HEALTHY': '{robot} is fit for work again', 'FAULT': '{robot} is out of service: {cause}', 'ABANDONED': '{robot} stays where it is: {why}', 'END': 'The run ends: {result}'}      # the log's own words; what is not in this list is not shown
WORD = {'QUEUED': 'waiting', 'AUCTION': 'in auction', 'AWARDED': 'awarded', 'ASSIGNED': 'awarded', 'UNDER WAY': 'on the way', 'IN SERVICE': 'in service', 'DONE': 'done', 'FAILED': 'failed', 'CANCELLED': 'cancelled', 'UNREACHABLE': 'no open road', 'PLANNED': 'planned'}


def rule(a, w):
    """Why w won, in words, and the robots with better bids that could not be used, for instance because they cannot leave their bays."""
    key = 'total' if a['policy'] == 'cost' else 'distance_m'; ahead = sorted((b[key], k) for k, b in a['bids'].items() if w in a['bids'] and k in a['out'] and b[key] < a['bids'][w][key])
    return ('lowest total cost' if a['policy'] == 'cost' else 'shortest way')+' of those that can go now'*bool(ahead), [k for _, k in ahead]


def why(a, kept=()):
    """Why the winner won, against the best other robot that could go, and which parts of the cost decided it. Comes from the bids alone. kept: robots reserved as the second one for the same task."""
    w, bids, cost = a['winner'], a['bids'], a['policy'] == 'cost'; key = 'total' if cost else 'distance_m'
    if w not in bids:
        return ''
    end = ''.join(f' {k} is kept for it as the second robot.' for k in kept); rest = sorted((b[key], k) for k, b in bids.items() if k != w and k not in a['out'] and k not in kept)
    if not rest:
        return f'No other robot with a bid could go.{end}'
    (v, k), mine = rest[0], bids[w][key]; both = f'{v:.2f} points against {mine:.2f}' if cost else f'{v:.0f} m of way against {mine:.0f} m'
    if v < mine:
        return f'{k} asked for less ({both}) and was not chosen; the log gives no reason.{end}'
    if not cost:
        return f'Next is {k}: {both}. Only the way counts under this rule.{end}'
    d = sorted(((bids[k]['parts'][p]-bids[w]['parts'][p], name.lower()) for p, name in PARTS), reverse=True); less = [f'{n} ({x:.2f})' for x, n in d if x >= .01]; more = [f'{n} ({-x:.2f})' for x, n in d[::-1] if x <= -.01]
    return f'Next is {k}: {both}.'+(f" {w} is cheaper in {', '.join(less)}" if less else '')+(f"{', but' if less else f' {w} is'} dearer in {', '.join(more)}" if more else '')+'.'*bool(less or more)+end


def says(e):
    """One line of the log as a sentence, or None if it is no decision. A field that the log does not have appears as ?."""
    x = e['event']; g = lambda k: e.get(k, '?')
    if x == 'TASK':
        return f"New task {g('task')}: "+(f"{e['load']} from {g('station')} to {g('to')}" if e.get('load') else f"{str(g('kind')).replace('_', ' ')} at {g('station')}")
    if x == 'ANNOUNCE':
        return f"Hub asks who can take {g('task')}" if g('type') == 'normal' else f"{g('by')} asks the others: who can "+{'handover': f"take over {g('task')}?", 'assist': f"help with {g('task')}?", 'recovery': 'tow it to the repair bay?'}.get(g('type'), f"take {g('task')}?")
    if x == 'OWNER':
        return f"{e['robot']} takes over {g('task')} ({e['why']})" if e['robot'] and e.get('why') in ('handover', 'assist') else None
    if x == 'DONE':
        return f"{e['robot']} has finished {g('task')}"+', too late'*bool(e.get('late'))
    if x in ('HANDLING', 'HANDLING FAILED'):
        do = {'take': 'take', 'set': 'set down'}.get(g('what'), '?'); return f"{e['robot']} could not {do} {g('load')} at {g('at')}: {g('why')}" if x != 'HANDLING' else f"{e['robot']} starts to {do} {g('load')} at {g('at')}"
    return SAYS[x].format_map(collections.defaultdict(lambda: '?', {k: str(v).replace('_', ' ') if k == 'kind' else v for k, v in e.items()})) if x in SAYS else None


def loads(ev, tasks):
    """Where every load is, from what the robots and the hub have written: a place, a robot, or lost."""
    out = {}
    for e in ev:
        x, p = e['event'], e.get('load')
        if x == 'LOADS':
            out = {k: {'id': k, 'place': at, 'robot': '', 'by': '', 'state': 'stands on the rails', 'before': (at, '')} for k, at in e['at'].items()}
        if not isinstance(p, str) or p not in out or x == 'TASK':
            continue
        q = out[p]
        if x == 'HANDLING':
            q.update(by=e['robot'], state='is being taken' if e['what'] == 'take' else 'is being set down')
        elif x in ('LOADED', 'PLACED'):
            q['before'] = q['place'], q['robot']; q.update(by='', **({'place': '', 'robot': e['robot'], 'state': 'on the robot'} if x == 'LOADED' else {'place': e['at'], 'robot': '', 'state': 'set down, not confirmed yet'}))
        elif x == 'HANDLING FAILED':
            q.update(by='', state='handling failed: '+e['why'])
        elif x == 'LOAD REFUSED':
            q['place'], q['robot'] = q['before']; q.update(by='', state='the books refuse the last message: '+e['why'])
        elif x == 'LOAD LOST':
            q.update(by='', robot='', place=str(e['place']), state='lost, a person has to come')
        elif x == 'DONE':
            q['state'] = 'delivered, confirmed by the rails'
    for q in out.values():
        del q['before']; todo = sorted((not n['robot'], i, n) for i, n in enumerate(tasks.values()) if n['load'] == q['id'] and n['state'] not in OVER); q.update(task=todo[0][2]['id'] if todo else '', to=todo[0][2]['to'] if todo else '')
    return list(out.values())


def ails(w):
    """The battery fault a robot reports, short: [extra watts now, watts more when driving, does the meter answer?]"""
    return '' if not w else 'no reading' if not w[2] else f'+{w[0]:.0f} W' if w[0] >= 15 else f'+{w[1]:.0f} W driving' if w[1] >= 15 else ''


class Board:
    def __init__(self, run):
        self.run = run; self.ev, self.st = [], []; self.files = {}; self.scene = json.load(open(run+'/scenario.json')); self.law = {k: NAME.get(c['controller'], c['controller']) for k, c in json.load(open(run+'/controllers.json')).items()}; self.read()

    def read(self):
        """Take in the lines written since the last look; half-written ones wait."""
        for name, rows in (('events.jsonl', self.ev), ('states.jsonl', self.st)):
            if name not in self.files and os.path.exists(f'{self.run}/{name}'):
                self.files[name] = [open(f'{self.run}/{name}'), '']
            if name in self.files:
                f = self.files[name]; f[1] += f[0].read(); *lines, f[1] = f[1].split('\n'); rows += [json.loads(ln) for ln in lines if ln]

    def at(self, t=None):
        ev = self.ev if t is None else self.ev[:bisect.bisect_right([e['t'] for e in self.ev], t+1e-6)]; i = len(self.st) if t is None else bisect.bisect_right([s['t'] for s in self.st], t); s = self.st[i-1] if i else {'t': 0, 'robots': {}, 'tasks': {}, 'closed': []}; t0 = next((e['t'] for e in ev if e['event'] == 'READY'), None)
        now = (t if t is not None else max([s['t']]+[e['t'] for e in ev[-1:]]))-(t0 if t0 is not None else 0); due = {q['id']: q['due'] for q in self.scene['tasks']}; tasks, robots = {}, {}
        for e in ev:                                                             # task states straight from the decisions, so that they are never half a second behind
            q = e.get('task')
            if e['event'] == 'OWNER' and q in tasks:
                tasks[q]['robot'] = e['robot']; tasks[q]['state'] = 'AWARDED' if e['robot'] else 'QUEUED'
            elif e['event'] == 'TASK':
                tasks[q] = {'id': q, 'station': e['station'], 'kind': e['kind'].replace('_', ' '), 'priority': e['priority'], 'due': due.get(q), 'state': 'QUEUED', 'robot': '', 'load': e.get('load') or '', 'to': e.get('to') or '', 'code': ''}
            elif q in tasks and e['event'] in ('AWARD', 'START', 'ARRIVED', 'DONE', 'FAILED', 'CANCELLED', 'REQUEUE', 'WITHDRAWN', 'ANNOUNCE', 'NOBODY', 'UNREACHABLE', 'REOPENED', 'LOADED') and e.get('type', 'normal') == 'normal':
                if e['event'] in ('START', 'ARRIVED', 'LOADED') and tasks[q]['state'] in ('CANCELLED', 'FAILED', 'DONE'):
                    continue
                tasks[q]['state'] = {'AWARD': 'AWARDED', 'START': 'UNDER WAY', 'ARRIVED': 'IN SERVICE', 'REQUEUE': 'QUEUED', 'WITHDRAWN': 'AUCTION', 'ANNOUNCE': 'AUCTION', 'NOBODY': 'QUEUED', 'REOPENED': 'QUEUED', 'LOADED': 'UNDER WAY'}.get(e['event'], e['event']); tasks[q]['code'] = e.get('code') or ''
                if e['event'] == 'AWARD':
                    tasks[q]['robot'] = e['robot']
                elif tasks[q]['state'] in ('QUEUED', 'AUCTION'):
                    tasks[q]['robot'] = ''
        cargo = loads(ev, tasks)
        for k in sorted(self.scene['battery']):
            b = s['robots'].get(k, {}); state = b.get('state') or 'IDLE'
            for e in ev[-60:]:                                                   # the same for the robots' states
                if e['robot'] == k and e['t'] > s['t']-.6 and e['event'] in ('ACCEPT', 'START', 'SERVED', 'SKIPPED', 'HOME', 'CHARGE', 'CHARGED', 'FAULT', 'DISABLED', 'COUPLED', 'REPAIR', 'CHECK', 'HEALTHY'):
                    state = {'ACCEPT': 'RESERVED', 'START': 'BUSY', 'SERVED': 'RETURNING', 'SKIPPED': 'RETURNING', 'HOME': 'IDLE', 'CHARGE': 'CHARGING', 'CHARGED': 'IDLE', 'FAULT': 'FAULT', 'DISABLED': 'DISABLED', 'COUPLED': 'TOWING', 'REPAIR': 'REPAIR', 'CHECK': 'CHECK', 'HEALTHY': 'RETURNING'}[e['event']]
            robots[k] = {'controller': self.law[k], 'state': state, 'pct': b.get('pct', self.scene['battery'][k]), 'task': b.get('task') or '', 'station': tasks[b['task']]['station'] if b.get('task') in tasks else '', 'waits': bool(b.get('waits')), 'load': ails(b.get('load')), 'cargo': next((p['id'] for p in cargo if p['robot'] == k), ''), 'hand': next((p['id'] for p in cargo if p['by'] == k), ''),
                         'refuge': next((e['place'] if e['event'] == 'SHELTER' else '' for e in reversed(ev) if e['robot'] == k and e['event'] in ('SHELTER', 'LEAVES SHELTER', 'HOME', 'FAULT', 'DISABLED')), '')}
        a = next((e for e in reversed(ev) if e['event'] == 'ANNOUNCE'), None); auction = None
        if a:
            mine = [e for e in ev if e.get('auction') == a['auction']]; auction = {'id': a['auction'], 'task': a['task'], 'station': a['station'], 'type': a['type'], 'by': a.get('by'), 'kind': a.get('kind', a['type']).replace('_', ' '), 'since_s': round(now+(t0 or 0)-a['t'], 1), 'bids': {e['robot']: {'total': e['total'], 'parts': e['parts'], 'distance_m': e['distance_m'], 'eta_s': e['eta_s']} for e in mine if e['event'] == 'BID'},
                                                                                  'passes': {e['robot']: e['reason'] for e in mine if e['event'] == 'PASS'}, 'out': {e['robot']: e['why'] for e in mine if e['event'] in ('SKIP', 'WITHDRAWN')}, 'winner': next((e['robot'] for e in reversed(mine) if e['event'] == 'AWARD'), None), 'policy': self.scene['policy'] if a['type'] == 'normal' else 'cost', 'nobody': any(e['event'] == 'NOBODY' for e in mine)}
            if auction['winner'] in auction['out']:
                auction['winner'] = None
            auction['rule'] = rule(auction, auction['winner'])[0]; auction['why'] = why(auction, [e['robot'] for e in mine if e['event'] == 'KEPT'])
        won = [{'auction': e['auction'], 'task': e['task'], 'station': e['station'], 'robot': e['robot'], 'value': e['value'], 'bids': e['bids'], 'nearest': e['robot'] == min((b['distance_m'], b['robot']) for b in ev if b['event'] == 'BID' and b['auction'] == e['auction'])[1]} for e in ev if e['event'] == 'AWARD' and e.get('type', 'normal') == 'normal']
        n = lambda *w: sum(q['state'] in w for q in tasks.values()); done = [e for e in ev if e['event'] == 'DONE' and e['task'] in due]
        log = []
        for e in reversed(ev):
            if len(log) < 14 and (text := says(e)):
                log.append({'t': round(e['t']-(t0 or 0), 1), 'text': text})
        return {'loads': cargo, 'log': log, 'clock_s': round(max(0, now), 1), 'title': self.scene['title'], 'policy': self.scene['policy'], 'robots': robots, 'tasks': list(tasks.values()), 'auction': auction, 'closed': s['closed'], 'won': won[::-1], 'ended': any(e['event'] == 'END' for e in ev),
                'kpi': {'done': len(done), 'waiting': n('QUEUED', 'AUCTION'), 'under way': n('AWARDED', 'ASSIGNED', 'UNDER WAY', 'IN SERVICE'), 'cancelled': n('CANCELLED'), 'failed': n('FAILED'), 'late': sum(e['late'] for e in done), 'mean completion s': round(sum(e['took_s'] for e in done)/len(done)) if done else None,
                        'auctions': sum(e['event'] == 'ANNOUNCE' for e in ev), 'handovers': sum(e['event'] == 'OWNER' and e['why'] == 'handover' for e in ev), 'helpers': sum(e['event'] == 'OWNER' and e['why'] == 'assist' for e in ev), 'repaired': sum(e['event'] == 'HEALTHY' for e in ev), 'left out: battery': sum(e['event'] == 'PASS' and e['code'] == 'battery' for e in ev), 'recharges': sum(e['event'] == 'CHARGED' for e in ev)}}


if __name__ == '__main__':
    b = Board(sys.argv[1]); t0 = next(e['t'] for e in b.ev if e['event'] == 'READY'); print(json.dumps(b.at(t0+float(sys.argv[2]) if len(sys.argv) > 2 else None), indent=1))
