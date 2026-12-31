#!/usr/bin/env python3
"""One auction on one page, readable at leisure: who asked for what, what each of the robots answered and why, how the winner was found, who told whom, and the map. Everything comes from the files of a run; nothing is made up.
usage: card.py RUN_DIR                      lists the auctions of a run
       card.py RUN_DIR AUCTION OUT.png      draws one of them (AUCTION: 3, R04-H1, ..)
       card.py RUN_DIR --all OUT_DIR        draws all of them
       card.py RUN_DIR --check              compares every card with the raw log: eight answers, sums, winner"""
import functools
import json
import math
import os
import sys

import yaml

from board import NAME, PARTS, rule
from routes import D, LANES, ROOT, keyed, route

CFG = yaml.safe_load(open(ROOT+'/config/fleet.yaml')); HUBCFG = yaml.safe_load(open(ROOT+'/config/hub.yaml')); RESERVE = HUBCFG['battery']['reserve_pct']
BACK, INK, SOFT, LINE = (25, 25, 25), (239, 239, 239), (160, 160, 160), (58, 58, 58); HUE = [tuple(int(h[i:i+2], 16) for i in (0, 2, 4)) for h in ('338ced', 'e76624', '00a888', 'd28e05', 'e24d8b', '0aac23')]      # one fixed colour per part of the cost, as in the film panel
KIND = {'normal': 'TASK AUCTION', 'handover': 'HANDOVER AUCTION', 'assist': 'HELPER AUCTION', 'recovery': 'RECOVERY AUCTION'}
ABOUT = {'normal': 'The hub announces a task to all robots', 'handover': 'A robot cannot finish its task and asks the others directly to take over what is left', 'assist': 'A robot needs a second robot with another skill and asks the others directly', 'recovery': 'A robot cannot drive any more and asks the others directly to tow it to the repair bay'}


@functools.lru_cache(None)
def font(size, bold=False):
    from PIL import ImageFont
    return ImageFont.truetype(f"/usr/share/fonts/truetype/dejavu/DejaVuSans{'-Bold' if bold else ''}.ttf", size)


def fit(d, text, f, width):
    while d.textlength(text, font=f) > width:
        text = text[:-2].rstrip()+'…'
    return text


def wrap(d, text, f, width, lines=2):
    out, now = [], ''
    for w in text.split():
        if d.textlength(f'{now} {w}', font=f) > width and now:
            out.append(now); now = w
        else:
            now = f'{now} {w}'.strip()
    out.append(now); return out[:lines-1]+[fit(d, ' '.join(out[lines-1:]), f, width)] if len(out) > lines else out


def chip(d, x, y, k, w=62, h=32, size=20):
    c = CFG['robots'][k]['colour']; d.rounded_rectangle((x, y, x+w, y+h), 7, fill=tuple(c)); d.text((x+w/2, y+h/2), k, font=font(size, True), fill=(20, 20, 20) if sum(c) > 420 else (255, 255, 255), anchor='mm')


class Run:
    def __init__(self, d):
        rows = lambda f: [json.loads(ln) for ln in open(f'{d}/{f}') if ln.endswith('\n')] if os.path.exists(f'{d}/{f}') else []; self.dir = d; self.ev = rows('events.jsonl'); self.st = rows('states.jsonl'); self.t0 = next((e['t'] for e in self.ev if e['event'] == 'READY'), 0.0); self.law = {k: NAME.get(c['controller'], c['controller']) for k, c in json.load(open(d+'/controllers.json')).items()}; self.names = sorted(self.law)
        self.mail = sorted((m for k in self.names for m in rows(f'peers_{k}.jsonl')), key=lambda m: (m['at'], {'HELP': 0, 'OFFER': 1, 'DECLINE': 1, 'CHOSEN': 2}.get(m['what'], 3)))      # times are logged to 0.1 s: question before answer

    def auctions(self):
        """Everything the log says about each auction, put together."""
        out = {}
        for i, e in enumerate(self.ev):
            a = out.get(e.get('auction') if e['event'] != 'OWNER' else e.get('corr'))
            if e['event'] == 'ANNOUNCE':
                out[e['auction']] = {'id': e['auction'], 'type': e['type'], 'by': e.get('by'), 't': e['t'], 'ask': e, 'bids': {}, 'passes': {}, 'out': {}, 'award': None, 'owner': None, 'accept': None, 'nobody': None, 'end': e['t'], 'policy': 'cost'}
            elif a:
                k = e['robot']; a['end'] = max(a['end'], e['t']) if e['event'] in ('AWARD', 'NOBODY', 'WITHDRAWN', 'ACCEPT') else a['end']
                if e['event'] == 'BID':
                    a['bids'][k] = e
                elif e['event'] == 'PASS':
                    a['passes'][k] = e
                elif e['event'] in ('SKIP', 'WITHDRAWN', 'REFUSED'):
                    a['out'][k] = e['why']
                elif e['event'] == 'AWARD':
                    a['award'] = e; a['policy'] = e['policy']
                elif e['event'] in ('OWNER', 'ACCEPT', 'NOBODY'):
                    a[e['event'].lower()] = e
        for a in out.values():
            if a['award'] and a['award']['robot'] in a['out']:
                a['award'] = None
            if a['type'] == 'normal' and a['award']:
                a['owner'] = next((e for e in self.ev if e['event'] == 'OWNER' and e['task'] == a['award']['task'] and e['t'] >= a['award']['t']), None)
        return out


def sheet(d, run, a, box):
    """The map: lanes, stations, known hazards, all robots, the winner's way. box: x0, y0, x1, y1 in the picture."""
    x0, y0, x1, y1 = box; s = min((x1-x0)/40, (y1-y0)/28); P = lambda x, y: (x0+x*s, y1-y*s); st = next((q for q in reversed(run.st) if q['t'] <= a['end']+.6), None); d.rectangle((*P(0, 28), *P(40, 0)), outline=LINE)
    for p, q in LANES.values():
        d.line((*P(*p[:2]), *P(*q[:2])), fill=(74, 74, 74), width=2)
    for z in D['stations']:
        x, y = z.get('pose', z.get('work', z.get('xy', [0, 0])))[:2] if isinstance(z.get('pose', z.get('work', z.get('xy', None))), (list, tuple)) else (0, 0)
        if x or y:
            d.rectangle((*P(x-.25, y+.25), *P(x+.25, y-.25)), outline=(110, 110, 110))
    w = a['award'] and a['award']['robot']; key = next((e['key'] for e in run.ev if e['event'] == 'START' and e['robot'] == w and e['t'] >= a['award']['t']), None) if w else None
    if key:
        r = route(*keyed(key)); n = r.stops[0][0] if r.stops else r.last; pts = [P(*p) for p in r.xy[::4]]; d.line([c for p in pts[n//4:] for c in p], fill=(120, 120, 120), width=3); d.line([c for p in pts[:n//4+1] for c in p], fill=INK, width=5); d.ellipse((*(v-7 for v in P(*r.xy[n])), *(v+7 for v in P(*r.xy[n]))), outline=INK, width=3)
    for h in (st or {}).get('hazards', []):
        b = h['box']; c = P((b[0]+b[2])/2, (b[1]+b[3])/2); d.line((c[0]-9, c[1]-9, c[0]+9, c[1]+9), fill=(227, 73, 72), width=4); d.line((c[0]-9, c[1]+9, c[0]+9, c[1]-9), fill=(227, 73, 72), width=4); d.text((c[0]+12, c[1]-10), h['id'], font=font(15, True), fill=INK)
    for k, b in (st or {}).get('robots', {}).items():
        if b.get('at'):
            c = P(*b['at'][:2]); q = CFG['robots'][k]['colour']; d.ellipse((c[0]-12, c[1]-12, c[0]+12, c[1]+12), fill=tuple(q), outline=BACK, width=2); d.text(c, k[2], font=font(15, True), fill=(20, 20, 20) if sum(q) > 420 else (255, 255, 255), anchor='mm')
    d.text((x0, y1+8), 'white: the winner\'s way there, grey: its way home; red cross: known hazard' if key else 'red cross: known hazard', font=font(15), fill=SOFT)


def story(run, a):
    """Messages and decisions of this auction in the order they happened, as short lines."""
    t = lambda x: f"{x-run.t0:7.1f} s  "; out = []; q = a['ask']
    if a['type'] == 'normal':
        out.append(t(a['t'])+f"hub → all robots: {q['task']} at {q['station']}, {q['service_s']:.0f} s of work, attempt {q['round']}"); late = [e['t'] for e in [*a['bids'].values(), *a['passes'].values()]]; out.append(t(max(late, default=a['t']))+f"robots → hub: {len(a['bids'])} bid{'s'*(len(a['bids']) != 1)}, {len(a['passes'])} without a bid")
    else:
        mine = [m for m in run.mail if m['corr'] == a['id'] and m['how'] in ('sent', 'repeated')]; asked = [m for m in mine if m['what'] == 'HELP' and m['how'] == 'sent']
        for what, text in (('HELP', '{f} → {n} robots: asks for help'), ('OFFER', '{s} → {o}: OFFER'), ('DECLINE', '{s} → {o}: DECLINE')):
            m = [x for x in mine if x['what'] == what and x['how'] == 'sent']
            if m:
                out.append(t(m[0]['at'])+text.format(f=a['by'], n=len(asked), s=' '.join(sorted({x['from'] for x in m})), o=a['by']))
        for m in mine:
            if m['what'] in ('CHOSEN', 'AGREED', 'SORRY') and m['how'] == 'sent':
                out.append(t(m['at'])+f"{m['from']} → {m['to']}: {m['what']}")
        again = sum(m['how'] == 'repeated' for m in mine)
        if again:
            out.append(f'            {again} messages had to be repeated')
    if a['award'] and a['type'] == 'normal':
        out.append(t(a['award']['t'])+f"hub → {a['award']['robot']}: award")
    if a['owner']:
        o = a['owner']; out.append(t(o['t'])+f"hub: {o['task']} belongs to {o['robot']} from now on"+(f", before {o['was']}" if o['was'] else '')+f" (version {o['version']}"+(f", {o['left_s']:.0f} s of work left)" if a['type'] in ('handover', 'normal') else ')'))
    if a['accept']:
        out.append(t(a['accept']['t'])+f"{a['accept']['robot']} → hub: accepted")
    if a['nobody']:
        out.append(t(a['nobody']['t'])+('no robot can do it'+(f"; again {a['nobody']['again']}" if a['nobody'].get('again') else '')))
    return out


def card(run, a):
    from PIL import Image, ImageDraw
    im = Image.new('RGB', (1920, 1080), BACK); d = ImageDraw.Draw(im); q = a['ask']; w = a['award'] and a['award']['robot']
    d.text((40, 26), KIND[a['type']], font=font(38, True), fill=INK); x = 60+d.textlength(KIND[a['type']], font=font(38, True)); what = {'normal': f"{q['task']} at {q['station']}", 'handover': f"rest of {q['task']} at {q['station']}", 'assist': f"second robot at {q['station']} for {q['task'].split('+')[0]}", 'recovery': f"tow {a['by']} from {q.get('place')} to the repair bay"}[a['type']]
    d.text((x, 32), f"{a['id']}:  {what}", font=font(31), fill=INK); d.text((1880, 30), f"{a['t']-run.t0:.1f} s simulated", font=font(24), fill=INK, anchor='ra'); d.text((1880, 62), 'card shown longer than it took; the simulation did not wait', font=font(16), fill=SOFT, anchor='ra')
    why = f" Reason: {q['why']}." if q.get('why') and a['type'] != 'assist' else f" {q['why']}." if q.get('why') else ''; more = f" {q['service_s']:.0f} s of work left, {q.get('served_s', 0):.0f} s done." if a['type'] == 'handover' else f" Needs: {q['needs']}; {q['joint_s']:.0f} s together." if a['type'] == 'assist' else f" Work: {q['service_s']:.0f} s." if a['type'] == 'normal' else ''
    d.text((40, 82), fit(d, ABOUT[a['type']]+'.'+why+more, font(20), 1500), font=font(20), fill=SOFT); d.line((40, 116, 1880, 116), fill=LINE)
    left, wide, right = 270, 640, 1270; y = 130; d.text((40, y), 'robot', font=font(17), fill=SOFT); x = left                       # head of the table with the legend
    for (_, name), c in zip(PARTS, HUE):
        d.rounded_rectangle((x, y+3, x+14, y+17), 3, fill=c); d.text((x+18, y+1), name, font=font(14), fill=SOFT); x += 18+d.textlength(name, font=font(14))+10
    for tx, name in ((980, 'cost'), (1056, 'way'), (1150, 'there in'), (right, 'battery')):
        d.text((tx, y), name, font=font(17), fill=SOFT, anchor='ra')
    y += 32; row = 90; top = max([b['total'] for b in a['bids'].values()]+[1e-6])
    for k in run.names:
        if k == w:
            d.rounded_rectangle((32, y-2, right+8, y+row-8), 8, outline=INK, width=2)
        chip(d, 42, y+4, k); d.text((114, y+9), run.law[k], font=font(18), fill=SOFT); b, p = a['bids'].get(k), a['passes'].get(k)
        if b:
            x = left
            for (part, _), c in zip(PARTS, HUE):
                n = b['parts'][part]/top*(wide-10)
                if n >= 3:
                    d.rectangle((x, y+6, x+n-2, y+36), fill=c)
                    if n > 44:
                        d.text((x+n/2-1, y+21), f"{b['parts'][part]:.2f}", font=font(16, True), fill=(255, 255, 255), anchor='mm')
                x += n
            r = b['raw']; d.text((980, y+8), f"{b['total']:.2f}", font=font(21, True), fill=INK, anchor='ra'); d.text((1056, y+9), f"{b['distance_m']:.0f} m", font=font(18, a['policy'] == 'nearest'), fill=INK, anchor='ra'); d.text((1150, y+9), f"{b['eta_s']:.0f} s", font=font(18), fill=INK, anchor='ra'); d.text((right, y+9), f"{r['before_pct']:.0f} → {r['after_pct']:.0f} %", font=font(18), fill=INK, anchor='ra')
            note = 'wins: '+rule(a, w)[0] if k == w else f"not taken: {a['out'][k]}" if k in a['out'] else 'could do it'; d.text((left, y+46), fit(d, note, font(19, k == w), 640), font=font(19, k == w), fill=INK if k == w else SOFT); d.text((right, y+48), f"waits {r['waiting_s']:.0f} s, at worst {r['worst_wait_s']:.0f} s → {r['worst_pct']:.0f} %", font=font(16), fill=SOFT, anchor='ra')
        elif k == a['by']:
            d.text((left, y+8), {'handover': 'asks: hands its task over', 'assist': 'asks: works at the station next to it', 'recovery': 'asks: cannot drive'}[a['type']]+(f", battery {q['pct']:.0f} %" if q.get('pct') is not None else ''), font=font(19, True), fill=INK)
        elif p:
            for i, ln in enumerate(wrap(d, 'no bid: '+p['reason'], font(20), right-left-8)):
                d.text((left, y+8+30*i), ln, font=font(20), fill=SOFT)
        else:
            d.text((left, y+8), 'no answer in the log', font=font(18), fill=SOFT)
        y += row; d.line((40, y-6, right, y-6), fill=(42, 42, 42))
    y += 10; second = sorted((b['total'] if a['policy'] == 'cost' else b['distance_m'], k) for k, b in a['bids'].items() if k != w and k not in a['out']); unit = '' if a['policy'] == 'cost' else ' m'
    ahead = rule(a, w)[1] if w else []; head = f"{w} ({run.law[w]}) gets it with {a['award']['value']:.2f}{unit}: {rule(a, w)[0]}"+(f", next best {second[0][1]} with {second[0][0]:.2f}{unit}" if second else ', the only bid') if w else 'No robot can take it now' if a['nobody'] else 'Not decided'
    for ln in wrap(d, head, font(26, True), right-40):
        d.text((40, y), ln, font=font(26, True), fill=INK); y += 34
    y += 6
    note = f"Every bid keeps {RESERVE} % battery at home even if the robot has to wait as long as it hardly ever does (forecast, simulated battery)." if a['bids'] else {'normal': 'The task stays in the list and is announced again.', 'handover': 'What is left goes back into the hub\'s list as one record.', 'assist': 'The robot asks again.', 'recovery': 'The robot stays where it is; its place remains marked as a hazard for everybody.'}[a['type']]
    for ln in wrap(d, (f"Better, but could not go: {', '.join(ahead)}. " if ahead else '')+note, font(17), right-40):
        d.text((40, y), ln, font=font(17), fill=SOFT); y += 24
    sheet(d, run, a, (1320, 140, 1880, 532)); y = 578; d.text((1320, y), 'Who said what', font=font(20, True), fill=INK); y += 34
    for ln in story(run, a):
        for i, part in enumerate(wrap(d, ln, font(16), 560, 3)):
            d.text((1320+(76 if i else 0), y), part, font=font(16), fill=INK if '→' in ln or 'belongs' in ln else SOFT); y += 25
        y += 5
        if y > 1040:
            break
    return im


def check(run):
    """Does every card say what the log says? Recomputes sums and winners from the raw lines."""
    from market import points
    bad, n = [], {'awarded': 0, 'nobody': 0}
    for i, a in run.auctions().items():
        who = set(a['bids']) | set(a['passes']) | ({a['by']} if a['by'] else set())
        if who != set(run.names) and a['end'] > a['t']:
            bad.append(f'auction {i}: no row for {sorted(set(run.names)-who)}')
        for k, b in a['bids'].items():
            if abs(sum(points(b['raw']).values())-b['total']) > 2e-3 or abs(sum(b['parts'].values())-b['total']) > 2e-3:
                bad.append(f'auction {i}: the bars of {k} do not add up')
        if a['award']:
            best = min((b['total'] if a['policy'] == 'cost' else b['distance_m'], k) for k, b in a['bids'].items() if k not in a['out'])[1]; n['awarded'] += 1
            if best != a['award']['robot']:
                bad.append(f"auction {i}: winner {a['award']['robot']}, best bid {best}")
        n['nobody'] += bool(a['nobody'])
    return bad, n


if __name__ == '__main__':
    run = Run(sys.argv[1]); al = run.auctions()
    if len(sys.argv) == 2:
        for i, a in al.items():
            print(f"{a['t']-run.t0:7.1f} s  {a['type']:9} {i!s:8} {a['ask']['task']:12} bids {len(a['bids'])}, without {len(a['passes'])}, winner {a['award'] and a['award']['robot']}")
    elif sys.argv[2] == '--check':
        bad, n = check(run); print('PASS' if not bad else 'FAIL', f"{len(al)} cards against the raw log: {n['awarded']} awarded, {n['nobody']} with nobody", *bad, sep='\n  '); sys.exit(bool(bad))
    elif sys.argv[2] == '--all':
        os.makedirs(sys.argv[3], exist_ok=True); [card(run, a).save(f'{sys.argv[3]}/auction_{i}.png') for i, a in al.items()]; print(len(al), 'cards')
    else:
        card(run, al.get(int(sys.argv[2]) if sys.argv[2].isdigit() else sys.argv[2])).save(sys.argv[3])
