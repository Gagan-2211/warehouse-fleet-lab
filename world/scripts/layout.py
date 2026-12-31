"""Loads config/layout.yaml and derives solid footprints and the directed route graph from it."""
import math
import os

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PALLET = (1.2, 0.8, 0.144)
# load kind -> height above the pallet deck
LOAD_H = {'crates': 0.9, 'totes': 0.72, 'wrapped': 1.25, 'quarantine': 0.5, 'empty': 0.72, 'totes_empty': 1.0}
FIXED = {'desk': (0.7, 1.4, 1.1), 'plinth': (0.7, 0.7, 0.45), 'arch': (0.5, 1.3, 1.9), 'forklift': (2.3, 1.1, 2.0), 'bollard': (0.16, 0.16, 1.0)}
CHARGER = (0.35, 0.6, 1.15)                       # depth from the wall, width, height


def load(path=None):
    return yaml.safe_load(open(path or os.path.join(ROOT, 'config', 'layout.yaml')))


def size_of(o):
    """Bounding box (length along local x, along local y, height) of an entry in `objects`."""
    t = o['type']
    if t == 'pallet':
        return PALLET[0], PALLET[1], PALLET[2]+LOAD_H[o['load']]
    if t in ('rail', 'fence'):
        return o['length'], 0.1, 0.9 if t == 'rail' else 1.6
    return tuple(o.get('size') or FIXED[t])


def solids(d):
    """Every solid: (id, type, [x, y, heading deg], (sx, sy, sz)). One box each, standing on the floor."""
    W, H = d['hall']['size']; t = d['hall']['wall_thickness']; h = d['hall']['wall_height']
    out = [('WALL-S', 'wall', [W/2, -t/2, 0], (W+2*t, t, h['south'])), ('WALL-N', 'wall', [W/2, H+t/2, 0], (W+2*t, t, h['north'])),
           ('WALL-W', 'wall', [-t/2, H/2, 0], (t, H, h['west'])), ('WALL-E', 'wall', [W+t/2, H/2, 0], (t, H, h['east']))]
    out += [(r['id'], 'rack', r['at'], tuple(r['size'])) for r in d['racks']]
    out += [(o['id'], o['type'], o['at'], size_of(o)) for o in d['objects']]
    out += [(c['id'], 'charger', [c['work'][0], CHARGER[0]/2+0.05, 90], CHARGER) for c in d['chargers']]
    return out


def corners(at, size, grow=0.0):
    c, s = math.cos(math.radians(at[2])), math.sin(math.radians(at[2])); a, b = size[0]/2+grow, size[1]/2+grow
    return [(at[0]+c*x-s*y, at[1]+s*x+c*y) for x, y in ((-a, -b), (a, -b), (a, b), (-a, b))]


def goals(d):
    """All robot poses by station: id -> dict with approach, work, exit (waiting slots have only approach)."""
    g = {s['id']: s for s in d['chargers']+d['stations']}
    for w in d['waiting']:
        for i, p in enumerate(w['slots'], 1):
            g[f"{w['id']}-{i}"] = {'id': f"{w['id']}-{i}", 'road': w['road'], 'approach': p, 'exit': p}
    return g


def route_graph(d):
    """Directed lane graph. Nodes: {id: [x, y]}. Edges: dicts with from, to, kind, road, length."""
    J, nodes, edges, into, out = d['junctions'], {}, [], {}, {}
    degree = {j: sum(j in (r['from'], r['to']) for r in d['roads']) for j in J}

    def edge(a, b, kind, road=None):
        edges.append({'from': a, 'to': b, 'kind': kind, 'road': road, 'length': round(math.dist(nodes[a], nodes[b]), 3)})
    lanes = {}
    for r in d['roads']:
        (ax, ay), (bx, by) = J[r['from']], J[r['to']]; n = math.hypot(bx-ax, by-ay); ux, uy = (bx-ax)/n, (by-ay)/n
        trim = [0.0 if degree[r[k]] == 1 else min(1.5, 0.35*n) for k in ('from', 'to')]
        for tag in (('F', 'R') if r['rule'] == 'two_way' else ('F',)):
            sgn = 1 if tag == 'F' else -1; off = r['width']/4 if r['rule'] == 'two_way' else 0.0
            rx, ry = uy*sgn*off, -ux*sgn*off                                      # keep right of the travel direction
            lane = f"{r['id']}.{tag}"; lo, hi = trim[0], n-trim[1]
            at = {f'{lane}.start': lo if sgn > 0 else hi, f'{lane}.end': hi if sgn > 0 else lo}
            stops = []
            for g in goals(d).values():
                if g['road'] == r['id']:
                    for k in ('exit', 'approach'):
                        s = min(hi, max(lo, (g[k][0]-ax)*ux+(g[k][1]-ay)*uy)); at[f"{lane}.{g['id']}.{k}"] = s; stops.append((g['id'], k))
            for k, s in at.items():
                nodes[k] = [round(ax+ux*s+rx, 3), round(ay+uy*s+ry, 3)]
            order = sorted(at, key=lambda k: (at[k]*sgn, not k.endswith('.start'), k.endswith('.end'), k.endswith('.approach')))
            for a, b in zip(order, order[1:]):
                edge(a, b, 'lane', r['id'])
            lanes[lane] = stops
            a, b = (r['from'], r['to']) if tag == 'F' else (r['to'], r['from'])
            out.setdefault(a, []).append((lane, b)); into.setdefault(b, []).append((lane, a))
    for g in goals(d).values():
        for k in ('approach', 'work', 'exit'):
            if k in g:
                nodes[f"{g['id']}.{k}"] = g[k][:2]
        if 'work' in g:
            edge(f"{g['id']}.approach", f"{g['id']}.work", 'service'); edge(f"{g['id']}.work", f"{g['id']}.exit", 'service')
        else:
            edge(f"{g['id']}.approach", f"{g['id']}.exit", 'service')
    for lane, stops in lanes.items():
        for sid, k in stops:
            a, b = f'{lane}.{sid}.{k}', f'{sid}.{k}'
            edge(*((a, b) if k == 'approach' else (b, a)), 'spur')
    for j in J:
        for lane_in, came in into.get(j, []):
            for lane_out, goes in out.get(j, []):
                if goes != came or degree[j] == 1:                                 # no U-turn except at a dead end
                    edge(f'{lane_in}.end', f'{lane_out}.start', 'junction')
    return nodes, edges


if __name__ == '__main__':                                   # self-check: right-hand lanes, and one-way roads get one lane
    d = load(); N, E = route_graph(d)
    assert N['W1.F.start'][0] > 7.8 > N['W1.R.start'][0] and N['S1.F.start'][1] < 7.3 < N['S1.R.start'][1]
    assert not any(k.startswith('A1S.R') for k in N) and all(e['from'] in N and e['to'] in N for e in E)
    print(f'{len(solids(d))} solids, {len(N)} route nodes, {len(E)} directed edges')
