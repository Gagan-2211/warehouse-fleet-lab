#!/usr/bin/env python3
"""Checks the generated warehouse. Reads the SDF, the map image and the route graph back from disk, so a builder bug cannot hide.
Geometry only: nothing here drives a robot. Writes results/validation.json, reachability_grid.csv, reachability_lanes.csv, routes.png."""
import csv
import json
import math
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import yaml
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components, dijkstra

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L

R = L.ROOT; p = lambda *a: os.path.join(R, *a); d = L.load(); r = d['robot']; CLR, RAD = r['clearance'], r['radius']; W, H = d['hall']['size']
G = L.goals(d); CH = [c['id'] for c in d['chargers']]; ST = [s['id'] for s in d['stations']]; checks = []
REQUIRED = {'charging', 'receiving', 'storage', 'transport', 'pick_place', 'inspection', 'dispatch'}
MAY_TOUCH = {frozenset(('QA-ARCH', 'QA-BELT'))}                                            # the scanner arch straddles the belt on purpose


def check(name, ok, detail):
    checks.append({'check': name, 'result': 'PASS' if ok else 'FAIL', 'detail': detail})


def sdf_boxes(path):
    """Every collision box in the world file: (model, x, y, yaw, sx, sy, bottom, top)."""
    out = []; f = lambda t: [float(v) for v in t.split()]
    for m in ET.parse(path).getroot().iter('model'):
        x, y, z, _, _, a = f(m.findtext('pose'))
        for c in m.iter('collision'):
            u, v, w, *_ = f(c.findtext('pose')); sx, sy, sz = f(c.findtext('geometry/box/size'))
            out.append((m.get('name'), x+math.cos(a)*u-math.sin(a)*v, y+math.sin(a)*u+math.cos(a)*v, a, sx, sy, z+w-sz/2, z+w+sz/2))
    return out


def dist(x, y, b):
    """Distance from points to a box footprint, 0 inside."""
    c, s = math.cos(b[3]), math.sin(b[3]); u = c*(x-b[1])+s*(y-b[2]); v = -s*(x-b[1])+c*(y-b[2])
    return np.hypot(np.maximum(abs(u)-b[4]/2, 0), np.maximum(abs(v)-b[5]/2, 0))


def clearance(xy, boxes):
    q = np.atleast_2d(np.asarray(xy, float)); D = np.array([dist(q[:, 0], q[:, 1], b) for b in boxes]); i = D.min(1).argmin()
    return float(D.min()), boxes[i][0]


def seg(a, b, step=.02):
    n = max(2, int(math.dist(a[:2], b[:2])/step)+1); return np.linspace(a[:2], b[:2], n)


def overlap(a, b, tol=1e-3):
    """Separating-axis test on footprints, plus height."""
    if a[7] <= b[6]+tol or b[7] <= a[6]+tol:
        return False
    P, Q = (np.array(L.corners([k[1], k[2], math.degrees(k[3])], k[4:6])) for k in (a, b))
    for t in (a[3], a[3]+math.pi/2, b[3], b[3]+math.pi/2):
        n = (math.cos(t), math.sin(t)); u, v = P@n, Q@n
        if u.max() <= v.min()+tol or v.max() <= u.min()+tol:
            return False
    return True


def grid_graph(free):
    """8-connected graph of free cells; diagonal moves may not cut a corner."""
    ny, nx = free.shape; idx = np.arange(ny*nx).reshape(ny, nx); A, B, C = [], [], []
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = (slice(0, ny-dy), slice(max(0, -dx), nx-max(0, dx))); b = (slice(dy, ny), slice(max(0, dx), nx-max(0, -dx))); ok = free[a] & free[b]
        if dx and dy:
            ok &= free[(a[0], b[1])] & free[(b[0], a[1])]
        A.append(idx[a][ok]); B.append(idx[b][ok]); C.append(np.full(ok.sum(), math.hypot(dx, dy)))
    A, B, C = map(np.concatenate, (A, B, C)); return coo_matrix((C, (A, B)), shape=(ny*nx, ny*nx)).tocsr()


def reach_grid(boxes, occ, res, org, parked=True):
    """Shortest path length from every charger exit to every station approach on the inflated map."""
    if boxes is not None:                                              # self-test: add obstacles that are not in the map file
        Y, X = np.mgrid[0:occ.shape[0], 0:occ.shape[1]]; X, Y = org[0]+(X+.5)*res, org[1]+(Y+.5)*res; occ = occ | np.any([dist(X, Y, b) <= res/2 for b in boxes], 0)
    D = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)*res-res/2
    free = D >= CLR
    cell = lambda q: (int((q[1]-org[1])/res), int((q[0]-org[0])/res))
    if parked:                                                         # all eight bays occupied at the same time
        Y, X = np.mgrid[0:occ.shape[0], 0:occ.shape[1]]
        for c in CH:
            x, y = G[c]['work'][:2]; free &= np.hypot(org[0]+(X+.5)*res-x, org[1]+(Y+.5)*res-y) >= RAD+CLR
    g = grid_graph(free); I = lambda k, w: np.ravel_multi_index(cell(G[k][w]), occ.shape)
    dd, pred = dijkstra(g, directed=False, indices=[I(c, 'exit') for c in CH], return_predecessors=True); dd *= res
    ok = lambda k, w: free[cell(G[k][w])]
    M = np.array([[dd[i, I(s, 'approach')] if ok(c, 'exit') and ok(s, 'approach') else np.inf for s in ST+waits] for i, c in enumerate(CH)])
    return M, pred, free, I


waits = [k for k in G if k.startswith('WAIT')]


def main():
    world = p('worlds', 'warehouse.world'); boxes = [b for b in sdf_boxes(world) if b[0] != 'FLOOR']
    # ---- files
    for f in ('warehouse.world', 'warehouse_with_proxies.world'):
        k = subprocess.run(['gz', 'sdf', '-k', p('worlds', f)], capture_output=True, text=True); check(f'SDF parses: {f}', 'Check complete' in k.stdout+k.stderr and 'rror' not in k.stdout+k.stderr, (k.stdout+k.stderr).strip()[:200])
    uris = set(re.findall(r'model://([^<]+)', open(world).read())); miss = [u for u in uris if not os.path.isfile(p('models', u))]; tex = 0
    for u in uris:
        for t in re.findall(r'map_Kd (\S+)', open(p('models', u[:-3]+'mtl')).read()):
            tex += 1; miss += [] if os.path.isfile(p('models', 'fleet_assets/meshes', t)) else [t]
    check('all mesh and texture files exist', not miss, f'{len(uris)} meshes, {tex} texture references, missing: {miss or 0}')
    # ---- world against layout
    want = {i: (at, sz) for i, _, at, sz in L.solids(d)}; have = {b[0]: b for b in boxes}
    bad = [i for i, (at, sz) in want.items() if i not in have or not np.allclose([have[i][1], have[i][2], have[i][3], have[i][4], have[i][5], have[i][7]], [at[0], at[1], math.radians(at[2]), *sz], atol=2e-3)]
    check('world collisions match layout.yaml', not bad and set(have) == set(want) and len(have) == len(boxes), f'{len(boxes)} solids compared, mismatches: {bad or 0}')
    names = [m.get('name') for m in ET.parse(world).getroot().iter('model')]; ghost = set(names)-set(have)
    check('paint, signs and doors are non-colliding', ghost == {'FLOOR', 'YARD', 'SIGNS'} | {o['id'] for o in d['doors']} | {o['id'].replace('DOOR', 'TRAILER') for o in d['doors']}, f'{len(ghost)} visual-only models (floor slab has its own ground collision)')
    # ---- map against world
    my = yaml.safe_load(open(p('maps', 'warehouse.yaml'))); img = cv2.imread(p('maps', my['image']), 0)[::-1]; res, org = my['resolution'], my['origin'][:2]; occ = img == 0
    Y, X = np.mgrid[0:occ.shape[0], 0:occ.shape[1]]; X, Y = org[0]+(X+.5)*res, org[1]+(Y+.5)*res; D = np.min([dist(X, Y, b) for b in boxes if b[6] < r['height']], 0)
    e1, e2 = int(((D == 0) & ~occ).sum()), int(((D > res) & occ).sum()); hall = (X > 0) & (X < W) & (Y > 0) & (Y < H)
    check('occupancy map matches world collisions', e1 == e2 == 0, f'{occ.shape[1]}x{occ.shape[0]} cells at {res} m; solid cells shown free: {e1}; cells >1 cell from any solid shown occupied: {e2}; free floor {100*(~occ & hall).sum()/hall.sum():.0f} %')
    # ---- IDs, bays, zones, headings
    ids = CH+ST+[w['id'] for w in d['waiting']]+[z['id'] for z in d['zones']]+list(want)[4:]; dup = {i for i in ids if ids.count(i) > 1 and i not in CH}
    check('exactly eight unique bays CHG-01..08', CH == [f'CHG-{i:02d}' for i in range(1, 9)] and len({tuple(G[c]['work']) for c in CH}) == 8, ', '.join(CH))
    check('all IDs unique', not dup, f'{len(set(ids))} IDs, duplicates: {dup or 0}')
    z = {k['id']: k for k in d['zones']}; served = {z[s['zone']]['type'] for s in d['stations']} | {'charging'}
    check('all required work zones exist and have stations', REQUIRED <= served, ', '.join(sorted(served)))
    inside = lambda q, rc, g=0: rc[0]+g <= q[0] <= rc[2]-g and rc[1]+g <= q[1] <= rc[3]-g
    out = [s['id'] for s in d['stations'] if s['zone'] != 'STO' and not (inside(s['approach'], z[s['zone']]['rect'], RAD) and inside(s['work'], z[s['zone']]['rect'], RAD))]
    check('approach and work poses lie fully inside their zone', not out, f'outside: {out or 0} (rack stations stand in the aisle by design)')
    bad = []; gap = {}
    for k in CH+ST:
        g = G[k]; a = math.radians(g['work'][2]); t = have[g.get('target', k)]; q = np.array([[g['work'][0]+math.cos(a)*s, g['work'][1]+math.sin(a)*s] for s in np.arange(0, 1.5, .005)])
        hit = {b[0]: np.argmax(h) for b in boxes for h in [dist(q[:, 0], q[:, 1], b) == 0] if h.any()}; first = min(hit, key=hit.get) if hit else None; gap[k] = hit.get(t[0], 999)*.005-RAD
        ang = lambda u, v: abs((u-v+180) % 360-180); line = math.degrees(math.atan2(g['work'][1]-g['approach'][1], g['work'][0]-g['approach'][0]))
        if first != t[0] or not .05 <= gap[k] <= .6 or ang(line, g['work'][2]) > 1 or ang(g['approach'][2], g['work'][2]) > .1:
            bad.append(k)
    check('robot faces its target at every work pose, straight ahead of approach', not bad, f'{len(gap)} stations; nose gap {min(gap.values()):.2f}-{max(gap.values()):.2f} m; bad: {bad or 0}')
    # ---- overlaps and clearances
    ov = [(a[0], b[0]) for i, a in enumerate(boxes) for b in boxes[i+1:] if overlap(a, b) and frozenset((a[0], b[0])) not in MAY_TOUCH and not a[0][:5] == b[0][:5] == 'WALL-']
    check('no unintended overlaps between solids', not ov, f'{len(boxes)*(len(boxes)-1)//2} pairs, overlapping: {ov or 0}; allowed on purpose: QA-ARCH over QA-BELT')
    low = {f'{k}.{w}': clearance(G[k][w][:2], boxes) for k in G for w in ('approach', 'work', 'exit') if w in G[k] and not (k in CH and w == 'work')}; mn = min(low, key=lambda k: low[k][0]); fail = [k for k, v in low.items() if v[0] < CLR-1e-6]
    check(f'every approach, work, exit and waiting pose has >= {CLR} m clearance', not fail, f'{len(low)} poses; smallest {low[mn][0]:.3f} m at {mn} (to {low[mn][1]}); below limit: {fail or 0}')
    pk = {c: clearance(G[c]['work'][:2], boxes) for c in CH}; need = RAD+r['park_gap']-.005; sep = min(math.dist(G[a]['work'][:2], G[b]['work'][:2]) for a in CH for b in CH if a < b)-2*RAD
    check('parked robots fit their bays', min(v[0] for v in pk.values()) >= need and sep > .3, f'nose to charger {min(v[0] for v in pk.values())-RAD:.3f} m; between neighbours {sep:.2f} m')
    mv = {k: min(clearance(seg(G[k]['approach'], G[k]['work']), boxes)[0], clearance(seg(G[k]['work'], G[k]['exit']), boxes)[0]) for k in CH+ST}; bad = [k for k, v in mv.items() if v < (need if k in CH else CLR-1e-6)]
    check('straight moves approach-work-exit are clear', not bad, f'{len(mv)} stations, bad: {bad or 0}')
    # ---- 1. geometric reachability on the inflated map, all eight bays occupied
    M, pred, free, I = reach_grid(None, occ, res, org); n = len(CH)*len(ST); un = [(CH[i], (ST+waits)[j]) for i, j in zip(*np.where(~np.isfinite(M)))]; core = M[:, :len(ST)]
    check(f'GRID: every charger exit reaches every station approach (inflated {CLR} m, 8 robots parked)', np.isfinite(core).all(), f'{int(np.isfinite(core).sum())}/{n} pairs reachable, path {core.min():.1f}-{core.max():.1f} m; waiting slots {int(np.isfinite(M[:, len(ST):]).sum())}/{len(CH)*len(waits)}; unreachable: {un or 0}')
    # ---- 2. directed lane network, separate from the grid test
    rg = json.load(open(p('maps', 'route_graph.json'))); N, E = rg['nodes'], rg['edges']; ix = {k: i for i, k in enumerate(N)}
    g = coo_matrix(([max(e['length'], 1e-3) for e in E], ([ix[e['from']] for e in E], [ix[e['to']] for e in E])), shape=(len(N),)*2).tocsr()
    F = dijkstra(g, indices=[ix[c+'.exit'] for c in CH])[:, [ix[s+'.approach'] for s in ST]]; B = dijkstra(g, indices=[ix[s+'.exit'] for s in ST])[:, [ix[c+'.approach'] for c in CH]]
    check('LANES: directed route charger exit -> station approach', np.isfinite(F).all(), f'{int(np.isfinite(F).sum())}/{F.size}, length {F.min():.1f}-{F.max():.1f} m'); check('LANES: directed route station exit -> charger approach (way home)', np.isfinite(B).all(), f'{int(np.isfinite(B).sum())}/{B.size}, length {B.min():.1f}-{B.max():.1f} m')
    nc = connected_components(g, connection='strong')[0]; check('LANES: whole network strongly connected', nc == 1, f'{len(N)} nodes, {len(E)} directed edges, {nc} component(s)')
    disc = [('PARKED-'+c[-2:], *G[c]['work'][:2], 0, .0, .0, 0, 1) for c in CH]; kinds = {}; bad = []
    for e in E:
        if e['kind'] == 'service':
            continue
        q = seg(N[e['from']], N[e['to']]); c = min(clearance(q, boxes)[0], clearance(q, disc)[0]-RAD); kinds[e['kind']] = min(kinds.get(e['kind'], 9), c); bad += [f"{e['from']}->{e['to']}"] if c < CLR-1e-6 else []
    check(f'LANES: every lane, junction and spur edge keeps >= {CLR} m to solids and parked robots', not bad, 'smallest: '+', '.join(f'{k} {v:.2f} m' for k, v in kinds.items())+f'; below limit: {bad or 0}')
    pas = min(k['width']/2 for k in d['roads'] if k['rule'] == 'two_way')-2*RAD; check('two robots can pass on every two-way road', pas >= .3, f'body gap at the narrowest road {pas:.2f} m (geometry only, no traffic was simulated)')
    j = [k for w in d['waiting'] for k in w['slots'] for q in d['junctions'].values() if math.dist(k[:2], q) < 2.0]; lane = [k for k in waits if min(np.hypot(*(seg(N[e['from']], N[e['to']])-np.array(G[k]['approach'][:2])).T).min() for e in E if e['kind'] in ('lane', 'junction')) < 2*RAD+.1]
    check('waiting slots are outside lanes and >= 2 m from junction centres', not j and not lane, f'{len(waits)} slots, bad: {(j+lane) or 0}')
    # ---- self-test: the checks must fail when the world is broken
    gate = [('X1', 7.8, 5.65, 0, 2.6, .1, 0, 1), ('X2', 12.2, 5.65, 0, 2.6, .1, 0, 1)]; m2 = reach_grid(gate, occ, res, org)[0][:, :len(ST)]; pal = [('X3', *G['RCV-1']['approach'][:2], 0, .8, .8, 0, 1)]; m3 = reach_grid(pal, occ, res, org)[0][:, :len(ST)]
    m1 = reach_grid(gate[:1], occ, res, org)[0][:, :len(ST)]
    check('SELF-TEST: blocked gates and a pallet on a goal are detected', not np.isfinite(m2).any() and np.isfinite(m1).all() and int((~np.isfinite(m3)).sum()) == 8, f'both gates blocked: {int(np.isfinite(m2).sum())}/{n} reachable; one gate blocked: {int(np.isfinite(m1).sum())}/{n}; pallet on RCV-1: {int(np.isfinite(m3).sum())}/{n}')
    # ---- outputs
    for f, cols, A in (('reachability_grid.csv', ST+waits, M), ('reachability_lanes.csv', ST, F)):
        with open(p('results', f), 'w', newline='') as h:
            w = csv.writer(h); w.writerow(['from_exit \\ to_approach (path metres)', *cols]); w.writerows([[c, *(f'{v:.1f}' if np.isfinite(v) else 'UNREACHABLE' for v in A[i])] for i, c in enumerate(CH)])
    routes = []
    for c, s in (('CHG-01', 'RCV-2'), ('CHG-04', 'STO-C1W'), ('CHG-05', 'PNP-2'), ('CHG-07', 'TRN-3'), ('CHG-08', 'DSP-2')):
        k, path = I(s, 'approach'), []
        while k >= 0:
            path.append(k); k = pred[CH.index(c), k]
        yy, xx = np.unravel_index(path, occ.shape); routes.append((f'{c} to {s}', org[0]+(xx+.5)*res, org[1]+(yy+.5)*res))
    route_plot(routes, free, res, org, N, E)
    n_ok = sum(c['result'] == 'PASS' for c in checks); json.dump({'scope': 'geometry and graph checks only; no robot was driven', 'passed': n_ok, 'total': len(checks), 'clearance_m': CLR, 'grid_pairs_tested': n, 'checks': checks}, open(p('results', 'validation.json'), 'w'), indent=1)
    for c in checks:
        print(f"{c['result']}  {c['check']}\n        {c['detail']}")
    print(f'\n{n_ok}/{len(checks)} checks passed'); return n_ok == len(checks)


def route_plot(routes, free, res, org, N, E):
    import build_world
    def extra(ax):
        ax.contourf(org[0]+(np.arange(free.shape[1])+.5)*res, org[1]+(np.arange(free.shape[0])+.5)*res, ~free, levels=[.5, 1.5], colors=['#c02020'], alpha=.16, zorder=2)
        for e in E:
            if e['kind'] in ('lane', 'junction'):
                a, b = N[e['from']], N[e['to']]; ax.plot([a[0], b[0]], [a[1], b[1]], color='#ffd84a', lw=.8, zorder=4)
        for (t, x, y), c in zip(routes, ('#00e5ff', '#ff4fd8', '#7dff5a', '#ffffff', '#ff9b2f')):
            ax.plot(x, y, color='black', lw=5, zorder=5); ax.plot(x, y, color=c, lw=3, label=t, zorder=5.1); ax.plot(x[0], y[0], 'o', color=c, mec='black', ms=9, zorder=6)
        ax.legend(loc='upper right', fontsize=12, title='shortest geometric paths on the inflated map', framealpha=.95)
    build_world.plan(p('results', 'routes.png'), extra)


if __name__ == '__main__':
    sys.exit(0 if main() else 1)
