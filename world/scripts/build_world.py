#!/usr/bin/env python3
"""Generates everything in worlds/, models/, maps/ and docs/floor_plan.png from config/layout.yaml."""
import hashlib
import json
import math
import os
import shutil
import sys

import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFilter, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L
import shapes as S

d = L.load(); W, H = d['hall']['size']; MODEL = os.path.join(L.ROOT, 'models', 'fleet_assets'); MESH = os.path.join(MODEL, 'meshes')
rad = math.radians


# ---------------------------------------------------------------- floor paint
def paint(ppm, detail=True):
    """The hall floor as an image, ppm pixels per metre. North is up."""
    im = Image.new('RGB', (int(W*ppm), int(H*ppm)), (172, 174, 176)); dr = ImageDraw.Draw(im, 'RGBA')
    X = lambda x, y: (x*ppm, (H-y)*ppm); px = lambda m: max(1, int(round(m*ppm)))
    rect = lambda r: (*X(r[0], r[3]), *X(r[2], r[1])); font = lambda h: ImageFont.truetype(S.FONT, px(h))

    def text(t, x, y, h, fill, rot=0):
        f = font(h); bb = f.getbbox(t); pad = 4; ti = Image.new('L', (bb[2]-bb[0]+2*pad, bb[3]-bb[1]+2*pad), 0)
        ImageDraw.Draw(ti).text((pad-bb[0], pad-bb[1]), t, font=f, fill=255); ti = ti.rotate(rot, expand=True); cx, cy = X(x, y)
        im.paste(Image.new('RGB', ti.size, fill[:3]), (int(cx-ti.size[0]/2), int(cy-ti.size[1]/2)), ti)

    def arrow(x, y, a, s, fill):
        c, n = math.cos(a), math.sin(a); P = lambda u, v: X(x+s*(c*u-n*v), y+s*(n*u+c*v))
        dr.polygon([P(.55, 0), P(.1, .3), P(.1, .11), P(-.55, .11), P(-.55, -.11), P(.1, -.11), P(.1, -.3)], fill=fill)
    if detail:
        noise = np.random.default_rng(1).normal(0, 1, (int(H*8), int(W*8))); noise = Image.fromarray(np.uint8(np.clip(128+noise*18, 0, 255))).filter(ImageFilter.GaussianBlur(2)).resize(im.size)
        im = Image.blend(im, Image.merge('RGB', [noise]*3), 0.12); dr = ImageDraw.Draw(im, 'RGBA')
        for x in range(5, int(W), 5):
            dr.line((*X(x, 0), *X(x, H)), fill=(120, 122, 126, 90), width=px(.015))
        for y in range(4, int(H), 4):
            dr.line((*X(0, y), *X(W, y)), fill=(120, 122, 126, 90), width=px(.015))
    for z in d['zones']:
        dr.rectangle(rect(z['rect']), fill=(*z['colour'], 105), outline=(*z['colour'], 255), width=px(.1))
    # roads: asphalt, yellow edges, dashed centre line, lane arrows
    J = d['junctions']; q = lambda r: [min(J[r['from']][0], J[r['to']][0]), min(J[r['from']][1], J[r['to']][1]), max(J[r['from']][0], J[r['to']][0]), max(J[r['from']][1], J[r['to']][1])]

    def road_rect(r, g):
        x0, y0, x1, y1 = q(r); w = r['width']/2+g; dead = lambda x, y: sum([x, y] in (J[k['from']], J[k['to']]) for k in d['roads']) == 1
        a, b = (.75+g if dead(*e) else w for e in ((x0, y0), (x1, y1)))                # reach into the junction, shorter at a dead end
        return [x0-a, y0-w, x1+b, y1+w] if y0 == y1 else [x0-w, y0-a, x1+w, y1+b]
    for g, col in ((.05, (240, 190, 30)), (-.03, (104, 109, 117))):                     # all edges first, then all surfaces, so junctions stay open
        for r in d['roads']:
            dr.rectangle(rect(road_rect(r, g)), fill=col)
    for r in d['roads']:
        (ax, ay), (bx, by) = J[r['from']], J[r['to']]; n = math.hypot(bx-ax, by-ay); ux, uy = (bx-ax)/n, (by-ay)/n; a = math.atan2(uy, ux); two = r['rule'] == 'two_way'
        s = 1.6
        while two and s < n-1.5:
            dr.line((*X(ax+ux*s, ay+uy*s), *X(ax+ux*min(s+.5, n-1.5), ay+uy*min(s+.5, n-1.5))), fill=(236, 238, 240), width=px(.08)); s += .95
        for k in ((.5,) if n < 5.5 else (.32, .68)):
            for sg in ((1, -1) if two else (1,)):
                off = r['width']/4 if two else 0; x, y = ax+ux*n*k+uy*sg*off, ay+uy*n*k-ux*sg*off
                arrow(x, y, a if sg > 0 else a+math.pi, .62 if n > 4 else .45, (236, 238, 240))
    # parking bays
    b = d['bay']; green = (40, 140, 70)
    for c in d['chargers']:
        x = c['work'][0]; r = [x-b['width']/2, .05, x+b['width']/2, b['depth']]
        dr.rectangle(rect(r), fill=(206, 232, 208, 235), outline=(*green, 255), width=px(.08)); text(c['id'], x, 1.62, .27, green)
        dr.ellipse((*X(x-.3, .8+.3), *X(x+.3, .8-.3)), outline=(*green, 200), width=px(.03)); arrow(x, 2.34, -math.pi/2, .4, (*green, 255))
    # station pads: ring at approach, square at work, id beside it
    for s in d['stations']:
        z = next(k for k in d['zones'] if k['id'] == s['zone'])['colour']; dk = tuple(int(v*.55) for v in z); (x, y, a), (u, v, _) = s['approach'], s['work']; a = rad(a)
        if s['zone'] != 'STO':
            dr.ellipse((*X(x-.3, y+.3), *X(x+.3, y-.3)), outline=(*dk, 255), width=px(.05))
        dr.rectangle(rect([u-.34, v-.34, u+.34, v+.34]), fill=(*z, 235), outline=(255, 255, 255, 255), width=px(.045)); arrow(u, v, a, .42, (255, 255, 255, 255))
        if s['zone'] == 'STO':
            text(s['id'][4:], u, v-.52, .24, (255, 255, 255))
        elif abs(math.cos(a)) > .5:
            text(s['id'], (x+u)/2, y+.5, .26, dk)
        else:
            text(s['id'], x+.85, y, .26, dk)
    for w in d['waiting']:
        dr.rectangle(rect(w['rect']), fill=(228, 214, 150, 190), outline=(150, 120, 20, 255), width=px(.06)); up = w['rect'][3]-w['rect'][1] > w['rect'][2]-w['rect'][0]
        for x, y, a in w['slots']:
            dr.ellipse((*X(x-.36, y+.36), *X(x+.36, y-.36)), outline=(150, 120, 20, 255), width=px(.05)); arrow(x, y, rad(a), .4, (150, 120, 20, 255))
        r = w['rect']; text(w['id'], *((r[0]+.28, (r[1]+r[3])/2, .24, (110, 86, 10), 90) if up else ((r[0]+r[2])/2, r[1]+.2, .24, (110, 86, 10))))
    for z in d['zones']:
        if z['text_h']:
            text(z['label'], *z['text_at'], z['text_h'], tuple(int(v*.5) for v in z['colour']))
    for o in d['doors']:                                                               # hazard stripes in front of dock doors
        x0 = .05 if o['wall'] == 'west' else W-.5
        for i in range(10):
            y = o['at']-1.5+.3*i; dr.polygon([X(x0, y), X(x0+.45, y+.15), X(x0+.45, y+.3), X(x0, y+.15)], fill=(246, 196, 28, 255))
    if detail:                                                                         # soft contact shade instead of costly real shadows
        sh = Image.new('L', (im.size[0]//4, im.size[1]//4), 0); sd = ImageDraw.Draw(sh)
        for i, t, at, sz in L.solids(d):
            sd.polygon([(x*ppm/4, (H-y)*ppm/4) for x, y in L.corners(at, sz, .05)], fill=150)
        sh = sh.filter(ImageFilter.GaussianBlur(ppm*.18/4)).resize(im.size); im = Image.composite(Image.new('RGB', im.size, (34, 36, 42)), im, sh)
    return im


# ---------------------------------------------------------------- world
def new():
    return S.Mesh(MESH)


def model(name, at, mesh, cols, z=0.0):
    """Static SDF model with one mesh visual and box collisions. cols: [(x, y, bottom, sx, sy, sz)] in the model frame."""
    f = f'{name.lower()}.obj'; mesh.write(os.path.join(MESH, f)); s = [f'    <model name="{name}"><static>true</static><pose>{at[0]:g} {at[1]:g} {z:g} 0 0 {rad(at[2]):.6f}</pose><link name="link">']
    s.append(f'      <visual name="visual"><cast_shadows>false</cast_shadows><geometry><mesh><uri>model://fleet_assets/meshes/{f}</uri></mesh></geometry></visual>')
    for i, (x, y, b, sx, sy, sz) in enumerate(cols):
        s.append(f'      <collision name="collision_{i}"><pose>{x:g} {y:g} {b+sz/2:g} 0 0 0</pose><geometry><box><size>{sx:g} {sy:g} {sz:g}</size></box></geometry></collision>')
    return '\n'.join(s+['    </link></model>'])


def build():
    out = []; paint(150).save(os.path.join(MESH, 'floor.png')); m = new()
    m.quad([(0, 0, 0), (W, 0, 0), (W, H, 0), (0, H, 0)], (0, 0, 1), 'floor.png', [(0, 0), (1, 0), (1, 1), (0, 1)]); out.append(model('FLOOR', [0, 0, 0], m, [(W/2, H/2, -.1, W+2, H+2, .1)], .0))
    m = new(); g = 26
    m.quad([(-g, -g, -.02), (W+g, -g, -.02), (W+g, H+g, -.02), (-g, H+g, -.02)], (0, 0, 1), (118, 122, 126)); out.append(model('YARD', [0, 0, 0], m, []))
    objs = {o['id']: o for o in d['objects']}; racks = {r['id']: r for r in d['racks']}
    for i, t, at, size in L.solids(d):
        m, r = new(), S.rng(i); col = [(0, 0, 0, *size)]
        if t == 'wall':
            m.box(0, 0, 0, *size, (206, 212, 218)); m.box(0, 0, 0, size[0]+.01, size[1]+.01, .3, (110, 118, 130)); m.box(0, 0, size[2], size[0]+.02, size[1]+.02, .05, (92, 98, 108))
        elif t == 'rack':
            S.rack(m, size, racks[i]['faces'], i, r)
        elif t == 'charger':
            S.charger(m, i)
        elif t == 'pallet':
            S.pallet(m, objs[i]['load'], r)
        elif t == 'table':
            S.table(m, size, objs[i]['load'], r)
        elif t == 'conveyor':
            S.conveyor(m, size, objs[i]['load'], r)
        else:
            S.misc(m, objs[i], size, r)
        out.append(model(i, at, m, col))
    m = new()
    for s in d['signs']:
        z = next(k for k in d['zones'] if k['id'] == s['zone'])['colour']; m.label(s['text'], s['at'], rad(s['facing']), s['width'], min(.7, s['width']/3.2), tuple(int(v*.8) for v in z), S.WHITE)
    out.append(model('SIGNS', [0, 0, 0], m, []))
    for o in d['doors']:
        w = o['wall'] == 'west'; at = [0 if w else W, o['at'], 0 if w else 180]; m = new(); S.door(m, o['label'], w); out.append(model(o['id'], at, m, []))
        m = new(); S.trailer(m, w); out.append(model(o['id'].replace('DOOR', 'TRAILER'), at, m, []))
    prox = []
    for c in d['chargers']:
        m = new(); S.proxy(m, d['proxies']['label']); prox.append(model('PROXY-'+c['id'][-2:], c['work'], m, [(0, 0, 0, .54, .54, 1.1)]))
    head = '''<?xml version="1.0"?>
<!-- GENERATED by scripts/build_world.py from config/layout.yaml. Do not edit by hand. -->
<sdf version="1.6">
  <world name="warehouse">
    <physics type="ode"><max_step_size>0.001</max_step_size><real_time_update_rate>1000</real_time_update_rate></physics>
    <scene><ambient>0.55 0.55 0.57 1</ambient><background>0.72 0.78 0.84 1</background><shadows>false</shadows><grid>false</grid></scene>
    <light name="sun" type="directional"><cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose><diffuse>0.55 0.54 0.51 1</diffuse><specular>0.05 0.05 0.05 1</specular><direction>0.35 0.45 -0.85</direction></light>
    <light name="fill" type="directional"><cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose><diffuse>0.20 0.21 0.24 1</diffuse><specular>0 0 0 1</specular><direction>-0.7 0.1 -0.5</direction></light>
    <gui fullscreen="0"><camera name="overview"><pose>20 -18 33 0 0.843 1.5708</pose></camera></gui>
'''
    for name, extra in (('warehouse', []), ('warehouse_with_proxies', prox)):
        open(os.path.join(L.ROOT, 'worlds', name+'.world'), 'w').write(head+'\n'.join(out+extra)+'\n  </world>\n</sdf>\n')
    open(os.path.join(MODEL, 'model.config'), 'w').write('<?xml version="1.0"?>\n<model><name>fleet_assets</name><version>1.0</version><sdf version="1.6">model.sdf</sdf><author><name>generated</name></author><description>Meshes generated from config/layout.yaml</description></model>\n')
    open(os.path.join(MODEL, 'model.sdf'), 'w').write('<?xml version="1.0"?>\n<sdf version="1.6"><model name="fleet_assets"><static>true</static><link name="link"/></model></sdf>\n')
    return len(out)


# ---------------------------------------------------------------- map, graph, plan
def grid_map():
    res, b = d['grid']['resolution'], d['grid']['border']; nx, ny = round((W+2*b)/res), round((H+2*b)/res)
    x = -b+(np.arange(nx)+.5)*res; y = -b+(np.arange(ny)+.5)*res; X, Y = np.meshgrid(x, y); occ = np.zeros((ny, nx), bool)
    for _, _, at, (sx, sy, sz) in L.solids(d):                              # a cell is occupied when its square touches the box
        c, s = math.cos(rad(at[2])), math.sin(rad(at[2])); u = c*(X-at[0])+s*(Y-at[1]); v = -s*(X-at[0])+c*(Y-at[1]); e = res/2*(abs(c)+abs(s))-1e-6
        occ |= (abs(u) < sx/2+e) & (abs(v) < sy/2+e)
    t = d['hall']['wall_thickness']; outside = (X < -t) | (X > W+t) | (Y < -t) | (Y > H+t); img = np.where(occ, 0, np.where(outside, 205, 254)).astype(np.uint8)
    Image.fromarray(img[::-1]).save(os.path.join(L.ROOT, 'maps', 'warehouse.pgm'))
    open(os.path.join(L.ROOT, 'maps', 'warehouse.yaml'), 'w').write(f'# GENERATED from config/layout.yaml\nimage: warehouse.pgm\nmode: trinary\nresolution: {res}\norigin: [{-b}, {-b}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def stations():
    N, E = L.route_graph(d); r3 = lambda p: [round(p[0], 3), round(p[1], 3), round(rad(p[2]), 5)]
    st = [{'id': s['id'], 'zone': s.get('zone', 'HOME'), 'type': s.get('service', 'charge'), 'capacity': s['capacity'], **{k: r3(s[k]) for k in ('approach', 'work', 'exit')}} for s in d['chargers']+d['stations']]
    wt = [{'id': w['id'], 'type': 'waiting', 'capacity': w['capacity'], 'slots': [r3(p) for p in w['slots']]} for w in d['waiting']]
    doc = {'frame': 'map', 'units': 'metres, radians; pose = [x, y, yaw]', 'layout_sha256': hashlib.sha256(open(os.path.join(L.ROOT, 'config', 'layout.yaml'), 'rb').read()).hexdigest(),
           'zones': [{k: z[k] for k in ('id', 'type', 'label', 'rect')} for z in d['zones']], 'stations': st, 'waiting': wt}
    yaml.safe_dump(doc, open(os.path.join(L.ROOT, 'maps', 'stations.yaml'), 'w'), sort_keys=False, default_flow_style=None, width=180)
    json.dump({'frame': 'map', 'units': 'metres', 'directed': True, 'roads': [{**r} for r in d['roads']], 'nodes': N, 'edges': E}, open(os.path.join(L.ROOT, 'maps', 'route_graph.json'), 'w'), indent=1)
    return len(N), len(E)


def plan(path, extra=None):
    """Labelled top-down plan with axes, solids and dimensions."""
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    fig, ax = plt.subplots(figsize=(22, 16)); ax.imshow(paint(60, False), extent=(0, W, 0, H), interpolation='lanczos'); shade = {'wall': '#5a6270', 'rack': '#2f5da8', 'charger': '#1f8a46'}
    for i, t, at, sz in L.solids(d):
        ax.add_patch(Polygon(L.corners(at, sz), fc=shade.get(t, '#7a6a55'), ec='black', lw=.6, alpha=.88, zorder=3))
        if t == 'rack':
            ax.text(at[0], at[1], i, color='white', ha='center', va='center', fontsize=15, weight='bold', zorder=4)
        elif t not in ('wall', 'charger', 'bollard', 'rail', 'fence', 'arch') and sz[0] >= 1.1:
            ax.text(at[0], at[1], i, color='white', ha='center', va='center', fontsize=6.5, zorder=4)
    if extra:
        extra(ax)

    def dim(x0, y0, x1, y1, t, dx=0, dy=0):
        ax.annotate('', (x0, y0), (x1, y1), arrowprops=dict(arrowstyle='<->', color='#b00020', lw=1.4), zorder=6, annotation_clip=False); ax.text((x0+x1)/2+dx, (y0+y1)/2+dy, t, color='#b00020', fontsize=11, ha='center', va='center', weight='bold', zorder=7, bbox=dict(fc='white', ec='none', alpha=.8, pad=1))
    dim(0, 28.75, W, 28.75, f'{W:g} m'); dim(-.8, 0, -.8, H, f'{H:g} m'); dim(24, 5.8, 24, 8.8, 'loop 3.0 m', 1.2); dim(15.8, 13.0, 18.6, 13.0, 'aisle 2.8 m', 0, .3); dim(28.2, 12.8, 28.2, 15.4, 'cross 2.6 m', 0, 0)
    dim(1.6, 3.1, 3.5, 3.1, 'bay pitch 1.9 m', 0, .3); dim(6.6, 6.15, 9.0, 6.15, 'gate 2.4 m', 0, -.28)
    ax.annotate('', (2.2, 0), (0, 0), arrowprops=dict(arrowstyle='-|>', color='red', lw=3), zorder=8); ax.annotate('', (0, 2.2), (0, 0), arrowprops=dict(arrowstyle='-|>', color='lime', lw=3), zorder=8)
    ax.text(2.35, -.05, 'x', color='red', fontsize=15, weight='bold', zorder=8); ax.text(-.35, 2.2, 'y', color='green', fontsize=15, weight='bold', zorder=8)
    ax.set_xlim(-1.4, W+.8); ax.set_ylim(-1, H+1.4); ax.set_xticks(range(0, 41, 2)); ax.set_yticks(range(0, 29, 2)); ax.set_xlabel('x east [m]'); ax.set_ylabel('y north [m]')
    ax.set_title('Warehouse Fleet Lab - floor plan. Frame "map", origin at the inside south-west corner. Generated from config/layout.yaml', fontsize=14); fig.tight_layout(); fig.savefig(path, dpi=100); plt.close(fig)


if __name__ == '__main__':
    shutil.rmtree(MODEL, ignore_errors=True); os.makedirs(MESH)                      # generated folder only
    for k in ('worlds', 'maps', 'docs'):
        os.makedirs(os.path.join(L.ROOT, k), exist_ok=True)
    n = build(); grid_map(); N, E = stations(); plan(os.path.join(L.ROOT, 'docs', 'floor_plan.png'))
    print(f'world: {n} models; route graph: {N} nodes, {E} directed edges; map, stations and floor plan written')
