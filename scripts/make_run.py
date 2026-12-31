#!/usr/bin/env python3
"""Writes everything one run needs into its run folder: the world with N robots (and optionally the film camera) and one Nav2 file per robot.
usage: make_run.py RUN_DIR R01,R02,... [--film WxHxFPS] [--box x,y]
The warehouse itself is the unchanged Phase 1 world; robots are added in front of its closing tag, and the physics step ceiling and thread count are set for the number of robots.
New in Phase 5: every robot has a drawbar (src/fleet_control/plugins/tow.cpp couples two robots with a ball joint), a repair bay is painted on free floor, and the scenario's broken tiles are drawn. Paint and tiles have no collision shape: nothing solid was added or moved.

New in Phase 7, only for a scenario with a docking station: the robots listed in config/docking.yaml get a simulated depth camera, the pallet at the pad carries a tote instead of crates, and docking.json tells the launch file whom to give a pose estimator and a docking supervisor.

New in Phase 8, only for a scenario with loads: the robot listed in config/payload.yaml gets a deck with two rails and a telescopic fork on its tower, every place used gets a pair of rails, and the loads are free bodies that nothing holds but weight and friction.
src/fleet_control/plugins/handler.cpp drives the fork and reads the switches. Rack A1 is then solid only where it is drawn solid: its slot in front of STO-A1E is open. Without loads the world is the one of Phase 7, byte for byte.

Robot model: a light mobile base with the measured size and PAL's published PMB-2 numbers (wheel size and spacing, casters, masses, speed and
acceleration limits, lidar place, field of view, rate and noise). It is not PAL's driver stack. Wheels are driven by motor torque against friction,
odometry comes from wheel encoders. The true pose and the contact sensor go to /truth/..., which only the recorder reads."""
import hashlib
import json
import math
import os
import re
import shutil
import sys

import cv2
import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'world', 'scripts'))
import layout as L
import shapes as S
import validate as V
from payload import FORK, PAY, PLACES, REACH, rails_at

CFG = yaml.safe_load(open(os.path.join(ROOT, 'config', 'fleet.yaml'))); R = CFG['robot']['radius']; MODEL = os.path.join(ROOT, 'models', 'fleet_robots'); G = L.goals(L.load()); DOCK = yaml.safe_load(open(os.path.join(ROOT, 'config', 'docking.yaml'))); PALLET = .144      # height of a wooden pallet, m
LIDAR_Z = .0945; DARK, WHITE = (44, 48, 54), (240, 240, 242)


def mesh(name, col):
    """Base with coloured band, lidar slot, and a tower carrying the robot's number on four sides and on top. +x is forward. All inside the 0.283 m body radius."""
    m = S.Mesh(os.path.join(MODEL, 'meshes')); fg = DARK if sum(col) > 420 else WHITE; b = .185
    m.cyl(0, 0, .03, .262, .05, DARK, n=28); m.cyl(0, 0, .08, .2, .03, DARK, n=20); m.cyl(0, 0, .11, .27, .07, col, n=28); m.cyl(0, 0, .18, .27, .1, WHITE, .262, n=28); m.cyl(0, 0, .28, .262, .02, DARK, .2, n=28)
    m.cyl(.202, 0, .078, .035, .034, (20, 22, 26), n=12)                                                   # lidar in its slot
    m.box(.262, 0, .15, .014, .12, .05, (30, 32, 36)); m.box(.262, .1, .2, .014, .05, .03, (250, 250, 210)); m.box(.262, -.1, .2, .014, .05, .03, (250, 250, 210))   # charging contacts and front lamps
    m.box(0, 0, .3, 2*b, 2*b, .5, col); m.box(0, 0, .8, 2*b+.02, 2*b+.02, .03, DARK)
    for i in range(4):
        a = i*math.pi/2; m.label(name, ((b+.001)*math.cos(a), (b+.001)*math.sin(a), .56), a, .36, .3, col, fg)
    m.label(name, (-.03, 0, .83), math.pi, .37, .3, col, fg, math.pi/2)                                     # reads upright when looking forward along the robot
    m.box(.165, 0, .83, .03, .12, .012, WHITE)
    m.write(os.path.join(MODEL, 'meshes', name.lower()+'.obj'))


def markings():
    """Floor paint of the repair bay and the picture of a broken tile. Seen by the camera only; robots cannot see or touch them."""
    m = S.Mesh(os.path.join(MODEL, 'meshes')); Y, K = (246, 196, 40), (40, 42, 46)
    m.box(18.75, 3.2, .001, 4.1, 3.9, .002, (70, 88, 104))
    for i in range(18):                                                          # striped border
        for y in (1.2, 5.15):
            m.box(16.8+i*.23, y, .002, .12, .1, .003, Y if i % 2 else K)
        for x in (16.7, 20.8):
            m.box(x, 1.25+i*.23, .002, .1, .12, .003, Y if i % 2 else K)
    m.box(19.9, 3.3, .003, .9, .9, .002, (0, 150, 110)); m.label('REPAIR', (18.75, 3.35, .006), -math.pi/2, 1.5, .5, (70, 88, 104), (255, 255, 255), math.pi/2); m.label('PAD', (19.9, 2.55, .006), -math.pi/2, .7, .3, (70, 88, 104), (255, 255, 255), math.pi/2); m.write(os.path.join(MODEL, 'meshes', 'repair.obj'))
    m = S.Mesh(os.path.join(MODEL, 'meshes')); m.box(0, 0, .001, .56, .56, .002, (250, 120, 20)); m.box(0, 0, .002, .42, .42, .004, (34, 30, 28))
    for x, y, a, b, c in ((-.1, .08, .16, .2, (120, 112, 104)), (.09, .11, .14, .12, (150, 142, 132)), (.1, -.07, .17, .2, (104, 98, 92)), (-.09, -.12, .2, .1, (138, 130, 120))):
        m.box(x, y, .004, a, b, .006, c)
    m.write(os.path.join(MODEL, 'meshes', 'tile.obj'))


def surface_map(res=.025):
    """Localisation map: the outlines of everything at lidar height, like a map made by driving a lidar around. Phase 1's map fills solids in, so a scan
    lying 18 cm inside a wall fitted as well as one on its surface and robots believed they were up to 0.2 m further ahead; with outlines the error is about 0.02 m."""
    w, h = (round((v+1)/res) for v in L.load()['hall']['size']); Y, X = np.mgrid[0:h, 0:w]; X, Y = (X+.5)*res-.5, (h-Y-.5)*res-.5; a = np.zeros((h, w), np.uint8); dst = os.path.join(ROOT, 'maps'); os.makedirs(dst, exist_ok=True)
    for b in V.sdf_boxes(V.p('worlds', 'warehouse.world')):
        if b[0] != 'FLOOR' and b[6] <= LIDAR_Z <= b[7]:
            a |= (V.dist(X, Y, b) < 1e-9).astype(np.uint8)
    im = np.where(a > 0, 0, 254).astype(np.uint8); im[cv2.erode(a, np.ones((3, 3), np.uint8), borderValue=1) > 0] = 205                # 0 surface, 205 unknown, 254 free
    cv2.imwrite(os.path.join(dst, 'surfaces.pgm'), im); yaml.safe_dump({'image': 'surfaces.pgm', 'mode': 'trinary', 'resolution': res, 'origin': [-.5, -.5, 0.0], 'negate': 0, 'occupied_thresh': .65, 'free_thresh': .196}, open(os.path.join(dst, 'surfaces.yaml'), 'w'))


def cyl(name, z0, z1, r):
    return f'<collision name="{name}"><pose>0 0 {(z0+z1)/2:.4f} 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{z1-z0:.4f}</length></cylinder></geometry></collision>'


def optical(p):
    """Quaternion x, y, z, w of a camera that looks forward and p rad down, in the usual axes of a picture: x right, y down, z into the scene."""
    c, s = math.cos(p/2)/2, math.sin(p/2)/2; return -(c+s), c+s, -(c-s), c-s


def eye(n):
    """SIMULATED depth camera on the front of the tower. It works only on request (config/docking.yaml), so that it costs nothing while the robot does not dock."""
    c = DOCK['camera']; return f'''
      <sensor name="dock_camera" type="depth"><pose>{c['x']} 0 {c['z']} 0 {c['pitch']} 0</pose><always_on>true</always_on><update_rate>10</update_rate>
        <camera name="dock_camera"><horizontal_fov>{c['hfov']}</horizontal_fov><image><width>{c['width']}</width><height>{c['height']}</height><format>R8G8B8</format></image><clip><near>0.1</near><far>{c['far']}</far></clip></camera>
        <plugin name="dock_camera" filename="libgazebo_ros_camera.so"><ros><namespace>/{n}</namespace></ros><camera_name>dock_camera</camera_name><frame_name>{n}/dock_camera</frame_name><min_depth>0.3</min_depth><max_depth>{c['far']}</max_depth><triggered>{str(c['triggered']).lower()}</triggered></plugin></sensor>'''


def solid(name, x, y, z, a, boxes, col):
    """A thing that stands still, made of boxes [cx, cy, cz, sx, sy, sz]."""
    part = lambda i, b: (lambda q: f'<collision name="c{i}">{q}</collision><visual name="v{i}"><cast_shadows>false</cast_shadows>{q}<material><ambient>{col} 1</ambient><diffuse>{col} 1</diffuse></material></visual>')(f'<pose>{b[0]} {b[1]} {b[2]} 0 0 0</pose><geometry><box><size>{b[3]} {b[4]} {b[5]}</size></box></geometry>')
    return f'\n  <model name="{name}"><static>true</static><pose>{x} {y} {z:.4f} 0 0 {math.radians(a):.6f}</pose><link name="link">{"".join(part(i, b) for i, b in enumerate(boxes))}</link></model>'


def loads(world, dock):
    """At every docking station of the scenario the full pallet becomes an empty one of the same outline, with a tote on it, or without if there is none. dock: station -> true place of the tote, see scenarios.py."""
    for s, at in dock.items():
        name = DOCK['stations'][s]['load']; old = re.findall(rf'<model name="{name}">.*?</model>', world, re.S); assert len(old) == 1, name; x, y, _, _, _, a = map(float, re.search(r'<pose>(.*?)</pose>', old[0])[1].split()); w, d, _ = map(float, re.search(r'<size>(.*?)</size>', old[0])[1].split()); tote = list(DOCK['tote'].values()); body = DOCK['tote']['body']
        world = world.replace(old[0], solid(name, x, y, 0, math.degrees(a), [[0, 0, PALLET/2, w, d, PALLET]], '0.72 0.55 0.35')+(solid('TOTE-'+s, at[0], at[1], PALLET+body[5]/2, at[2], tote, '0.20 0.40 0.75') if at else ''))
    return world


SOFT = '<contact><ode><kp>1e6</kp><kd>100</kd><min_depth>0.0005</min_depth><max_vel>0.1</max_vel></ode></contact>'      # max_vel: a load that sinks in a little is pushed out gently


def boxes(parts, col, mu=None):
    """Solid, visible boxes of one link. parts: name -> [x, y, z, size x, y, z]."""
    out = ''
    for k, b in parts.items():
        q = '<pose>{:.4f} {:.4f} {:.4f} 0 0 0</pose><geometry><box><size>{:.4f} {:.4f} {:.4f}</size></box></geometry>'.format(*b); out += f'<collision name="{k}">{q}<surface><friction><ode><mu>{mu or 1}</mu><mu2>{mu or 1}</mu2></ode></friction>{SOFT}</surface></collision><visual name="{k}"><cast_shadows>false</cast_shadows>{q}<material><ambient>{col} 1</ambient><diffuse>{col} 1</diffuse></material></visual>'
    return out


def inertial(parts):
    """One <inertial> for bodies on the robot's middle plane. parts: (kg, x, z, (ixx, iyy, izz) about its own centre)."""
    M = sum(p[0] for p in parts); X, Z = (sum(p[0]*p[i] for p in parts)/M for i in (1, 2)); I = [sum(i[j]+m*d for m, x, z, i in parts for d in [((z-Z)**2, (x-X)**2+(z-Z)**2, (x-X)**2)[j]]) for j in range(3)]
    return f'<inertial><pose>{X:.4f} 0 {Z:.4f} 0 0 0</pose><mass>{M:.4f}</mass><inertia><ixx>{I[0]:.5f}</ixx><iyy>{I[1]:.5f}</iyy><izz>{I[2]:.5f}</izz></inertia></inertial>'


def brick(kg, a, b, c):
    """Moments of inertia of a box; never less than 0.004, because the solver gets restless with very flat parts."""
    return tuple(max(.004, kg*(p*p+q*q)/12) for p, q in ((b, c), (a, c), (a, b)))


def fork():
    """(what is added to the robot's base, its own <inertial>, the links and joints of the fork). The stages slide one above the other between the rails; only the last one carries. One common drive moves them all by the same length."""
    d, load = PAY['deck'], PAY['load']; x, y, z, a, b, c = d['plate']; L_, W, H = d['rail']; low = z+c/2; h = d['top']+d['lip_h']-low; ry = d['rail_y']; parts = {'deck_plate': d['plate']}; n = FORK['stages']; sa, sb, sc = FORK['stage']
    for s, q in (('l', 1), ('r', -1)):
        parts.update({f'rail_{s}': [0, q*ry, d['top']-H/2, L_, W, H], f'deck_arm_{s}': [0, q*(b/2+d['lip_y'])/2, z, .16, d['lip_y']-b/2, c], f'lip_{s}': [0, q*d['lip_y'], low+h/2, .16, .01, h], f'lip_front_{s}': [d['lip_x'], q*.135, low+h/2, .01, .07, h], f'lip_back_{s}': [-d['lip_x'], q*.135, low+h/2, .01, .07, h]})
    joint = lambda name, up, down, axis, top, N: f'<joint name="{name}" type="prismatic"><parent>{up}</parent><child>{down}</child><axis><xyz>{axis}</xyz><limit><lower>0</lower><upper>{top:.4f}</upper><effort>{N}</effort></limit></axis></joint>'
    link = lambda name, z, kg, size, body: f'<link name="{name}"><pose>0 0 {z:.4f} 0 0 0</pose><inertial><mass>{kg}</mass><inertia><ixx>{brick(kg, *size)[0]:.5f}</ixx><iyy>{brick(kg, *size)[1]:.5f}</iyy><izz>{brick(kg, *size)[2]:.5f}</izz></inertia></inertial>{body}</link>'
    out = link('fork_carriage', z-.03, FORK['carriage_kg'], (.3, .12, .04), '')+joint('fork_lift', 'base', 'fork_carriage', '0 0 1', FORK['high']+.005, FORK['lift_N']); up = 'fork_carriage'
    for i in range(1, n+1):
        name = f'fork_stage_{i}'; solid = boxes({'fork': [0, 0, 0, sa, sb, sc]}, '0.75 0.77 0.80', load['fork_contact_mu'])
        if i == n:
            p = FORK['retention']; h, thick, width, inside = (p[k] for k in ('height','thickness','width','inner_x'))
            stops = {f'retain_{suffix}':[sign*(inside+thick/2),0,sc/2+h/2,thick,width,h] for suffix,sign in [('near',-1),('far',1)]}
            solid += boxes(stops, '0.9 0.6 0.1', load['fork_contact_mu'])
        out += link(name, d['top']-FORK['below']-(n-i+.5)*sc, FORK['stage_kg'], FORK['stage'], solid)+joint(f'fork_{i}', up, name, '1 0 0', REACH/n+.005, FORK['slide_N']); up = name
    # Four finite-stroke parking shoes remain within body outline and above floor when stowed.
    foot=FORK['support']; size=tuple(foot[k] for k in ('sx','sy','sz')); iz=foot['clearance']+foot['sz']/2
    for i,(x,y) in enumerate(((foot['x'],foot['y']),(foot['x'],-foot['y']),(-foot['x'],foot['y']),(-foot['x'],-foot['y']))):
        name=f'support_{i}'; ii=brick(foot['mass_kg'],*size)
        out+=f'<link name="{name}"><pose>{x} {y} {iz} 0 0 0</pose><inertial><mass>{foot["mass_kg"]}</mass><inertia><ixx>{ii[0]}</ixx><iyy>{ii[1]}</iyy><izz>{ii[2]}</izz></inertia></inertial>{boxes({"pad":[0,0,0,*size]}, "0.12 0.12 0.12",foot["mu"])}</link>'+joint(f'support_joint_{i}','base',name,'0 0 -1',foot['stroke'],foot['force_N'])
    return boxes(parts, '0.20 0.22 0.25', load['mu']), inertial([(48.3, -.02, .14, (1.6, 1.6, 1.9)), (d['kg'], 0, .89, brick(d['kg'], a, b, .08))]), out


def stand_parts(p):
    """(rails, their frame) of one place, in the frame of the robot on the pad: on a frame behind the tote of a docking station, or on the shelf of a rack."""
    r = PAY['rails']; top = PAY['deck']['top']; z = top-r['height']/2; far = 1.40; mid, long = (r['front']+r['back'])/2, r['back']-r['front']; rail = {f'rail_{s}': [mid, q*r['y'], z, long, r['width'], r['height']] for s, q in (('l', 1), ('r', -1))}; frame = {}
    if PLACES[p]['kind'] == 'pallet':
        for s, q in (('l', 1), ('r', -1)):
            frame.update({f'frame_arm_{s}': [(r['back']+far)/2, q*r['y'], z, far-r['back'], r['width'], r['height']], f'frame_post_{s}': [far, q*r['y'], (PALLET+top)/2, .05, .05, top-PALLET], f'frame_foot_{s}': [far+.05, q*r['y'], PALLET+.01, .25, .12, .02]})
        frame['frame_bar'] = [far, 0, z, .05, 2*r['y']-.05, r['height']]
    return rail, frame


def stand(p):
    rail, frame = stand_parts(p); x, y, w = G[pad(p)]['work']; return f'\n  <model name="HND-{p}"><static>true</static><pose>{x} {y} 0 0 0 {math.radians(w):.6f}</pose><link name="link">{boxes(rail, "0.95 0.75 0.10", PAY["load"]["mu"])}{boxes(frame, "0.45 0.47 0.50")}</link></model>'


def pad(p):
    """The pad behind the name of a place."""
    return DOCK['stations'][p]['pad'] if p in DOCK['stations'] else p


def carrier(name, v):
    """One load: a free body on the rails of its place, or shifted from there by off = [along, sideways, degrees]."""
    c = PAY['load']; a, b, h = c['size']; kg = v.get('kg', c['kg']); x, y, w = rails_at(pad(v['at']), G); u, s, turn = v.get('off', (0, 0, 0)); I = brick(kg, a, b, h); part = {'body': [0, 0, 0, a, b, h]}
    return f'\n  <model name="{name}"><allow_auto_disable>{str(c["allow_auto_disable"]).lower()}</allow_auto_disable><pose>{x+u*math.cos(w)-s*math.sin(w):.4f} {y+u*math.sin(w)+s*math.cos(w):.4f} {PAY["deck"]["top"]+h/2+.001:.4f} 0 0 {w+math.radians(turn):.6f}</pose><link name="link"><inertial><mass>{kg}</mass><inertia><ixx>{I[0]:.5f}</ixx><iyy>{I[1]:.5f}</iyy><izz>{I[2]:.5f}</izz></inertia></inertial>{boxes(part, "0.10 0.45 0.75", c["fork_contact_mu"])}</link></model>'


# Rack A1 as it is drawn, in its own frame: closed below the shelf and above the slot; in between a full half, a post, the back and the tote that is drawn in the slot. Its outline on the floor stays the same
SLOT = {'low': [0, 0, .436, 1.1, 3.8, .872], 'high': [0, 0, 1.82, 1.1, 3.8, .96], 'north': [0, .93, 1.106, 1.1, 1.94, .468], 'post': [0, -1.855, 1.106, 1.1, .09, .468], 'back': [-.525, -.925, 1.106, .05, 1.77, .468], 'tote': [0, -1.37, .992, .51, .34, .24]}


def slot(world):
    """Rack A1 with its slot open."""
    old = re.findall(r'<model name="A1">.*?</model>', world, re.S); assert len(old) == 1; solid_ = re.findall(r'<collision name="collision_0">.*?</collision>', old[0], re.S); assert len(solid_) == 1 and old[0].count('<collision') == 1
    new = ''.join('<collision name="{}"><pose>{} {} {} 0 0 0</pose><geometry><box><size>{} {} {}</size></box></geometry></collision>'.format(k, *b) for k, b in SLOT.items()); return world.replace(old[0], old[0].replace(solid_[0], new))


def handler(out, name, scene):
    """The fork's drives and all switches."""
    f = scene.get('fork_faults', {}).get(name, {}); one = lambda k, v: f'<{k}>{v}</{k}>'
    return f'\n  <plugin name="handler" filename="{ROOT}/install/lib/fleet_control/libhandler.so">'+one('robot', name)+one('log', os.path.abspath(out)+'/payload.csv')+''.join(one('load', k) for k, v in scene['loads'].items() if not v.get('missing'))+''.join(one('place', p) for p in scene['places'])+''.join(one(k, FORK[k]) for k in ('slide_mps', 'lift_mps', 'slide_N', 'lift_N', 'stowed_m'))+one('switch_N', PAY['checks']['switch_N'])+''.join(one(k, v) for k,v in FORK['parking'].items())+''.join(one('support_'+k, FORK['support'][k]) for k in ('stroke','force_N','kp_N_m','kd_Ns_m','switch_N','stow_m','mass_kg'))+''.join(one(k, float(f[k])) for k in ('jam_out', 'jam_down', 'shove_s', 'times') if k in f)+'</plugin>'


def robot(n, pose, extra='', top=None):
    """The body is two full-radius cylinders with a 3 cm slot at lidar height, like the real base. The block inside the slot is what other robots' lidars see."""
    w, h, sep = .0985, CFG['robot']['height'], .4044; x, y, a = pose; ros = f'<ros><namespace>/{n}</namespace>'; soft = '<ode><kp>1e6</kp><kd>100</kd><min_depth>0.0005</min_depth><max_vel>1.0</max_vel></ode>'
    wheels = ''.join(f'''
    <link name="wheel_{s}"><pose>0 {k*sep/2} {w} -1.5707963 0 0</pose><inertial><mass>1.82</mass><inertia><ixx>0.005</ixx><iyy>0.005</iyy><izz>0.0084</izz></inertia></inertial>
      <collision name="tyre"><geometry><cylinder><radius>{w}</radius><length>0.04</length></cylinder></geometry><surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction><contact>{soft}</contact></surface></collision></link>
    <joint name="wheel_{s}_joint" type="revolute"><parent>base</parent><child>wheel_{s}</child><axis><xyz>0 0 1</xyz><dynamics><damping>0.5</damping><friction>0.2</friction></dynamics></axis></joint>''' for s, k in (('left', 1), ('right', -1)))
    casters = ''.join(f'<collision name="caster_{i}"><pose>{cx} {cy} 0.0255 0 0 0</pose><geometry><sphere><radius>0.025</radius></sphere></geometry><surface><friction><ode><mu>0.01</mu><mu2>0.01</mu2></ode></friction><contact>{soft}</contact></surface></collision>'
                      for i, (cx, cy) in enumerate(((.1535, .102), (.1535, -.102), (-.1895, .102), (-.1895, -.102))))
    weight = '<inertial><pose>-0.02 0 0.14 0 0 0</pose><mass>48.3</mass><inertia><ixx>1.6</ixx><iyy>1.6</iyy><izz>1.9</izz></inertia></inertial>'; above = more = ''
    if top:                                                                      # Phase 8: deck and fork
        above, weight, more = top
    return f'''
  <model name="{n}"><pose>{x} {y} 0 0 0 {math.radians(a):.6f}</pose>
    <link name="base">
      {weight}
      <visual name="visual"><cast_shadows>false</cast_shadows><geometry><mesh><uri>model://fleet_robots/meshes/{n.lower()}.obj</uri></mesh></geometry></visual>
      <visual name="drawbar"><transparency>0</transparency><visible>false</visible><pose>-0.35 0 0.15 0 0 0</pose><geometry><box><size>0.24 0.06 0.05</size></box></geometry><material><ambient>1 0.75 0.1 1</ambient><diffuse>1 0.75 0.1 1</diffuse></material></visual>
      {cyl('body_low', .03, .08, R)}{cyl('body_top', .109, .30, R)}{cyl('tower', .30, h, .262)}
      <collision name="body_slot"><pose>-0.0758 0 0.0945 0 0 0</pose><geometry><box><size>0.3485 0.444 0.028</size></box></geometry></collision>{casters}
      <sensor name="lidar" type="ray"><pose>0.202 0 0.0945 0 0 0</pose><update_rate>10</update_rate><always_on>true</always_on>
        <ray><scan><horizontal><samples>441</samples><resolution>1</resolution><min_angle>-1.919862</min_angle><max_angle>1.919862</max_angle></horizontal></scan><range><min>0.05</min><max>25.0</max><resolution>0.001</resolution></range>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></ray>
        <plugin name="lidar" filename="libgazebo_ros_ray_sensor.so">{ros}<remapping>~/out:=scan</remapping></ros><output_type>sensor_msgs/LaserScan</output_type><frame_name>{n}/lidar</frame_name></plugin></sensor>
      <sensor name="contacts" type="contact"><always_on>true</always_on><update_rate>50</update_rate><contact><collision>body_low</collision><collision>body_top</collision><collision>tower</collision></contact>
        <plugin name="contacts" filename="libgazebo_ros_bumper.so"><ros><namespace>/truth/{n}</namespace><remapping>bumper_states:=contacts</remapping></ros><frame_name>map</frame_name></plugin></sensor>{extra}{above}
    </link>{wheels}{more}
    <plugin name="drive" filename="libgazebo_ros_diff_drive.so">{ros}<remapping>/tf:=/{n}/tf</remapping></ros><update_rate>30</update_rate><left_joint>wheel_left_joint</left_joint><right_joint>wheel_right_joint</right_joint>
      <wheel_separation>{sep}</wheel_separation><wheel_diameter>{2*w}</wheel_diameter><max_wheel_torque>6.0</max_wheel_torque><max_wheel_acceleration>2.0</max_wheel_acceleration>
      <publish_odom>true</publish_odom><publish_odom_tf>true</publish_odom_tf><publish_wheel_tf>false</publish_wheel_tf><odometry_source>0</odometry_source><odometry_frame>{n}/odom</odometry_frame><robot_base_frame>{n}/base_footprint</robot_base_frame></plugin>
    <plugin name="true_pose" filename="libgazebo_ros_p3d.so"><ros><namespace>/truth/{n}</namespace><remapping>odom:=pose</remapping></ros><body_name>base</body_name><frame_name>map</frame_name><update_rate>50</update_rate></plugin>
  </model>'''


def camera(out, w, h, fps):
    return f'''
  <plugin name="state" filename="libgazebo_ros_state.so"><ros><namespace>/lab</namespace></ros><update_rate>1.0</update_rate></plugin>
  <model name="observer"><pose>20 -18 33 0 0.843 1.5708</pose><link name="link"><gravity>false</gravity><kinematic>true</kinematic><inertial><mass>1</mass></inertial>
    <sensor name="observer" type="camera"><always_on>true</always_on><update_rate>{fps}</update_rate>
      <camera><horizontal_fov>1.047</horizontal_fov><image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image><clip><near>0.1</near><far>200</far></clip></camera>
      <plugin name="film" filename="{ROOT}/plugins/libfilm.so"><dir>{out}</dir></plugin></sensor></link></model>'''


def main(out, names, opt):
    os.makedirs(os.path.join(MODEL, 'meshes'), exist_ok=True); os.makedirs(out, exist_ok=True); add = ''
    open(os.path.join(MODEL, 'model.config'), 'w').write('<?xml version="1.0"?>\n<model><name>fleet_robots</name><version>1.0</version><sdf version="1.6">model.sdf</sdf><author><name>generated</name></author><description>Robot meshes, written by scripts/make_run.py</description></model>\n')
    open(os.path.join(MODEL, 'model.sdf'), 'w').write('<?xml version="1.0"?>\n<sdf version="1.6"><model name="fleet_robots"><static>true</static><link name="link"/></model></sdf>\n')
    scene = json.load(open(out+'/scenario.json')) if os.path.exists(out+'/scenario.json') else {}; dock = scene.get('dock') or {}; eyes = [n for n in names if dock and n in DOCK['robots']]; freight = scene.get('loads') or {}; forks = [n for n in names if freight and n in PAY['robots']]; assert len(forks) == bool(freight), 'loads need the robot with the fork'; picture = lambda name, mesh, x, y: f'\n  <model name="{name}"><static>true</static><pose>{x} {y} 0 0 0 0</pose><link name="link"><visual name="v"><cast_shadows>false</cast_shadows><geometry><mesh><uri>model://fleet_robots/meshes/{mesh}.obj</uri></mesh></geometry></visual></link></model>'
    markings(); add += picture('REPAIR-BAY', 'repair', 0, 0)+''.join(picture(z['id'], 'tile', (z['box'][0]+z['box'][2])/2, (z['box'][1]+z['box'][3])/2) for z in scene.get('site', {}).get('tiles', []))
    add += f'\n  <plugin name="tow" filename="{ROOT}/install/lib/fleet_control/libtow.so"><log>{os.path.abspath(out)}/tow.csv</log><break_N>{scene.get("snap_N") or 400}</break_N><drive_guard>true</drive_guard><drive_guard_log>{os.path.abspath(out)}/drive_guard.csv</drive_guard_log></plugin>'
    surface_map(); nav = open(os.path.join(ROOT, 'config', 'nav2.yaml')).read(); laws = yaml.safe_load(open(os.path.join(ROOT, 'config', 'controllers.yaml'))); test = json.loads(os.environ.get('FLEET_TEST_LAWS', '{}'))      # only the failure tests set this
    opt_of = lambda name, default: opt[opt.index(name)+1] if name in opt else default; same, speed = opt_of('--controller', None), float(opt_of('--speed', 1)); chosen = {}
    for n in names:
        c = CFG['robots'][n]; p = G[c['bay']]['work']; mesh(n, tuple(c['colour'])); add += robot(n, p, eye(n) if n in eyes else '', fork() if n in forks else None)
        open(os.path.join(out, n+'.yaml'), 'w').write(nav.replace('R00', n).replace('START_YAW', f'{math.radians(p[2]):.5f}').replace('START_X', f'{p[0]:.3f}').replace('START_Y', f'{p[1]:.3f}').replace('RADIUS', str(R)))
        law = same or c['controller']; chosen[n] = {'controller': law, 'parameters': {**laws.get(law, {}), **test.get(n, {})}}
        if law != 'baseline':                                                    # our own controller replaces Nav2's controller server and velocity smoother
            text = open(os.path.join(out, n+'.yaml')).read(); text = re.sub(rf'^/{n}/(controller_server|local_costmap/local_costmap|velocity_smoother):.*?(?=^/|\Z)', '', text, flags=re.S | re.M).replace('[amcl, velocity_smoother, controller_server]', '[amcl]')
            open(os.path.join(out, n+'.yaml'), 'w').write(text+'\n'+yaml.safe_dump({f'/{n}/lane_controller': {'ros__parameters': {'use_sim_time': False, 'controller': law, 'log': os.path.abspath(out)+f'/control_{n}.csv', 'law': {k: float(v) for k, v in chosen[n]['parameters'].items() if not k.startswith('test_')}, **{k: float(v) for k, v in chosen[n]['parameters'].items() if k.startswith('test_')}}}}))
    json.dump(chosen, open(os.path.join(out, 'controllers.json'), 'w'), indent=1)
    if freight:
        add += ''.join(stand(p) for p in scene['places'])+''.join(carrier(k, v) for k, v in freight.items() if not v.get('missing'))+handler(out, forks[0], scene)
    if '--film' in opt:
        add += camera(os.path.abspath(out), *opt[opt.index('--film')+1].split('x'))
    if '--box' in opt:                                                           # fault test: something nobody told the robots about
        x, y = opt[opt.index('--box')+1].split(','); add += f'\n  <model name="SURPRISE-BOX"><static>true</static><pose>{x} {y} 0.3 0 0 0</pose><link name="link"><collision name="c"><geometry><box><size>0.6 0.6 0.6</size></box></geometry></collision><visual name="v"><geometry><box><size>0.6 0.6 0.6</size></box></geometry></visual></link></model>'
    if dock:
        c = DOCK['camera']; json.dump({n: {'camera': dict(zip(('translation.x', 'translation.y', 'translation.z', 'rotation.x', 'rotation.y', 'rotation.z', 'rotation.w'), (c['x'], 0.0, c['z'], *optical(c['pitch'])))), 'estimator': {'test_noise_scale': c['noise'], 'test_dropout': c['dropout']}, 'supervisor': DOCK['supervisor']} for n in eyes}, open(os.path.join(out, 'docking.json'), 'w'), indent=1)
    w = loads(open(os.path.join(ROOT, 'world', 'worlds', 'warehouse.world')).read(), dock); rate = '<real_time_update_rate>1000</real_time_update_rate>'; assert w.count(rate) == 1
    w = slot(w) if any(PLACES[p].get('model') == 'A1' for p in scene.get('places', ())) else w
    w = w.replace(rate, rate.replace('1000', str(round((1000+60*len(names))*speed)))+'<ode><solver><type>quick</type><iters>50</iters><sor>1.3</sor><island_threads>4</island_threads></solver></ode>')      # Gazebo's default solver, but robots are solved in parallel.
    # Gazebo never makes up for a slow step; the slightly higher step ceiling lets it, which holds eight robots near 1.0x real time instead of 0.8x
    i = w.rindex('</world>'); open(os.path.join(out, 'run.world'), 'w').write(w[:i]+add+'\n  '+w[i:])
    shutil.copy(os.path.join(ROOT, 'config', 'fleet.yaml'), out); used = [os.path.join(d, f) for d in ('config', 'launch', 'scripts', 'maps', 'plugins', 'src/fleet_control/src', 'src/fleet_control/plugins', 'src/fleet_control/include/fleet_control', 'install/lib/fleet_control') for f in sorted(os.listdir(os.path.join(ROOT, d))) if os.path.isfile(os.path.join(ROOT, d, f))]
    used += sorted(os.path.relpath(os.path.join(d, f), ROOT) for top in ('src/wdl_msgs', 'src/wdl_core', 'src/wdl_perception', 'src/wdl_docking', 'install/lib/wdl_perception', 'install/lib/wdl_docking') for d, _, fs in os.walk(os.path.join(ROOT, top)) for f in fs) if dock else []
    open(os.path.join(out, 'inputs.sha256'), 'w').write(''.join(f'{hashlib.sha256(open(os.path.join(ROOT, f), "rb").read()).hexdigest()}  {f}\n' for f in used))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2].split(','), sys.argv[3:]); print('run folder ready:', sys.argv[1])
