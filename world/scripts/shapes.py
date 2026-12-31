"""Low-poly shapes. Each function fills a Mesh in local coordinates: x along the object's length, z up, floor at z = 0."""
import math
import os
import random

from PIL import Image, ImageDraw, ImageFont

FONT = '/usr/share/fonts/truetype/liberation2/LiberationSans-Bold.ttf'
STEEL, DARK, WHITE = (96, 104, 116), (52, 56, 62), (236, 238, 240)
WOOD, WOOD_D, CARD, CARD_D = (190, 148, 96), (150, 112, 68), (202, 164, 112), (182, 142, 92)
BLUE, ORANGE, YELLOW, GREEN, RED = (38, 82, 156), (228, 112, 32), (246, 196, 28), (52, 150, 78), (200, 52, 44)
TOTES = [(44, 98, 178), (206, 72, 48), (58, 148, 92), (232, 178, 44), (92, 98, 110)]


class Mesh:
    def __init__(self, texdir):
        self.v, self.faces, self.tex, self.texdir = [], {}, {}, texdir

    def quad(self, pts, n, mat, uv=None):
        i = len(self.v)+1; self.v += [(p, n, t) for p, t in zip(pts, uv or [(0, 0)]*4)]
        self.faces.setdefault(mat, []).append((i, i+1, i+2, i+3))

    def box(self, x, y, z, sx, sy, sz, col, yaw=0.0):
        """Centre x, y; z is the BOTTOM."""
        a, b = sx/2, sy/2; c, s = math.cos(yaw), math.sin(yaw)
        P = lambda u, v, w: (x+c*u-s*v, y+s*u+c*v, w); R = lambda u, v, w: (c*u-s*v, s*u+c*v, w); t = z+sz
        for q, n in ((((-a, -b, t), (a, -b, t), (a, b, t), (-a, b, t)), (0, 0, 1)), (((-a, b, z), (a, b, z), (a, -b, z), (-a, -b, z)), (0, 0, -1)),
                     (((a, -b, z), (a, b, z), (a, b, t), (a, -b, t)), (1, 0, 0)), (((-a, b, z), (-a, -b, z), (-a, -b, t), (-a, b, t)), (-1, 0, 0)),
                     (((a, b, z), (-a, b, z), (-a, b, t), (a, b, t)), (0, 1, 0)), (((-a, -b, z), (a, -b, z), (a, -b, t), (-a, -b, t)), (0, -1, 0))):
            self.quad([P(*p) for p in q], R(*n), col)

    def cyl(self, x, y, z, r, h, col, r2=None, n=18):
        r2 = r if r2 is None else r2
        for i in range(n):
            a, b = 2*math.pi*i/n, 2*math.pi*(i+1)/n; m = (a+b)/2
            A, B = (math.cos(a), math.sin(a)), (math.cos(b), math.sin(b))
            self.quad([(x+r*A[0], y+r*A[1], z), (x+r*B[0], y+r*B[1], z), (x+r2*B[0], y+r2*B[1], z+h), (x+r2*A[0], y+r2*A[1], z+h)], (math.cos(m), math.sin(m), 0), col)
            self.quad([(x, y, z+h), (x+r2*A[0], y+r2*A[1], z+h), (x+r2*B[0], y+r2*B[1], z+h), (x, y, z+h)], (0, 0, 1), col)

    def label(self, text, c, facing, w, h, bg=WHITE, fg=(20, 24, 30), tilt=0.0):
        """Textured plate centred at c. facing = heading in radians; tilt 0 is upright, pi/2 lies flat."""
        name = text_png(self.texdir, text, w/h, bg, fg)
        cf, sf = math.cos(facing), math.sin(facing); r = (-sf, cf, 0); u = (-cf*math.sin(tilt), -sf*math.sin(tilt), math.cos(tilt))
        n = (cf*math.cos(tilt), sf*math.cos(tilt), math.sin(tilt))
        P = lambda i, j: tuple(c[k]+r[k]*i*w/2+u[k]*j*h/2+n[k]*0.006 for k in range(3))
        self.quad([P(-1, -1), P(1, -1), P(1, 1), P(-1, 1)], n, name, [(0, 0), (1, 0), (1, 1), (0, 1)])

    def write(self, path):
        base = os.path.splitext(os.path.basename(path))[0]
        with open(path, 'w') as f:
            f.write(f'mtllib {base}.mtl\no {base}\n')
            f.writelines('v %.4f %.4f %.4f\n' % p for p, _, _ in self.v); f.writelines('vt %.4f %.4f\n' % t for _, _, t in self.v)
            f.writelines('vn %.4f %.4f %.4f\n' % n for _, n, _ in self.v)
            for m, fs in self.faces.items():
                f.write(f'usemtl {mat_name(m)}\n')
                for a, b, c, d in fs:
                    f.write('f %d/%d/%d %d/%d/%d %d/%d/%d\n' % (a, a, a, b, b, b, c, c, c))
                    if self.v[c-1][0] != self.v[d-1][0] and self.v[a-1][0] != self.v[d-1][0]:
                        f.write('f %d/%d/%d %d/%d/%d %d/%d/%d\n' % (a, a, a, c, c, c, d, d, d))
        with open(path[:-4]+'.mtl', 'w') as f:
            for m in self.faces:
                col = (1, 1, 1) if isinstance(m, str) else tuple(v/255 for v in m); k = '%.4f %.4f %.4f' % col
                f.write(f'newmtl {mat_name(m)}\nKa {k}\nKd {k}\nKs 0.02 0.02 0.02\nNs 5\nd 1\nillum 2\n'+(f'map_Kd {m}\n' if isinstance(m, str) else '')+'\n')


def mat_name(m):
    return 'tex_'+m[:-4] if isinstance(m, str) else 'c_%d_%d_%d' % tuple(m)


def text_png(texdir, text, aspect, bg, fg):
    name = 'txt_'+''.join(ch if ch.isalnum() else '_' for ch in text)+'_%02x%02x%02x_%d.png' % (*bg, round(aspect*10))
    p = os.path.join(texdir, name)
    if not os.path.exists(p):
        H = 128; W = max(32, int(H*aspect)); im = Image.new('RGB', (W, H), tuple(bg)); d = ImageDraw.Draw(im); s = 100
        while s > 8:
            f = ImageFont.truetype(FONT, s); bb = d.textbbox((0, 0), text, font=f)
            if bb[2]-bb[0] <= W*0.9 and bb[3]-bb[1] <= H*0.72:
                break
            s -= 2
        d.text(((W-bb[2]-bb[0])/2, (H-bb[3]-bb[1])/2), text, font=f, fill=tuple(fg)); d.rectangle((2, 2, W-3, H-3), outline=tuple(fg), width=3); im.save(p)
    return name


def tote(m, x, y, z, col, k=1.0, yaw=0.0):
    """Asymmetric tote: body, off-centre step, off-centre lip. Same idea and proportions as the docking lab's tote.yaml, scaled."""
    c, s = math.cos(yaw), math.sin(yaw); dark = tuple(int(v*.72) for v in col)
    for cx, cy, z0, a, b, h, cc in ((0, 0, 0, .40, .60, .28, col), (-.08, .17, .28, .20, .22, .10, dark), (-.23, -.18, .04, .06, .16, .12, dark)):
        m.box(x+k*(c*cx-s*cy), y+k*(s*cx+c*cy), z+k*z0, k*a, k*b, k*h, cc, yaw)


def carton(m, x, y, z, a, b, h, r):
    col = r.choice([CARD, CARD_D, (212, 178, 130)]); m.box(x, y, z, a, b, h, col); m.box(x, y, z+h, a, .05, .003, (228, 206, 160))


def deck(m, z=0.0):
    for y in (-.35, 0, .35):
        m.box(0, y, z, 1.2, .1, .1, WOOD_D)
    for x in (-.5, -.25, 0, .25, .5):
        m.box(x, 0, z+.1, .2, .8, .044, WOOD)


def pallet(m, load, r):
    if load == 'empty':
        for i in range(6):
            deck(m, i*.144)
        return
    deck(m); z = .144
    if load == 'crates':
        for k in range(3):
            for i in range(3):
                for j in range(2):
                    if k < 2 or r.random() < .7:
                        carton(m, -.4+.4*i, -.2+.4*j, z+.3*k, .385, .385, .295, r)
    elif load == 'totes':
        for k in range(2):
            for i, x in enumerate((-.38, .04, .44)):
                tote(m, x, 0, z+.36*k, r.choice(TOTES), .9)
    elif load == 'totes_empty':
        for i, x in enumerate((-.38, .04, .44)):
            for k in range(4):
                m.box(x, 0, z+.24*k, .38, .56, .22, TOTES[(i*2) % 5])
    elif load == 'quarantine':
        for x in (-.3, .3):
            m.box(x, 0, z, .5, .6, .4, RED); m.box(x, 0, z+.4, .5, .08, .003, WHITE)
    elif load == 'wrapped':
        for k in range(3):
            m.box(0, 0, z+.4*k, 1.14, .76, .38, (186, 206, 222) if k % 2 else (170, 194, 214))
        m.box(0, 0, z+1.18, 1.14, .76, .03, (208, 222, 234)); m.label('OUTBOUND', (-.572, 0, .85), math.pi, .5, .2)


def rack(m, size, faces, name, r):
    dep, L, H = size; shelves = (.28, .86, 1.44); half = 2 if faces == 'WE' else 1
    m.box(0, 0, 0, dep-.06, L-.06, .1, (70, 74, 82))                                                # solid plinth, seen by a floor-level LiDAR
    for y in (-L/2+.05, 0, L/2-.05):
        for x in ((-dep/2+.04, 0, dep/2-.04) if half == 2 else (-dep/2+.04, dep/2-.04)):
            m.box(x, y, 0, .08, .08, H, BLUE)
    cx = (-dep/4, dep/4) if half == 2 else (0,)
    for z in shelves:
        for x in ((-dep/2+.03, dep/2-.03)):
            m.box(x, 0, z-.1, .05, L-.1, .1, ORANGE)
        m.box(0, 0, z-.03, dep-.1, L-.1, .03, (164, 170, 178))
    for x in cx:
        face = 'E' if (half == 2 and x > 0) or (half == 1 and faces == 'E') else 'W'
        for b, yb in enumerate((-L/4, L/4)):
            stow_bay = b == (0 if face == 'E' else 1)                                               # the bay in front of the stowing pad
            m.box(x, yb, .1, .8, 1.5, .12, WOOD_D)
            for lv, z in enumerate(shelves):
                if stow_bay and lv == 1:                                                           # open slot at robot height
                    s = 1 if face == 'E' else -1
                    m.box(x, yb, z, dep/half-.2, 1.55, .012, GREEN); m.label('STOW '+name+face, (s*(dep/2+.006), yb, z-.05), 0 if s > 0 else math.pi, .9, .1, GREEN, WHITE)
                    tote(m, x, yb-.42, z+.012, TOTES[(ord(name[0])+b) % 5], .85, 0 if s < 0 else math.pi)
                elif lv == 2 or r.random() < .6:
                    for i in range(3):
                        if r.random() < .9:
                            carton(m, x+r.uniform(-.03, .03), yb-.52+.52*i, z, min(.72, dep/half-.25), .47, r.uniform(.3, .46), r)
                else:
                    for i in range(3):
                        tote(m, x, yb-.52+.52*i, z, r.choice(TOTES), .8, 0 if face == 'W' else math.pi)
    for s in (-1, 1):
        m.box(0, s*(L/2-.02), .35, dep*.94, .03, 1.75, (208, 212, 218)); m.label(name, (0, s*(L/2), 1.6), s*math.pi/2, .8, .5, BLUE, WHITE)
        m.box(0, s*(L/2-.015), .0, dep, .03, .35, YELLOW)


def table(m, size, load, r):
    a, b, h = size; m.box(0, 0, h-.06, a, b, .06, (214, 218, 222)); m.box(0, 0, 0, a-.1, b-.1, .12, DARK); m.box(0, -b/2+.02, h-.2, a, .03, .14, (152, 108, 196))
    for x in (-a/2+.06, a/2-.06):
        for y in (-b/2+.06, b/2-.06):
            m.box(x, y, 0, .08, .08, h, STEEL)
    if load == 'bins':
        for i in range(4):
            col = TOTES[i]; x = -.84+.56*i; m.box(x, .08, h, .46, .5, .16, col); m.box(x, .08, h+.16, .38, .42, .004, tuple(int(v*.45) for v in col))
            for k in range(4):
                m.box(x-.1+.2*(k % 2), -.02+.2*(k//2), h+.12, .1, .1, .09, r.choice([(240, 240, 236), (250, 200, 60), (120, 200, 220)]))
    else:
        for i in range(3):
            tote(m, -.75+.75*i, .05, h, TOTES[(i+1) % 5], .8, math.pi/2)


def conveyor(m, size, load, r):
    a, b, h = size
    for y in (-b/2+.04, b/2-.04):
        m.box(0, y, h-.14, a, .07, .16, STEEL)
    n = int(a/.14)
    for i in range(n):
        m.box(-a/2+.08+i*(a-.16)/(n-1), 0, h-.07, .06, b-.16, .06, (206, 210, 214))
    for x in [-a/2+.12+i*(a-.24)/max(1, round(a/1.6)) for i in range(round(a/1.6)+1)]:
        m.box(x, 0, 0, .1, b-.06, h-.14, (76, 82, 92))
    m.box(0, 0, 0, a-.1, b-.3, .08, DARK)
    for i in range(load):
        x = -a/2+a*(i+.5)/load; tote(m, x, 0, h-.005, TOTES[i % 5], .85) if i % 2 == 0 else carton(m, x, 0, h-.005, .5, .4, .32, r)


def charger(m, name):                          # local +x points from the wall towards the robot
    d, w, h = .35, .6, 1.15
    m.box(-.04, 0, 0, d-.08, w, h, (238, 240, 242)); m.box(-.04, 0, h, d-.04, w+.04, .04, GREEN); m.box(-.04, 0, 0, d-.06, w+.02, .1, DARK)
    m.box(d/2-.05, 0, .04, .09, .44, .2, DARK); m.box(d/2-.008, 0, .1, .012, .06, .06, (220, 180, 60))              # dock face with contacts
    m.box(d/2-.075, 0, .62, .012, .3, .2, (30, 60, 44)); m.box(d/2-.068, 0, .68, .008, .2, .05, (120, 240, 150))
    m.label(name, (d/2-.074, 0, .98), 0, .54, .2, GREEN, WHITE); m.label(name[-2:], (-.04, 0, h+.04), math.pi, .5, .28, GREEN, WHITE, math.pi/2)


def misc(m, o, size, r):
    t = o['type']; a, b, h = size
    if t == 'desk':
        m.box(0, 0, .74, a, b, .04, (200, 178, 146)); m.box(0, -b/2+.2, 0, a-.08, .36, .74, STEEL); m.box(0, b/2-.05, 0, a-.08, .06, .74, STEEL); m.box(0, 0, 0, a, b, .06, DARK)
        m.box(-.1, .1, .78, .06, .56, .32, DARK); m.box(-.066, .1, .8, .01, .5, .27, (96, 176, 224))
    elif t == 'plinth':
        m.box(0, 0, 0, a, b, .06, YELLOW); m.cyl(0, 0, .06, .26, h-.06, STEEL); m.cyl(0, 0, h-.01, .2, .012, DARK); m.label(o['label'], (0, -b/2-.002, .03), -math.pi/2, .6, .055, YELLOW)
        m.label(o['label'], (0, -.262, .26), -math.pi/2, .4, .14, YELLOW)
    elif t == 'arch':
        for y in (-b/2+.05, b/2-.05):
            m.box(0, y, 0, .3, .08, h, WHITE)
        m.box(0, 0, h-.16, .4, b, .16, (60, 170, 140)); m.box(0, 0, h-.24, .16, .3, .08, DARK); m.label('SCAN', (0, -b/2-.002, h-.08), -math.pi/2, .36, .13, (60, 170, 140), WHITE)
    elif t == 'forklift':
        m.box(-.35, 0, .12, 1.2, 1.0, .5, YELLOW); m.box(-.8, 0, .62, .35, .96, .3, DARK); m.box(-.3, 0, .62, .5, .5, .12, DARK); m.box(-.5, 0, .7, .1, .5, .5, DARK)
        for x in (-.75, .1):
            for y in (-.42, .42):
                m.box(x, y, .9 if x < 0 else .6, .06, .06, 1.1 if x < 0 else 1.4, DARK)
        m.box(-.33, 0, 1.96, .95, .92, .04, DARK)
        for y in (-.25, .25):
            m.box(.33, y, .05, .08, .1, 1.9, STEEL); m.box(.75, y, .05, .8, .12, .05, STEEL)
        for x in (-.72, .08):
            for y in (-.47, .47):
                m.box(x, y, 0, .42, .14, .4, (30, 32, 36))
    elif t == 'bollard':
        for i in range(5):
            m.cyl(0, 0, i*h/5, .08, h/5, YELLOW if i % 2 == 0 else DARK, n=12)
    elif t in ('rail', 'fence'):
        n = max(1, round(a/1.5)); col = YELLOW if t == 'rail' else (246, 196, 28)
        for i in range(n+1):
            m.box(-a/2+.05+i*(a-.1)/n, 0, 0, .08, .1, h, col if t == 'fence' else DARK)
        for z in ((.08, .38, .68) if t == 'rail' else (.05, 1.5)):
            m.box(0, 0, z, a, .06, .16 if t == 'rail' else .06, col)
        if t == 'fence':
            for i in range(int(a/.16)):
                m.box(-a/2+.1+i*.16, 0, .1, .02, .02, 1.42, DARK)
            for z in (.45, .8, 1.15):
                m.box(0, 0, z, a, .02, .02, DARK)
    elif t == 'shelf':
        for x in [-a/2+.04+i*(a-.08)/5 for i in range(6)]:
            m.box(x, 0, 0, .06, b, h, STEEL)
        m.box(0, 0, 0, a, b-.04, .1, DARK)
        for z in (.35, .85, 1.35):
            m.box(0, 0, z-.03, a, b-.04, .03, (180, 184, 190))
            for i in range(int(a/.5)):
                m.box(-a/2+.32+i*.49, 0, z, .4, .42, .24, TOTES[(i+int(z*2)) % 5])
    elif t == 'office':
        g, w = (150, 190, 214), (222, 226, 230)
        m.box(0, 0, 0, a, b, .95, w); m.box(0, 0, .95, a-.06, b-.06, .95, g); m.box(0, 0, 1.9, a, b, .3, w); m.box(0, 0, 2.2, a+.1, b+.1, .2, (92, 98, 108))
        for i in range(5):
            m.box(-a/2+.04+i*(a-.08)/4, 0, .95, .07, b+.01, .95, w)
        m.box(-.9, -b/2-.01, 0, .9, .04, 2.0, (92, 98, 108)); m.label(o['label'], (0, -b/2-.03, 2.08), -math.pi/2, 3.2, .24, DARK, WHITE)
        m.label('RESERVED', (0, 0, 2.4), -math.pi/2, 2.8, .7, (92, 98, 108), WHITE, math.pi/2)


def proxy(m, label):                            # local +x is forward; same width and height as the intended base, no function
    m.cyl(0, 0, .05, .269, .22, (240, 240, 242)); m.cyl(0, 0, 0, .2, .05, DARK); m.cyl(0, 0, .27, .25, .03, ORANGE, .2); m.box(-.06, 0, .3, .22, .26, .5, (240, 240, 242))
    m.box(-.06, 0, .8, .2, .22, .14, DARK); m.box(0, 0, .96, .16, .24, .14, (240, 240, 242)); m.box(.085, 0, 1.0, .01, .16, .06, DARK)
    m.label(label, (-.172, 0, .6), math.pi, .24, .1, YELLOW)


def door(m, label, inbound):                    # local +x points into the hall, origin on the wall face at floor level
    m.box(.02, 0, 0, .04, 3.0, 2.5, (58, 62, 70)); col = BLUE if inbound else ORANGE
    for s in (-1, 1):
        m.box(.05, s*1.58, 0, .1, .16, 2.6, YELLOW)
        for i in range(4):
            m.box(.055, s*1.58, .2+.6*i, .1, .165, .28, DARK)
        m.box(.06, s*1.28, .05, .1, .22, .5, (28, 30, 34))
    m.box(.05, 0, 2.5, .12, 3.32, .5, col); m.label(label, (.112, 0, 2.75), 0, 2.9, .42, col, WHITE)
    m.box(.045, 0, 1.75, .02, 2.9, .75, (206, 212, 218))                                       # roller door, part open
    for i in range(4):
        m.box(.058, 0, 1.8+.18*i, .01, 2.9, .02, (150, 156, 164))
    m.box(.044, 0, .0, .012, 2.5, 1.72, (88, 94, 104)); m.box(.05, 0, .0, .014, 2.3, .16, WOOD)          # lit trailer interior


def trailer(m, inbound):                        # outside the hall, behind the wall
    m.box(-3.6, 0, 1.0, 6.6, 2.5, 2.5, (232, 234, 238)); m.box(-3.6, 0, .75, 6.6, 2.2, .25, DARK); m.box(-3.6, 0, 3.5, 6.5, .5, .01, BLUE if inbound else ORANGE)
    for x in (-1.6, -2.7):
        for y in (-1.05, 1.05):
            m.box(x, y, 0, .9, .3, .9, (30, 32, 36))


def rng(name):
    return random.Random('fleet-'+name)
