"""Drive units: motor, gears, differential, inverter. Axis of rotation is y."""

import numpy as np, functools
import motor_geom as MG
import front_geom as FG
from geom import *
from tree import Node, refine
from shapely.geometry import Polygon, LineString, Point, box as sbox, MultiPolygon
from shapely.ops import unary_union
from shapely import affinity

XZ = np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]], float)  # polygon (x,z) extruded along +y


def exty(poly, y0, y1, bev=0, m='steel', crease=32, nb=2, side_m=None):
    """extrude an (x,z) outline along y"""
    return extrude(poly, y1 - y0, bev, m, y0, crease, nb, side_m=side_m).xf(XZ)


def face_mat(mesh, axis, pos, m='mach_al', tol=0.0016, nmin=0.94):
    """mark flat machined faces lying in a plane"""
    k = 'xyz'.index(axis)
    ok = (np.abs(mesh.V[:, k] - pos) < tol) & (np.abs(mesh.N[:, k]) > nmin)
    t = ok[mesh.T].all(1)
    a = M(mesh.V, mesh.N, mesh.T[~t], 0)
    a.m = mesh.m.copy()
    b = M(mesh.V, mesh.N, mesh.T[t], m)
    return a + b


def ball_bearing(ri, ro, w, n=9, c=(0, 0, 0), shield=False):
    t = (ro - ri) * 0.26
    rb = (ro - ri) * 0.30
    rm = (ri + ro) / 2
    h = w / 2
    b = 0.0008
    outer = lathe(
        [
            (-h, ro - t),
            (-h, ro - b),
            (-h + b, ro),
            (h - b, ro),
            (h, ro - b),
            (h, ro - t),
            (rb * 0.7, ro - t),
            (0, ro - t + rb * 0.28),
            (-rb * 0.7, ro - t),
            (-h, ro - t),
        ],
        48,
        'steel',
        'y',
        34,
    )
    inner = lathe(
        [(-h, ri), (-h, ri + t), (-rb * 0.7, ri + t), (0, ri + t - rb * 0.28), (rb * 0.7, ri + t), (h, ri + t), (h, ri), (-h, ri)],
        48,
        'steel',
        'y',
        34,
    )
    o = outer + inner
    if shield:
        return (
            o
            + lathe([(-h * 0.86, ri + t), (-h * 0.86, ro - t)][::-1], 48, 'steel_dark', 'y')
            + lathe([(h * 0.86, ri + t), (h * 0.86, ro - t)], 48, 'steel_dark', 'y')
        ).at(c)
    for q in circ(rm, n):
        o = o + sphere(rb, 14, 'mirror', (q[0], 0, q[1]))
    cage = lathe(
        [
            (-h * 0.55, rm - rb * 0.30),
            (-h * 0.55, rm + rb * 0.30),
            (h * 0.55, rm + rb * 0.30),
            (h * 0.55, rm - rb * 0.30),
            (-h * 0.55, rm - rb * 0.30),
        ],
        48,
        'brass',
        'y',
        34,
    )
    return (o + cage).at(c)


def spline_teeth(r, l, n, y0, m='steel'):
    p = []
    for i in range(n):
        a = 2 * np.pi * i / n
        d = np.pi / n
        for f, rr in ((-0.62, r), (-0.30, r + 0.0016), (0.30, r + 0.0016), (0.62, r)):
            p.append((rr * np.cos(a + d * f), rr * np.sin(a + d * f)))
    return exty(Polygon(p), y0, y0 + l, 0.0006, m, 25, 1)


# ================================================================ stator
NS = MG.NS
RS = (MG.RSI, MG.RSO)


def stator_core(L):
    ring = Point(0, 0).buffer(RS[1], 54).difference(Point(0, 0).buffer(RS[0], 54))
    cut = []
    s = Polygon(MG.slot())
    for i in range(NS):
        cut.append(affinity.rotate(s, 360 * i / NS, origin=(0, 0)))
    for i in range(6):
        cut.append(affinity.rotate(Point(RS[1] + 0.0004, 0).buffer(0.0038, 6), 60 * i + 15, origin=(0, 0)))
    core = ring.difference(unary_union(cut))
    # split into slices so the shading has vertices along the length
    out = M()
    n = 4
    top, bot, side = extrude(core, L, 0.0004, 'lamination', -L / 2, 24, 1, split=True)
    side = refine(side, L / n * 1.05)
    return (top + bot + side).xf(XZ)


def windings(L, lead=0.034):
    """four-layer hairpin winding: bars in the slots, woven crowns one side, twisted welded ends the other"""
    rad = list(MG.BAR_R)
    w, h = MG.BAR_W, MG.BAR_H
    pitch = 9
    dth = 2 * np.pi / NS
    H = L / 2
    sec = np.array([(h / 2, w / 2), (-h / 2, w / 2), (-h / 2, -w / 2), (h / 2, -w / 2)])
    parts = []

    def strip(P, up):  # P: polyline, U = radial
        return sweep(P, sec, 'copper', fixed_up=None, up=up, caps=True, crease=30)

    def pol(r, a, y):
        return np.array([r * np.cos(a), y, r * np.sin(a)])

    # one of each, then rotate
    crown = M()
    for r0, r1 in ((rad[1], rad[0]), (rad[3], rad[2])):  # the inner bar of each pair leans the other way
        P = []
        n = 9
        for i in range(n):
            t = i / (n - 1)
            a = pitch * dth * t
            yy = -H - 0.009 - lead * (1 - abs(2 * t - 1)) ** 0.92
            P.append(pol(r0 + (r1 - r0) * float(np.clip((t - 0.40) / 0.20, 0, 1)), a, yy))
        P = [pol(r0, 0, -H + 0.002), pol(r0, 0, -H - 0.004)] + P[0:] + [pol(r1, pitch * dth, -H - 0.004), pol(r1, pitch * dth, -H + 0.002)]
        crown = crown + bar(P, sec)
    ends = M()
    for k, r in enumerate(rad):
        s = -1 if k % 2 == 0 else 1
        P = [pol(r, 0, H - 0.002), pol(r, 0, H + 0.005)]
        for i in range(1, 6):
            t = i / 5
            P.append(pol(r, s * pitch / 2 * dth * t, H + 0.008 + lead * 0.74 * t))
        P.append(pol(r, s * pitch / 2 * dth, H + 0.008 + lead * 0.74 + 0.008))
        ends = ends + bar(P, sec)
        ends = ends + bar([pol(r, 0, -H + 0.001), pol(r, 0, H - 0.001)], sec, caps=False)
    weld = M()
    for r in ((rad[0] + rad[1]) / 2, (rad[2] + rad[3]) / 2):
        p = pol(r, pitch / 2 * dth, H + 0.008 + lead * 0.74 + 0.0085)
        weld = weld + sphere(0.0031, 8, 'copper').scale(1.35, 0.9, 1.0).rot('y', -np.degrees(pitch / 2 * dth)).at(p)
    one = crown + ends + weld
    out = M()
    for i in range(NS):
        out = out + one.rot('y', -360 * i / NS)
    return out


def bar(P, sec, caps=True):
    """rectangular conductor whose flat side always faces the motor axis"""
    P = np.asarray(P, float)
    n = len(P)
    t = np.gradient(P, axis=0)
    t = nrm(t)
    rad = P * [1, 0, 1]
    rad = nrm(rad)
    U = nrm(rad - t * (rad * t).sum(1)[:, None])
    W = np.cross(t, U)
    k = len(sec)
    e = nrm(np.roll(sec, -1, 0) - sec)
    en = np.stack([e[:, 1], -e[:, 0]], 1)
    vn = nrm(en + np.roll(en, 1, 0))
    V = (P[:, None] + sec[None, :, :1] * U[:, None] + sec[None, :, 1:] * W[:, None]).reshape(-1, 3)
    N = (vn[None, :, :1] * U[:, None] + vn[None, :, 1:] * W[:, None]).reshape(-1, 3)
    i = np.arange(k)
    j = (i + 1) % k
    T = []
    for r in range(n - 1):
        T += [np.c_[i + r * k, j + r * k, i + (r + 1) * k], np.c_[j + r * k, j + (r + 1) * k, i + (r + 1) * k]]
    m = M(V, nrm(N), np.vstack(T), 'copper')
    fn = np.cross(m.V[m.T[:, 1]] - m.V[m.T[:, 0]], m.V[m.T[:, 2]] - m.V[m.T[:, 0]])
    if (fn * m.N[m.T[:, 0]]).sum() < 0:
        m.T = m.T[:, ::-1]
    if caps:
        for r, s in ((0, -1), (n - 1, 1)):
            q = np.arange(1, k - 1)
            T2 = np.c_[0 * q, q, q + 1]
            c = M(V[r * k : (r + 1) * k], np.tile(t[r] * s, (k, 1)), T2, 'copper')
            f = np.cross(c.V[1] - c.V[0], c.V[2] - c.V[0])
            if f @ t[r] * s < 0:
                c.T = c.T[:, ::-1]
            m = m + c
    return m


def terminals(L, r=0.098):
    """three phase tabs leaving the winding"""
    o = M()
    for k, a in enumerate((70, 90, 110)):
        a = np.radians(a)
        c, s = np.cos(a), np.sin(a)
        P = [
            np.array([(r - 0.012) * c, L / 2 + 0.030, (r - 0.012) * s]),
            np.array([(r + 0.004) * c, L / 2 + 0.034, (r + 0.004) * s]),
            np.array([(r + 0.032) * c, L / 2 + 0.034, (r + 0.032) * s]),
        ]
        o = o + sweep(np.array(P), rrect(0.0028, 0.013, 0.0008, 1), 'copper', fixed_up=(0, 1, 0), crease=30)
        e = P[-1]
        o = o + cyl(0.0085, 0.0032, 20, 0.0005, 'copper', 'y', e, rin=0.0042)
    ring = lathe(
        [
            (L / 2 + 0.026, r - 0.016),
            (L / 2 + 0.026, r + 0.001),
            (L / 2 + 0.031, r + 0.001),
            (L / 2 + 0.031, r - 0.016),
            (L / 2 + 0.026, r - 0.016),
        ],
        60,
        'insulation',
        'y',
        34,
    )
    return o + ring


def liners(L):
    o = M()
    a, b, w = MG.SLOT_IN + 0.0002, MG.SLOT_OUT - 0.0001, MG.SLOT_W / 2 - 0.00005
    u = Polygon([(a, -w), (b - 0.0012, -w), (b, -w + 0.0014), (b, w - 0.0014), (b - 0.0012, w), (a, w)])
    s = u.difference(u.buffer(-0.0003))
    e = exty(s, -L / 2 - 0.004, L / 2 + 0.004, 0, 'insulation', 30)
    for i in range(NS):
        o = o + e.rot('y', 360 * i / NS)
    return o


# ================================================================ rotors
def rotor_pm(L, r=MG.RRO):
    """six poles, each with one V of magnets and pockets of air at their ends. Four blocks: the two in the middle sit half a slot further round"""
    m = Polygon(MG.magnet())
    air = [Polygon(q).buffer(0.00005, join_style=2) for q in MG.pockets()]
    core, mg = M(), M()
    for i in range(4):
        turn = -np.degrees(MG.SKEW) / 2 * (1 if i in (1, 2) else -1)  # angles run the other way round here than in the field calculation
        y0, y1 = -L / 2 + L * i / 4, -L / 2 + L * (i + 1) / 4
        hole = []
        for k in range(6):
            for s in (1, -1):
                place = lambda g: affinity.rotate(affinity.scale(g, 1, s, origin=(0, 0)), 60 * k + turn, origin=(0, 0))
                hole.append(place(unary_union([m.buffer(0.00012, join_style=2), *air])))
                mg = mg + exty(place(m), y0 + 0.0006, y1 - 0.0006, 0.0005, 'magnet', 30, 1)
            hole.append(affinity.rotate(Point(MG.HOLE_R, 0).buffer(MG.HOLE, 7), 60 * k + turn, origin=(0, 0)))
        ring = Point(0, 0).buffer(r, 45).difference(Point(0, 0).buffer(MG.RRI, 24)).difference(unary_union(hole))
        t, b, s = extrude(ring.simplify(0.00001), L / 4 - 0.00004, 0, 'lamination', y0, 24, 1, split=True)
        core = core + (t + b + s).xf(XZ)
    ep = M()
    for s in (1, -1):
        y = s * (L / 2 + 0.0035)
        d = (
            Point(0, 0)
            .buffer(r - 0.003, 32)
            .difference(Point(0, 0).buffer(MG.RRI, 24))
            .difference(unary_union([affinity.rotate(Point(MG.HOLE_R, 0).buffer(MG.HOLE, 7), 60 * k, origin=(0, 0)) for k in range(6)]))
        )
        ep = ep + exty(d, y - 0.003, y + 0.003, 0.0010, 'mach_al', 30, 1)
    return core, mg, ep


# ---- the front motor: four poles, round wire, a cage of cast aluminium
def stator_im(L):
    ring = Point(0, 0).buffer(FG.RSO, 54).difference(Point(0, 0).buffer(FG.RSI, 60))
    cut = [affinity.rotate(Polygon(FG.slot()), 360 * i / FG.NS, origin=(0, 0)) for i in range(FG.NS)]
    cut += [affinity.rotate(Point(FG.RSO + 0.0004, 0).buffer(0.0038, 6), 60 * i + 15, origin=(0, 0)) for i in range(6)]
    top, bot, side = extrude(ring.difference(unary_union(cut)), L, 0.0004, 'lamination', -L / 2, 24, 1, split=True)
    return (top + bot + refine(side, L / 3 * 1.05)).xf(XZ)


def liners_im(L):
    o = M()
    s = Polygon(FG.slot()).intersection(sbox(FG.SLOT_IN + 0.0004, -0.01, FG.SLOT_OUT - 0.0001, 0.01)).buffer(-0.00005)
    e = exty(s.difference(s.buffer(-0.00028)), -L / 2 - 0.004, L / 2 + 0.004, 0, 'insulation', 30)
    for i in range(FG.NS):
        o = o + e.rot('y', 360 * i / FG.NS)
    return o


def windings_im(L, lead=0.0165):
    """bundles of round wire: every coil runs from the inner half of one slot to the outer half of the slot twelve further on"""
    H = L / 2
    mid = [np.array(FG.wires(k))[:, 0] for k in (0, 1)]
    r0, r1 = (mid[0].min() + mid[0].max()) / 2, (mid[1].min() + mid[1].max()) / 2 - 0.0004
    pitch = np.radians(FG.PITCH * 360 / FG.NS)
    one = M()
    for k in (0, 1):
        one = one + exty(Polygon(FG.wires(k)), -H - 0.007, H + 0.007, 0, 'copper', 30, 1)
    for s in (1, -1):
        P = []
        for t in np.linspace(0, 1, 13):
            a, w = -pitch * t, 0.5 - 0.5 * np.cos(np.pi * np.clip((t - 0.30) / 0.40, 0, 1))
            r = r0 + (r1 - r0) * w + 0.0012 * np.sin(np.pi * t)
            P.append((r * np.cos(a), s * (H + 0.006 + lead * np.sin(np.pi * t) ** 0.62), r * np.sin(a)))
        P = [(r0, s * (H + 0.001), 0)] + P + [(r1 * np.cos(-pitch), s * (H + 0.001), r1 * np.sin(-pitch))]
        one = one + tube(P, 0.0031, 6, 'copper', 18, False)
    o = M()
    for i in range(FG.NS):
        o = o + one.rot('y', 360 * i / FG.NS)
    return o


def rotor_im(L, r=FG.RRO):
    """induction rotor: steel sheets with 74 closed slots, filled with aluminium that joins into a ring at each end"""
    q = Polygon(FG.bar(4))
    slots = unary_union([affinity.rotate(q.buffer(0.00004, join_style=2), 360 * k / FG.NB, origin=(0, 0)) for k in range(FG.NB)])
    core = Point(0, 0).buffer(r, 56).difference(Point(0, 0).buffer(FG.RRI, 24)).difference(slots)
    t, b, s = extrude(core, L, 0, 'lamination', -L / 2, 24, 1, split=True)
    core = (t + b + refine(s, L / 2)).xf(XZ)
    one = exty(q, -L / 2 - 0.002, L / 2 + 0.002, 0, 'cast_al', 30, 1)
    cage = M()
    for k in range(FG.NB):
        cage = cage + one.rot('y', 360 * k / FG.NB)
    w, r0, r1 = FG.RING
    for s in (1, -1):
        y = s * (L / 2 + 0.0008 + w / 2)
        cage = cage + cyl(r1, w, 88, 0.0018, 'cast_al', 'y', (0, y, 0), rin=r0)
        for k in range(11):  # pins that stir the oil and take balance washers
            cage = cage + rbox(0.011, 0.007, 0.0032, 0.0010, 'cast_al', ((r0 + r1) / 2, y + s * (w / 2 + 0.0022), 0)).rot('y', 360 * k / 11)
    return core, cage


def rotor_shaft(L, y_pin, spl=True):
    H = L / 2
    p = [
        (-H - 0.068, 0),
        (-H - 0.068, 0.0150),
        (-H - 0.066, 0.0170),
        (-H - 0.044, 0.0170),
        (-H - 0.044, 0.0200),
        (-H - 0.026, 0.0200),
        (-H - 0.026, 0.0270),
        (-H - 0.010, 0.0270),
        (-H - 0.010, 0.0375),
        (-H - 0.0072, 0.0375),
        (-H - 0.0072, MG.RRI),
        (H + 0.010, MG.RRI),
        (H + 0.012, 0.0262),
        (H + 0.024, 0.0262),
        (H + 0.024, 0.0225),
        (H + 0.044, 0.0225),
        (H + 0.044, 0.0190),
        (y_pin - 0.018, 0.0190),
        (y_pin - 0.017, 0.0176),
        (y_pin + 0.020, 0.0176),
        (y_pin + 0.020, 0.0150),
        (y_pin + 0.036, 0.0150),
        (y_pin + 0.038, 0.0135),
        (y_pin + 0.038, 0.0070),
        (y_pin + 0.030, 0.0060),
        (y_pin + 0.030, 0),
    ]
    s = lathe(p, 40, 'steel', 'y', 32)
    return s


# ================================================================ gears and differential
Z1, Z2, Z3, Z4 = 31, 81, 24, 83  # tooth counts of the real gear set: 81/31 x 83/24 = 9.036
M1, M2 = 0.0015 * 101 / 112 / np.cos(np.radians(22)), 0.0023 * 99 / 107 / np.cos(np.radians(18))  # modules chosen so the shaft spacing stays the same
R1, R2, R3_, R4 = Z1 * M1 / 2, Z2 * M1 / 2, Z3 * M2 / 2, Z4 * M2 / 2
A1, A2 = R1 + R2, R3_ + R4


def input_pinion(y):
    return helical_gear(Z1, M1, 0.030, 22, 0.0, 'steel', 4, axis='y', hand=1).at((0, y, 0))


def idler(y1, y2):
    g = helical_gear(Z2, M1, 0.027, 22, 0.0190, 'steel', 4, web=(0.0300, R2 - 0.0085, 0.0110), axis='y', hand=-1).at((0, y1, 0))
    p = helical_gear(Z3, M2, 0.040, 18, 0.0, 'steel', 4, axis='y', hand=-1).at((0, y2, 0))
    sh = lathe(
        [
            (y1 - 0.036, 0),
            (y1 - 0.036, 0.0140),
            (y1 - 0.034, 0.0155),
            (y1 - 0.018, 0.0155),
            (y1 - 0.018, 0.0215),
            (y2 - 0.020, 0.0215),
            (y2 + 0.020, 0.0205),
            (y2 + 0.021, 0.0170),
            (y2 + 0.040, 0.0170),
            (y2 + 0.042, 0.0150),
            (y2 + 0.042, 0),
        ],
        32,
        'steel',
        'y',
        32,
    )
    idler.nt = len(g.T)
    return g + p + sh


def ring_gear(y):
    g = helical_gear(Z4, M2, 0.034, 18, mat='steel', steps=4, web=(0.0560, R4 - 0.0110, 0.0130), bore=0.0480, axis='y', hand=1).at((0, y, 0))
    for q in circ(0.0640, 10):
        g = g + bolt(0.009, 'steel_dark').xf(np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)).move(q[0], y + 0.0065, q[1])
    return g


def bevel(z, m, delta, face, bore, hub):
    """straight bevel gear along +z: pitch cone half-angle delta (deg), big end at z=0"""
    d = np.radians(delta)
    prof = gear_outline(z, m, add=0.9, pts=3)
    R0 = z * m / 2 / np.sin(d)
    rows = [(0, 1.0), (0.0004, 1.0)]
    n = 3
    V = []
    k = len(prof)
    sc = np.linspace(1, 1 - face / R0, n)
    for s in sc:
        zz = (1 - s) * R0 * np.cos(d)
        V.append(np.c_[prof * s, np.full(k, zz)])
    V = np.vstack(V)
    i = np.arange(k)
    j = (i + 1) % k
    T = []
    for r in range(n - 1):
        T += [np.c_[i + r * k, j + r * k, i + (r + 1) * k], np.c_[j + r * k, j + (r + 1) * k, i + (r + 1) * k]]
    o = flat_mesh(V, np.vstack(T), 'steel', 36)
    for r, s in ((0, -1), (n - 1, 1)):
        P = Polygon(prof * sc[r], [circ(bore, 32)]).buffer(0)
        v2, t2, _ = tri2d(P)
        zz = (1 - sc[r]) * R0 * np.cos(d)
        o = o + M(np.c_[v2, np.full(len(v2), zz)], np.tile([0, 0, s], (len(v2), 1)).astype(float), t2 if s > 0 else t2[:, ::-1], 'steel')
    rf = z * m / 2 * 0.80
    o = (
        o
        + lathe([(-hub, bore), (-hub, rf * 0.82), (-hub + 0.001, rf * 0.86), (-0.004, rf), (0, rf)], 40, 'steel', 'z', 32)
        + lathe([((1 - sc[-1]) * R0 * np.cos(d), bore), (-hub, bore)], 32, 'steel', 'z')
    )
    return o


ZS, ZP = 16, 10  # teeth of the side gears and the spider gears


def differential(y):
    """returns (case, two side gears, two spider gears, cross pin) centred on the output axis at y"""
    mb = 0.0036
    ds = np.degrees(np.arctan2(ZS, ZP))
    cone = ZS * mb / 2 / np.sin(np.radians(ds))  # all four pitch cones meet in one point, the centre: only then do the teeth run together
    ys, zp = cone * np.cos(np.radians(ds)), cone * np.sin(np.radians(ds))
    sg = bevel(ZS, mb, ds, 0.0135, 0.0145, 0.012)  # side gears face each other along y
    a = sg.xf(np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)).move(0, y + ys, 0)
    b = sg.xf(np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)).move(0, y - ys, 0)
    pn = bevel(ZP, mb, 90 - ds, 0.0135, 0.0078, 0.006)
    p1 = pn.xf(np.diag([1.0, -1, -1])).move(0, y, zp)  # turned so that its gaps face the side gears' teeth
    p2 = pn.move(0, y, -zp)
    pin = cyl(0.0078, 0.0920, 20, 0.0010, 'steel', 'z', (0, y, 0))
    s = (
        sd_ell((0, y, 0), (0.0500, 0.0470, 0.0500))
        .union(sd_cyl((0, y - 0.046, 0), (0, y - 0.034, 0), 0.0300, 0.004), 0.010)
        .union(sd_cyl((0, y + 0.034, 0), (0, y + 0.046, 0), 0.0300, 0.004), 0.010)
    )
    s = s.union(sd_cyl((0, y - 0.0120, 0), (0, y - 0.0010, 0), 0.0720, 0.002), 0.006)
    s = (
        s.cut(sd_ell((0, y, 0), (0.0420, 0.0385, 0.0420)), 0.003)
        .cut(sd_cyl((0, y - 0.08, 0), (0, y + 0.08, 0), 0.0170, 0.001), 0.002)
        .cut(sd_cyl((-0.08, y, 0), (0.08, y, 0), 0.0240, 0.003), 0.004)
        .cut(sd_cyl((0, y, -0.08), (0, y, 0.08), 0.0080, 0.0005), 0.001)
    )
    case = s.mesh(0.0028, 'cast_al', target=9000)
    case = case.mat('bracket')
    brg = ball_bearing(0.0302, 0.0480, 0.014, 13, (0, y - 0.054, 0)) + ball_bearing(0.0302, 0.0480, 0.014, 13, (0, y + 0.054, 0))
    return case, (a, b), (p1, p2), pin


def far_shaft(y, y1):
    """from the side gear on the motor's side, through the motor housing, to the half shaft on that side. y: middle of the differential, y1: end"""
    s = lathe(
        [
            (y1 + 0.0240, 0),
            (y1 + 0.0225, 0.0148),
            (y1 + 0.0010, 0.0148),
            (y1, 0.0158),
            (y1, 0.0195),
            (y1 + 0.0010, 0.0205),
            (y1 + 0.0295, 0.0205),
            (y1 + 0.0310, 0.0195),
            (y1 + 0.0380, 0.0150),
            (y - 0.0325, 0.0150),
            (y - 0.0305, 0.0132),
            (y - 0.0120, 0.0132),
            (y - 0.0113, 0.0125),
            (y - 0.0113, 0),
        ],
        40,
        'steel',
        'y',
        30,
    )
    for i in range(26):
        t = 2 * np.pi * i / 26
        s = s + rbox(0.0014, 0.0170, 0.0014, 0.0002, 'steel', (0, y - 0.0213, 0.0134), nb=1, n=1).rot('y', np.degrees(t))
    return s


# ================================================================ housings
def shaft_seal(y, way, r, c):
    """rubber lip seal around a 30 mm shaft; `way` points into the housing"""
    q = [
        (0.0005, 0.0162),
        (0.0005, r),
        (0.0070, r),
        (0.0070, r - 0.0022),
        (0.0032, r - 0.0022),
        (0.0032, 0.0180),
        (0.0068, 0.0156),
        (0.0056, 0.0151),
        (0.0005, 0.0162),
    ]
    return lathe([(y + way * a, b) for a, b in (q if way > 0 else q[::-1])], 40, 'rubber', 'y', 34, c=c)


def housings(Mx, Mz, Ix, Iz, Ox, Oz, L, yb, yc, ye, inv_top):
    """motor housing with gearbox half, gearbox cover, motor end cover. yb: gearbox joint plane, yc: outer face, ye: motor end plane"""
    Ro = 0.1290
    Ri = 0.1140
    c3 = [((Mx, Mz), 0.062), ((Ix, Iz), 0.076), ((Ox, Oz), 0.1085)]

    def boxes(y0, y1, g, k=0.030, rd=0.008):
        return union([sd_cyl((x, y0, z), (x, y1, z), r + g, rd) for (x, z), r in c3], k)

    # ---- main casting
    s = sd_cyl((Mx, ye, Mz), (Mx, yb, Mz), Ro, 0.003)
    s = s.union(boxes(yb - 0.034, yb, 0.0075), 0.014)
    # sealing flanges
    s = s.union(boxes(yb - 0.009, yb, 0.0190, rd=0.002), 0.004)
    s = s.union(sd_cyl((Mx, ye, Mz), (Mx, ye + 0.010, Mz), Ro + 0.0110, 0.002), 0.004)
    # cooling jacket ribs
    n = 7
    for i in range(n):
        y = ye + 0.030 + (yb - 0.040 - ye - 0.030) * i / (n - 1)
        s = s.union(sd_cyl((Mx, y - 0.0028, Mz), (Mx, y + 0.0028, Mz), Ro + 0.0065, 0.002), 0.004)
    for a in (35, 145, 215, 270, 325):
        a = np.radians(a)
        d = np.array([np.cos(a), 0, np.sin(a)])
        p = np.array([Mx, 0, Mz]) + d * (Ro + 0.001)
        s = s.union(sd_cap(p + [0, ye + 0.012, 0], p + [0, yb - 0.020, 0], 0.0055), 0.006)
    # passage for the output shaft on the motor's side
    yo = min(ye + 0.030, -0.140)
    s = s.union(sd_cyl((Ox, yo, Oz), (Ox, yb - 0.02, Oz), 0.0330, 0.004), 0.016)
    # inverter pad and mounts
    tz = inv_top - 0.004
    for x, y in ((Mx - 0.092, ye + 0.040), (Mx + 0.092, ye + 0.040), (Mx - 0.092, yb - 0.045), (Mx + 0.092, yb - 0.045)):
        s = s.union(sd_cap((x, y, Mz + 0.070), (x, y, tz - 0.010), 0.0150, 0.0125), 0.014)
    mts = [
        ((Mx + 0.150, ye + 0.055, Mz - 0.060), (Mx + 0.090, ye + 0.055, Mz - 0.060)),
        ((Mx + 0.150, yb - 0.060, Mz - 0.060), (Mx + 0.090, yb - 0.060, Mz - 0.060)),
        ((Ox - 0.1400, yb - 0.030, Oz + 0.030), (Ox - 0.080, yb - 0.030, Oz + 0.020)),
    ]
    for a, b in mts:
        a = np.array(a)
        s = s.union(sd_cap(a, b, 0.020, 0.024), 0.022).union(sd_cyl(a - [0, 0.024, 0], a + [0, 0.024, 0], 0.027, 0.003), 0.010)
    # cavities
    s = s.cut(sd_cyl((Mx, ye - 0.02, Mz), (Mx, yb - 0.024, Mz), Ri, 0.002), 0.002)
    s = s.cut(boxes(yb - 0.028, yb + 0.02, -0.0010, 0.024, 0.006), 0.003)
    s = s.cut(sd_cyl((Mx, ye - 0.02, Mz), (Mx, yb + 0.02, Mz), 0.0300, 0.001), 0.002).cut(
        sd_cyl((Ox, ye, Oz), (Ox, yb + 0.02, Oz), 0.0220, 0.001), 0.002
    )
    s = s.union(
        sd_cyl((Ox, yb - 0.0290, Oz), (Ox, yb - 0.0110, Oz), 0.0545, 0.002)
        .cut(sd_cyl((Ox, yb - 0.0245, Oz), (Ox, yb, Oz), 0.0478, 0.001), 0.001)
        .cut(sd_cyl((Ox, yb - 0.05, Oz), (Ox, yb, Oz), 0.0340, 0.001), 0.001),
        0.003,
    )  # seat of the bearing
    for a, b in mts:
        a = np.array(a)
        s = s.cut(sd_cyl(a - [0, 0.05, 0], a + [0, 0.05, 0], 0.0150, 0.001), 0.002)
    main = s.mesh(0.0031, 'cast_al', target=46000)
    main = face_mat(face_mat(main, 'y', yb), 'y', ye)
    for a, b in mts:
        main = main + bushing(a, (0, 1, 0), 0.0150, 0.052, rin=0.0055)
    main = main + shaft_seal(yo, 1, 0.0221, (Ox, 0, Oz))
    # ---- gearbox cover
    dy = yc - yb
    c = boxes(yb, yc - 0.012, 0.0075).union(boxes(yb, yb + 0.009, 0.0190, rd=0.002), 0.004)
    c = (
        c.union(sd_cyl((Mx, yb + 0.02, Mz), (Mx, yc - 0.004, Mz), 0.034, 0.005), 0.012)
        .union(sd_cyl((Ix, yb + 0.02, Iz), (Ix, yc + 0.002, Iz), 0.037, 0.005), 0.012)
        .union(sd_cyl((Ox, yb + 0.02, Oz), (Ox, yc + 0.0185, Oz), 0.056, 0.006), 0.014)
        .union(sd_cyl((Ox, yb + 0.02, Oz), (Ox, yc + 0.030, Oz), 0.033, 0.003), 0.008)
    )

    def ribs(p, q, r=0.0045):
        return sd_cap((p[0], yc - 0.013, p[1]), (q[0], yc - 0.013, q[1]), r)

    for k in range(9):
        a = 2 * np.pi * k / 9 + 0.2
        c = c.union(ribs((Ox + 0.05 * np.cos(a), Oz + 0.05 * np.sin(a)), (Ox + 0.107 * np.cos(a), Oz + 0.107 * np.sin(a))), 0.006)
    for k in range(5):
        a = 2 * np.pi * k / 5 + 0.5
        c = c.union(ribs((Ix + 0.035 * np.cos(a), Iz + 0.035 * np.sin(a)), (Ix + 0.074 * np.cos(a), Iz + 0.074 * np.sin(a))), 0.006)
        c = c.union(ribs((Mx + 0.03 * np.cos(a), Mz + 0.03 * np.sin(a)), (Mx + 0.060 * np.cos(a), Mz + 0.060 * np.sin(a))), 0.006)
    c = c.cut(boxes(yb - 0.02, yc - 0.019, -0.0010, 0.024, 0.008), 0.003).cut(sd_cyl((Ox, yb, Oz), (Ox, yc + 0.0105, Oz), 0.0478, 0.001), 0.001)
    c = c.cut(sd_cyl((Ox, yb, Oz), (Ox, yc + 0.05, Oz), 0.0200, 0.001), 0.001).cut(
        sd_cyl((Ox, yc + 0.0225, Oz), (Ox, yc + 0.05, Oz), 0.0240, 0.0005), 0.001
    )
    cov = face_mat(c.mesh(0.0031, 'cast_al', target=26000), 'y', yb)
    # seal and drain plug
    cov = (
        cov
        + shaft_seal(yc + 0.0300, -1, 0.0241, (Ox, 0, Oz))
        + ext_axis(extrude(hexagon(0.017), 0.008, 0.001, 'steel_dark', 0), 'y').at((Ox - 0.02, yc - 0.010, Oz - 0.088))
    )
    # flange bolts follow the joint outline
    out = unary_union([Point(x, z).buffer(r + 0.0125, 48) for (x, z), r in c3]).buffer(0.03).buffer(-0.03)
    ring = out.exterior
    nb = 15
    bt = bolt(0.0065, 'steel_dark').xf(np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float))
    for i in range(nb):
        q = ring.interpolate(i / nb, normalized=True)
        cov = cov + bt.at((q.x, yb + 0.009, q.y))
    # ---- end cover
    e = (
        sd_cyl((Mx, ye - 0.012, Mz), (Mx, ye, Mz), Ro + 0.0110, 0.003)
        .union(sd_cyl((Mx, ye - 0.030, Mz), (Mx, ye, Mz), 0.098, 0.010), 0.012)
        .union(sd_cyl((Mx, ye - 0.046, Mz), (Mx, ye, Mz), 0.044, 0.006), 0.012)
    )
    for k in range(10):
        a = 2 * np.pi * k / 10
        d = np.array([np.cos(a), 0, np.sin(a)])
        p = np.array([Mx, ye - 0.026, Mz])
        e = e.union(sd_cap(p + d * 0.040, p + d * 0.120 + [0, 0.010, 0], 0.0046, 0.0040), 0.006)
    e = e.cut(sd_cyl((Mx, ye - 0.022, Mz), (Mx, ye + 0.02, Mz), 0.090, 0.006), 0.003).cut(
        sd_cyl((Mx, ye - 0.038, Mz), (Mx, ye + 0.02, Mz), 0.0335, 0.001), 0.002
    )
    end = face_mat(e.mesh(0.0031, 'cast_al', target=15000), 'y', ye)
    be = bolt(0.0065, 'steel_dark').xf(np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float))
    for q in circ(Ro + 0.004, 12, a0=15):
        end = end + be.at((Mx + q[0], ye - 0.012, Mz + q[1]))
    end = (
        end
        + cyl(0.036, 0.010, 40, 0.002, 'plastic_black', 'y', (Mx, ye - 0.050, Mz))
        + rbox(0.026, 0.020, 0.030, 0.003, 'plastic_black', (Mx + 0.030, ye - 0.050, Mz + 0.026))
    )
    return main, cov, end


# ================================================================ inverter
def inverter(cx, cy, z0, W=0.300, D=0.235, H=0.072):
    """W along x, D along y; sits on z0"""
    wall = 0.0045
    o = rrect(W, D, 0.022, 5)
    body = Polygon(o)
    inn = body.buffer(-wall)
    fl = body.buffer(0.010)
    # housing: floor, walls, flange, feet
    hs = (
        extrude(body, 0.007, 0.0010, 'cast_al', z0, nb=1)
        + extrude(body.difference(inn), H - 0.012, 0.0010, 'cast_al', z0 + 0.004, nb=1)
        + extrude(fl.difference(inn), 0.006, 0.0010, 'mach_al', z0 + H - 0.012, nb=1)
    )
    for i in range(9):  # outside ribs
        x = -W / 2 + 0.03 + i * (W - 0.06) / 8
        for s in (1, -1):
            hs = hs + rbox(0.004, 0.008, H - 0.020, 0.0010, 'cast_al', (x, s * (D / 2 + 0.003), z0 + H / 2 - 0.008), nb=1)
    pin = M()
    pc = cyl(0.0024, 0.006, 8, 0.0006, 'mach_al', 'z', nb=1)
    for ix in range(22):
        for iy in range(5):
            pin = pin + pc.move(-W / 2 + 0.034 + ix * 0.0110, -0.090 + iy * 0.0100, z0 + 0.010)
    for s, x in ((1, -0.085), (1, -0.045)):
        hs = (
            hs
            + cyl(0.0095, 0.034, 20, 0.001, 'mach_al', 'y', (x, -D / 2 - 0.016, z0 + 0.018), rin=0.0070)
            + cyl(0.0108, 0.004, 20, 0.001, 'mach_al', 'y', (x, -D / 2 - 0.030, z0 + 0.018), rin=0.0070)
        )
    hv = (
        rbox(0.074, 0.040, 0.044, 0.006, 'hv_orange', (0.088, -D / 2 - 0.020, z0 + 0.036))
        + rbox(0.086, 0.008, 0.054, 0.004, 'plastic_black', (0.088, -D / 2 - 0.004, z0 + 0.036))
        + cyl(0.0095, 0.030, 20, 0.0015, 'hv_orange', 'y', (0.070, -D / 2 - 0.050, z0 + 0.036))
        + cyl(0.0095, 0.030, 20, 0.0015, 'hv_orange', 'y', (0.106, -D / 2 - 0.050, z0 + 0.036))
    )
    lv = rbox(0.044, 0.022, 0.024, 0.003, 'plastic_black', (0.010, -D / 2 - 0.012, z0 + 0.040))
    housing = hs + hv + lv
    # power stage: 24 SiC packages on the cold floor, in 6 switches of 4
    pk = rbox(0.0145, 0.0190, 0.0034, 0.0008, 'chip', (0, 0, 0.0022), nb=1) + rbox(0.0120, 0.0060, 0.0022, 0.0004, 'steel', (0, 0.0115, 0.0014), nb=1)
    for k in range(5):
        pk = pk + rbox(0.0011, 0.0070, 0.0008, 0.0002, 'gold', (-0.0050 + 0.0025 * k, -0.0125, 0.0026), nb=1)
    pw = extrude(rrect(W - 0.040, 0.074, 0.006, 3), 0.0050, 0.0008, 'mach_al', z0 + 0.0125, nb=1).move(0, -0.062, 0)
    for i in range(12):
        x = -W / 2 + 0.040 + i * 0.0200 + (i // 4) * 0.0
        for j, s in ((0, -1), (1, 1)):
            q = pk if s < 0 else pk.rot('z', 180)
            pw = pw + q.move(x, -0.062 + s * 0.0195, z0 + 0.0175)
    # DC link capacitor
    cap = rbox(0.235, 0.078, 0.043, 0.006, 'chip', (0, 0.058, z0 + 0.031), nb=2) + rbox(
        0.225, 0.068, 0.0012, 0.0004, 'resin', (0, 0.058, z0 + 0.0530), nb=1
    )
    for i in range(6):
        cap = (
            cap
            + rbox(0.014, 0.012, 0.0016, 0.0004, 'copper', (-0.0900 + i * 0.036, 0.0125, z0 + 0.0500), nb=1)
            + rbox(0.014, 0.0016, 0.020, 0.0004, 'copper', (-0.0900 + i * 0.036, 0.0070, z0 + 0.0410), nb=1)
        )
    cap = cap + rbox(0.060, 0.030, 0.0004, 0.0001, 'label', (0.060, 0.062, z0 + 0.0542), nb=1)
    # busbars: DC pair and three phase bars
    bb = M()
    bb = (
        bb
        + rbox(0.225, 0.012, 0.0022, 0.0006, 'copper', (0, -0.0480, z0 + 0.0300), nb=1)
        + rbox(0.225, 0.012, 0.0022, 0.0006, 'copper', (0, -0.0640, z0 + 0.0345), nb=1)
        + rbox(0.225, 0.026, 0.0010, 0.0002, 'insulation', (0, -0.0560, z0 + 0.0322), nb=1)
    )
    bb = bb + sweep(
        np.array([(0.088, -0.064, z0 + 0.0345), (0.088, -0.085, z0 + 0.0345), (0.088, -0.100, z0 + 0.0360), (0.088, -0.116, z0 + 0.0360)]),
        rrect(0.0022, 0.016, 0.0006, 1),
        'copper',
        fixed_up=(0, 0, 1),
        crease=30,
    )
    for i, x in enumerate((-0.080, 0, 0.080)):
        P = fillet_path([(x, -0.088, z0 + 0.0290), (x, -0.030, z0 + 0.0290 + 0.002), (x, -0.012, z0 + 0.0225), (x, -0.012, z0 + 0.0060)], 0.006, 3)
        bb = bb + sweep(P, rrect(0.0026, 0.020, 0.0006, 1), 'copper', fixed_up=(0, 0.7, 0.7), crease=30)
        bb = (
            bb
            + extrude(hexagon(0.012), 0.005, 0.0006, 'steel', z0 + 0.0330, nb=1).move(x, -0.086, 0)
            + lathe([(-0.008, 0.0062), (-0.008, 0.0105), (0.008, 0.0105), (0.008, 0.0062)], 24, 'mirror', 'z', 34, c=(x, -0.012, z0 + 0.0140))
        )
    # control board
    pcb = pcb_board(0.268, 0.200, 0.0018, seed=3).move(0, 0, z0 + 0.0585)
    lid_ = extrude(fl, 0.0045, 0.0012, 'cast_al', z0 + H - 0.0055, nb=2) + extrude(
        fl.buffer(-0.030).buffer(-0.0), 0.0040, 0.0018, 'cast_al', z0 + H - 0.0015, nb=2
    )
    for i in range(4):
        lid_ = lid_ + rbox(W * 0.62, 0.0060, 0.0040, 0.0018, 'cast_al', (0, -0.054 + 0.036 * i, z0 + H + 0.0036), nb=1)
    ex = Polygon(rrect(W + 0.010, D + 0.010, 0.026, 5)).exterior
    for i in range(12):
        q = ex.interpolate(i / 12, normalized=True)
        lid_ = lid_ + bolt(0.0050, 'steel_dark').at((q.x, q.y, z0 + H - 0.0012))
    lid_ = lid_ + rbox(0.090, 0.052, 0.0005, 0.0001, 'label', (0.070, 0.055, z0 + H + 0.0028), nb=1)
    t = lambda m: m.at((cx, cy, 0))
    return dict(hp=t(housing + pin), power=t(pw), cap=t(cap), bus=t(bb), pcb=t(pcb), lid=t(lid_))


def pcb_board(w, d, t, seed=1, dens=1.0, conn=True, m='pcb'):
    """populated circuit board centred on the origin, component side up"""
    rng = np.random.default_rng(seed)
    base = Polygon(rrect(w, d, 0.005, 3)).difference(
        unary_union([Point(sx * (w / 2 - 0.007), sy * (d / 2 - 0.007)).buffer(0.0022, 6) for sx in (1, -1) for sy in (1, -1)])
    )
    o = extrude(base, t, 0.0002, m, 0, nb=1)
    occ = [(sx * (w / 2 - 0.007), sy * (d / 2 - 0.007), 0.006, 0.006) for sx in (1, -1) for sy in (1, -1)]

    def free(x, y, a, b, g=0.0012):
        return (
            all(abs(x - q[0]) > a + q[2] + g or abs(y - q[1]) > b + q[3] + g for q in occ)
            and abs(x) + a < w / 2 - 0.003
            and abs(y) + b < d / 2 - 0.003
        )

    def place(a, b, tries=60):
        for _ in range(tries):
            x = rng.uniform(-w / 2, w / 2)
            y = rng.uniform(-d / 2, d / 2)
            x = round(x / 0.002) * 0.002
            y = round(y / 0.002) * 0.002
            if free(x, y, a, b):
                occ.append((x, y, a, b))
                return x, y
        return None

    if conn:
        for x, y, a, b in ((-w * 0.28, d / 2 - 0.011, w * 0.13, 0.0075), (w * 0.22, d / 2 - 0.011, w * 0.16, 0.0075)):
            if free(x, y, a, b, 0):
                occ.append((x, y, a, b))
                o = o + rbox(2 * a, 2 * b, 0.011, 0.0012, 'plastic_black', (x, y, t + 0.0055), nb=1)
                o = o + rbox(2 * a - 0.006, 0.004, 0.0012, 0.0003, 'gold', (x, y, t + 0.0112), nb=1)
    area = w * d / 0.054
    for a, b, h, n, mt in ((0.0110, 0.0110, 0.0020, 2, 'chip'), (0.0080, 0.0080, 0.0018, 4, 'chip'), (0.0060, 0.0045, 0.0022, 8, 'chip')):
        for _ in range(max(1, int(n * area * dens))):
            p = place(a + 0.0015, b + 0.0015)
            if p is None:
                continue
            o = o + rbox(2 * a, 2 * b, h, 0.0004, mt, (p[0], p[1], t + h / 2 + 0.0002), nb=1, n=1)
            # leads: one thin plate reads as a row of pins
            o = (
                o
                + rbox(2 * a + 0.0026, 2 * b * 0.86, 0.0005, 0.0001, 'gold', (p[0], p[1], t + 0.0004), nb=1, n=1)
                + rbox(2 * a * 0.86, 2 * b + 0.0026, 0.0005, 0.0001, 'gold', (p[0], p[1], t + 0.0004), nb=1, n=1)
            )
    for _ in range(int(10 * area * dens)):
        p = place(0.0042, 0.0042)
        if p:
            o = (
                o
                + cyl(0.0040, 0.0090, 14, 0.0008, 'mach_al', 'z', (p[0], p[1], t + 0.0045), nb=1)
                + rbox(0.0086, 0.0086, 0.0012, 0.0006, 'chip', (p[0], p[1], t + 0.0006), nb=1, n=1)
            )
    for _ in range(int(46 * area * dens)):
        p = place(0.0016, 0.0010)
        if p:
            o = (
                o
                + rbox(0.0020, 0.0016, 0.0011, 0.0002, 'insulation' if rng.random() < 0.5 else 'chip', (p[0], p[1], t + 0.0006), nb=1, n=1)
                + rbox(0.0032, 0.0015, 0.0009, 0.0002, 'steel', (p[0], p[1], t + 0.0005), nb=1, n=1)
            )
    return o


def oil_parts(px, py, pz):
    """electric pump, spin-on filter and plate heat exchanger, positioned around (px,py,pz)"""
    pump = (
        lathe(
            [
                (-0.048, 0),
                (-0.048, 0.024),
                (-0.044, 0.028),
                (0.004, 0.028),
                (0.006, 0.034),
                (0.018, 0.034),
                (0.020, 0.030),
                (0.030, 0.022),
                (0.030, 0),
            ],
            36,
            ['plastic_black'] * 3 + ['cast_al'] * 5,
            'y',
            32,
        )
        + rbox(0.024, 0.018, 0.020, 0.003, 'plastic_black', (0, -0.040, 0.030))
        + pipe([(0, 0.022, 0), (0, 0.038, 0), (0, 0.046, -0.02), (0, 0.046, -0.045)], 0.0075, 12, 'cast_al', 0.012)
    )
    filt = lathe(
        [(-0.045, 0), (-0.045, 0.020), (-0.040, 0.030), (0.026, 0.030), (0.030, 0.034), (0.040, 0.034), (0.042, 0.030), (0.042, 0)],
        40,
        ['steel_dark'] * 3 + ['mach_al'] * 4,
        'z',
        32,
    )
    for k in range(12):
        filt = filt + rbox(0.004, 0.005, 0.030, 0.001, 'steel_dark', (0.0300, 0, -0.020), nb=1, n=1).rot('z', 30 * k)
    hx = M()
    for i in range(14):
        hx = hx + extrude(rrect(0.120, 0.058, 0.014, 5), 0.0030, 0.0011, 'mach_al', i * 0.0040, nb=1)
    hx = (
        hx
        + extrude(rrect(0.124, 0.062, 0.016, 5), 0.0040, 0.001, 'mach_al', -0.0045, nb=1)
        + extrude(rrect(0.124, 0.062, 0.016, 5), 0.0040, 0.001, 'mach_al', 0.0560, nb=1)
    )
    for x, y in ((-0.043, 0.013), (0.043, -0.013)):
        hx = (
            hx
            + cyl(0.0100, 0.026, 20, 0.001, 'mach_al', 'z', (x, y, 0.070), rin=0.0076)
            + cyl(0.0112, 0.004, 20, 0.001, 'mach_al', 'z', (x, y, 0.080), rin=0.0076)
        )
    return pump, filt, hx


def jacket(L, r=0.1138):
    """coolant sleeve with a spiral channel"""
    n = 6
    H = L / 2 + 0.012
    p = [(-H, 0.1130)]
    p += [(-H, r), (-H + 0.006, r)]
    st = (2 * H - 0.012) / n
    for i in range(n):
        y = -H + 0.006 + i * st
        p += [(y + 0.0015, r - 0.0050), (y + st - 0.0055, r - 0.0050), (y + st - 0.0040, r), (y + st, r)]
    p[-1] = (H, r)
    p = [(a, b + 0.0006) for a, b in p]
    return lathe(p + [(H, 0.1130), (-H, 0.1130)], 72, 'mach_al', 'y', 30)


# ================================================================ assembly
_SH = {}
TURNS = []


def _part(m, k):
    r = M(m.V, m.N, m.T[k], 0)
    r.m = m.m
    return r


def _twin(n, a, b):
    return Node(n.id.replace(a, b, 1), n.label, n.mesh, n.off, n.win, n.info, [_twin(c, a, b) for c in n.ch], hid=n.hid, view=n.view)


def drive_unit(tag, O, side, label, stack=0.134, pm=True, ym=-0.075, up=-0.022, fore=1):
    """O=(x,z) of the output axis; motor sits `fore` (+1 ahead, -1 behind) of it. ym: y of the stack centre"""
    Ox, Oz = O
    D = 0.1840
    Mx = Ox + fore * np.sqrt(D * D - up * up)
    Mz = Oz + up
    # idler from the two centre distances, on the lower side
    d = np.array([Mx - Ox, Mz - Oz])
    a = (A2**2 - A1**2 + D * D) / (2 * D)
    h = np.sqrt(max(A2**2 - a * a, 0))
    u = d / D
    nn = np.array([-u[1], u[0]]) * (-1 if fore > 0 else 1)
    Ix, Iz = np.array([Ox, Oz]) + u * a + nn * h
    H = stack / 2
    ye = ym - H - 0.052
    yb = ym + H + 0.062
    y1 = yb + 0.012
    y2 = yb + 0.047
    yc = yb + 0.088
    at = lambda m, p=(Mx, Mz): m.at((p[0], ym, p[1]))
    inv_z = Mz + 0.1370
    main, cov, end = housings(Mx, Mz, Ix, Iz, Ox, Oz, stack, yb, yc, ye, inv_z)
    import deep_drive as DD

    first = 'cov' not in _SH  # the front unit reuses gearbox, inverter and ancillaries
    cov = _SH.setdefault('cov', cov)
    core = at(stator_core(stack) if pm else stator_im(stack))
    wd = at(windings(stack) if pm else windings_im(stack))
    tm = at(terminals(stack))
    ln = at(liners(stack) if pm else liners_im(stack))
    shaft = at(rotor_shaft(stack, y1 - ym) + input_pinion(y1 - ym))
    p = tag
    brg, kb = DD.bearing_nodes(
        p + '_br', [(0.0200, 0.0370, 0.014, 9, (Mx, ym - H - 0.035, Mz)), (0.0225, 0.0400, 0.015, 9, (Mx, ym + H + 0.034, Mz))], 0.022
    )
    if pm:
        rc, mg, ep = rotor_pm(stack)
        rot = [
            Node(p + '_rcore', 'Rotor laminations', at(rc), off=(0, 0, 0), info='rotor_core'),
            Node(p + '_mag', 'Permanent magnets', at(mg), off=(0, 0.24, 0), hid=1, info='magnets'),
            Node(p + '_rend', 'End plates', at(ep), off=(0, -0.13, 0), info='end_plates'),
        ]
    else:
        rc, cg = rotor_im(stack)
        rot = [
            Node(p + '_rcore', 'Rotor laminations', at(rc), off=(0, 0, 0), info='rotor_core_im'),
            Node(p + '_cage', 'Aluminum cage', at(cg), off=(0, 0.21, 0), info='cage'),
        ]
    rot += [
        Node(p + '_shaft', 'Shaft and input gear', shaft, off=(0, -0.40, 0), info='shaft'),
        Node(p + '_brg', 'Rotor bearings', off=(0, 0, 0.19), info='bearings', ch=brg),
    ]
    od = lambda m: m.at((Ox, 0, Oz))
    px = Mx + fore * 0.150
    if first:
        case, sg, pn, pin = differential(y2 - 0.010)
        pump, filt, hx = oil_parts(0, 0, 0)
        flat = lambda m: (setattr(m, 'V', np.c_[m.V[:, :2], inv_z + (m.V[:, 2] - inv_z) * 0.873]), m)[1]  # a little lower, to clear the trunk floor

        # line the teeth up: on each pair, a tooth of one gear sits in a gap of the other
        def phase(m, c, Z, y, r):
            q = m.V - [c[0], 0, c[1]]
            rr = np.hypot(q[:, 0], q[:, 2])
            k = (np.abs(q[:, 1] - y) < 4e-4) & (rr > r * 1.004)
            a = np.arctan2(q[k][:, 2], q[k][:, 0])
            return np.angle(np.exp(1j * a * Z).mean()) / Z

        def turn(m, c, a):
            return m.rot('y', -np.degrees(a), (c[0], 0, c[1]))

        I_, O_, M_ = (Ix, Iz), (Ox, Oz), (Mx, Mz)
        g_i = idler(y1, y2).at((Ix, 0, Iz))
        g_r = od(ring_gear(y2))
        dirn = lambda a, b: np.arctan2(b[1] - a[1], b[0] - a[0])
        f1 = (dirn(M_, I_) - phase(shaft, M_, Z1, y1, R1)) * Z1 / (2 * np.pi)
        want = 0.5 - f1
        g_i = turn(g_i, I_, dirn(I_, M_) - want * 2 * np.pi / Z2 - phase(g_i, I_, Z2, y1, R2))
        small = lambda m: M(m.V, m.N, m.T, 0) if False else m
        q_ = g_i.V - [Ix, 0, Iz]
        kk = np.abs(q_[:, 1] - y2) < 4e-4
        rr_ = np.hypot(q_[:, 0], q_[:, 2])
        kk &= (rr_ > R3_ * 1.004) & (rr_ < R3_ * 1.3)
        a3 = np.angle(np.exp(1j * np.arctan2(q_[kk][:, 2], q_[kk][:, 0]) * Z3).mean()) / Z3
        f2 = (dirn(I_, O_) - a3) * Z3 / (2 * np.pi)
        g_r = turn(g_r, O_, dirn(O_, I_) - (0.5 - f2) * 2 * np.pi / Z4 - phase(g_r, O_, Z4, y2, R4))
        _SH.update(
            inv={k: flat(v) for k, v in inverter(Mx - fore * 0.034, -0.055, inv_z).items()},
            ring=g_r,
            case=od(case),
            sg=[od(m) for m in sg],
            sp=[od(m) for m in pn],
            xpin=od(pin),
            far=od(far_shaft(y2 - 0.010, -0.1225)),
            dbr=DD.bearing_nodes('dur_db', [(0.0302, 0.0480, 0.014, 13, (Ox, y2 - 0.010 + s * 0.054, Oz)) for s in (-1, 1)], 0.022),
            idl=DD.bearing_nodes(
                'dur_ib', [(0.0155, 0.0310, 0.013, 8, (Ix, y1 - 0.027, Iz)), (0.0170, 0.0330, 0.013, 8, (Ix, y2 + 0.031, Iz))], 0.022
            ),
            big=_part(g_i, slice(0, idler.nt)),
            pin=_part(g_i, slice(idler.nt, None)),
            pump=[Node('dur_op_' + s, l, m.at((Mx + fore * 0.115, 0.085, Mz - 0.050)), off=o, info=i, hid=h) for s, l, m, o, i, h in DD.oil_pump()],
            filt=filt.at((px + fore * 0.010, -0.182, Mz - 0.045)),
            hx=hx.rot('y', fore * 90).at((Mx + fore * 0.1400, -0.010, Mz + 0.040)),
        )
    q = _SH
    inv = q['inv']
    gz = min(Oz - 0.1, Iz - 0.07)
    n = Node(
        p,
        label,
        info='drive_unit' if pm else 'drive_unit_f',
        view=[60, 34, 30, 18],
        ch=[
            Node(
                p + '_inv',
                'Inverter',
                info='inverter',
                off=(0, 0.02, 0.34),
                ch=[
                    Node(p + '_ilid', 'Inverter lid', inv['lid'], off=(0, 0, 0.43), info='inv_lid'),
                    Node(p + '_ipcb', 'Control board', inv['pcb'], off=(0, 0, 0.335), hid=1, info='inv_pcb'),
                    Node(p + '_icap', 'DC-link capacitor', inv['cap'], off=(0, 0.10, 0.195), hid=1, info='inv_cap'),
                    Node(p + '_ibus', 'Copper busbars', inv['bus'], off=(0, -0.03, 0.215), hid=1, info='inv_bus'),
                    Node(p + '_ipow', 'Silicon-carbide switches', inv['power'], off=(0, -0.02, 0.115), hid=1, info='inv_sic'),
                    Node(p + '_ihou', 'Inverter housing', inv['hp'], off=(0, 0, 0), info='inv_house'),
                ],
            ),
            Node(p + '_end', 'Motor end cover', end, off=(0, -1.12, 0), info='end_cover'),
            Node(p + '_hou', 'Motor housing', main, off=(0, -0.72, 0), info='motor_housing'),
            Node(p + '_jac', 'Oil jacket', at(jacket(stack)), off=(0, -0.33, 0), hid=1, info='jacket'),
            Node(
                p + '_sta',
                'Stator',
                hid=1,
                info='stator',
                off=(0, 0.0, 0),
                ch=[
                    Node(p + '_core', 'Stator laminations', core, off=(0, 0, 0), info='stator_core' if pm else 'stator_core_f'),
                    Node(p + '_lin', 'Slot insulation', ln, off=(0, 0.18, 0), info='slot_liner'),
                    Node(p + '_wind', 'Copper windings', wd, off=(0, 0.39, 0), info='windings' if pm else 'windings_f'),
                    Node(p + '_term', 'Phase terminals', tm, off=(0, 0.50, 0), info='terminals'),
                ],
            ),
            Node(p + '_rot', 'Rotor', hid=1, info='rotor' if pm else 'rotor_im', off=(0, 0.36, 0), ch=rot),
            Node(
                p + '_idl',
                'Intermediate gears',
                off=(0, 0.58, 0),
                hid=1,
                info='idler',
                ch=[
                    Node(p + '_ibig', 'Large gear', q['big'], off=(0, 0, 0), info='idler_big'),
                    Node(p + '_ipin', 'Shaft and small gear', q['pin'], off=(0, 0.120, 0), info='idler_pin'),
                    Node(
                        p + '_ibrg',
                        'Shaft bearings',
                        off=(0, 0, -0.13),
                        info='bearings',
                        ch=[_twin(n, 'dur_', p + '_') for n in q['idl'][0]],
                    ),
                ],
            ),
            Node(
                p + '_dif',
                'Final drive and differential',
                hid=1,
                info='diff',
                off=(0, 0.72, 0),
                ch=[
                    Node(p + '_ring', 'Ring gear', q['ring'], off=(0, 0.13, 0), info='ring_gear'),
                    Node(p + '_case', 'Differential case', q['case'], off=(0, 0, 0), info='diff_case'),
                    *[
                        Node(p + '_sg' + k, side + ' side gear', m, off=(0.17, o, 0), info='side_gear')
                        for k, side, m, o in zip('lr' if pm else 'rl', ('Left', 'Right') if pm else ('Right', 'Left'), q['sg'], (0.045, -0.045))
                    ],
                    *[
                        Node(p + '_sp%d' % (i + 1), 'Spider gear %d' % (i + 1), m, off=(0, 0, o), info='spider')
                        for i, (m, o) in enumerate(zip(q['sp'], (0.10, -0.10)))
                    ],
                    Node(p + '_xpin', 'Spider gear pin', q['xpin'], off=(0, 0, 0.185), info='spider_pin'),
                    Node(
                        p + '_dbr',
                        'Differential bearings',
                        off=(0, -0.13, 0),
                        info='bearings',
                        ch=[_twin(n, 'dur_', p + '_') for n in q['dbr'][0]],
                    ),
                    Node(p + '_far', 'Long output shaft', q['far'], off=(0, -0.24, 0), info='far_shaft'),
                ],
            ),
            Node(p + '_cov', 'Gearbox cover', cov, off=(0, 1.0, 0), info='gear_cover'),
            Node(
                p + '_pump',
                'Oil pump',
                off=(fore * 0.20, 0.05, -0.02),
                info='oil_pump',
                view=[64, 14, 58, 16],
                ch=[_twin(n, 'dur_', p + '_') for n in q['pump']],
            ),
            Node(p + '_filt', 'Oil filter', q['filt'], off=(fore * 0.20, -0.10, -0.02), info='oil_filter'),
            Node(p + '_hx', 'Oil cooler', q['hx'], off=(fore * 0.24, 0, 0.12), info='oil_cooler'),
        ],
    )
    n.geo = dict(
        M=(Mx, Mz),
        I=(Ix, Iz),
        O=(Ox, Oz),
        ye=ye,
        yb=yb,
        yc=yc,
        y1=y1,
        y2=y2,
        ym=ym,
        inv_z=inv_z,
        kb=kb,
        ki=q['idl'][1],
        kd=q['dbr'][1],
        pump=(Mx + fore * 0.115, Mz - 0.050),
        ecc=DD.gerotor()[2],
    )
    return n
