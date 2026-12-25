"""Wheel end, one level deeper: tire layers, pads, front fixed caliper, rear sliding caliper with the parking brake drive, wheel bearing.
Everything is drawn round the origin with the wheel axis along y, then placed."""

import numpy as np
from geom import *
from tree import Node
from shapely.geometry import Polygon, box as sbox, Point
from shapely import affinity
import chassis as CH

XY = np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]], float)  # polygon (x, z), pulled along +y


def pull(poly, y0, y1, m='steel', bev=0.0006, nb=1):
    return extrude(poly, y1 - y0, bev, m, y0, nb=nb).xf(XY).flip() if False else _pull(poly, y0, y1, m, bev, nb)


def _pull(poly, y0, y1, m, bev, nb):
    a = extrude(poly, y1 - y0, bev, m, y0, nb=nb)
    r = a.copy()
    r.V = a.V[:, [0, 2, 1]]
    r.N = a.N[:, [0, 2, 1]]
    r.T = a.T[:, ::-1].copy()
    return r


def loop(p, m, n=56, crease=34, c=(0, 0, 0)):
    return lathe(list(p) + [p[0]], n, m, 'y', crease, c=c)  # closed ring section, (y, r), clockwise from the inner left corner


def ring(r0, r1, y0, y1, m, n=48, b=0.0004, c=(0, 0, 0)):
    return loop([(y0, r0), (y0, r1 - b), (y0 + b, r1), (y1 - b, r1), (y1, r1 - b), (y1, r0)], m, n, c=c)


def P_(a, r):
    a = np.radians(a)
    return np.array([r * np.cos(a), 0, r * np.sin(a)])


def sector(r0, r1, a, n=20):
    return Polygon(np.vstack([arc_pts(r1, -a, a, n), arc_pts(r0, a, -a, n)]))


def bolt_y(d, l=0.0, m='steel_dark', s=1):
    return bolt(d, m, l=l).xf(basis((0, s, 0)))


def group(id, label, info, parts, place=lambda m: m, turn=lambda o: o, **k):
    """parts: (suffix, label, mesh, offset, info, hidden while closed)"""
    ch = []
    for sfx, lab, m, off, inf, hid in parts:
        if isinstance(m, Node):
            m.off = tuple(map(float, turn(np.array(off, float))))
            m.hid = hid
            ch.append(m)
            continue
        ch.append(
            Node(
                id[:-3] + '_' + sfx + id[-3:] if id[-3:] in ('_fl', '_rl') else id + '_' + sfx,
                lab,
                place(m),
                off=tuple(turn(np.array(off, float))),
                info=inf,
                hid=hid,
            )
        )
    return Node(id, label, info=info, ch=ch, **k)


# ------------------------------------------------------------------ tire
def rr(r):
    return 0.2672 + (np.asarray(r, float) - 0.2402) * (0.3453 - 0.2672) / (0.3420 - 0.2402)


INNER = np.array(
    [
        (-0.0905, 0.2402),
        (-0.0990, 0.2560),
        (-0.1075, 0.2800),
        (-0.1070, 0.3000),
        (-0.0980, 0.3220),
        (-0.0600, 0.3300),
        (0, 0.3315),
        (0.0600, 0.3300),
        (0.0980, 0.3220),
        (0.1070, 0.3000),
        (0.1075, 0.2800),
        (0.0990, 0.2560),
        (0.0905, 0.2402),
    ]
)


def skin(P, d0, d1, m, n=72):
    """shell that follows a section curve, between two offsets from it"""
    P = np.array(P, float)
    t = nrm(np.gradient(P, axis=0))
    nn = np.c_[-t[:, 1], t[:, 0]]
    a = P + nn * d1
    b = P + nn * d0
    return lathe(np.vstack([b[:1], a, b[::-1]]), n, m, 'y', 50)


def strips(rows, w, m, n):
    """n copies round the axis of a flat cord; rows: (y, r, angle in degrees) along one cord"""
    y, r, a = np.array(rows, float).T
    a = np.radians(a)
    C = np.c_[r * np.cos(a), y, r * np.sin(a)]
    N = nrm(np.c_[np.cos(a), np.zeros(len(a)), np.sin(a)])
    if len(rows) > 4 and np.ptp(a) < 1e-6:
        t = nrm(np.gradient(C, axis=0))
        N = nrm(np.cross(t, np.cross(N, t)))
    t = nrm(np.gradient(C, axis=0))
    s = nrm(np.cross(N, t))
    V = np.vstack([C + s * w / 2, C - s * w / 2])
    k = len(C)
    i = np.arange(k - 1)
    T = np.vstack([np.c_[i, i + k, i + 1], np.c_[i + 1, i + k, i + k + 1]])
    if np.dot(np.cross(V[T[0, 1]] - V[T[0, 0]], V[T[0, 2]] - V[T[0, 0]]), N[0]) < 0:
        T = T[:, ::-1]
    q = M(V, np.vstack([N, N]), T, m)
    o = M()
    Vs = []
    Ns = []
    Ts = []
    for j in range(n):
        b = 2 * np.pi * j / n
        c, d = np.cos(b), np.sin(b)
        R = np.array([[c, 0, -d], [0, 1, 0], [d, 0, c]])
        Vs.append(q.V @ R.T)
        Ns.append(q.N @ R.T)
        Ts.append(q.T + j * len(q.V))
    return M(np.vstack(Vs), np.vstack(Ns), np.vstack(Ts), m)


def tire(outer):
    I = np.c_[INNER[:, 0] * 0.995, rr(INNER[:, 1])]
    car = I.copy()
    liner = skin(I, 0.0002, 0.0014, 'plastic_black')
    cs = I + np.c_[-nrm(np.gradient(I, axis=0))[:, 1], nrm(np.gradient(I, axis=0))[:, 0]] * 0.0031
    carc = skin(I, 0.0016, 0.0030, 'rubber') + strips([(y, r, 0) for y, r in cs], 0.0040, 'insulation', 190)

    def belt(r, half, sign):
        n = 9
        ys = np.linspace(-half, half, n)
        return ring(r - 0.0006, r, -half, half, 'rubber', 84) + strips(
            [(y, r + 0.0003, sign * y / np.tan(np.radians(26)) / r * 57.3) for y in ys], 0.0062, 'steel', 124
        )

    cap = ring(0.3386, 0.3392, -0.099, 0.099, 'plastic_grey', 84)
    for y in np.linspace(-0.091, 0.091, 13):
        cap = cap + lathe(
            [(y - 0.0058, 0.3391), (y - 0.0050, 0.3398), (y + 0.0050, 0.3398), (y + 0.0058, 0.3391)], 64, 'insulation', 'y', 60
        )
    bead = M()
    for s in (1, -1):
        for a, b in ((0, 0), (0.0034, 0.0004), (0.0068, 0.0008), (0.0017, 0.0032), (0.0051, 0.0036)):
            bead = bead + torus(0.2690 + b, 0.0016, 60, 5, 'copper', 'y', (0, s * (0.0830 + a), 0))
        bead = bead + loop(
            [(0.0815, 0.2745), (0.0850, 0.2960), (0.0865, 0.2745)] if s > 0 else [(-0.0865, 0.2745), (-0.0850, 0.2960), (-0.0815, 0.2745)],
            'hose',
            60,
        )
    foam = loop([(-0.075, 0.3120), (-0.075, 0.3320), (-0.070, 0.3345), (0.070, 0.3345), (0.075, 0.3320), (0.075, 0.3120)], 'foam', 60)
    return [
        ('rub', 'Tread and sidewalls', outer, (0, 0.92, 0), 'tire_rubber', 0),
        ('cap', 'Cap ply', cap, (0, 0.62, 0), 'tire_cap', 1),
        ('b2', 'Outer steel belt', belt(0.3385, 0.090, 1), (0, 0.38, 0), 'tire_belt2', 1),
        ('b1', 'Inner steel belt', belt(0.3378, 0.097, -1), (0, 0.14, 0), 'tire_belt1', 1),
        ('car', 'Body ply', carc, (0, -0.13, 0), 'tire_ply', 1),
        ('bead', 'Bead wires', bead, (0, -0.38, 0), 'tire_bead', 1),
        ('lin', 'Inner liner', liner, (0, -0.62, 0), 'tire_liner', 1),
        ('foam', 'Sound-absorbing foam', foam, (0, -0.86, 0), 'tire_foam', 1),
    ]


# ------------------------------------------------------------------ disc, cast in one piece
def disc1(R, ri, t, yc, hat, vanes=44):
    tp = 0.0085
    a = M()
    for y0 in (yc + t / 2 - tp, yc - t / 2):
        a = a + loop(
            [(y0, ri), (y0, R - 0.001), (y0 + 0.001, R), (y0 + tp - 0.001, R), (y0 + tp, R - 0.001), (y0 + tp, ri)], 'brake_iron', 96, 40
        )
    v = Polygon(
        np.vstack(
            [
                [(r, 0.0022 + 0.010 * np.sin((r - ri) * 22)) for r in np.linspace(ri + 0.004, R - 0.003, 6)],
                [(r, -0.0022 + 0.010 * np.sin((r - ri) * 22)) for r in np.linspace(R - 0.003, ri + 0.004, 6)],
            ]
        )
    )
    va = _pull(v, yc - t / 2 + tp - 0.0002, yc + t / 2 - tp + 0.0002, 'brake_iron', 0, 1)
    for k in range(vanes):
        a = a + va.rot('y', 360 * k / vanes)
    b = loop(
        [
            (hat - 0.008, 0.0355),
            (hat - 0.008, 0.0720),
            (hat - 0.012, 0.0760),
            (yc + t / 2 - 0.003, 0.0800),
            (yc + t / 2 - 0.008, ri + 0.002),
            (yc + t / 2 - 0.001, ri + 0.002),
            (yc + t / 2 + 0.004, 0.0865),
            (hat - 0.006, 0.0845),
            (hat, 0.0800),
            (hat, 0.0355),
        ][::1],
        'steel_dark',
        72,
        34,
    )
    return a + b


# ------------------------------------------------------------------ pads
def pads(t, span, yc, sh):
    fr = Polygon(np.vstack([arc_pts(0.1735, -span + 2, span - 2, 20), arc_pts(0.1300, span - 2, -span + 2, 20)])).difference(
        sbox(0, -0.0012, 0.3, 0.0012)
    )
    pl = Polygon(np.vstack([arc_pts(0.1755, -span, span, 20), arc_pts(0.1290, span, -span, 20)])).buffer(-0.004).buffer(0.004)
    sm = pl.buffer(-0.0045)
    F, B, S, W = M(), M(), M(), M()
    ft = 0.0100 if t > 0.022 else 0.0090  # lining when new: 10 mm front, 9 mm rear
    for s in (1, -1):
        g = lambda a, b: (yc + s * (t / 2 + a), yc + s * (t / 2 + b)) if s > 0 else (yc + s * (t / 2 + b), yc + s * (t / 2 + a))
        F = F + _pull(fr, *g(0.0004, 0.0004 + ft), 'plastic_grey', 0.0008, 1)
        B = B + _pull(pl, *g(0.0005 + ft, 0.0147), 'steel_dark', 0.0006, 1)
        S = S + _pull(sm, *g(0.0148, 0.0154), 'mach_al', 0.0002, 1)
        p = P_(span - 5, 0.176)
        W = (
            W
            + rbox(0.010, 0.0008, 0.006, 0.0003, 'steel', (p[0] - 0.002, yc + s * (t / 2 + 0.0085), p[2]), nb=1).rot(
                'y', -(span - 5), (p[0], 0, p[2])
            )
            + rbox(0.0008, 0.010, 0.006, 0.0003, 'steel', (p[0] + 0.003, yc + s * (t / 2 + 0.0040), p[2]), nb=1).rot(
                'y', -(span - 5), (p[0], 0, p[2])
            )
        )
    return [
        ('fric', 'Friction material', F.move(*sh), (0, 0, 0), 'pad_friction', 0),
        ('plate', 'Steel backing plates', B.move(*sh), (0.10, 0, 0), 'pad_plate', 0),
        ('shim', 'Noise shims', S.move(*sh), (0.19, 0, 0), 'pad_shim', 0),
        ('wear', 'Wear indicators', W.move(*sh), (-0.08, 0, 0), 'pad_wear', 0),
    ]


# ------------------------------------------------------------------ front: fixed, four pistons
def caliper_front(t, yc, sh, span=34):
    s = (
        sd_ext(sector(0.118, 0.2010, span), 'y', yc - 0.062, yc + 0.062, 0.010)
        .cut(sd_ext(sector(0.05, 0.1835, span + 12), 'y', yc - t / 2 - 0.0170, yc + t / 2 + 0.0170, 0.002), 0.004)
        .cut(sd_ext(sector(0.12, 0.25, span * 0.46), 'y', yc - t / 2 - 0.010, yc + t / 2 + 0.010, 0.004), 0.006)
    )
    cs = [(P_(a, 0.1500), g) for a in (-15.6, 15.6) for g in (1, -1)]
    s = union([s] + [sd_cyl(c + [0, yc + g * 0.036, 0], c + [0, yc + g * 0.070, 0], 0.0262, 0.005) for c, g in cs], 0.008)
    for a in (-1, 1):
        c = P_(a * (span + 9), 0.1270)
        s = s.union(sd_cyl(c + [0, yc - 0.0365, 0], c + [0, yc - 0.0200, 0], 0.0150, 0.002), 0.008).union(
            sd_cap(c + [0, yc - 0.0290, 0], P_(a * (span - 6), 0.1420) + [0, yc - 0.0290, 0], 0.0095, 0.0110), 0.010
        )
    for a in (-1, 1):
        c = P_(a * (span + 9), 0.1270)
        s = s.cut(sd_cyl(c + [0, yc - 0.07, 0], c + [0, yc, 0], 0.0062, 0.0003), 0.0004)
    for c, g in cs:
        s = s.cut(sd_cyl(c + [0, yc + g * (t / 2 + 0.010), 0], c + [0, yc + g * 0.0640, 0], 0.0211, 0.001), 0.001)
    c = P_(0, 0.170)
    s = s.cut(sd_box((c[0], yc + 0.066, c[2]), (0.008, 0.012, 0.034), 0.004), 0.004)
    body = s.mesh(0.0030, 'caliper', target=9000)
    f0 = t / 2 + 0.0160
    one = lambda pr, m, n=36: lathe(pr, n, m, 'y', 34)
    pis = M()
    seal = M()
    boot = M()
    for c, g in cs:
        q = one(
            [
                (0.0030, 0),
                (0.0030, 0.0150),
                (0.0000, 0.0170),
                (0, 0.0200),
                (0.0010, 0.0209),
                (0.0250, 0.0209),
                (0.0262, 0.0197),
                (0.0262, 0),
            ],
            'mach_al',
        )
        sq = ring(0.0205, 0.0236, 0.0140, 0.0180, 'rubber', 36, 0.0003)
        bt = loop(
            [
                (-0.0010, 0.0190),
                (-0.0020, 0.0215),
                (0.0006, 0.0225),
                (-0.0014, 0.0245),
                (0.0030, 0.0252),
                (0.0040, 0.0225),
                (0.0024, 0.0205),
            ],
            'hose',
            36,
            60,
        )
        for o, lst in ((q, 0), (sq, 1), (bt, 2)):
            o = (o if g > 0 else o.mir('y')).move(c[0], yc + g * f0, c[2])
            if lst == 0:
                pis = pis + o
            elif lst == 1:
                seal = seal + o
            else:
                boot = boot + o
    bo = M()
    for a in (-span - 9, span + 9):
        c = P_(a, 0.1270)
        bo = bo + bolt(0.012, 'steel_dark', l=0.040).xf(basis((0, -1, 0))).move(c[0], yc - 0.0625, c[2])
    a0 = P_(20, 0.2005)
    bl = (
        cyl(0.0050, 0.012, 14, 0.001, 'brass', 'z', (a0[0] - 0.006, yc - 0.040, a0[2] + 0.006))
        + cyl(0.0032, 0.012, 12, 0.0008, 'brass', 'z', (a0[0] - 0.006, yc - 0.040, a0[2] + 0.018))
        + cyl(0.0045, 0.008, 12, 0.0012, 'hose', 'z', (a0[0] - 0.006, yc - 0.040, a0[2] + 0.027))
    )
    e0, e1 = P_(-span + 2, 0.190), P_(-span + 1, 0.2060)
    pi = pipe(
        [e0 + [0, yc - 0.046, 0], e1 + [0, yc - 0.030, 0], e1 + [0, yc + 0.030, 0], e0 + [0, yc + 0.046, 0]], 0.0026, 8, 'steel', 0.010
    )
    pin = M()
    for a in (-13, 13):
        c = P_(a, 0.1800)
        pin = pin + cyl(0.0032, 0.092, 14, 0.0008, 'steel', 'y', c + [0, yc, 0])
    c = P_(0, 0.1835)
    pin = (
        pin
        + rbox(0.0010, 0.040, 0.094, 0.0003, 'steel', c + [0, yc, 0], nb=1)
        + rbox(0.0010, 0.052, 0.020, 0.0003, 'steel', c + [0.0006, yc, 0], nb=1)
    )
    mv = lambda m: m.move(*sh)
    X = lambda s: (-s, 0, 0)
    return [
        ('body', 'Caliper body', mv(body), (0, 0, 0), 'cal_body', 0),
        ('pis', 'Four pistons', mv(pis), X(0.105), 'cal_pistons', 1),
        ('seal', 'Square seals', mv(seal), X(0.170), 'cal_seals', 1),
        ('boot', 'Dust boots', mv(boot), X(0.235), 'cal_boots', 1),
        ('pin', 'Pad pins and spring', mv(pin), (0.085, 0, 0), 'cal_pins', 0),
        ('pipe', 'Fluid bridge pipe', mv(pi), (0.050, 0, -0.050), 'cal_pipe', 0),
        ('blee', 'Bleed screw', mv(bl), (0.030, 0, 0.060), 'cal_bleed', 0),
        ('bolt', 'Mounting bolts', mv(bo), (0, -0.100, 0), 'cal_bolts', 0),
    ]


# ------------------------------------------------------------------ rear: one sliding piston, with the parking brake screw behind it
def caliper_rear(t, yc, sh, epb):
    r0 = 0.1500
    c = P_(0, r0)
    h = t / 2
    A = 27
    y1 = yc - h - 0.0160
    y0 = y1 - 0.052
    Y = lambda p, a, b, r, q=0.001: sd_cyl(p + [0, a, 0], p + [0, b, 0], r, q)
    # carrier: bolted to the upright, holds the pads and the two slide pins; it reaches over the edge of the disc
    ym, yo = yc - h - 0.023, yc + h + 0.023
    k = [
        sd_ext(sector(0.1060, 0.1200, A + 7), 'y', yc - h - 0.030, yc - h - 0.016, 0.003),
        sd_ext(sector(0.1180, 0.1290, A + 5), 'y', yc + h + 0.018, yc + h + 0.028, 0.002),
    ]
    for a in (1, -1):
        e = P_(a * (A + 3), 0.1900)
        k += [
            sd_cap(P_(a * (A + 3), 0.1150) + [0, ym, 0], e + [0, ym, 0], 0.0085, 0.0080),
            sd_cap(e + [0, ym, 0], e + [0, yo, 0], 0.0080, 0.0080),
            sd_cap(P_(a * (A + 3), 0.1240) + [0, yo, 0], e + [0, yo, 0], 0.0065, 0.0080),
            Y(P_(a * (A + 1), 0.1620), y1 - 0.0150, y1 + 0.0100, 0.0095, 0.002),
            Y(P_(a * (A - 3), 0.1140), yc - h - 0.0335, yc - h - 0.0140, 0.0135, 0.002),
        ]
    k = union(k, 0.006)
    for a in (1, -1):
        k = k.cut(Y(P_(a * (A + 1), 0.1620), y1 - 0.03, y1 + 0.0085, 0.0051, 0.0003), 0.0004).cut(
            Y(P_(a * (A - 3), 0.1140), yc - h - 0.05, yc - h - 0.010, 0.0058, 0.0003), 0.0004
        )
    car = k.mesh(0.0030, 'steel_dark', target=6500)
    # sliding housing: cylinder inboard, bridge over the disc, two fingers outboard; the drive sits in a recess at its back
    b = union(
        [
            Y(c, y0, y1, 0.0285, 0.004),
            sd_ext(sector(0.1500, 0.1900, 15), 'y', y1 - 0.040, y1 - 0.003, 0.004),
            sd_ext(sector(0.1795, 0.1965, A - 6), 'y', y0 + 0.014, yc + h + 0.034, 0.005),
            sd_ext(sector(0.1310, 0.1965, A - 6), 'y', yc + h + 0.0175, yc + h + 0.034, 0.004),
        ],
        0.008,
    )
    for a in (-1, 1):
        p = P_(a * (A + 1), 0.1620)
        b = b.union(Y(p, y1 - 0.036, y1 - 0.024, 0.0110, 0.002), 0.008).union(
            sd_cap(P_(a * (A - 8), 0.162) + [0, y1 - 0.030, 0], p + [0, y1 - 0.030, 0], 0.0080, 0.0065), 0.010
        )
    b = b.cut(
        sd_ext(Polygon([(0.10, -0.011), (0.158, -0.011), (0.158, 0.011), (0.10, 0.011)]), 'y', yc + h + 0.010, yc + h + 0.05, 0.002), 0.003
    ).cut(sd_ext(sector(0.05, 0.1815, A + 12), 'y', yc - h - 0.0158, yc + h + 0.0172, 0.002), 0.003)
    b = (
        b.cut(Y(c, y0 + 0.0125, y1 + 0.01, 0.0212), 0.001)
        .cut(Y(c, y0 - 0.01, y0 + 0.0075, 0.0257), 0.0006)
        .cut(Y(c, y0, y0 + 0.02, 0.0066, 0.0003), 0.0004)
        .cut(Y(c + [0, 0, 0.0395], y0 - 0.01, y0 + 0.0465, 0.0146), 0.001)
    )
    hou = b.mesh(0.0027, 'caliper', target=10000)
    at = lambda m, y=0: m.move(c[0], y, c[2])
    pis = at(
        lathe(
            [
                (-0.0010, 0),
                (-0.0010, 0.0150),
                (-0.0015, 0.0190),
                (-0.0025, 0.0205),
                (-0.0250, 0.0209),
                (-0.0340, 0.0209),
                (-0.0350, 0.0198),
                (-0.0350, 0.0150),
                (-0.0060, 0.0145),
                (-0.0060, 0),
            ][::-1],
            40,
            'mach_al',
            'y',
            30,
        ),
        y1 + 0.002,
    )
    seal = at(ring(0.0206, 0.0237, -0.0130, -0.0090, 'rubber', 40, 0.0003), y1)
    boot = at(
        loop(
            [(-0.0030, 0.0205), (-0.0030, 0.0250), (0.0010, 0.0250), (0.0000, 0.0232), (0.0016, 0.0222), (0.0002, 0.0212)], 'hose', 40, 60
        ),
        y1,
    )
    pins = M()
    pb = M()
    bo = M()
    for a in (-1, 1):
        p = P_(a * (A + 1), 0.1620)
        pins = (
            pins
            + cyl(0.0048, 0.0430, 18, 0.0010, 'steel', 'y', p + [0, y1 - 0.0145, 0])
            + bolt(0.0085, 'steel_dark').xf(basis((0, -1, 0))).move(p[0], y1 - 0.036, p[2])
        )
        pb = pb + loop(
            [
                (-0.0238, 0.0050),
                (-0.0238, 0.0080),
                (-0.0222, 0.0068),
                (-0.0206, 0.0084),
                (-0.0190, 0.0068),
                (-0.0174, 0.0084),
                (-0.0160, 0.0080),
                (-0.0152, 0.0090),
                (-0.0152, 0.0050),
            ],
            'hose',
            20,
            60,
            c=p + [0, y1, 0],
        )
        p = P_(a * (A - 3), 0.1140)
        bo = bo + bolt(0.0115, 'steel_dark', l=0.040).xf(basis((0, -1, 0))).move(p[0], yc - h - 0.0585, p[2])
    # screw, its thrust bearing against the back wall, and the nut inside the piston
    sp = loop(
        [
            (0.0080, 0.0048),
            (0.0080, 0.0062),
            (0.0174, 0.0062),
            (0.0174, 0.0120),
            (0.0215, 0.0120),
            (0.0215, 0.0062),
            (0.0230, 0.0060),
            (0.0442, 0.0060),
            (0.0452, 0.0050),
            (0.0452, 0.0002),
            (0.0145, 0.0002),
            (0.0145, 0.0048),
        ],
        'steel',
        28,
        30,
    )
    n = 6 * 24
    th = np.linspace(0, 6 * 2 * np.pi, n)
    sp = sp + sweep(
        np.c_[0.0064 * np.cos(th), 0.0245 + th / (2 * np.pi) * 0.0032, 0.0064 * np.sin(th)],
        np.array([(-0.0009, -0.0004), (0.0009, -0.0004), (0.0004, 0.0010), (-0.0004, 0.0010)]),
        'steel',
        caps=False,
        crease=20,
    )
    screw = at(sp, y0)
    nut = at(
        loop([(0.0, 0.0074), (0.0, 0.0128), (0.0060, 0.0140), (0.0200, 0.0140), (0.0210, 0.0130), (0.0210, 0.0074)], 'brass', 32),
        y0 + 0.0262,
    )
    trb = at(ring(0.0068, 0.0125, 0.0002, 0.0016, 'mach_al', 28), y0 + 0.0125)
    for i in range(12):
        q = P_(30 * i, 0.0096)
        trb = trb + at(sphere(0.0015, 8, 'mirror', (q[0], 0.0032, q[2])), y0 + 0.0125)
    mv = lambda m: m.move(*sh)
    X = lambda s, y=0: (-s, y, 0)
    return [
        ('hou', 'Sliding caliper housing', mv(hou), (0.0, 0, 0), 'rcal_housing', 0),
        ('car', 'Caliper carrier', mv(car), (0, 0.125, 0), 'rcal_carrier', 0),
        ('pin', 'Slide pins', mv(pins), (0, -0.085, 0.0), 'rcal_pins', 0),
        ('pbt', 'Pin boots', mv(pb), (0, -0.050, 0.0), 'rcal_pinboots', 0),
        ('pis', 'Piston', mv(pis), X(0.115, 0.020), 'rcal_piston', 1),
        ('seal', 'Square seal', mv(seal), X(0.115, 0.060), 'cal_seals', 1),
        ('boot', 'Dust boot', mv(boot), X(0.115, 0.085), 'cal_boots', 1),
        ('nut', 'Spindle nut', mv(nut), X(0.115, -0.030), 'epb_nut', 1),
        ('thr', 'Thrust bearing', mv(trb), X(0.115, -0.070), 'epb_thrust', 1),
        ('spi', 'Spindle', mv(screw), X(0.115, -0.115), 'epb_spindle', 1),
        ('bolt', 'Mounting bolts', mv(bo), (0, -0.150, 0), 'cal_bolts', 0),
        ('epb', '', epb, (0, -0.200, 0), '', 0),
    ]


def mate(phi, p1, z1, z2, inner=False):
    """turn (degrees) that puts gear 2 in step with gear 1; phi: direction from 1 to 2, p1: turn of gear 1"""
    f = (phi - p1) * z1 / 360 % 1
    return phi - f * 360 / z2 if inner else phi + 180 - (0.5 - f) * 360 / z2


def parking_drive(tag, place, t, yc, sh):
    """motor, first gear pair and planetary stage behind the rear piston: 56/12 x (1 + 42/12) = 21 to 1"""
    mz, z1, z2 = 0.0395, 12, 56
    m1 = 2 * mz / (z1 + z2)
    c = P_(0, 0.1500)
    yb = yc - t / 2 - 0.0160 - 0.052  # back of the caliper; the motor sits beside the spindle
    pl = Point(0, 0).buffer(0.0355).union(Point(0, mz).buffer(0.0180)).convex_hull.buffer(0.001)
    at = lambda m: m.move(c[0], 0, c[2])
    cover = at(
        _pull(pl, yb - 0.0160, yb - 0.0145, 'plastic_black', 0.0008, 1)
        + _pull(pl.difference(pl.buffer(-0.0018)), yb - 0.0146, yb - 0.0002, 'plastic_black', 0.0003, 1)
        + rbox(0.016, 0.016, 0.013, 0.002, 'plastic_grey', (0, yb - 0.0235, mz + 0.010), nb=1)
    )
    mot = at(
        lathe(
            [(0, 0), (0, 0.0128), (0.0010, 0.0138), (0.0400, 0.0138), (0.0415, 0.0120), (0.0415, 0.0050), (0.0440, 0.0050), (0.0440, 0)],
            28,
            'steel',
            'y',
            30,
            c=(0, yb + 0.0010, mz),
        )
        + cyl(0.0016, 0.010, 10, 0.0004, 'steel', 'y', (0, yb - 0.004, mz))
    )

    def spur(z, m, w, mat, bore=0, y=0, turn=0):
        p = Polygon(gear_outline(z, m, pts=3))
        p = affinity.rotate(p, turn, origin=(0, 0))
        p = p.difference(Point(0, 0).buffer(bore, 6)) if bore else p
        return _pull(p, y, y + w, mat, 0.0002, 1)

    big = at(spur(z2, m1, 0.0055, 'plastic_white', 0.0040, yb - 0.0088))
    pin = at(spur(z1, m1, 0.0060, 'brass', 0.0016, yb - 0.0090, mate(90, 0, z2, z1)).move(0, 0, mz))
    ms = 0.00100
    zs, zp, zr = 12, 15, 42
    sun = spur(zs, ms, 0.0060, 'steel', 0.0020, yb - 0.0030)
    pls = []
    rp = ms * (zs + zp) / 2
    for i in range(3):
        psi = 90 + 120 * i
        q = P_(psi, rp)
        t2 = mate(psi, 0, zs, zp)
        pls.append(
            (
                at(
                    (
                        spur(zp, ms, 0.0058, 'brass', 0.0022, yb - 0.0029, t2)
                        + cyl(0.0021, 0.010, 12, 0.0004, 'steel', 'y', (0, yb + 0.001, 0))
                    ).move(q[0], 0, q[2])
                ),
                q,
            )
        )
        tr = mate(psi, t2, zp, zr, True)
    rg = Polygon(
        np.array(Point(0, 0).buffer(0.0250, 24).exterior.coords),
        [np.array(affinity.rotate(Polygon(gear_outline(zr, ms, clear=0, add=1.0, pts=3)), tr, origin=(0, 0)).exterior.coords)],
    )
    rg = _pull(rg, yb - 0.0032, yb + 0.0032, 'plastic_grey', 0.0002, 1)
    carr = ring(0.0030, 0.0165, yb + 0.0044, yb + 0.0064, 'steel', 32) + cyl(0.0055, 0.008, 6, 0.0005, 'steel', 'y', (0, yb + 0.010, 0))
    N = lambda s, l, m, o, i, h=1: Node('epb_' + s + '_' + tag, l, place(m.move(*sh)), off=o, info=i, hid=h)
    LB = ('first', 'second', 'third')
    n = Node(
        'epb_' + tag,
        'Parking brake drive',
        info='epb',
        ch=[
            N('cov', 'Cover and plug', cover, (0, -0.130, 0), 'epb_cover', 0),
            N('pin', 'Motor pinion', pin, (0, -0.082, 0), 'epb_pinion'),
            N('big', 'Large gear', big, (0, -0.082, 0), 'epb_gear'),
            N('mot', 'Electric motor', mot, (0, 0.055, 0), 'epb_motor', 0),
            N('sun', 'Sun gear', at(sun), (0, -0.050, 0), 'epb_sun'),
        ]
        + [N('pl%d' % (i + 1), 'Planet gear, ' + LB[i], p, (0, -0.018, 0), 'epb_planets') for i, (p, _) in enumerate(pls)]
        + [N('rin', 'Ring gear', at(rg), (0, 0.018, 0), 'epb_ring'), N('car', 'Carrier', at(carr), (0, 0.085, 0), 'epb_carrier')],
    )
    # turning speeds, relative to the sun: (part, own centre, own speed, orbit centre, orbit speed), centres in the caliper's frame
    C = np.array([c[0] + sh[0], c[2] + sh[2]])
    wc = zs / (zs + zr)
    wp = wc - (1 - wc) * zs / zp
    n.turns = [
        ('epb_big_', C, 1, None, 0),
        ('epb_sun_', C, 1, None, 0),
        ('epb_pin_', C + [0, mz], -z2 / z1, None, 0),
        ('epb_car_', C, wc, None, 0),
    ] + [('epb_pl%d_' % (i + 1), C + [q[0], q[2]], wp, C, wc) for i, (_, q) in enumerate(pls)]
    return n


# ------------------------------------------------------------------ wheel bearing: two rows of balls in one unit
def wheel_bearing():
    rb = 0.0056
    rp = 0.0386
    rows = (-0.0605, -0.0385)
    ro = rp + rb * 0.82
    ri = rp - rb * 0.82

    def groove(y, r, s, n=5):
        return [(y + rb * 1.02 * np.sin(a), r + s * (rb * 0.82 - rb * 1.02 * np.cos(a)) * -1 + 0) for a in np.linspace(-0.62, 0.62, n)]

    og = [
        (y, rp + np.sqrt(max((rb * 1.03) ** 2 - d * d, 0))) for y0 in rows[::-1] for d in np.linspace(0.0040, -0.0040, 6) for y in (y0 + d,)
    ]
    ig = [(y, rp - np.sqrt(max((rb * 1.03) ** 2 - d * d, 0))) for y0 in rows for d in np.linspace(-0.0040, 0.0040, 6) for y in (y0 + d,)]
    out = loop(
        [
            (-0.078, 0.0432),
            (-0.078, 0.0455),
            (-0.074, 0.0470),
            (-0.040, 0.0470),
            (-0.040, 0.0640),
            (-0.036, 0.0660),
            (-0.028, 0.0660),
            (-0.024, 0.0640),
            (-0.024, 0.0480),
            (-0.020, 0.0465),
            (-0.020, 0.0432),
        ]
        + og,
        'steel',
        60,
        30,
    )
    for q in circ(0.0570, 4, a0=45):
        out = out + bolt(0.010, 'steel_dark', l=0.03).xf(np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)).move(q[0], -0.024, q[1])
    inn = loop([(-0.0775, 0.0312), (-0.0775, 0.0340)] + ig + [(-0.0205, 0.0340), (-0.0205, 0.0312)], 'steel', 60, 30)

    def balls(y):
        o = M()
        s = sphere(rb, 14, 'mirror')
        [o := o + s.move(rp * np.cos(a), y, rp * np.sin(a)) for a in np.arange(15) * 2 * np.pi / 15]
        return o

    def cage(y):
        p = Polygon([(a, b) for a, b in ()]) if False else None
        o = loop(
            [(y + 0.0034, rp - 0.0012), (y + 0.0034, rp + 0.0012), (y + 0.0052, rp + 0.0012), (y + 0.0052, rp - 0.0012)],
            'plastic_white',
            60,
        )
        for i in range(15):
            b = (i + 0.5) * 24
            q = P_(b, rp)
            o = o + rbox(0.0022, 0.0072, 0.0026, 0.0004, 'plastic_white', (0, 0, 0), nb=1, n=1).rot('y', -b).move(q[0], y + 0.0002, q[2])
        return o

    sl = M()
    [
        sl := sl
        + loop([(y, 0.0325), (y, 0.0452 if s < 0 else 0.0448), (y + 0.0014, 0.0452 if s < 0 else 0.0448), (y + 0.0014, 0.0325)], 'hose', 56)
        + loop(
            [(y + 0.0002, 0.0360), (y + 0.0002, 0.0425), (y + 0.0016 if s > 0 else y + 0.0012, 0.0425), (y + 0.0012, 0.0360)],
            'steel_dark',
            56,
        )
        for y, s in ((-0.0780, -1), (-0.0214, 1))
    ]
    enc = ring(0.0345, 0.0425, -0.0796, -0.0784, 'resin', 56)
    for i in range(24):
        enc = enc + _pull(sector(0.0350, 0.0420, 3.4, 3), -0.0800, -0.0795, 'magnet' if i % 2 else 'mach_al', 0, 1).rot('y', 15 * i)
    return [
        ('out', 'Outer ring and flange', out, (0, 0.0, 0), 'wb_outer', 0),
        ('b2', 'Outer row of balls', balls(rows[1]), (0, 0.060, 0), 'wb_balls', 1),
        ('c2', 'Outer ball cage', cage(rows[1]), (0, 0.085, 0), 'wb_cage', 1),
        ('inn', 'Inner ring', inn, (0, 0.150, 0), 'wb_inner', 0),
        ('b1', 'Inner row of balls', balls(rows[0]), (0, -0.060, 0), 'wb_balls', 1),
        ('c1', 'Inner ball cage', cage(rows[0]).mir('y').move(0, 2 * rows[0], 0) if False else cage(rows[0]), (0, -0.085, 0), 'wb_cage', 1),
        ('seal', 'Seals', sl, (0, -0.125, 0), 'wb_seals', 0),
        ('enc', 'Speed sensor ring', enc, (0, -0.160, 0), 'wb_encoder', 0),
    ]
