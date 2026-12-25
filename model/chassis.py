"""Wheels, brakes, suspension, steering, subframes. Left side is modelled; the right is mirrored."""

import numpy as np
from geom import *
from tree import Node, refine
from shapely.geometry import Polygon, LineString, Point, box as sbox
from shapely.ops import unary_union
from shapely import affinity
import functools

XF, XR, WZ, WY = 1.45, -1.45, 0.342, 0.800


# ---------------------------------------------------------------- tyre
def tyre():
    half = [
        (0.0905, 0.2402),
        (0.1030, 0.2455),
        (0.1125, 0.2560),
        (0.1150, 0.2620),
        (0.1195, 0.2720),
        (0.1228, 0.2860),
        (0.1236, 0.2980),
        (0.1220, 0.3100),
        (0.1188, 0.3200),
        (0.1196, 0.3225),
        (0.1150, 0.3290),
        (0.1070, 0.3352),
        (0.0960, 0.3388),
    ]
    crown = lambda y: 0.3420 - 0.0034 * (abs(y) / 0.096) ** 2.4
    gr = [(0.0635, 0.0095), (0.0215, 0.0100)]
    tread = []
    ys = [0.0960]
    for c, w in gr:
        a, b = c + w / 2, c - w / 2
        tread += [(a, crown(a)), (a - 0.0012, crown(a) - 0.0070), (b + 0.0012, crown(b) - 0.0070), (b, crown(b))]
    right = half + tread
    left = [(-y, r) for y, r in right]
    mid = [(0.0085, crown(0.0085)), (-0.0085, crown(0.0085))]
    # run in the +along direction: left bead -> crown -> right bead
    prof = left + [(-0.0085, crown(0.0085)), (0.0085, crown(0.0085))] + right[::-1]
    prof = np.array(prof)
    mats = []
    for a, b in zip(prof[:-1], prof[1:]):
        r = (a[1] + b[1]) / 2
        mats.append('tread' if r > 0.3355 and abs(a[0]) < 0.097 and abs(b[0]) < 0.097 else 'rubber')
    t = lathe(prof, 84, mats, 'y', 28)
    inner = [
        (0.0905, 0.2402),
        (0.0990, 0.2560),
        (0.1075, 0.2800),
        (0.1070, 0.3000),
        (0.0980, 0.3220),
        (0.0600, 0.3300),
        (0, 0.3315),
        (-0.0600, 0.3300),
        (-0.0980, 0.3220),
        (-0.1070, 0.3000),
        (-0.1075, 0.2800),
        (-0.0990, 0.2560),
        (-0.0905, 0.2402),
    ]
    return t + lathe(inner, 48, 'rubber', 'y', 60)


# ---------------------------------------------------------------- rim
def rim():
    p = [
        (-0.1125, 0.2455),
        (-0.1125, 0.2500),
        (-0.1050, 0.2500),
        (-0.1005, 0.2415),
        (-0.0750, 0.2398),
        (-0.0600, 0.2190),
        (0.0180, 0.2165),
        (0.0480, 0.2340),
        (0.0800, 0.2400),
        (0.1005, 0.2415),
        (0.1050, 0.2500),
        (0.1130, 0.2503),
        (0.1142, 0.2470),
        (0.1085, 0.2360),
        (0.0980, 0.2305),
        (0.0800, 0.2270),
        (0.0450, 0.2235),
        (0.0180, 0.2085),
        (-0.0600, 0.2110),
        (-0.0780, 0.2310),
        (-0.1040, 0.2335),
        (-0.1125, 0.2455),
    ]
    mats = ['rim_dark'] * (len(p) - 1)
    mats[10] = mats[11] = mats[12] = 'rim_cut'
    barrel = lathe(p, 96, mats, 'y', 34)

    # spoked face: five split pairs, slightly swept
    def spoke(a0, a1, sw, w0, w1):
        rs = np.linspace(0.050, 0.236, 14)
        t = (rs - 0.05) / 0.186
        a = np.radians(a0 + (a1 - a0) * t + sw * t**1.5)
        c = np.stack([rs * np.cos(a), rs * np.sin(a)], 1)
        n = nrm(np.gradient(c, axis=0))
        n = np.stack([-n[:, 1], n[:, 0]], 1)
        w = (w0 + (w1 - w0) * t)[:, None] / 2
        return Polygon(np.vstack([c + n * w, (c - n * w)[::-1]]))

    sp = []
    for k in range(5):
        for s in (-1, 1):
            q = spoke(s * 10.5, s * 15.5, 7, 0.0265, 0.0185)
            sp.append(affinity.rotate(q, 72 * k + 18, origin=(0, 0)))
    hub = Point(0, 0).buffer(0.0800, 48)
    ring = Point(0, 0).buffer(0.2365, 96).difference(Point(0, 0).buffer(0.2215, 96))
    face = unary_union(sp + [hub, ring]).buffer(-0.0065, quad_segs=5).buffer(0.0130, quad_segs=5).buffer(-0.0065, quad_segs=5)
    holes = unary_union([Point(*q).buffer(0.0118, 12) for q in circ(0.0572, 5, a0=54)] + [Point(0, 0).buffer(0.0325, 24)])
    face = face.difference(holes).simplify(0.00025)
    T = 0.030
    top, bot, sd = extrude(face, T, 0.0030, 'rim_dark', 0, split=True, nb=2, crease=30)
    top = top.mat('rim_cut')
    yf = lambda r: 0.0565 + 0.0480 * (r / 0.236) ** 1.55
    th = lambda r: 0.0330 - 0.0120 * np.clip((r - 0.07) / 0.16, 0, 1)

    def dish(V):
        r = np.hypot(V[:, 0], V[:, 1])
        y = yf(r) - (1 - V[:, 2] / T) * th(r)
        return np.stack([V[:, 0], y, V[:, 1]], 1)

    out = M()
    for q, cr in ((top, 50), (bot, 50), (sd, 38)):
        w = warp(refine(q, 0.020), dish, cr)
        out = out + w
    fn = np.cross(out.V[out.T[:, 1]] - out.V[out.T[:, 0]], out.V[out.T[:, 2]] - out.V[out.T[:, 0]])
    if (fn * out.N[out.T[:, 0]]).sum() < 0:
        out.T = out.T[:, ::-1]
    # flat_mesh normals follow the winding; xz swap mirrored it, so flip both back to outside
    ctr = out.V[out.T].mean(1)
    front = out.m[out.T[:, 0]] == MID['rim_cut']
    fn = np.cross(out.V[out.T[:, 1]] - out.V[out.T[:, 0]], out.V[out.T[:, 2]] - out.V[out.T[:, 0]])
    if fn[front][:, 1].mean() < 0:
        out = out.flip()
    pads = cyl(0.0800, 0.010, 48, 0.001, 'mach_al', 'y', (0, 0.0240, 0), rin=0.0325)
    return barrel + out + pads


def wheel_cap():
    c = lathe([(0.050, 0.0318), (0.0555, 0.0318), (0.0585, 0.0295), (0.0605, 0.0200), (0.0612, 0)], 36, 'gloss_black', 'y', 40) + lathe(
        [(0.0580, 0.0318), (0.0588, 0.0308), (0.0580, 0.0296)], 36, 'rim_cut', 'y', 40
    )
    return c


def lugs():
    o = M()
    one = (
        ext_axis(extrude(hexagon(0.0190), 0.020, 0.0016, 'steel_dark', 0), 'y')
        + lathe([(0.020, 0.0098), (0.0236, 0.0072), (0.0250, 0)], 18, 'steel_dark', 'y', 50)
        + cyl(0.0105, 0.008, 24, 0.001, 'steel_dark', 'y', (0, 0.002, 0))
    )
    for q in circ(0.0572, 5, a0=54):
        o = o + one.move(q[0], 0.0300, q[1])
    return o


# ---------------------------------------------------------------- brakes (local wheel coordinates, outboard +y)
def disc(R=0.1775, ri=0.1080, t=0.032, yc=-0.052, hat=0.024, vanes=40):
    tp = 0.0088
    o = M()
    for s in (1, -1):
        y0, y1 = (yc + t / 2 - tp, yc + t / 2) if s > 0 else (yc - t / 2, yc - t / 2 + tp)
        o = o + lathe(
            [
                (y0, ri),
                (y0, ri),
                (y0, R - 0.001),
                (y0 + 0.001, R),
                (y1 - 0.001, R),
                (y1, R - 0.001),
                (y1, ri + 0.001),
                (y1 - 0.001, ri),
                (y0, ri),
            ][1:],
            96,
            'brake_iron',
            'y',
            40,
        )
    v = Polygon(
        np.vstack(
            [
                [(r, 0.0022 + 0.010 * np.sin((r - ri) * 22)) for r in np.linspace(ri + 0.004, R - 0.003, 7)],
                [(r, -0.0022 + 0.010 * np.sin((r - ri) * 22)) for r in np.linspace(R - 0.003, ri + 0.004, 7)],
            ]
        )
    )
    vane = extrude(v, t - 2 * tp, 0, 'brake_iron', yc - (t / 2 - tp))
    vane = vane.xf(np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]], float))
    for k in range(vanes):
        o = o + vane.rot('y', 360 * k / vanes)
    bell = lathe(
        [
            (hat - 0.007, 0.0330),
            (hat, 0.0330),
            (hat, 0.0800),
            (hat - 0.003, 0.0850),
            (yc + 0.020, 0.0905),
            (yc + 0.008, 0.0980),
            (yc + 0.008, 0.1140),
            (yc + 0.001, 0.1140),
            (yc + 0.001, 0.0940),
            (yc + 0.012, 0.0850),
            (hat - 0.010, 0.0790),
            (hat - 0.007, 0.0745),
            (hat - 0.007, 0.0330),
        ],
        72,
        'mach_al',
        'y',
        32,
    )
    o = o + bell
    b = bolt(0.0060, 'steel').xf(np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float))
    for q in circ(0.1070, 10, a0=9):
        o = o + b.move(q[0], yc + 0.008, q[1])
    return o


def caliper(R=0.1775, yc=-0.052, t=0.032, pist=4, m='caliper', span=34):
    """fixed monobloc caliper centred on +x (rotated into place later)"""

    def sector(r0, r1, a):
        return Polygon(np.vstack([arc_pts(r1, -a, a, 24), arc_pts(r0, a, -a, 24)]))

    body = sd_ext(sector(0.118, 0.2010, span), 'y', yc - 0.062, yc + 0.062, 0.010)
    slot = sd_ext(sector(0.05, 0.1835, span + 12), 'y', yc - t / 2 - 0.0135, yc + t / 2 + 0.0135, 0.002)
    s = body.cut(slot, 0.004)
    win = sd_ext(sector(0.12, 0.25, span * 0.46), 'y', yc - t / 2 - 0.010, yc + t / 2 + 0.010, 0.004)
    s = s.cut(win, 0.006)
    ps = []
    for a in ((-15, 15) if pist == 4 else (0,)):
        c = arc_pts(0.1500, a, a, 1)[0]
        for sg in (1, -1):
            ps.append(sd_cyl((c[0], yc + sg * 0.034, c[1]), (c[0], yc + sg * 0.070, c[1]), 0.0255, 0.005))
    s = union([s] + ps, 0.008)
    # mounting ears
    for a in (-span - 1, span + 1):
        c = arc_pts(0.1270, a, a, 1)[0]
        s = s.union(sd_cyl((c[0], yc - 0.062, c[1]), (c[0], yc - 0.022, c[1]), 0.0150, 0.003), 0.012)
    # weight-saving pockets on the outer face
    c = arc_pts(0.170, 0, 0, 1)[0]
    s = s.cut(sd_box((c[0], yc + 0.066, c[1]), (0.008, 0.012, 0.034), 0.004), 0.004)
    o = s.mesh(0.0034, m, target=6500)
    for a in (-span - 1, span + 1):
        c = arc_pts(0.1270, a, a, 1)[0]
        o = o + bolt(0.011, 'steel_dark').xf(np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)).move(c[0], yc - 0.062, c[1])
    # bleed nipple and crossover pipe
    a0 = arc_pts(0.2005, 20, 20, 1)[0]
    o = o + cyl(0.0035, 0.016, 10, 0.001, 'brass', 'z', (a0[0] - 0.006, yc - 0.040, a0[1] + 0.012))
    P = [
        np.r_[arc_pts(0.190, -span + 2, -span + 2, 1)[0][0], yc - 0.046, arc_pts(0.190, -span + 2, -span + 2, 1)[0][1]],
        np.r_[arc_pts(0.2055, -span + 1, -span + 1, 1)[0][0], yc - 0.030, arc_pts(0.2055, -span + 1, -span + 1, 1)[0][1]],
        np.r_[arc_pts(0.2055, -span + 1, -span + 1, 1)[0][0], yc + 0.030, arc_pts(0.2055, -span + 1, -span + 1, 1)[0][1]],
        np.r_[arc_pts(0.190, -span + 2, -span + 2, 1)[0][0], yc + 0.046, arc_pts(0.190, -span + 2, -span + 2, 1)[0][1]],
    ]
    return o + pipe(P, 0.0026, 8, 'steel', 0.010)


def pads(yc=-0.052, t=0.032, span=27):
    o = M()
    pl = Polygon(np.vstack([arc_pts(0.1755, -span, span, 20), arc_pts(0.1290, span, -span, 20)])).buffer(-0.004).buffer(0.004)
    fr = Polygon(np.vstack([arc_pts(0.1735, -span + 2, span - 2, 20), arc_pts(0.1300, span - 2, -span + 2, 20)])).difference(
        sbox(0, -0.0012, 0.3, 0.0012)
    )
    X = np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]], float)
    for s in (1, -1):
        y = yc + s * (t / 2)
        a = extrude(fr, 0.0085, 0.0006, 'plastic_grey', 0).xf(X) + extrude(pl, 0.0050, 0.0006, 'steel_dark', 0.0086).xf(X)
        o = o + (a if s > 0 else a.mir('y')).move(0, y + s * 0.0004, 0)
    return o


def hub():
    f = lathe(
        [
            (-0.075, 0),
            (-0.075, 0.0300),
            (-0.020, 0.0310),
            (-0.016, 0.0480),
            (-0.004, 0.0500),
            (-0.004, 0.0760),
            (0.004, 0.0780),
            (0.012, 0.0770),
            (0.014, 0.0700),
            (0.014, 0.0322),
            (0.030, 0.0318),
            (0.033, 0.0300),
            (0.033, 0.0170),
            (0.020, 0.0160),
            (0.020, 0),
        ],
        64,
        'steel',
        'y',
        34,
    )
    studs = M()
    for q in circ(0.0572, 5, a0=54):
        studs = studs + cyl(0.0070, 0.040, 14, 0.0012, 'steel_dark', 'y', (q[0], 0.032, q[1]))
    return f + studs


def bearing():
    o = lathe(
        [
            (-0.078, 0.0320),
            (-0.078, 0.0440),
            (-0.074, 0.0460),
            (-0.040, 0.0460),
            (-0.040, 0.0640),
            (-0.036, 0.0660),
            (-0.028, 0.0660),
            (-0.024, 0.0640),
            (-0.024, 0.0480),
            (-0.020, 0.0460),
            (-0.020, 0.0320),
            (-0.078, 0.0320),
        ],
        48,
        'steel',
        'y',
        30,
    )
    for q in circ(0.0570, 4, a0=45):
        o = o + bolt(0.010, 'steel_dark', l=0.03).xf(np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)).move(q[0], -0.024, q[1])
    return o


# ---------------------------------------------------------------- uprights
UBJ_F = (1.435, 0.655, 0.722)
LBJ1_F = (1.478, 0.728, 0.196)
LBJ2_F = (1.430, 0.722, 0.200)
TIE_F = (1.592, 0.690, 0.272)


def knuckle_f():
    c = np.array([XF, 0.716, WZ])
    s = sd_cyl((XF, 0.690, WZ), (XF, 0.738, WZ), 0.068, 0.006)
    neck = [
        sd_cap((XF - 0.005, 0.706, WZ + 0.045), (1.442, 0.660, 0.500), 0.029, 0.022),
        sd_cap((1.442, 0.660, 0.500), (1.437, 0.648, 0.640), 0.022, 0.019),
        sd_cap((1.437, 0.648, 0.640), (UBJ_F[0], 0.655, 0.702), 0.019, 0.021),
    ]
    low = [
        sd_cap((XF, 0.712, WZ - 0.045), (1.474, 0.722, 0.222), 0.027, 0.022),
        sd_cap((XF - 0.005, 0.712, WZ - 0.045), (1.432, 0.718, 0.226), 0.024, 0.020),
    ]
    arm = [sd_cap((XF + 0.045, 0.706, WZ - 0.02), (TIE_F[0] - 0.004, 0.690, 0.290), 0.022, 0.017)]
    ears = [
        sd_cap((XF - 0.045, 0.705, WZ + 0.04), (XF - 0.118, 0.708, WZ + 0.072), 0.022, 0.017),
        sd_cap((XF - 0.045, 0.705, WZ - 0.04), (XF - 0.118, 0.708, WZ - 0.072), 0.022, 0.017),
    ]
    s = union([s] + neck + low + arm + ears, 0.030)
    s = s.cut(sd_cyl((XF, 0.60, WZ), (XF, 0.80, WZ), 0.0465, 0.002), 0.003)
    for p, ax in ((UBJ_F, (0, 0, 1)), (LBJ1_F, (0, 0, 1)), (LBJ2_F, (0, 0, 1)), (TIE_F, (0, 0, 1))):
        p = np.array(p)
        s = s.cut(sd_cyl(p - [0, 0, 0.06], p + [0, 0, 0.06], 0.0085, 0.001), 0.002)
    s = s.cut(sd_cap((1.452, 0.640, 0.470), (1.448, 0.632, 0.610), 0.009), 0.006)
    return s.mesh(0.0042, 'cast_al', target=9000)


def knuckle_r():
    x = XR
    s = sd_cyl((x, 0.690, WZ), (x, 0.738, WZ), 0.070, 0.006)
    b = [
        ((x + 0.045, 0.705, WZ + 0.05), (-1.335, 0.672, 0.505)),
        ((x - 0.045, 0.705, WZ + 0.05), (-1.560, 0.672, 0.505)),
        ((x + 0.05, 0.705, WZ - 0.04), (-1.312, 0.708, 0.240)),
        ((x - 0.04, 0.705, WZ - 0.05), (-1.552, 0.706, 0.215)),
        ((x - 0.055, 0.705, WZ - 0.0), (-1.612, 0.700, 0.322)),
        ((x + 0.045, 0.705, WZ + 0.02), (x + 0.118, 0.708, WZ + 0.072)),
        ((x + 0.045, 0.705, WZ - 0.02), (x + 0.118, 0.708, WZ - 0.072)),
        ((-1.335, 0.672, 0.505), (-1.560, 0.672, 0.505)),
    ]
    s = union([s] + [sd_cap(p, q, 0.026, 0.020) for p, q in b], 0.030)
    s = s.cut(sd_cyl((x, 0.60, WZ), (x, 0.80, WZ), 0.0465, 0.002), 0.003)
    s = s.cut(sd_cap((x + 0.05, 0.706, WZ + 0.115), (x - 0.05, 0.706, WZ + 0.115), 0.022), 0.010)
    return s.mesh(0.0042, 'cast_al', target=9000)


# ---------------------------------------------------------------- springs and dampers
def coilover(lo, hi, R=0.052, wire=0.0062, turns=7.2):
    lo = np.array(lo, float)
    hi = np.array(hi, float)
    L = np.linalg.norm(hi - lo)
    # along +z from the lower eye
    body = lathe(
        [(0.050, 0), (0.050, 0.0220), (0.056, 0.0245), (0.052 + L * 0.46, 0.0245), (0.056 + L * 0.46, 0.0215), (0.058 + L * 0.46, 0.0085)],
        32,
        'gloss_black',
        'z',
        34,
    )
    rod = cyl(0.0078, L * 0.42, 16, 0.0005, 'mirror', 'z', (0, 0, L * 0.72))
    seat = lathe(
        [
            (L * 0.28, 0.0245),
            (L * 0.28, 0.0620),
            (L * 0.28 + 0.004, 0.0640),
            (L * 0.28 + 0.012, 0.0640),
            (L * 0.28 + 0.012, 0.0600),
            (L * 0.28 + 0.006, 0.0560),
            (L * 0.28 + 0.006, 0.0245),
        ],
        40,
        'mach_al',
        'z',
        34,
    )
    collar = lathe(
        [(L * 0.28 - 0.018, 0.0245), (L * 0.28 - 0.018, 0.0330), (L * 0.28 - 0.002, 0.0330), (L * 0.28 - 0.002, 0.0245)],
        32,
        'mach_al',
        'z',
        30,
    )
    top = lathe(
        [
            (L - 0.062, 0.0085),
            (L - 0.062, 0.0300),
            (L - 0.056, 0.0640),
            (L - 0.046, 0.0660),
            (L - 0.040, 0.0600),
            (L - 0.030, 0.0420),
            (L - 0.012, 0.0360),
            (L - 0.006, 0.0300),
            (L - 0.006, 0),
        ],
        40,
        'bracket',
        'z',
        34,
    )
    bump = lathe(
        [
            (L * 0.60, 0.0090),
            (L * 0.60, 0.0150),
            (L * 0.625, 0.0190),
            (L * 0.64, 0.0160),
            (L * 0.66, 0.0205),
            (L * 0.68, 0.0170),
            (L * 0.70, 0.0220),
            (L * 0.74, 0.0230),
            (L * 0.80, 0.0220),
            (L * 0.80, 0.0090),
        ],
        24,
        'foam',
        'z',
        50,
    )
    sp = coil_spring(R, wire, (L - 0.060) - (L * 0.28 + 0.008), turns, 10, 18, 'spring').move(0, 0, L * 0.28 + 0.008)
    studs = M()
    for q in circ(0.045, 3, a0=30):
        studs = studs + cyl(0.004, 0.03, 10, 0.0008, 'steel', 'z', (q[0], q[1], L - 0.030))
    # fork and lower eye
    fork = union(
        [
            sd_cap((0, 0, 0.055), (0, 0, 0.105), 0.0275, 0.0275),
            sd_cap((0, 0.0, 0.075), (0, 0.030, 0.030), 0.013, 0.012),
            sd_cap((0, 0.0, 0.075), (0, -0.030, 0.030), 0.013, 0.012),
            sd_cyl((0, 0.021, 0), (0, 0.040, 0), 0.017, 0.002),
            sd_cyl((0, -0.040, 0), (0, -0.021, 0), 0.017, 0.002),
            sd_cap((0, 0.030, 0.030), (0, 0.030, 0.002), 0.012, 0.013),
            sd_cap((0, -0.030, 0.030), (0, -0.030, 0.002), 0.012, 0.013),
        ],
        0.014,
    )
    fork = (
        fork.cut(sd_cyl((0, 0, 0.06), (0, 0, 0.2), 0.0245, 0.001), 0.001)
        .cut(sd_cyl((0, -0.06, 0), (0, 0.06, 0), 0.0065, 0.0005), 0.001)
        .mesh(0.0036, 'cast_al', target=2600)
    )
    a = M() + body + rod + seat + collar + top + bump + studs
    R3 = basis(hi - lo)
    # keep the fork straddling the lower arm (its axis along x)
    x = R3.T @ np.array([1.0, 0, 0])
    ang = np.degrees(np.arctan2(x[1], x[0])) - 90
    f = fork.rot('z', ang)
    return dict(damper=a.xf(R3, lo), spring=sp.xf(R3, lo), fork=f.xf(R3, lo))


def anti_roll(xf, y, z, drop, back, r=0.0125):
    """U-shaped bar; both halves"""
    P = np.array([(xf, 0, z), (xf, y * 0.80, z), (xf - back * 0.25, y * 0.95, z - drop * 0.15), (xf - back, y, z - drop)])
    h = pipe(P, r, 12, 'ecoat', 0.060)
    end = rbox(0.034, 0.010, 0.024, 0.003, 'ecoat', P[-1])
    clamp = lathe([(-0.018, r), (-0.018, r + 0.012), (0.018, r + 0.012), (0.018, r)], 24, 'rubber', 'y', 40).at((xf, y * 0.58, z)) + rbox(
        0.052, 0.022, 0.014, 0.003, 'bracket', (xf, y * 0.58, z + r + 0.016)
    )
    return h + end + clamp


def droplink(a, b):
    a = np.array(a, float)
    b = np.array(b, float)
    return (
        seg_cyl(a, b, 0.0055, 12, 'steel')
        + sphere(0.0125, 16, 'steel_dark', a)
        + sphere(0.0125, 16, 'steel_dark', b)
        + seg_cyl(a, a + [0, 0.022, 0], 0.005, 10, 'steel')
        + seg_cyl(b, b + [0, 0.022, 0], 0.005, 10, 'steel')
    )


def cv_shaft(p_in, p_out, r=0.0135):
    """half shaft with inner plunge joint and outer CV joint"""
    a = np.array(p_in, float)
    b = np.array(p_out, float)
    L = np.linalg.norm(b - a)
    pr = [(-0.045, 0), (-0.045, 0.0150), (0, 0.0150), (0.002, 0.0420), (0.006, 0.0440), (0.060, 0.0440), (0.064, 0.0420)]
    ms = ['steel'] * 6
    boot = lambda s0, n, r0, r1, step: [
        (s0 + step * (i + f), r0 + (r1 - r0) * (i / n) + (0 if f == 0 else 0.0052)) for i in range(n) for f in (0, 0.5)
    ]
    q = boot(0.064, 6, 0.0390, 0.0165, 0.0125)
    pr += q
    ms += ['hose'] * len(q)
    pr += [(0.141, 0.0160), (0.149, 0.0160), (0.150, r)]
    ms += ['hose', 'hose', 'hose']
    pr += [(L - 0.162, r), (L - 0.161, 0.0160), (L - 0.153, 0.0160)]
    ms += ['steel_dark', 'hose', 'hose']
    q = [(L - 0.153 + 0.0125 * (i + f), 0.0165 + 0.0225 * (i / 6) + (0 if f == 0 else 0.0052)) for i in range(6) for f in (0, 0.5)]
    pr += q
    ms += ['hose'] * len(q)
    pr += [
        (L - 0.076, 0.0400),
        (L - 0.072, 0.0430),
        (L - 0.020, 0.0430),
        (L - 0.012, 0.0380),
        (L - 0.006, 0.0160),
        (L + 0.050, 0.0145),
        (L + 0.062, 0.0120),
        (L + 0.062, 0),
    ]
    ms += ['hose'] + ['steel'] * 7
    m = lathe(pr, 32, ms, 'z', 36)
    return m.xf(basis(b - a), a)


# ---------------------------------------------------------------- subframes
def bush_mount(c, h=0.060, r=0.034):
    return lathe(
        [(-h / 2, 0.0085), (-h / 2, r * 0.9), (-h / 2 + 0.004, r), (h / 2 - 0.004, r), (h / 2, r * 0.9), (h / 2, 0.0085)],
        28,
        ['rubber', 'steel_dark', 'steel_dark', 'steel_dark', 'rubber'],
        'z',
        34,
    ).at(c) + bolt(0.014, 'steel').xf(np.diag([1, -1, -1.0])).at(np.array(c) - [0, 0, h / 2])


def subframe_f():
    pts = {'fl': (1.800, 0.400, 0.262), 'rl': (1.115, 0.455, 0.232)}
    s = [
        sd_cap(pts['fl'], (1.640, 0.345, 0.232), 0.028, 0.030),
        sd_cap((1.640, 0.345, 0.232), (1.300, 0.345, 0.205), 0.030, 0.030),
        sd_cap((1.300, 0.345, 0.205), pts['rl'], 0.030, 0.028),
        sd_cap((1.655, 0, 0.215), (1.640, 0.345, 0.225), 0.030, 0.029),
        sd_cap((1.180, 0, 0.190), (1.215, 0.380, 0.205), 0.034, 0.030),
        sd_box((1.180, 0.0, 0.190), (0.052, 0.36, 0.020), 0.010),
    ]
    s = union(s, 0.020)
    for k in ('fl', 'rl'):
        p = np.array(pts[k])
        s = s.union(sd_cyl(p - [0, 0, 0.026], p + [0, 0, 0.026], 0.040, 0.004), 0.016)
    # clevis blocks for the arms
    for p in ((1.500, 0.352, 0.212), (1.128, 0.405, 0.218)):
        s = s.union(sd_box(np.array(p), (0.034, 0.022, 0.030), 0.006), 0.012)
    s = s.cut(sd_cap((1.18, 0.06, 0.190), (1.18, 0.27, 0.190), 0.020), 0.008)
    m = s.absy().mesh(0.0055, 'ecoat', target=13000)
    for k in ('fl', 'rl'):
        m = m + bush_mount(pts[k]).both()
    return m


def subframe_r():
    s = [
        sd_cap((-1.085, 0.455, 0.300), (-1.190, 0.400, 0.285), 0.030, 0.032),
        sd_cap((-1.190, 0.400, 0.285), (-1.700, 0.400, 0.300), 0.032, 0.032),
        sd_cap((-1.700, 0.400, 0.300), (-1.865, 0.470, 0.330), 0.032, 0.030),
        sd_cap((-1.175, 0, 0.262), (-1.190, 0.400, 0.285), 0.034, 0.032),
        sd_cap((-1.735, 0, 0.300), (-1.720, 0.400, 0.300), 0.034, 0.032),
        sd_cap((-1.300, 0.385, 0.300), (-1.290, 0.380, 0.500), 0.026, 0.022),
        sd_cap((-1.600, 0.390, 0.300), (-1.600, 0.400, 0.500), 0.026, 0.022),
        sd_cap((-1.290, 0.380, 0.500), (-1.600, 0.400, 0.500), 0.018, 0.018),
    ]
    s = union(s, 0.024)
    for p in ((-1.085, 0.455, 0.300), (-1.865, 0.470, 0.330)):
        p = np.array(p)
        s = s.union(sd_cyl(p - [0, 0, 0.028], p + [0, 0, 0.028], 0.042, 0.004), 0.016)
    for p in ((-1.205, 0.368, 0.238), (-1.620, 0.320, 0.222), (-1.682, 0.345, 0.312)):
        s = s.union(sd_box(np.array(p), (0.030, 0.026, 0.030), 0.006), 0.016)
    m = s.absy().mesh(0.0055, 'cast_al', target=15000)
    for p in ((-1.085, 0.455, 0.300), (-1.865, 0.470, 0.330)):
        m = m + bush_mount(p, 0.064, 0.036).both()
    return m


def rack():
    y = 0.300
    h = lathe(
        [
            (-0.330, 0.0150),
            (-0.330, 0.0290),
            (-0.318, 0.0310),
            (-0.200, 0.0300),
            (-0.180, 0.0270),
            (0.180, 0.0270),
            (0.200, 0.0300),
            (0.318, 0.0310),
            (0.330, 0.0290),
            (0.330, 0.0150),
        ],
        32,
        'cast_al',
        'y',
        34,
    ).at((1.592, 0, 0.272))
    boot = lambda s: lathe(
        [(s * (0.330 + i * 0.011), (0.030 - i * 0.0016) + (0.0055 if k else 0)) for i in np.arange(0, 9, 0.5) for k in ((i * 2) % 2,)][
            :: 1 if s > 0 else -1
        ],
        24,
        'hose',
        'y',
        60,
    ).at((1.592, 0, 0.272))
    m = h + boot(1) + boot(-1)
    mot = union(
        [
            sd_cyl((1.640, -0.235, 0.300), (1.640, -0.070, 0.300), 0.044, 0.006),
            sd_cyl((1.640, -0.250, 0.300), (1.640, -0.235, 0.300), 0.050, 0.004),
            sd_box((1.612, -0.250, 0.285), (0.050, 0.022, 0.050), 0.010),
            sd_box((1.655, -0.300, 0.300), (0.050, 0.036, 0.052), 0.010),
        ],
        0.010,
    ).mesh(0.0045, 'cast_al', target=3600)
    pin = union(
        [
            sd_cyl((1.592, 0.110, 0.272), (1.555, 0.135, 0.400), 0.026, 0.004),
            sd_cyl((1.592, 0.080, 0.272), (1.592, 0.150, 0.272), 0.040, 0.006),
        ],
        0.016,
    ).mesh(0.0045, 'cast_al', target=1800)
    sh = seg_cyl((1.555, 0.135, 0.400), (1.545, 0.142, 0.435), 0.009, 16, 'steel')
    br = M()
    for yy in (-0.27, 0.22):
        br = (
            br
            + rbox(0.075, 0.040, 0.018, 0.004, 'cast_al', (1.592, yy, 0.235))
            + bolt(0.010, 'steel').at((1.620, yy, 0.244))
            + bolt(0.010, 'steel').at((1.565, yy, 0.244))
        )
    return m + mot + pin + sh + br


def tie_rod():
    a = np.array([1.592, 0.425, 0.272])
    b = np.array(TIE_F) + [0, 0, -0.018]
    return (
        seg_cyl(a, b, 0.0085, 16, 'steel_dark')
        + seg_cyl(a - [0, 0.08, 0], a + [0, 0.01, 0], 0.0075, 14, 'steel')
        + ext_axis(extrude(hexagon(0.021), 0.022, 0.002, 'steel'), 'y').at(a + [0, 0.10, 0])
        + ball_joint(b, (0, 0, 1), 0.0165)
    )


T = lambda w: w  # readability


def corner(front):
    """wheel, brake and hub for the left side as tree nodes; explode along +y"""
    x = XF if front else XR
    tag = 'fl' if front else 'rl'
    P = (x, WY, WZ)
    ang = 180 if front else 0  # caliper sits towards the middle of the car
    if front:
        d = disc()
        c = caliper()
        p = pads()
    else:
        d = disc(R=0.1675, ri=0.1080, t=0.022, vanes=36)
        c = caliper(R=0.1675, t=0.022, pist=2, span=26)
        p = pads(t=0.022, span=22)
    c = c.rot('y', ang)
    p = p.rot('y', ang)
    n = Node(
        'wheel_' + tag,
        ('Front' if front else 'Rear') + ' left wheel and brake',
        view=[30, 15, 34, 15],
        ch=[
            Node('tyre_' + tag, 'Tyre', TYRE().at(P), off=(0, 0.98, 0), info='tyre'),
            Node('rim_' + tag, 'Wheel rim', RIM().at(P), off=(0, 0.56, 0), info='rim'),
            Node('lugs_' + tag, 'Wheel bolts and cap', (LUGS() + CAP()).at(P), off=(0, 1.26, 0), info='lugs'),
            Node('caliper_' + tag, 'Brake caliper', c.at(P), off=(0, 0.16, 0.30), info='caliper'),
            Node('pads_' + tag, 'Brake pads', p.at(P), off=(0, 0.16, 0.16), info='pads'),
            Node('disc_' + tag, 'Brake disc', d.at(P), off=(0, 0.20, 0), info='disc'),
            Node('hub_' + tag, 'Hub', HUB().at((x, 0.8275, WZ)), off=(0, 0.0, 0), info='hub'),
            Node('bearing_' + tag, 'Wheel bearing', BRG().at((x, 0.8275, WZ)), off=(0, -0.18, 0), info='bearing'),
        ],
    )
    return n


TYRE = functools.lru_cache(None)(tyre)
RIM = functools.lru_cache(None)(rim)
LUGS = functools.lru_cache(None)(lugs)
CAP = functools.lru_cache(None)(wheel_cap)
HUB = functools.lru_cache(None)(hub)
BRG = functools.lru_cache(None)(bearing)


def front_susp():
    co = coilover((1.470, 0.600, 0.232), (1.418, 0.548, 0.794), turns=6.6)
    up = union(
        [
            sd_cap(np.array(UBJ_F) + [0, 0, 0.018], (1.545, 0.480, 0.748), 0.019, 0.017),
            sd_cap(np.array(UBJ_F) + [0, 0, 0.018], (1.310, 0.480, 0.748), 0.019, 0.017),
            sd_cap((1.500, 0.545, 0.742), (1.355, 0.545, 0.742), 0.012, 0.012),
            sd_cyl((1.522, 0.480, 0.748), (1.568, 0.480, 0.748), 0.024, 0.003),
            sd_cyl((1.287, 0.480, 0.748), (1.333, 0.480, 0.748), 0.024, 0.003),
        ],
        0.018,
    )
    for p in ((1.545, 0.480, 0.748), (1.310, 0.480, 0.748)):
        p = np.array(p)
        up = up.cut(sd_cyl(p - [0.04, 0, 0], p + [0.04, 0, 0], 0.0185, 0.001), 0.002)
    ua = (
        up.mesh(0.0042, 'cast_al', target=3800)
        + bushing((1.545, 0.480, 0.748), (1, 0, 0), 0.0185, 0.050)
        + bushing((1.310, 0.480, 0.748), (1, 0, 0), 0.0185, 0.050)
        + ball_joint(np.array(UBJ_F) + [0, 0, 0.012], (0, 0, -1))
    )
    ll = link((1.500, 0.352, 0.212), np.array(LBJ1_F) + [0, 0, -0.012], axis=((1, 0, 0), (0, 0, 1)), bush=(True, False), w=0.023, er=0.027)
    tl = link(
        (1.128, 0.405, 0.218),
        np.array(LBJ2_F) + [0, 0, -0.010],
        axis=((0, 0, 1), (0, 0, 1)),
        bush=(True, False),
        w=0.022,
        er=0.034,
        el=0.050,
    )
    kn = Node('fs_knuckle_l', 'Steering knuckle', knuckle_f(), off=(0, 0.22, 0.02), info='knuckle')
    return Node(
        'fsus_l',
        'Front left suspension',
        ch=[
            Node('fs_upper_l', 'Upper control arm', ua, off=(0.0, -0.10, 0.24), info='upper_arm'),
            Node(
                'fs_coil_l',
                'Coil-over',
                ch=[
                    Node('fs_spring_l', 'Coil spring', co['spring'], off=(0, -0.02, 0.42), info='spring'),
                    Node('fs_damper_l', 'Damper', co['damper'], off=(0, 0, 0), info='damper'),
                    Node('fs_fork_l', 'Damper fork', co['fork'], off=(0, 0, -0.14), info='fork'),
                ],
                off=(0, -0.26, 0.10),
                info='coilover',
            ),
            Node('fs_lat_l', 'Lateral link', ll, off=(0.10, -0.02, -0.10), info='lateral_link'),
            Node('fs_ten_l', 'Tension link', tl, off=(-0.18, -0.02, -0.10), info='tension_link'),
            kn,
            Node('fs_tie_l', 'Tie rod', tie_rod(), off=(0.22, 0.0, 0), info='tie_rod'),
        ],
    )


def rear_susp():
    ax = ((1, 0, 0), (1, 0, 0))
    uf = link((-1.290, 0.400, 0.508), (-1.335, 0.672, 0.505), axis=ax, w=0.017, er=0.023, el=0.044)
    ur = link((-1.600, 0.415, 0.508), (-1.560, 0.672, 0.505), axis=ax, w=0.017, er=0.023, el=0.044)
    lf = link((-1.205, 0.365, 0.238), (-1.312, 0.708, 0.240), axis=ax, w=0.018, er=0.024, el=0.046)
    toe = link((-1.682, 0.345, 0.312), (-1.612, 0.700, 0.322), axis=ax, w=0.013, er=0.019, el=0.040)
    # spring link: broad stamped arm with a seat
    L = (
        Polygon(
            [
                (-1.655, 0.300),
                (-1.590, 0.300),
                (-1.545, 0.420),
                (-1.525, 0.500),
                (-1.535, 0.590),
                (-1.530, 0.715),
                (-1.575, 0.720),
                (-1.620, 0.600),
                (-1.655, 0.500),
                (-1.660, 0.420),
            ]
        )
        .buffer(0.012)
        .buffer(-0.004)
    )
    pan = extrude(L, 0.034, 0.004, 'ecoat', 0.188).__add__(None)
    well = extrude(L.buffer(-0.0055), 0.031, 0.002, 'ecoat', 0.1935)
    sl = extrude(L.difference(L.buffer(-0.0050)), 0.036, 0.0012, 'ecoat', 0.190) + extrude(L, 0.005, 0.001, 'ecoat', 0.188)
    sl = (
        sl
        + lathe(
            [(0.193, 0), (0.193, 0.058), (0.199, 0.060), (0.199, 0.046), (0.206, 0.042), (0.220, 0.030), (0.222, 0)],
            36,
            'ecoat',
            'z',
            34,
            c=(-1.590, 0.505, 0),
        )
        + bushing((-1.622, 0.318, 0.222), (1, 0, 0), 0.024, 0.052)
        + bushing((-1.552, 0.706, 0.215), (1, 0, 0), 0.022, 0.048)
    )
    sp = coil_spring(0.0535, 0.0068, 0.262, 6.2, 10, 18, 'spring').move(-1.590, 0.505, 0.205)
    pads_ = lathe([(0.196, 0.030), (0.196, 0.062), (0.208, 0.063), (0.208, 0.030)], 32, 'rubber', 'z', 34, c=(-1.590, 0.505, 0)) + lathe(
        [(0.462, 0.030), (0.462, 0.063), (0.476, 0.062), (0.476, 0.030)], 32, 'rubber', 'z', 34, c=(-1.590, 0.505, 0)
    )
    lo = np.array([-1.500, 0.640, 0.262])
    hi = np.array([-1.505, 0.570, 0.790])
    Ld = np.linalg.norm(hi - lo)
    dm = (
        lathe([(0.018, 0), (0.018, 0.0230), (0.024, 0.0255), (0.300, 0.0255), (0.306, 0.0225), (0.308, 0.0075)], 32, 'gloss_black', 'z', 34)
        + cyl(0.0068, 0.24, 16, 0.0005, 'mirror', 'z', (0, 0, 0.40))
        + lathe([(0.36, 0.0078), (0.36, 0.0270), (0.365, 0.0285), (Ld - 0.03, 0.0285), (Ld - 0.03, 0.0078)], 28, 'hose', 'z', 34)
        + lathe(
            [(Ld - 0.032, 0.008), (Ld - 0.032, 0.040), (Ld - 0.026, 0.044), (Ld - 0.018, 0.044), (Ld - 0.006, 0.028), (Ld - 0.006, 0)],
            32,
            'bracket',
            'z',
            34,
        )
        + bushing((0, 0, 0), (1, 0, 0), 0.020, 0.044)
    )
    dm = dm.xf(basis(hi - lo), lo)
    return Node(
        'rsus_l',
        'Rear left suspension',
        ch=[
            Node('rs_uf_l', 'Upper front link', uf, off=(0.10, -0.04, 0.22), info='upper_link'),
            Node('rs_ur_l', 'Upper rear link', ur, off=(-0.12, -0.04, 0.22), info='upper_link'),
            Node('rs_damper_l', 'Damper', dm, off=(0, -0.10, 0.46), info='damper'),
            Node('rs_spring_l', 'Coil spring', sp + pads_, off=(-0.10, -0.30, 0.16), info='spring'),
            Node('rs_sl_l', 'Spring link', sl, off=(-0.10, -0.10, -0.10), info='spring_link'),
            Node('rs_lf_l', 'Lower front link', lf, off=(0.16, -0.02, -0.08), info='lower_link'),
            Node('rs_toe_l', 'Toe link', toe, off=(-0.24, 0.0, 0.02), info='toe_link'),
            Node('rs_knuckle_l', 'Rear knuckle', knuckle_r(), off=(0, 0.22, 0), info='knuckle_r'),
        ],
    )
