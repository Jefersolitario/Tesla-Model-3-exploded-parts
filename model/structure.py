"""Body-in-white, closures' inner structure, bumpers beams, liners."""

import numpy as np
import surf as S
from geom import *
from panels import *
from exterior import T30, T45, FR, RE, side, top, fr, re, proj, rail_offset, W_IN, cutx, BELT_OUT, arch, HOOD, SIDE, TOP, GLASS_EDGE, DEG
from tree import Node, refine
from shapely.geometry import Polygon, LineString, Point, box as sbox
from shapely.ops import unary_union
from shapely import affinity

SH = dict(mat='alu_sheet', inner='alu_sheet')


def side_frame(P):
    ge = rail_offset(w_in=W_IN + 0.024)
    o = np.argsort(-ge[:, 0])
    ge = ge[o]
    railp = ge[(ge[:, 0] < 0.800) & (ge[:, 0] > -2.00)]
    a = side(np.array([(1.030, 0.222), (1.030, 0.60), (1.022, 0.800), (0.985, 0.868)]))
    foot = top(np.array([(0.930, 0.800), (0.860, 0.775)]), S.F)
    deck = top(np.array([(-2.05, 0.600), (-2.130, 0.640), (-2.150, 0.720)]))
    rear = side(np.array([(-2.150, 0.930), (-2.120, 0.860), (-2.030, 0.690), (-1.930, 0.585), (-1.838, 0.502)]))
    ar = side(arch(S.XR, 158, -17.5, r=0.401, n=50))
    bot = side(np.c_[np.linspace(-1.076, 1.030, 60), np.full(60, 0.222)])
    q = poly_from(T45, a, foot, railp, deck, rear, ar, bot).buffer(0)
    U = unary_union([P['_d1_45'], P['_d2_45'], P['_dl45'].buffer(0.020)]).buffer(0.008).buffer(-0.042)
    band = lambda pts: proj(Polygon(pts), SIDE, T45, S.F)
    Bp = band([(-0.158, 0.20), (-0.292, 0.20), (-0.292, 0.80), (-0.312, 1.43), (-0.205, 1.43), (-0.170, 0.80)])
    Cp = band([(-1.150, 0.97), (-1.222, 0.97), (-1.262, 1.36), (-1.190, 1.36)])
    U = U.difference(Bp).difference(Cp)
    q = biggest(q.difference(U))
    # tooling and weight-saving holes
    h = []
    for x in np.arange(0.86, -0.96, -0.175):
        if abs(x + 0.22) > 0.09:
            h.append(Point(*SIDE.to2(side([(x, 0.262)]))[0]).buffer(0.015, 6))
    for z in (0.36, 0.46, 0.56, 0.66, 0.76):
        h.append(affinity.scale(Point(-0.226, z).buffer(0.017, 6), 1, 1.35))
    for z in (0.36, 0.52, 0.68):
        h.append(affinity.scale(Point(0.955, z).buffer(0.020, 6), 1, 1.4))
    for p_ in ((-1.38, 0.93), (-1.52, 0.93), (-1.66, 0.93)):
        h.append(affinity.scale(Point(*p_).buffer(0.024, 6), 1.3, 1))
    q = biggest(q.difference(unary_union([proj(g, SIDE, T45, S.F) for g in h])))
    q = biggest(round_poly(q, 0.012))
    m = panel(q, T45, S.F, off=-0.033, t=0.040, r=0.0055, gap=0, sym=False, dev=8, h=0.07, hb=0.055, **SH)
    # nothing may stand proud of the skin
    f = S.F(m.V)
    k = np.nonzero(f > -0.010)[0]
    if len(k):
        m.V[k] = S.snap(m.V[k], S.F, -0.012)
    return m


def floor_pan():
    o = M()
    z = 0.2890
    pl = Polygon([(1.035, 0.705), (-0.600, 0.705), (-0.600, -0.705), (1.035, -0.705)]).buffer(-0.02).buffer(0.02)
    o = o + refine(extrude(pl, 0.0016, 0.0004, 'alu_sheet', z, nb=1), 0.13)
    for y in (0.62, 0.47, 0.32, 0.17):  # swaged stiffening ribs
        for s in (1, -1):
            o = o + rbox(1.30, 0.022, 0.0060, 0.0028, 'alu_sheet', (0.20, s * y, z + 0.0030), nb=1)
    hat = lambda x0, x1, zc, w: extrude(
        Polygon(
            [
                (-w / 2 - 0.018, 0),
                (-w / 2, 0),
                (-w / 2 + 0.008, 0.062),
                (w / 2 - 0.008, 0.062),
                (w / 2, 0),
                (w / 2 + 0.018, 0),
                (w / 2 + 0.018, 0.002),
                (w / 2 + 0.002, 0.002),
                (w / 2 - 0.006, 0.064),
                (-w / 2 + 0.006, 0.064),
                (-w / 2 - 0.002, 0.002),
                (-w / 2 - 0.018, 0.002),
            ]
        ),
        x1 - x0,
        0,
        'alu_sheet',
        x0,
    )
    X = np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]], float)
    for x in (0.40, 0.00):  # seat cross-members
        c = refine(hat(-0.690, 0.690, 0, 0.085), 0.12).xf(X).move(x, 0, z + 0.001)
        o = o + c
        for y in (0.24, 0.47, -0.24, -0.47):
            o = o + bolt(0.0100, 'steel').at((x, y, z + 0.064))
    # heel kick-up and rear seat pan over the electronics box
    kick = refine(
        extrude(
            Polygon([(-0.600, z), (-0.6016, z), (-0.6400, 0.3560), (-1.030, 0.3640), (-1.030, 0.3656), (-0.6385, 0.3576)]),
            1.400,
            0,
            'alu_sheet',
            -0.700,
        ),
        0.12,
    ).xf(np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]], float))
    o = o + kick
    for k in range(5):
        o = o + rbox(0.30, 0.030, 0.0070, 0.0030, 'alu_sheet', (-0.83, -0.50 + k * 0.25, 0.3640), nb=1)
    return o


def firewall():
    """dash panel with pressed shape and pass-through openings"""
    p = (
        Polygon(
            [
                (-0.735, 0.290),
                (0.735, 0.290),
                (0.735, 0.640),
                (0.700, 0.800),
                (0.560, 0.872),
                (-0.560, 0.872),
                (-0.700, 0.800),
                (-0.735, 0.640),
            ]
        )
        .buffer(-0.03)
        .buffer(0.03)
    )
    holes = [
        Point(0.40, 0.585).buffer(0.052, 10),
        Polygon(rrect(0.15, 0.085, 0.02, 4, 0.30, 0.425)),
        Polygon(rrect(0.24, 0.12, 0.03, 5, -0.22, 0.640)),
        Point(-0.50, 0.52).buffer(0.030, 8),
        Point(0.62, 0.72).buffer(0.018, 8),
    ]
    q = p.difference(unary_union(holes))
    Xy = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)
    m = refine(extrude(q, 0.0022, 0.0006, 'alu_sheet', 0, nb=1), 0.07)
    bul = lambda V: np.c_[
        1.042
        + V[:, 2]
        + 0.040 * np.exp(-(((V[:, 1] - 0.36) / 0.10) ** 2)) * (np.abs(V[:, 0]) < 2)
        + 0.018 * np.cos(V[:, 0] * 9) * np.exp(-(((V[:, 1] - 0.60) / 0.16) ** 2)),
        V[:, 0],
        V[:, 1],
    ]
    o = warp(m, bul, 45)
    for z, w in ((0.470, 1.30), (0.760, 1.20)):
        o = o + rbox(0.024, w, 0.034, 0.008, 'alu_sheet', (1.050, 0, z), nb=2)
    # cowl box carrying the screen
    cw = []
    for y in np.linspace(-0.70, 0.70, 25):
        x = 1.045 - 0.50 * y * y - 0.02
        cw.append((x, y, 0.872 - 0.06 * y * y))
    o = o + sweep(np.array(cw), np.array(rrect(0.052, 0.110, 0.016, 3)), 'alu_sheet', fixed_up=(0, 0, 1), crease=40)
    return o


def front_casting():
    """left front structure: cast shock tower running into the longitudinal rail"""
    s = [sd_box((1.545, 0.470, 0.475), (0.500, 0.040, 0.058), 0.012)]  # main rail
    s += [sd_cap((1.050, 0.600, 0.420), (1.140, 0.475, 0.470), 0.050, 0.052)]  # rail root on the sill
    s += [sd_cyl((1.418, 0.548, 0.772), (1.418, 0.548, 0.790), 0.092, 0.006)]  # tower top
    leg = lambda a, b, r0, r1: sd_cap(a, b, r0, r1)
    s += [
        leg((1.350, 0.520, 0.764), (1.255, 0.480, 0.52), 0.026, 0.030),
        leg((1.490, 0.520, 0.764), (1.600, 0.480, 0.52), 0.026, 0.030),
        leg((1.418, 0.470, 0.764), (1.425, 0.470, 0.52), 0.024, 0.028),
    ]
    s += [
        leg((1.350, 0.600, 0.772), (1.050, 0.730, 0.770), 0.026, 0.032),
        leg((1.490, 0.590, 0.772), (1.960, 0.640, 0.625), 0.024, 0.022),
        leg((1.360, 0.53, 0.770), (1.060, 0.50, 0.750), 0.018, 0.024),
    ]
    s = union(s, 0.040)
    # tower dish walls
    s = s.union(
        sd_cyl((1.418, 0.548, 0.734), (1.418, 0.548, 0.779), 0.100, 0.006).cut(
            sd_cyl((1.418, 0.548, 0.64), (1.418, 0.548, 0.770), 0.085, 0.004), 0.004
        ),
        0.020,
    )
    for a in range(0, 360, 40):
        a = np.radians(a)
        s = s.union(
            sd_cap(
                (1.418 + 0.050 * np.cos(a), 0.548 + 0.050 * np.sin(a), 0.794),
                (1.418 + 0.105 * np.cos(a), 0.548 + 0.105 * np.sin(a), 0.786),
                0.0050,
            ),
            0.006,
        )
    s = s.cut(sd_cyl((1.418, 0.548, 0.64), (1.418, 0.548, 0.90), 0.036, 0.002), 0.003)
    # pockets in the rail give it a ribbed, cast look
    for i, x in enumerate(np.arange(1.16, 1.98, 0.105)):
        s = s.cut(sd_box((x, 0.515, 0.475), (0.043, 0.022, 0.042), 0.012), 0.006).cut(
            sd_box((x, 0.425, 0.475), (0.043, 0.022, 0.042), 0.012), 0.006
        )
    m = s.mesh(0.0066, 'cast_al', target=24000)
    for q in circ(0.045, 3, a0=30):
        m = m + bolt(0.0090, 'steel').at((1.418 + q[0], 0.548 + q[1], 0.795))
    for x, z in ((1.80, 0.235),):
        m = m + rbox(0.075, 0.060, 0.19, 0.010, 'cast_al', (x, 0.435, 0.350), nb=2)
    return m


def rear_casting():
    """one-piece rear underbody"""
    s = [
        sd_cap((-0.985, 0.610, 0.330), (-1.140, 0.520, 0.455), 0.058, 0.052),
        sd_cap((-1.140, 0.520, 0.455), (-1.700, 0.490, 0.530), 0.050, 0.050),
        sd_cap((-1.700, 0.490, 0.530), (-2.200, 0.500, 0.490), 0.050, 0.042),
    ]
    s += [
        sd_cap((-1.020, 0, 0.395), (-1.050, 0.560, 0.390), 0.040, 0.044),
        sd_cap((-1.205, 0, 0.575), (-1.215, 0.500, 0.500), 0.034, 0.040),
        sd_cap((-1.745, 0, 0.560), (-1.740, 0.490, 0.530), 0.034, 0.040),
        sd_cap((-2.150, 0, 0.500), (-2.150, 0.490, 0.495), 0.032, 0.036),
    ]
    s += [
        sd_cyl((-1.590, 0.505, 0.478), (-1.590, 0.505, 0.535), 0.078, 0.006),
        sd_cap((-1.560, 0.520, 0.53), (-1.508, 0.580, 0.800), 0.044, 0.030),
        sd_cyl((-1.505, 0.572, 0.795), (-1.505, 0.572, 0.820), 0.062, 0.005),
        sd_cap((-1.505, 0.572, 0.80), (-1.360, 0.700, 0.86), 0.026, 0.028),
        sd_cap((-1.505, 0.572, 0.80), (-1.700, 0.700, 0.86), 0.026, 0.028),
        sd_cap((-1.30, 0.505, 0.50), (-1.470, 0.565, 0.79), 0.024, 0.024),
        sd_cap((-1.75, 0.495, 0.53), (-1.545, 0.570, 0.79), 0.024, 0.024),
    ]
    s = union(s, 0.042)
    # diagonal ribs between the cross-members
    for a, b in (
        ((-1.06, 0.06, 0.400), (-1.200, 0.30, 0.550)),
        ((-1.225, 0.10, 0.560), (-1.725, 0.42, 0.548)),
        ((-1.225, 0.42, 0.520), (-1.725, 0.10, 0.558)),
        ((-1.765, 0.08, 0.553), (-2.135, 0.42, 0.500)),
        ((-1.765, 0.42, 0.535), (-2.135, 0.08, 0.503)),
    ):
        s = s.union(sd_cap(a, b, 0.012, 0.012), 0.014)
    s = s.cut(sd_cyl((-1.505, 0.572, 0.70), (-1.505, 0.572, 0.90), 0.030, 0.002), 0.003)
    for x in np.arange(-1.26, -2.12, -0.115):
        z = np.interp(-x, [1.14, 1.70, 2.20], [0.455, 0.530, 0.490])
        y = np.interp(-x, [1.14, 1.70, 2.20], [0.520, 0.490, 0.500])
        s = s.cut(sd_box((x, y + 0.052, z), (0.044, 0.018, 0.030), 0.010), 0.008)
    m = s.absy().mesh(0.0072, 'cast_al', target=42000)
    # boot floor skin and wheel tub
    fl = (
        Polygon([(-1.190, 0.46), (-2.200, 0.46), (-2.200, -0.46), (-1.190, -0.46)])
        .buffer(-0.02)
        .buffer(0.02)
        .difference(Polygon(rrect(0.42, 0.74, 0.05, 5, -1.955, 0)))
    )
    m = m + refine(extrude(fl, 0.0018, 0.0004, 'alu_sheet', 0.616, nb=1), 0.13)
    return m


def crash_beams():
    ys = np.linspace(-0.640, 0.640, 33)
    sec = Polygon(rrect(0.052, 0.098, 0.007, 3))

    def beam(x0, k, z, sx):
        P = np.stack([x0 - sx * k * ys**2, ys, np.full(len(ys), z)], 1)
        b = sweep(P, np.array(rrect(0.098, 0.046, 0.007, 3)), 'mach_al', fixed_up=(0, 0, 1), crease=30)
        rib = sweep(P + [sx * 0.0235, 0, 0], np.array(rrect(0.012, 0.004, 0.0015, 1)), 'mach_al', fixed_up=(0, 0, 1), crease=30)
        return b + rib

    def can(x, y, z, sx, l=0.10):
        o = M()
        r = rrect(0.076, 0.100, 0.010, 3)
        c = extrude(Polygon(r).difference(Polygon(r).buffer(-0.0035)), l, 0.0006, 'alu_sheet', 0, nb=1).xf(
            np.array([[0, 0, sx], [1, 0, 0], [0, 1, 0]], float)
        )
        for i in range(3):
            c = c + extrude(
                Polygon(rrect(0.082, 0.106, 0.011, 3)).difference(Polygon(r).buffer(-0.002)),
                0.006,
                0.002,
                'alu_sheet',
                0.022 + i * 0.026,
                nb=1,
            ).xf(np.array([[0, 0, sx], [1, 0, 0], [0, 1, 0]], float))
        pl = rbox(0.008, 0.120, 0.145, 0.003, 'alu_sheet', (-sx * 0.004, 0, 0), nb=1)
        for a in ((0.045, 0.058), (-0.045, 0.058), (0.045, -0.058), (-0.045, -0.058)):
            pl = pl + bolt(0.0085, 'steel').xf(basis((sx, 0, 0))).at((0, a[0], a[1]))
        return (c + pl).at((x, y, z))

    f = beam(2.180, 0.235, 0.470, 1) + can(2.052, 0.470, 0.470, 1, 0.060) + can(2.052, -0.470, 0.470, 1, 0.060)
    r = beam(-2.300, 0.150, 0.500, -1) + can(-2.215, 0.490, 0.500, -1, 0.035) + can(-2.215, -0.490, 0.500, -1, 0.035)
    return f, r


def roof_bows():
    o = M()

    def bow(x0, w, h, dz, wrap=0.0):
        yy = np.linspace(0, 0.62, 200)
        xx = x0 - wrap * yy * yy  # stop short of the outer skin
        ff = S.F(np.stack([xx, yy, S.roof_z(xx, yy) - dz + h / 2], 1))
        y1 = yy[ff < -0.0165].max()
        ys = np.linspace(-y1, y1, 33)
        xs = x0 - wrap * ys * ys
        zs = S.roof_z(xs, ys) - dz
        P = np.stack([xs, ys, zs], 1)
        return sweep(P, np.array(rrect(h, w, 0.006, 2)), 'alu_sheet', fixed_up=(0, 0, 1), crease=40)

    return bow(0.138, 0.078, 0.022, 0.030, 0.07) + bow(-0.250, 0.070, 0.022, 0.034) + bow(-1.020, 0.078, 0.024, 0.032, 0.07)


def parcel_shelf():
    p = Polygon([(-1.215, 0.640), (-1.880, 0.560), (-1.880, -0.560), (-1.215, -0.640)]).buffer(-0.02).buffer(0.02)
    p = p.difference(unary_union([Polygon(rrect(0.20, 0.30, 0.04, 4, -1.52, s * 0.27)) for s in (1, -1)]))
    m = refine(extrude(p, 0.0018, 0.0004, 'alu_sheet', 0.930, nb=1), 0.12)
    # bulkhead behind the seats, an X-braced frame
    fr = Polygon([(-0.640, 0.585), (0.640, 0.585), (0.640, 0.935), (-0.640, 0.935)])
    inn = Polygon([(-0.575, 0.632), (0.575, 0.632), (0.575, 0.890), (-0.575, 0.890)])
    X = (
        fr.difference(inn)
        .union(LineString([(-0.60, 0.61), (0.60, 0.91)]).buffer(0.022))
        .union(LineString([(-0.60, 0.91), (0.60, 0.61)]).buffer(0.022))
        .intersection(fr)
    )
    b = (
        refine(extrude(X, 0.020, 0.0030, 'alu_sheet', 0, nb=1), 0.12)
        .xf(np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float))
        .rot('y', -16, (0, 0, 0.585))
        .move(-1.205, 0, 0)
    )
    return m + b


def door_inner(poly, chart=T30, spk=None, front=True):
    """structural inner panel, cut out like a real one"""
    q = biggest(poly.buffer(-0.046))
    x0, y0, x1, y1 = q.bounds
    w = x1 - x0
    h = y1 - y0
    holes = []
    bx = lambda cx, cy, sx, sy, r: Polygon(rrect(sx, sy, r, 5, x0 + cx * w, y0 + cy * h))
    if front:
        holes = [
            bx(0.36, 0.66, 0.42 * w, 0.34 * h, 0.035),
            bx(0.76, 0.62, 0.24 * w, 0.30 * h, 0.03),
            Point(x0 + 0.74 * w, y0 + 0.24 * h).buffer(0.086, 16),
            bx(0.30, 0.22, 0.34 * w, 0.20 * h, 0.03),
        ]
    else:
        holes = [
            bx(0.60, 0.66, 0.44 * w, 0.34 * h, 0.035),
            bx(0.24, 0.74, 0.16 * w, 0.20 * h, 0.02),
            Point(x0 + 0.72 * w, y0 + 0.25 * h).buffer(0.078, 16),
            bx(0.40, 0.24, 0.18 * w, 0.18 * h, 0.02),
        ]
    for g in holes:
        q = q.difference(g)
    for a in np.linspace(0.08, 0.92, 6):
        q = q.difference(Point(x0 + a * w, y0 + 0.47 * h).buffer(0.009, 5))
    q = biggest(q)
    return panel(q, chart, S.F_low, off=-0.040, t=0.026, r=0.004, gap=0, sym=False, dev=8, h=0.08, hb=0.06, mat='alu_sheet', inner=None)


def door_beam(x0, x1, z0, z1):
    P = side(np.c_[np.linspace(x0, x1, 14), np.linspace(z0, z1, 14)], S.F_low)
    P[:, 1] -= 0.028
    o = tube(P, 0.0150, 14, 'steel_dark', smooth=False)
    for q in (P[0], P[-1]):
        o = o + rbox(0.060, 0.004, 0.070, 0.0015, 'steel_dark', q + [0, -0.013, 0], nb=1)
    return o


def door_trim(poly, front=True):
    q = biggest(poly.buffer(-0.022))
    b = q.bounds
    q = biggest(round_poly(biggest(q.intersection(sbox(b[0] - 1, b[1] + 0.115 * (b[3] - b[1]), b[2] + 1, b[3] + 1))), 0.03))
    b = q.bounds
    w = b[2] - b[0]
    h = b[3] - b[1]
    up = biggest(q.intersection(sbox(b[0] - 1, b[1] + 0.60 * h, b[2] + 1, b[3] + 1)))
    mid = biggest(q.intersection(sbox(b[0] - 1, b[1] + 0.52 * h, b[2] + 1, b[1] + 0.60 * h)))
    lo = biggest(q.intersection(sbox(b[0] - 1, b[1] - 1, b[2] + 1, b[1] + 0.52 * h)))
    kw = dict(off=-0.096, t=0.0055, r=0.0018, gap=0.0008, sym=False, dev=8, h=0.08, hb=0.05, inner=None)
    pk = Polygon(rrect(0.52 * w, 0.16 * h, 0.03, 5, b[0] + 0.5 * w, b[1] + 0.20 * h))
    sp = Point(b[0] + (0.78 if front else 0.74) * w, b[1] + 0.22 * h).buffer(0.074, 16)
    o = (
        panel(up, T30, S.F_low, mat='leather_dark', **kw)
        + panel(mid, T30, S.F_low, mat='trim_accent', **kw)
        + panel(biggest(lo.difference(sp).difference(pk)), T30, S.F_low, mat='leather', **kw)
    )
    o = (
        o
        + panel(sp, T30, S.F_low, mat='mach_al', **{**kw, 'off': -0.0955, 't': 0.003})
        + panel(pk, T30, S.F_low, mat='plastic_black', **{**kw, 'off': -0.090})
    )
    # armrest with pull and window switches
    cx = 0.30 if front else -0.72
    L = 0.30 if front else 0.24
    yb = float(S.side_y(np.array(cx), np.array(0.66))) - 0.118
    s = union(
        [
            sd_cap((cx + L, yb + 0.010, 0.690), (cx - L * 0.9, yb - 0.012, 0.672), 0.030, 0.036),
            sd_cap((cx + L * 0.5, yb - 0.012, 0.684), (cx - L * 0.8, yb - 0.030, 0.672), 0.026, 0.030),
        ],
        0.03,
    ).inter(sd_box((cx, yb, 0.665), (1, 0.3, 0.040), 0.012), 0.012)
    a = s.mesh(0.0060, 'leather', target=2600)
    a = a + rbox(0.16, 0.036, 0.006, 0.002, 'gloss_black', (cx + L * 0.42, yb - 0.012, 0.706), nb=1)
    for k in range(2 if front else 1):
        a = a + rbox(0.030, 0.016, 0.010, 0.003, 'plastic_black', (cx + L * 0.42 + 0.03 - k * 0.05, yb - 0.012, 0.712), nb=1)
    hd = sweep(
        np.array([(cx + L * 1.02, yb + 0.018, 0.770), (cx + L * 0.80, yb + 0.010, 0.780), (cx + L * 0.55, yb + 0.018, 0.778)]),
        np.array(rrect(0.012, 0.020, 0.005, 2)),
        'mirror',
        fixed_up=(0, 0, 1),
    )
    return o + a + hd


def speaker(p, r=0.078, n=(0, 1, 0)):
    m = (
        lathe(
            [
                (-0.045, 0),
                (-0.045, r * 0.42),
                (-0.022, r * 0.44),
                (-0.020, r * 0.60),
                (-0.004, r * 0.96),
                (0.0, r * 1.05),
                (0.004, r * 1.05),
            ],
            36,
            ['steel_dark'] * 4 + ['plastic_black'] * 2,
            'z',
            34,
        )
        + lathe(
            [(-0.018, r * 0.24), (-0.006, r * 0.78), (0.001, r * 0.86), (0.001, r * 0.95), (0.004, r * 1.05)][::-1],
            36,
            ['rubber', 'rubber', 'rubber', 'chip'],
            'z',
            60,
        )
        + sphere(r * 0.25, 20, 'chip', (0, 0, -0.020), 0, 90)
    )
    return m.xf(basis(n), p)


def regulator(x, z0, z1, front=True):
    y = float(S.side_y(np.array(x), np.array((z0 + z1) / 2))) - 0.066
    o = M()
    for dx in (-0.16, 0.16):
        o = (
            o
            + sweep(
                np.array([(x + dx, y - 0.004, z0), (x + dx + 0.010, y + 0.004, (z0 + z1) / 2), (x + dx + 0.022, y - 0.008, z1)]),
                np.array(rrect(0.006, 0.028, 0.002, 1)),
                'steel',
                fixed_up=(0, 1, 0),
            )
            + rbox(0.046, 0.016, 0.040, 0.004, 'plastic_grey', (x + dx + 0.010, y - 0.004, z0 + (z1 - z0) * 0.7), nb=1)
        )
        o = (
            o
            + cyl(0.017, 0.010, 20, 0.001, 'plastic_white', 'y', (x + dx, y, z0))
            + cyl(0.017, 0.010, 20, 0.001, 'plastic_white', 'y', (x + dx + 0.022, y - 0.004, z1))
        )
    o = (
        o
        + tube([(x - 0.16, y, z0), (x, y - 0.006, (z0 + z1) / 2 - 0.03), (x + 0.16 + 0.022, y, z1)], 0.0014, 6, 'steel_dark')
        + tube([(x + 0.16, y, z0), (x, y - 0.010, (z0 + z1) / 2 + 0.02), (x - 0.16 + 0.022, y, z1)], 0.0014, 6, 'steel_dark')
    )
    mt = (
        cyl(0.018, 0.070, 24, 0.003, 'steel', 'x', (x + 0.050, y - 0.016, z0 + 0.10))
        + rbox(0.050, 0.030, 0.056, 0.006, 'plastic_black', (x, y - 0.014, z0 + 0.10), nb=2)
        + cyl(0.026, 0.014, 28, 0.002, 'plastic_black', 'y', (x - 0.002, y - 0.010, z0 + 0.125))
    )
    return o + mt


def latch(x, z):
    y = float(S.side_y(np.array(x), np.array(z))) - 0.060
    return (
        rbox(0.026, 0.044, 0.100, 0.006, 'steel_dark', (x, y, z), nb=2)
        + rbox(0.050, 0.034, 0.060, 0.006, 'plastic_black', (x + 0.034, y, z - 0.008), nb=2)
        + rbox(0.006, 0.020, 0.030, 0.003, 'steel', (x - 0.013, y, z + 0.010), nb=1)
    )


def hood_inner():
    """bonded inner frame of the bonnet"""
    full = biggest(HOOD.union(affinity.scale(HOOD, 1, -1, origin=(0, 0))).buffer(1e-4)).buffer(-0.030)
    H = []
    for x, y, a, b, r in (
        (1.93, 0.20, 0.20, 0.26, 0.05),
        (1.63, 0.175, 0.26, 0.24, 0.05),
        (1.63, 0.485, 0.26, 0.22, 0.05),
        (1.30, 0.175, 0.26, 0.24, 0.05),
        (1.30, 0.50, 0.26, 0.24, 0.05),
        (1.03, 0.42, 0.10, 0.30, 0.035),
    ):
        for s in (1, -1):
            H.append(Polygon(rrect(a, b, r, 5, x, s * y)))
    q = biggest(full.difference(unary_union(H)).intersection(sbox(0, 0, 3, 2)))
    return panel(q, TOP, S.F, off=-0.010, t=0.014, r=0.004, gap=0, sym=True, dev=8, h=0.08, hb=0.07, mat='alu_sheet', inner=None)


def hood_hinge():
    a = np.array([0.900, 0.628, 0.834])
    return (
        rbox(0.11, 0.006, 0.030, 0.002, 'steel_dark', a + [0.02, 0, 0], nb=1)
        + rbox(0.13, 0.006, 0.022, 0.002, 'steel_dark', a + [0.07, 0.008, 0.018], nb=1).rot('y', -4, a)
        + cyl(0.0085, 0.026, 18, 0.001, 'steel', 'y', a + [-0.02, 0.004, 0.004])
        + cyl(0.0085, 0.026, 18, 0.001, 'steel', 'y', a + [0.10, 0.004, 0.020])
    )


def trunk_inner(P):
    TX = P['_TX']
    q = P['_tk']
    pos = q.bounds[2] > 0.1
    H = []
    c = biggest(q.union(affinity.scale(q, -1, 1, origin=(0, 0))).buffer(1e-4)).buffer(-0.028)
    b = c.bounds
    w = b[2] - b[0]
    h = b[3] - b[1]
    for cx in (-0.30, -0.10, 0.10, 0.30):
        H.append(Polygon(rrect(0.17 * w, 0.34 * h, 0.03, 5, cx * w, b[1] + 0.70 * h)))
    q = biggest(c.difference(unary_union(H)).intersection(sbox(0, -5, 5, 5) if pos else sbox(-5, -5, 0, 5)))
    return panel(q, TX, S.F_low, off=-0.010, t=0.012, r=0.004, gap=0, sym=True, dev=8, h=0.08, hb=0.07, mat='alu_sheet', inner=None)


def liners():
    """wheel arch liners"""
    out = []
    for xc, y0, y1 in ((S.XF, 0.640, 0.882), (S.XR, 0.640, 0.926)):
        a = np.radians(np.linspace(-20, 200, 40))
        r = 0.389
        o = M()
        P = np.stack([xc + r * np.cos(a), 0 * a, S.WZ + r * np.sin(a)], 1)
        k = len(P)
        n = (np.array([xc, 0, S.WZ]) - P) / r
        ys = np.linspace(y0, y1, 5)
        V = np.vstack([P + [0, y, 0] for y in ys])
        N = np.vstack([n] * len(ys))
        i = np.arange(k - 1)
        T = []
        for j in range(len(ys) - 1):
            T += [np.c_[i + j * k, i + 1 + j * k, i + (j + 1) * k], np.c_[i + 1 + j * k, i + 1 + (j + 1) * k, i + (j + 1) * k]]
        T = np.vstack(T)
        fn = np.cross(V[T[0, 1]] - V[T[0, 0]], V[T[0, 2]] - V[T[0, 0]])
        if fn @ N[T[0, 0]] < 0:
            T = T[:, ::-1]
        o = o + M(V, N, T, 'carpet') + M(V - N * 0.003, -N, T[:, ::-1], 'plastic_black')
        # inner wall with an opening for shaft and arms
        w = Polygon(np.vstack([np.c_[xc + r * np.cos(a), S.WZ + r * np.sin(a)]])).difference(Polygon(rrect(0.48, 0.50, 0.10, 6, xc, 0.385)))
        for g in (w.geoms if hasattr(w, 'geoms') else [w]):
            if g.area > 0.002:
                o = o + extrude(g, 0.003, 0, 'carpet', 0).xf(np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]], float)).move(0, y0, 0)
        for _ in range(4):  # keep the edge behind the painted lip
            f = S.F(o.V)
            k = (f > -0.014) & (o.V[:, 1] > 0.70)
            o.V[k, 1] -= (f[k] + 0.014) * 1.02
        out.append(o)
    return out


def body_group(P):
    fb, rb = crash_beams()
    sf = side_frame(P)
    fc = front_casting()
    n = Node(
        'biw',
        'Body structure',
        info='biw',
        ch=[
            Node('biw_side_l', 'Left side frame', sf, off=(0, 0.75, 0.0), info='side_frame'),
            Node('biw_side_r', 'Right side frame', sf, off=(0, -0.75, 0.0), info='side_frame', flip=1),
            Node('biw_front_l', 'Left front casting', fc, off=(0.62, 0.26, 0.0), info='front_casting'),
            Node('biw_front_r', 'Right front casting', fc, off=(0.62, -0.26, 0.0), info='front_casting', flip=1),
            Node('biw_rear', 'Rear underbody casting', rear_casting(), off=(-0.62, 0, 0.0), info='rear_casting'),
            Node('biw_floor', 'Floor panel', floor_pan(), off=(0, 0, -0.12), info='floor_pan'),
            Node('biw_fire', 'Bulkhead and cowl', firewall(), off=(0.26, 0, 0.10), info='firewall'),
            Node('biw_beam_f', 'Front crash beam', fb, off=(1.02, 0, 0), info='crash_beam'),
            Node('biw_beam_r', 'Rear crash beam', rb, off=(-1.02, 0, 0), info='crash_beam'),
            Node('biw_roof', 'Roof bows', roof_bows(), off=(0, 0, 0.42), info='roof_bows'),
            Node('biw_shelf', 'Rear bulkhead and shelf', parcel_shelf(), off=(-0.10, 0, 0.40), info='rear_bulkhead'),
        ],
    )
    return n
