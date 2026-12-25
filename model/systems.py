"""Cooling, high-voltage cabling, low-voltage electronics, storage tubs."""

import numpy as np
from geom import *
from tree import Node, refine
from driveunit import pcb_board
from shapely.geometry import Polygon, LineString, Point, box as sbox
from shapely.ops import unary_union
from shapely import affinity

YZ = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)  # outline (y,z) extruded along +x


def heat_core(x, w, h, t, z, n, mat='mach_al', fins=True):
    o = rbox(t * 0.55, w, h, 0.001, 'steel_dark', (x, 0, z), nb=1)
    for i in range(n):
        zz = z - h / 2 + (i + 0.5) * h / n
        o = o + rbox(t, w, h / n * 0.30, h / n * 0.10, mat, (x, 0, zz), nb=1, n=1)
    if fins:
        m = int(w / 0.0085)
        for k in range(m):
            o = o + rbox(t * 0.82, 0.0010, h, 0.0002, mat, (x, -w / 2 + (k + 0.5) * w / m, z), nb=1, n=1)
    return o


def radiator():
    r = heat_core(2.026, 0.600, 0.300, 0.030, 0.385, 24)
    for s in (1, -1):
        r = (
            r
            + rbox(0.046, 0.040, 0.330, 0.010, 'plastic_black', (2.026, s * 0.318, 0.385))
            + cyl(0.017, 0.050, 22, 0.002, 'plastic_black', 'x', (1.990, s * 0.318, 0.470 if s > 0 else 0.290), rin=0.0135)
        )
    r = (
        r
        + rbox(0.040, 0.68, 0.014, 0.004, 'plastic_black', (2.026, 0, 0.545))
        + rbox(0.040, 0.68, 0.014, 0.004, 'plastic_black', (2.026, 0, 0.225))
    )
    c = heat_core(2.068, 0.600, 0.300, 0.016, 0.385, 28)
    for s in (1, -1):
        c = c + cyl(0.0115, 0.320, 20, 0.003, 'mach_al', 'z', (2.068, s * 0.308, 0.385))
    return r, c


def fan():
    pl = (
        Polygon([(-0.335, 0.230), (0.335, 0.230), (0.335, 0.545), (-0.335, 0.545)])
        .buffer(-0.02)
        .buffer(0.02)
        .difference(Point(0, 0.388).buffer(0.146, 24))
    )
    o = extrude(pl, 0.012, 0.003, 'plastic_black', 0, nb=1).xf(YZ).move(1.985, 0, 0) + lathe(
        [(-0.034, 0.1460), (-0.034, 0.1520), (0.006, 0.1520), (0.006, 0.1460), (-0.034, 0.1460)],
        56,
        'plastic_black',
        'x',
        34,
        c=(1.985, 0, 0.388),
    )
    for a in np.linspace(0, 360, 5, endpoint=False):
        o = o + rbox(0.006, 0.012, 0.110, 0.002, 'plastic_black', (1.953, 0, 0.388 + 0.093), nb=1).rot('x', a, (1.953, 0, 0.388))
    o = o + cyl(0.040, 0.040, 32, 0.005, 'plastic_black', 'x', (1.946, 0, 0.388))
    hub = lathe([(-0.010, 0), (-0.010, 0.044), (0.012, 0.046), (0.018, 0.040), (0.020, 0)], 32, 'plastic_black', 'x', 40)
    f = hub
    for k in range(9):
        rs = np.linspace(0.042, 0.1400, 8)
        P = np.stack([0 * rs, rs * np.cos(0.75 * (rs - 0.04) / 0.1), rs * np.sin(0.75 * (rs - 0.04) / 0.1)], 1)
        tw = np.radians(np.linspace(48, 22, 8))
        V = []
        sec = np.array([(-0.5, 0), (-0.25, 0.035), (0.1, 0.045), (0.5, 0.0), (0.1, -0.015), (-0.25, -0.015)])
        t = nrm(np.gradient(P, axis=0))
        xh = np.array([1.0, 0, 0])
        W = nrm(np.cross(t, xh))
        ch = np.interp(np.arange(8), [0, 4, 7], [0.040, 0.052, 0.046])
        for i in range(8):
            c, s = np.cos(tw[i]), np.sin(tw[i])
            u = W[i] * c + xh * s
            v = -W[i] * s + xh * c
            V.append(P[i] + sec[:, :1] * ch[i] * u + sec[:, 1:] * ch[i] * v)
        V = np.vstack(V)
        m = 6
        i = np.arange(m)
        j = (i + 1) % m
        T = []
        for r in range(7):
            T += [np.c_[i + r * m, j + r * m, i + (r + 1) * m], np.c_[j + r * m, j + (r + 1) * m, i + (r + 1) * m]]
        T = np.vstack(T + [np.c_[np.full(4, 7 * m), 7 * m + np.arange(1, 5), 7 * m + np.arange(2, 6)]])
        b = flat_mesh(V, T, 'plastic_black', 50)
        ctr = b.V.mean(0)
        fn = np.cross(b.V[b.T[:, 1]] - b.V[b.T[:, 0]], b.V[b.T[:, 2]] - b.V[b.T[:, 0]])
        d = 0
        for r in range(8):
            pass
        if (
            (
                b.V[b.T].mean(1)
                - np.array([np.interp(np.linalg.norm(p[1:]), rs, P[:, k]) for p in b.V[b.T].mean(1) for k in range(3)]).reshape(-1, 3)
            )
            * fn
        ).sum() < 0:
            b = b.flip()
        f = f + b.rot('x', 40 * k)
    return o, f.at((1.985 - 0.014, 0, 0.388))


def heat_pump():
    """compressor, valve block, chiller, pumps, coolant bottle: one compact front-end assembly"""
    cx, cy, cz = 1.800, -0.250, 0.520
    comp = (
        lathe(
            [
                (-0.105, 0),
                (-0.105, 0.044),
                (-0.100, 0.050),
                (-0.040, 0.052),
                (-0.036, 0.057),
                (-0.030, 0.057),
                (-0.026, 0.052),
                (0.050, 0.052),
                (0.054, 0.057),
                (0.060, 0.057),
                (0.064, 0.050),
                (0.095, 0.046),
                (0.100, 0.040),
                (0.100, 0),
            ],
            44,
            'cast_al',
            'y',
            30,
            c=(cx, cy, cz),
        )
        + rbox(0.086, 0.080, 0.034, 0.008, 'cast_al', (cx, cy + 0.030, cz + 0.062))
        + rbox(0.034, 0.036, 0.024, 0.004, 'hv_orange', (cx + 0.010, cy + 0.088, cz + 0.064))
        + cyl(0.0115, 0.040, 20, 0.001, 'mach_al', 'x', (cx - 0.066, cy - 0.066, cz + 0.010), rin=0.008)
        + cyl(0.0115, 0.040, 20, 0.001, 'mach_al', 'x', (cx - 0.066, cy + 0.060, cz + 0.010), rin=0.008)
    )
    for a in range(0, 360, 60):
        comp = comp + bolt(0.0060, 'steel_dark').xf(basis((0, 1, 0))).at(
            (cx + 0.0535 * np.cos(np.radians(a)), cy + 0.061, cz + 0.0535 * np.sin(np.radians(a)))
        )
    # valve manifold
    bx, by, bz = 1.800, 0.060, 0.520
    mb = sd_box((bx, by, bz), (0.050, 0.120, 0.052), 0.010)
    for y in (-0.080, -0.030, 0.025, 0.080):
        mb = mb.union(sd_cyl((bx, by + y, bz + 0.04), (bx, by + y, bz + 0.070), 0.0185, 0.003), 0.008)
    for y, z in ((-0.09, -0.02), (-0.05, 0.02), (0, -0.02), (0.05, 0.02), (0.09, -0.02)):
        mb = mb.union(sd_cyl((bx + 0.04, by + y, bz + z), (bx + 0.072, by + y, bz + z), 0.0140, 0.002), 0.006).cut(
            sd_cyl((bx + 0.05, by + y, bz + z), (bx + 0.09, by + y, bz + z), 0.0095, 0.001), 0.001
        )
    man = mb.mesh(0.0036, 'cast_al', target=6500)
    for i, y in enumerate((-0.080, -0.030, 0.025, 0.080)):
        man = (
            man
            + lathe(
                [(0, 0.0175), (0.004, 0.0190), (0.034, 0.0190), (0.038, 0.0160), (0.038, 0)],
                28,
                'plastic_black',
                'z',
                34,
                c=(bx, by + y, bz + 0.070),
            )
            + rbox(0.018, 0.014, 0.014, 0.002, 'plastic_grey', (bx - 0.022, by + y, bz + 0.092), nb=1)
        )
    # chiller plates
    ch = M()
    for i in range(16):
        ch = ch + extrude(rrect(0.150, 0.064, 0.014, 4), 0.0030, 0.0011, 'mach_al', i * 0.0042, nb=1)
    ch = (
        ch
        + cyl(0.0105, 0.026, 20, 0.001, 'mach_al', 'z', (-0.055, 0.012, 0.078), rin=0.0078)
        + cyl(0.0105, 0.026, 20, 0.001, 'mach_al', 'z', (0.055, -0.012, 0.078), rin=0.0078)
    )
    ch = ch.xf(np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)).at((1.665, 0.050, 0.540))
    # coolant pumps
    pm = M()
    for y in (0.240, 0.335):
        pm = (
            pm
            + lathe(
                [
                    (-0.050, 0),
                    (-0.050, 0.024),
                    (-0.046, 0.028),
                    (0.004, 0.028),
                    (0.008, 0.036),
                    (0.022, 0.036),
                    (0.028, 0.030),
                    (0.034, 0.014),
                    (0.056, 0.0125),
                    (0.056, 0.0095),
                ],
                32,
                ['plastic_black'] * 9,
                'x',
                34,
                c=(1.800, y, 0.500),
            )
            + cyl(0.0120, 0.034, 18, 0.001, 'plastic_black', 'z', (1.814, y + 0.024, 0.540), rin=0.0092)
        )
    # bottle
    bt = union(
        [sd_box((1.800, 0.285, 0.620), (0.075, 0.098, 0.052), 0.026), sd_box((1.775, 0.240, 0.672), (0.040, 0.045, 0.022), 0.016)], 0.02
    ).mesh(0.0050, 'plastic_white', target=2600) + lathe(
        [(0.690, 0), (0.690, 0.026), (0.700, 0.030), (0.716, 0.030), (0.720, 0.026), (0.720, 0)][::1],
        28,
        'plastic_black',
        'z',
        34,
        c=(1.775, 0.240, 0),
    )
    for k in range(10):
        bt = bt + rbox(
            0.004,
            0.006,
            0.018,
            0.001,
            'plastic_black',
            (1.775 + 0.0305 * np.cos(k * 0.6283), 0.240 + 0.0305 * np.sin(k * 0.6283), 0.708),
            nb=1,
            n=1,
        )
    pipes = pipe(
        [
            (cx - 0.080, cy - 0.066, cz + 0.010),
            (cx - 0.125, cy - 0.066, cz + 0.010),
            (cx - 0.125, 0.02, cz + 0.010),
            (1.672, 0.02, cz + 0.05),
        ],
        0.0085,
        12,
        'mach_al',
        0.025,
    ) + pipe(
        [
            (cx - 0.080, cy + 0.060, cz + 0.010),
            (cx - 0.100, cy + 0.060, cz + 0.010),
            (cx - 0.100, -0.03, cz + 0.03),
            (bx - 0.048, -0.03, cz + 0.03),
        ],
        0.0070,
        12,
        'mach_al',
        0.020,
    )
    return comp, man, ch, pm, bt, pipes


def hoses():
    H = 'hose'
    o = M()
    o = o + pipe([(1.965, 0.318, 0.470), (1.915, 0.318, 0.470), (1.905, 0.335, 0.500), (1.856, 0.335, 0.500)], 0.0165, 14, H, 0.035)
    o = o + pipe(
        [(1.965, -0.318, 0.290), (1.900, -0.318, 0.290), (1.890, -0.120, 0.330), (1.880, 0.060, 0.440), (1.872, 0.060, 0.500)],
        0.0150,
        14,
        H,
        0.040,
    )
    o = o + pipe(
        [
            (1.872, 0.010, 0.540),
            (1.930, 0.010, 0.540),
            (1.935, 0.100, 0.430),
            (1.720, 0.200, 0.180),
            (1.300, -0.060, 0.150),
            (1.120, -0.090, 0.198),
            (1.052, -0.090, 0.198),
        ],
        0.0135,
        14,
        H,
        0.06,
    )
    o = o + pipe(
        [
            (1.872, -0.030, 0.500),
            (1.945, -0.030, 0.500),
            (1.945, 0.040, 0.360),
            (1.700, 0.150, 0.165),
            (1.300, -0.120, 0.140),
            (1.120, -0.150, 0.198),
            (1.052, -0.150, 0.198),
        ],
        0.0135,
        14,
        H,
        0.06,
    )
    return o


def hv_cables():
    o = M()
    C = 'hv_orange'
    r = 0.0078
    for d in (-0.016, 0.016):
        o = o + pipe(
            [
                (-1.070, -0.120 + d, 0.279),
                (-1.105, -0.120 + d, 0.285),
                (-1.115, -0.235, 0.400),
                (-1.180 + d, -0.300, 0.520),
                (-1.196 + d, -0.285, 0.559),
                (-1.196 + d, -0.236, 0.559),
            ],
            r,
            12,
            C,
            0.040,
        )
        o = o + pipe(
            [
                (-0.632, -0.300 + d, 0.279),
                (-0.580, -0.300 + d, 0.279),
                (-0.400, -0.030 + d, 0.2745),
                (0.960, -0.030 + d, 0.2745),
                (1.040, 0.060 + d, 0.300),
                (1.075, 0.230, 0.420),
                (1.196 - d, 0.315, 0.530),
                (1.196 - d, 0.300, 0.559),
                (1.196 - d, 0.236, 0.559),
            ],
            r,
            12,
            C,
            0.050,
        )
        o = o + pipe(
            [
                (-1.690, 0.872 + d * 0.5, 0.888 + d),
                (-1.640, 0.800, 0.860 + d),
                (-1.480, 0.690, 0.760 + d),
                (-1.180, 0.610 + d, 0.590),
                (-1.075, 0.440 + d, 0.420),
                (-1.095, 0.100 + d, 0.300),
                (-1.070, 0.100 + d, 0.279),
            ],
            r,
            12,
            C,
            0.060,
        )
    for p, ax in (((-0.30, -0.030, 0.2745), 'x'), ((0.10, -0.030, 0.2745), 'x'), ((0.50, -0.030, 0.2745), 'x')):
        o = o + rbox(0.014, 0.058, 0.020, 0.004, 'plastic_black', p, nb=1)
    return o


def charge_port():
    c = np.array([-1.735, 0.0, 0.905])
    y = 0.905
    pocket = lathe(
        [(-0.055, 0), (-0.055, 0.046), (-0.050, 0.050), (0, 0.0600), (0.004, 0.0640), (0.004, 0.0600), (-0.046, 0.0465), (-0.046, 0)],
        40,
        'plastic_black',
        'y',
        34,
    )
    sock = lathe(
        [(-0.046, 0.0), (-0.046, 0.034), (-0.010, 0.034), (-0.008, 0.032), (-0.008, 0.0295), (-0.034, 0.0285), (-0.034, 0)],
        40,
        'plastic_black',
        'y',
        34,
    )
    pins = M()
    for x, z, r in (
        (0, 0.0, 0.0042),
        (0.0115, 0.0, 0.0042),
        (-0.0115, 0, 0.0042),
        (0.0065, -0.0110, 0.0042),
        (-0.0065, -0.0110, 0.0042),
        (0.0070, 0.0110, 0.0026),
        (-0.0070, 0.0110, 0.0026),
    ):
        pins = (
            pins
            + cyl(r, 0.020, 14, 0.0012, 'gold', 'y', (x, -0.022, z))
            + cyl(r + 0.0022, 0.016, 14, 0.0006, 'plastic_black', 'y', (x, -0.026, z), rin=r + 0.0008)
        )
    dc = M()
    for s in (1, -1):
        dc = (
            dc
            + cyl(0.0062, 0.022, 18, 0.0016, 'gold', 'y', (s * 0.0135, -0.022, -0.0440))
            + cyl(0.0095, 0.030, 20, 0.001, 'plastic_black', 'y', (s * 0.0135, -0.020, -0.0440), rin=0.0076)
        )
    ring = lathe([(-0.004, 0.0360), (0.0, 0.0375), (0.0, 0.0395), (-0.004, 0.0405)], 40, 'led_white', 'y', 50)
    back = cyl(0.030, 0.070, 28, 0.004, 'hv_orange', 'y', (0, -0.088, -0.010))
    o = (pocket + sock + pins + dc + ring + back).scale(0.92, 1, 0.92)
    # sit square to the body side
    return o.rot('x', 6).at((c[0], y, c[2]))


def tub(x0, x1, yw, z_top, z_bot, taper=0.05, r=0.06, mat='plastic_black', t=0.004, fl=0.030, steps=5):
    """tapered storage bin with a rolled flange"""
    cx = (x0 + x1) / 2
    L = x1 - x0
    k = 6
    rows = []

    def ring(s, z, ins):
        return np.c_[rrect(L - 2 * ins, 2 * yw - 2 * ins, max(r - ins * 0.3, 0.02), k, cx, 0), np.full(4 * (k + 1), z)]

    prof = (
        [(-fl, z_top), (-0.006, z_top), (0, z_top - 0.006)]
        + [(taper * a, z_top - (z_top - z_bot - 0.04) * a) for a in np.linspace(0.15, 1, steps)]
        + [(taper + 0.010, z_bot + 0.016), (taper + 0.040, z_bot)]
    )
    V = np.vstack([ring(0, z, ins) for ins, z in prof])
    n = 4 * (k + 1)
    i = np.arange(n)
    j = (i + 1) % n
    T = []
    for q in range(len(prof) - 1):
        T += [np.c_[i + q * n, j + q * n, i + (q + 1) * n], np.c_[j + q * n, j + (q + 1) * n, i + (q + 1) * n]]
    b = len(prof) - 1
    V2, T2, _ = tri2d(Polygon(V[b * n :, :2]))
    off = len(V)
    V = np.vstack([V, np.c_[V2, np.full(len(V2), z_bot)]])
    T = np.vstack(T + [T2 + off])
    m = flat_mesh(V, T, mat, 40)
    ctr = np.array([cx, 0, z_bot + 0.1])
    fn = np.cross(m.V[m.T[:, 1]] - m.V[m.T[:, 0]], m.V[m.T[:, 2]] - m.V[m.T[:, 0]])
    c = m.V[m.T].mean(1)
    bot = c[:, 2] < z_bot + 0.001
    if fn[bot][:, 2].sum() < 0:
        m = m.flip()
    m = refine(m, 0.10)
    return m + M(m.V - m.N * t, -m.N, m.T[:, ::-1], mat)


def frunk():
    o = tub(1.190, 1.900, 0.385, 0.742, 0.612, 0.05, 0.07)
    o = o + rbox(0.10, 0.03, 0.010, 0.003, 'suede', (1.30, 0.30, 0.628), nb=1)
    o = o + refine(extrude(Polygon(rrect(0.54, 0.58, 0.06, 5, 1.545, 0)), 0.006, 0.002, 'carpet', 0.6130, nb=1), 0.12)
    return o


def boot_tub():
    o = tub(-2.150, -1.785, 0.330, 0.628, 0.400, 0.03, 0.05) + refine(
        extrude(Polygon(rrect(0.27, 0.54, 0.04, 5, -1.965, 0)), 0.006, 0.002, 'carpet', 0.401, nb=1), 0.12
    )
    fl = Polygon([(-1.225, 0.470), (-2.200, 0.470), (-2.200, -0.470), (-1.225, -0.470)]).buffer(-0.03).buffer(0.03)
    return o, refine(extrude(fl, 0.014, 0.005, 'carpet', 0.636, nb=1), 0.12) + rbox(
        0.018, 0.10, 0.008, 0.003, 'leather_dark', (-2.165, 0, 0.652), nb=1
    )


def lv_battery():
    c = np.array([1.125, -0.440, 0.660])
    o = (
        rbox(0.110, 0.215, 0.130, 0.010, 'plastic_black', c)
        + rbox(0.106, 0.211, 0.014, 0.006, 'plastic_grey', c + [0, 0, 0.066], nb=1)
        + cyl(0.0080, 0.016, 18, 0.001, 'steel', 'z', c + [0.028, 0.078, 0.078])
        + cyl(0.0080, 0.016, 18, 0.001, 'steel', 'z', c + [0.028, -0.078, 0.078])
        + rbox(0.036, 0.018, 0.010, 0.003, 'red_lens' if False else 'amber', c + [0.028, 0.078, 0.075], nb=1)
        + rbox(0.0006, 0.15, 0.07, 0.0002, 'label', c + [0.0554, 0, -0.004], nb=1)
    )
    return (
        o
        + rbox(0.124, 0.230, 0.008, 0.003, 'bracket', c + [0, 0, -0.068], nb=1)
        + rbox(0.020, 0.232, 0.006, 0.002, 'bracket', c + [0, 0, 0.0745], nb=1)
    )


def computer():
    """two-board car computer on a shared cold plate"""
    c = np.array([0.905, -0.430, 0.555])
    W, D, H = 0.230, 0.250, 0.062
    R = np.array([[0.0, 0, 1], [0, 1, 0], [-1, 0, 0.0]], float).T  # boards stand upright
    box = Polygon(rrect(W, D, 0.010, 4))
    inn = box.buffer(-0.003)
    cold = (
        extrude(box, 0.014, 0.002, 'mach_al', -0.007, nb=1)
        + cyl(0.0070, 0.030, 18, 0.001, 'mach_al', 'x', (W / 2 + 0.012, 0.050, 0), rin=0.005)
        + cyl(0.0070, 0.030, 18, 0.001, 'mach_al', 'x', (W / 2 + 0.012, -0.050, 0), rin=0.005)
    )
    a = pcb_board(W - 0.016, D - 0.016, 0.0018, seed=31, dens=1.6).move(0, 0, 0.0120)
    b = pcb_board(W - 0.016, D - 0.016, 0.0018, seed=37, dens=1.6).rot('x', 180).move(0, 0, -0.0120)
    a = (
        a
        + rbox(0.050, 0.050, 0.0040, 0.001, 'mach_al', (-0.020, 0.030, 0.0160), nb=1)
        + rbox(0.050, 0.050, 0.0040, 0.001, 'mach_al', (-0.020, -0.050, 0.0160), nb=1)
    )
    ca = extrude(box.difference(inn), H / 2 - 0.010, 0.0008, 'cast_al', 0.0080, nb=1) + extrude(
        box, 0.0030, 0.0010, 'cast_al', H / 2 - 0.003, nb=1
    )
    for i in range(9):
        ca = ca + rbox(W * 0.8, 0.006, 0.005, 0.002, 'cast_al', (0, -0.10 + i * 0.025, H / 2 + 0.001), nb=1)
    cb = ca.rot('x', 180)
    con = M()
    for y in (-0.080, -0.020, 0.045):
        con = con + rbox(0.024, 0.046, 0.016, 0.003, 'plastic_black' if y else 'plastic_grey', (-W / 2 - 0.010, y, 0.016), nb=1)
    T = lambda m: m.xf(R, c)
    return T(ca), T(cb), T(a + con), T(b), T(cold)


def sensors():
    """front radar, windscreen camera cluster, parking sensors"""
    rd = rbox(0.028, 0.100, 0.076, 0.006, 'plastic_black', (2.236, 0, 0.560)) + rbox(
        0.010, 0.034, 0.020, 0.003, 'plastic_grey', (2.216, 0.020, 0.550), nb=1
    )
    cam = union(
        [sd_box((0.180, 0, 1.290), (0.060, 0.070, 0.014), 0.010), sd_box((0.130, 0, 1.270), (0.030, 0.045, 0.022), 0.010)], 0.012
    ).mesh(0.0045, 'plastic_black', target=1600)
    for y in (-0.030, 0, 0.030):
        cam = (
            cam
            + cyl(0.0085, 0.010, 20, 0.002, 'gloss_black', 'x', (0.2400, y, 1.2960))
            + sphere(0.0060, 16, 'glass_dark' if False else 'gloss_black', (0.2450, y, 1.2960))
        )
    mir = union([sd_box((0.095, 0, 1.225), (0.012, 0.115, 0.032), 0.010), sd_cap((0.120, 0, 1.265), (0.100, 0, 1.235), 0.010)], 0.01).mesh(
        0.0045, 'gloss_black', target=1400
    ) + rbox(0.0016, 0.214, 0.052, 0.0006, 'mirror', (0.0822, 0, 1.225), nb=1)
    return rd, cam.move(-0.014, 0, -0.010) + mir.move(-0.010, 0, -0.004)


def undertray():
    a = refine(
        extrude(
            Polygon([(1.080, 0.56), (1.900, 0.60), (2.180, 0.50), (2.180, -0.50), (1.900, -0.60), (1.080, -0.56)])
            .buffer(-0.03)
            .buffer(0.03),
            0.0040,
            0.0015,
            'plastic_black',
            0.1420,
            nb=1,
        ),
        0.13,
    )
    b = refine(
        extrude(
            Polygon([(-1.080, 0.54), (-2.200, 0.56), (-2.200, -0.56), (-1.080, -0.54)]).buffer(-0.03).buffer(0.03),
            0.0040,
            0.0015,
            'plastic_black',
            0.1500,
            nb=1,
        ),
        0.13,
    )
    for x in np.arange(1.2, 2.1, 0.12):
        a = a + rbox(0.010, 0.80, 0.006, 0.002, 'plastic_black', (x, 0, 0.1405), nb=1)
    for x in np.arange(-1.2, -2.1, -0.12):
        b = b + rbox(0.010, 0.84, 0.006, 0.002, 'plastic_black', (x, 0, 0.1485), nb=1)
    return a, b


def thermal_group():
    r, c = radiator()
    fs, fb = fan()
    comp, man, ch, pm, bt, pipes = heat_pump()
    return Node(
        'thermal',
        'Cooling and heat pump',
        info='thermal',
        ch=[
            Node('th_cond', 'Condenser', c, off=(0.42, 0, 0), info='condenser'),
            Node('th_rad', 'Radiator', r, off=(0.20, 0, 0), info='radiator'),
            Node('th_shroud', 'Fan shroud', fs, off=(-0.0, 0, 0), info='fan_shroud'),
            Node('th_fan', 'Fan', fb, off=(0.11, 0, 0), info='fan'),
            Node('th_comp', 'Compressor', comp, off=(-0.10, -0.16, 0.16), info='compressor'),
            Node('th_man', 'Valve manifold', man, off=(-0.12, 0, 0.26), info='manifold'),
            Node('th_chill', 'Chiller', ch, off=(-0.36, 0.0, 0.14), info='chiller'),
            Node('th_pump', 'Coolant pumps', pm, off=(-0.10, 0.22, 0.06), info='coolant_pump'),
            Node('th_bot', 'Coolant bottle', bt, off=(-0.10, 0.20, 0.34), info='coolant_bottle'),
            Node('th_pipe', 'Refrigerant pipes', pipes, off=(-0.34, -0.18, 0.02), info='refrigerant'),
            Node('th_hose', 'Coolant hoses', hoses(), off=(-0.10, 0.0, -0.16), info='hoses'),
        ],
    )


def lv_group():
    ca, cb, a, b, cold = computer()
    return Node(
        'comp',
        'Car computer',
        info='computer',
        ch=[
            Node('co_a', 'Autopilot side cover' if False else 'Front cover', ca, off=(-0.26, 0, 0), info='comp_cover'),
            Node('co_pa', 'Driver-assist board', a, off=(-0.14, 0, 0), info='adas_board', hid=1),
            Node('co_cold', 'Cold plate', cold, off=(0, 0, 0), info='cold_plate'),
            Node('co_pb', 'Infotainment board', b, off=(0.14, 0, 0), info='info_board', hid=1),
            Node('co_b', 'Rear cover', cb, off=(0.26, 0, 0), info='comp_cover'),
        ],
    )
