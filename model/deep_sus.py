"""Dampers, links and the steering rack, one level deeper"""

import numpy as np
from geom import *
from tree import Node
from shapely.geometry import Polygon, Point, box as sbox
from shapely import affinity
from deep_wheel import _pull, loop, ring, P_
from deep_drive import bearing_parts
import chassis as CH
import steer_shaft as SS
from steer_shaft import _ry


def zl(p, n, m, cr=34):
    return lathe(p, n, m, 'z', cr)


def zloop(p, m, n=40, cr=34):
    return lathe(list(p) + [p[0]], n, m, 'z', cr)


def zring(r0, r1, z0, z1, m, n=40, b=0.0004):
    return zloop([(z0, r0), (z0, r1 - b), (z0 + b, r1), (z1 - b, r1), (z1, r1 - b), (z1, r0)], m, n)


def valve_piston(R, z, bore=0.0055, band=True):
    """drilled piston with a stack of thin spring discs on each side"""
    p = Point(0, 0).buffer(R - 0.0004, 24).difference(Point(0, 0).buffer(bore, 12))
    hz = R * 0.62
    for k in range(6):
        p = p.difference(affinity.rotate(affinity.scale(Point(hz, 0).buffer(R * 0.115, 8), 1, 1.7), 60 * k, origin=(0, 0)))
    o = extrude(p, 0.0110, 0.0006, 'mach_al', z, nb=1)
    if band:
        o = o + zring(R - 0.0006, R, z + 0.0022, z + 0.0088, 'resin', 40)
    for s, z0 in ((1, z + 0.0110), (-1, z)):
        for i, r in enumerate((0.86, 0.80, 0.72, 0.62, 0.50)):
            a, b = (z0 + i * 0.0006, z0 + (i + 1) * 0.0006 - 0.00008) if s > 0 else (z0 - (i + 1) * 0.0006 + 0.00008, z0 - i * 0.0006)
            o = o + zring(bore, R * r, a, b, 'brass' if i % 2 else 'mach_al', 30, 0.00005)
    return o


def damper(tag, lo, hi, front):
    """twin-tube damper: rod and piston run in an inner tube, the outer tube holds spare oil and gas"""
    lo = np.array(lo, float)
    hi = np.array(hi, float)
    L = np.linalg.norm(hi - lo)
    R3 = basis(hi - lo)
    u = (hi - lo) / L
    pl = lambda m: m.xf(R3, lo)
    ro, r2, zb, zt, rr_ = (0.0245, 0.0170, 0.050, 0.056 + L * 0.46, 0.0078) if front else (0.0255, 0.0176, 0.018, 0.306, 0.0070)
    outer = zl(
        [
            (zb, 0),
            (zb, ro - 0.0025),
            (zb + 0.006, ro),
            (zt - 0.004, ro),
            (zt, ro - 0.0030),
            (zt + 0.001, ro - 0.0060),
            (zt - 0.0006, ro - 0.0060),
            (zt - 0.0050, ro - 0.0018),
            (zb + 0.008, ro - 0.0018),
            (zb + 0.004, 0),
        ],
        40,
        'gloss_black',
    )
    zi, zj = zb + 0.0170, zt - 0.0120
    inner = zring(r2 - 0.0011, r2, zi, zj, 'mach_al', 40)
    foot = (
        zl(
            [
                (zi - 0.0060, 0),
                (zi - 0.0060, r2 * 0.80),
                (zi - 0.0030, r2 + 0.0030),
                (zi, r2 + 0.0030),
                (zi + 0.0002, r2 - 0.0014),
                (zi + 0.0050, r2 - 0.0014),
                (zi + 0.0050, 0),
            ],
            36,
            'mach_al',
        )
        + zring(0.0001, r2 * 0.66, zi + 0.0052, zi + 0.0058, 'brass', 28, 0.0001)
        + cyl(0.0030, 0.0080, 12, 0.0006, 'steel', 'z', (0, 0, zi + 0.0080))
    )
    zp = zb + (zt - zb) * 0.52
    top = L * 0.93 if front else 0.52
    rod = zl(
        [
            (zp - 0.0060, 0),
            (zp - 0.0060, 0.0048),
            (zp + 0.0150, 0.0052),
            (zp + 0.0156, rr_),
            (top - 0.024, rr_),
            (top - 0.0225, 0.0056),
            (top, 0.0056),
            (top, 0),
        ],
        24,
        'mirror',
    ) + zring(rr_, rr_ + 0.0040, zp + 0.030, zp + 0.036, 'steel', 24)
    pis = valve_piston(r2 - 0.0012, zp - 0.0010) + extrude(
        (
            hexagon(0.0130).difference(Point(0, 0).buffer(0.0050))
            if hasattr(hexagon(0.013), 'difference')
            else Polygon(hexagon(0.0130)).difference(Point(0, 0).buffer(0.0050))
        ),
        0.0050,
        0.0004,
        'steel_dark',
        zp - 0.0098,
        nb=1,
    )
    gd = zloop(
        [
            (zt - 0.0118, rr_ + 0.0004),
            (zt - 0.0118, r2 - 0.0013),
            (zt - 0.0098, r2 - 0.0013),
            (zt - 0.0098, ro - 0.0020),
            (zt - 0.0030, ro - 0.0020),
            (zt - 0.0016, ro - 0.0050),
            (zt - 0.0016, rr_ + 0.0004),
        ],
        'mach_al',
        36,
    ) + zloop(
        [
            (zt - 0.0014, rr_ - 0.0002),
            (zt - 0.0014, ro - 0.0070),
            (zt + 0.0004, ro - 0.0070),
            (zt + 0.0004, rr_ + 0.0030),
            (zt + 0.0022, rr_ + 0.0016),
            (zt + 0.0018, rr_ - 0.0002),
        ],
        'rubber',
        36,
    )
    N = lambda s, l, m, o, i, h=0: Node('%s_%s_l' % (tag, s), l, pl(m), off=o, info=i, hid=h)
    if front:
        mt = zl(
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
        ) + zl([(L - 0.0615, 0.0290), (L - 0.0615, 0.0085)], 32, 'rubber')
        for q in circ(0.045, 3, a0=30):
            mt = mt + cyl(0.004, 0.03, 10, 0.0008, 'steel', 'z', (q[0], q[1], L - 0.030))
        seat = zl(
            [
                (L * 0.28, ro),
                (L * 0.28, 0.0620),
                (L * 0.28 + 0.004, 0.0640),
                (L * 0.28 + 0.012, 0.0640),
                (L * 0.28 + 0.012, 0.0600),
                (L * 0.28 + 0.006, 0.0560),
                (L * 0.28 + 0.006, ro),
            ],
            40,
            'mach_al',
        ) + zl([(L * 0.28 - 0.018, ro), (L * 0.28 - 0.018, 0.0330), (L * 0.28 - 0.002, 0.0330), (L * 0.28 - 0.002, ro)], 32, 'mach_al', 30)
        bump = zl(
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
            50,
        )
        A = 0.062
        return [
            N('mt', 'Top mount', mt, (0.050, 0, 0.150), 'dmp_mount'),
            N('bump', 'Bump stop', bump, (0.050, 0, 0.085), 'dmp_bump'),
            N('gd', 'Rod guide and seal', gd, (0.050, 0, 0.030), 'dmp_guide', 1),
            N('rod', 'Piston rod', rod, (0.050, 0, 0), 'dmp_rod'),
            N('pis', 'Piston and valve discs', pis, (0.050, 0, -0.055), 'dmp_piston', 1),
            N('in', 'Inner tube', inner, (-0.045, 0, 0), 'dmp_inner', 1),
            N('ft', 'Foot valve', foot, (-0.045, 0, -0.050), 'dmp_foot', 1),
            N('seat', 'Spring seat', seat, (-0.150, 0, 0.130), 'dmp_seat'),
            N('out', 'Outer tube', outer, (-0.150, 0, 0), 'dmp_outer'),
        ]
    mt = zl(
        [(L - 0.032, 0.008), (L - 0.032, 0.040), (L - 0.026, 0.044), (L - 0.018, 0.044), (L - 0.006, 0.028), (L - 0.006, 0)], 32, 'bracket'
    )
    dust = zloop([(0.36, 0.0262), (0.36, 0.0275), (0.365, 0.0285), (L - 0.032, 0.0285), (L - 0.032, 0.0262)], 'hose', 32)
    bump = zl(
        [
            (0.395, 0.0075),
            (0.395, 0.0150),
            (0.415, 0.0190),
            (0.430, 0.0165),
            (0.445, 0.0200),
            (0.460, 0.0180),
            (0.4995, 0.0215),
            (0.4995, 0.0075),
        ],
        24,
        'foam',
        50,
    )
    eye = bushing((0, 0, 0), (1, 0, 0), 0.020, 0.044)
    return [
        N('mt', 'Top mount', mt, (0.055, 0, 0.130), 'dmp_mount'),
        N('bump', 'Bump stop', bump, (0.055, 0, 0.070), 'dmp_bump', 1),
        N('gd', 'Rod guide and seal', gd, (0.055, 0, 0.030), 'dmp_guide', 1),
        N('rod', 'Piston rod', rod, (0.055, 0, 0), 'dmp_rod'),
        N('pis', 'Piston and valve discs', pis, (0.055, 0, -0.055), 'dmp_piston', 1),
        N('in', 'Inner tube', inner, (-0.040, 0, 0), 'dmp_inner', 1),
        N('ft', 'Foot valve', foot, (-0.040, 0, -0.050), 'dmp_foot', 1),
        N('dust', 'Dust cover', dust, (-0.130, 0, 0.060), 'dmp_dust'),
        N('out', 'Outer tube', outer, (-0.130, 0, 0), 'dmp_outer'),
        N('eye', 'Lower bushing', eye, (-0.130, 0, -0.060), 'bushing'),
    ]


# ------------------------------------------------------------------ links: arm, rubber, sleeves and ball joint come apart
def split_link(n, arm_label, arm_info, spread=0.055):
    """n holds one merged mesh; its materials tell the pieces apart"""
    from comp import comps

    m = n.mesh
    mt = np.array(MATS)[m.m[m.T[:, 0]]]
    c = comps(dict(V=m.V, T=m.T))
    P = m.V[m.T]
    nc = c.max() + 1
    first = np.unique(c, return_index=True)[1]
    cm = np.array([set(mt[c == i]) for i in range(nc)], object)
    cen = np.array([P[c == i].reshape(-1, 3).mean(0) for i in range(nc)])
    size = np.array([np.ptp(P[c == i].reshape(-1, 3), axis=0).max() for i in range(nc)])
    kind = np.empty(nc, object)
    for i in range(nc):
        kind[i] = 'arm' if cm[i] & {'cast_al', 'ecoat'} else 'rub' if cm[i] == {'rubber'} else 'x'
    rub = [cen[i] for i in range(nc) if kind[i] == 'rub']
    for i in range(nc):
        if kind[i] == 'x':
            kind[i] = 'slv' if any(np.linalg.norm(cen[i] - q) < 0.020 for q in rub) else 'ball'
    sub = lambda k: (lambda t: (lambda r: (setattr(r, 'm', m.m), r)[1])(M(m.V, m.N, m.T[t], 0)))(
        np.isin(c, [i for i in range(nc) if kind[i] == k])
    )
    ax = lambda k: (lambda i: nrm(np.linalg.svd(P[c == i].reshape(-1, 3) - cen[i], full_matrices=False)[2][0]))(k)
    rb = [i for i in range(nc) if kind[i] == 'rub']
    a = np.array([1.0, 0, 0])
    if rb:
        e = np.ptp(P[c == rb[0]].reshape(-1, 3), axis=0)
        a = np.eye(3)[np.argmax(np.abs(e - np.median(e)))]  # the odd one out is the bushing's own axis
    pre, sfx = n.id[:-2], n.id[-2:]
    ch = [Node(pre + '_arm' + sfx, arm_label, sub('arm'), off=(0, 0, 0), info=arm_info)]
    if rub:
        ch += [
            Node(
                pre + '_rub' + sfx, 'Rubber bushing' + ('s' if len(rub) > 1 else ''), sub('rub'), off=tuple(a * spread), info='bush_rubber'
            ),
            Node(pre + '_slv' + sfx, 'Steel sleeves', sub('slv'), off=tuple(a * spread * 2), info='bush_sleeve'),
        ]
    if (kind == 'ball').any():
        ch.append(
            Node(
                pre + '_bj' + sfx,
                'Ball joint',
                sub('ball'),
                off=(0, 0, 0.070 if cen[kind == 'ball'][:, 2].mean() < 0.45 else -0.070),
                info='ball_joint',
            )
        )
    n.mesh = None
    n.ch = ch
    return n


def tie_rod(a, b):
    """from the end of the rack bar (a) to the ball on the upright's steering arm (b): inner joint, threaded rod, lock nut, outer end"""
    a = np.array(a, float)
    b = np.array(b, float)
    L = np.linalg.norm(b - a)
    u = (b - a) / L
    R3 = basis(u)
    pl = lambda m: m.xf(R3, a)
    inn = zl(
        [
            (-0.0300, 0),
            (-0.0300, 0.0062),
            (-0.0290, 0.0070),
            (-0.0140, 0.0070),
            (-0.0138, 0.0118),
            (-0.0120, 0.0128),
            (0.0060, 0.0128),
            (0.0110, 0.0112),
            (0.0120, 0.0098),
            (0.0120, 0.0092),
            (0.0060, 0.0104),
            (-0.0100, 0.0104),
            (-0.0104, 0),
        ],
        32,
        'steel',
    ) + sphere(0.0102, 20, 'mirror')
    zt = L - 0.016
    rod = zl(
        [
            (0.0060, 0.0048),
            (0.0100, 0.0066),
            (0.0300, 0.0078),
            (L - 0.105, 0.0078),
            (L - 0.103, 0.0066),
            (zt, 0.0066),
            (zt + 0.001, 0.0056),
            (zt + 0.001, 0),
        ],
        24,
        'ecoat',
    )
    n = 40 * 16
    th = np.linspace(0, 40 * 2 * np.pi, n)
    z0 = L - 0.101
    rod = rod + sweep(
        np.c_[0.0066 * np.cos(th), 0.0066 * np.sin(th), z0 + th / (2 * np.pi) * (zt - z0 - 0.002) / 40],
        np.array([(-0.0008, -0.0003), (0.0008, -0.0003), (0.0003, 0.0009), (-0.0003, 0.0009)]),
        'steel',
        caps=False,
        crease=20,
    )
    nut = extrude(Polygon(hexagon(0.0210)).difference(Point(0, 0).buffer(0.0072, 20)), 0.0100, 0.0008, 'steel', L - 0.070, nb=2)
    v = R3.T @ np.array([0, 0, 1.0])
    end = (
        sd_cyl((0, 0, L - 0.0590), (0, 0, L - 0.008), 0.0112, 0.002)
        .union(sd_cyl(tuple(np.array([0, 0, L]) - v * 0.013), tuple(np.array([0, 0, L]) + v * 0.010), 0.0165, 0.003), 0.007)
        .cut(sd_cyl((0, 0, L - 0.08), (0, 0, L - 0.0140), 0.0071, 0.0004), 0.0004)
        .cut(sd_cyl(tuple(np.array([0, 0, L]) - v * 0.008), tuple(np.array([0, 0, L]) + v * 0.02), 0.0118, 0.001), 0.001)
        .mesh(0.0020, 'ecoat', target=3200)
    )
    ball = lathe(
        [
            (-0.0105, 0),
            (-0.0098, 0.0040),
            (-0.0072, 0.0076),
            (-0.0030, 0.0100),
            (0.0010, 0.0104),
            (0.0050, 0.0092),
            (0.0082, 0.0064),
            (0.0130, 0.0060),
            (0.0210, 0.0066),
            (0.0360, 0.0056),
            (0.0370, 0.0052),
            (0.0520, 0.0050),
            (0.0530, 0.0042),
            (0.0530, 0),
        ],
        26,
        'steel',
        'z',
        34,
    ).move(*b)
    boot = lathe(
        [
            (0.0095, 0.0158),
            (0.0100, 0.0172),
            (0.0125, 0.0172),
            (0.0145, 0.0150),
            (0.0170, 0.0148),
            (0.0200, 0.0112),
            (0.0222, 0.0098),
            (0.0236, 0.0068),
            (0.0236, 0.0060),
            (0.0210, 0.0072),
            (0.0180, 0.0110),
            (0.0110, 0.0150),
            (0.0095, 0.0158),
        ],
        30,
        'rubber',
        'z',
        50,
    ).move(*b)
    hx = extrude(Polygon(hexagon(0.0180)).difference(Point(0, 0).buffer(0.0050, 16)), 0.0090, 0.0008, 'steel', 0.0400, nb=2).move(*b)
    N = lambda s, l, m, o, i: Node('fs_tie_%s_l' % s, l, m, off=tuple(float(q) for q in o), info=i)
    return [
        N('in', 'Inner ball joint', pl(inn), u * -0.050, 'tie_inner'),
        N('rod', 'Rod', pl(rod), u * 0, 'tie_bar'),
        N('nut', 'Lock nut', pl(nut), u * 0.045, 'tie_nut'),
        N('end', 'Outer end', pl(end), u * 0.100, 'tie_end'),
        N('ball', 'Ball stud and boot', ball + boot, u * 0.100 + np.array([0, 0, 0.060]), 'ball_joint'),
        N('top', 'Stud nut', hx, u * 0.100 + np.array([0, 0, 0.100]), 'tie_top'),
    ]


# ------------------------------------------------------------------ steering rack
def rack():
    """housing, bar, pinion and the motor that helps; the pinion sits where steer_shaft.py needs it"""
    X, Z = 1.592, 0.272
    mx, mz = 1.6440, 0.3035
    yb = -0.2500
    MR = 0.0360
    C = lambda x, y, z: (x, y, z)
    pd = SS.PD
    p0 = SS.P0 + [X - SS.BAR[0], 0, 0]  # pinion axis
    yp = SS.YP
    lean = lambda x, y, z: tuple(_ry(SS.TILT) @ np.array([x - X, 0, z - Z]) + [X, y, Z])  # the pinion, its housing and the yoke lean back together
    # housing, bored right through
    s = union(
        [
            sd_cyl((X, -0.330, Z), (X, 0.330, Z), 0.0218, 0.002),
            sd_cyl((X, -0.330, Z), (X, -0.316, Z), 0.0310, 0.002),
            sd_cyl((X, 0.316, Z), (X, 0.330, Z), 0.0310, 0.002),
            sd_box((1.612, yb - 0.002, 0.285), (0.0490, 0.0200, 0.0490), 0.010),
            sd_cyl((X, yb, Z), (X, yb + 0.0335, Z), 0.0385, 0.003),
            sd_cyl(p0 - pd * 0.030, p0 + pd * 0.118, 0.0245, 0.004),
            sd_cyl((X, yp, Z), lean(X + 0.0500, yp, Z), 0.0190, 0.003),
            sd_cyl((mx, yb + 0.010, mz), (mx, yb + 0.034, mz), 0.0400, 0.003),
        ],
        0.008,
    )
    for y in (-0.27, 0.15):
        s = s.union(sd_box((X, y, 0.2360), (0.0375, 0.0200, 0.0100), 0.004), 0.010)
    s = (
        s.cut(sd_cyl((X, -0.36, Z), (X, 0.36, Z), 0.0180, 0.001), 0.001)
        .cut(sd_cyl((X, yb - 0.03, Z), (X, yb + 0.0320, Z), 0.0245, 0.001), 0.001)
        .cut(sd_cyl((X, yb - 0.03, Z), (X, yb + 0.0290, Z), 0.0332, 0.0006), 0.0008)
        .cut(sd_box((1.612, yb - 0.0120, 0.285), (0.0440, 0.0265, 0.0440), 0.008), 0.002)
        .cut(sd_cyl(p0 - pd * 0.026, p0 + pd * 0.14, 0.0192, 0.001), 0.001)
        .cut(sd_cyl((X, yp, Z), lean(X + 0.07, yp, Z), 0.0140, 0.001), 0.001)
        .cut(sd_cyl((mx, yb, mz), (mx, yb + 0.06, mz), 0.0120, 0.001), 0.001)
        .cut(sd_cyl((mx, yb + 0.0345, mz), (mx, 0.0, mz), MR + 0.0018, 0.001), 0.001)
    )
    hou = s.mesh(0.0033, 'cast_al', target=12000)
    for y in (-0.27, 0.15):
        hou = hou + bolt(0.010, 'steel').at((X + 0.028, y, 0.246)) + bolt(0.010, 'steel').at((X - 0.027, y, 0.246))
    # rack bar: teeth on the pinion side, ball-screw thread at the other end
    bar = lathe(
        [(-0.352, 0), (-0.352, 0.0120), (-0.350, 0.0130), (0.350, 0.0130), (0.352, 0.0120), (0.352, 0)], 32, 'mach_al', 'y', 34, c=(X, 0, Z)
    )
    pit = 0.00675
    y0 = yp - 0.074
    t = []
    for i in range(23):
        y = y0 + i * pit
        t += [(y, -0.0091), (y + pit * 0.24, -0.0136), (y + pit * 0.48, -0.0136), (y + pit * 0.72, -0.0091)]
    tp = Polygon([(y0, -0.0040)] + t + [(y0 + 23 * pit, -0.0091), (y0 + 23 * pit, -0.0040)])
    tm = extrude(tp, 0.0230, 0.0005, 'steel', -0.0115, nb=1)
    q = tm.copy()
    q.V = np.c_[X + tm.V[:, 1], tm.V[:, 0], Z + tm.V[:, 2]]
    q.N = tm.N[:, [1, 0, 2]]
    q.T = tm.T[:, ::-1].copy()
    bar = bar + q.rot('y', SS.TILT, (X, 0, Z))
    n = 27 * 15
    th = np.linspace(0, 27 * 2 * np.pi, n)
    bar = bar + sweep(
        np.c_[X + 0.0131 * np.cos(th), -0.336 + th / (2 * np.pi) * 0.0070, Z + 0.0131 * np.sin(th)],
        np.array([(-0.0017, -0.0004), (0.0017, -0.0004), (0.0012, 0.0011), (-0.0012, 0.0011)]),
        'steel',
        caps=False,
        crease=20,
    )
    # ball nut with its belt wheel
    c0 = (X, yb, Z)
    nut = loop([(-0.0060, 0.0150), (-0.0060, 0.0230), (0.0308, 0.0230), (0.0308, 0.0150)], 'steel', 44, c=c0)
    big = Polygon(gear_outline(64, 0.00088, pts=2)).difference(Point(0, 0).buffer(0.0228, 32))
    nut = (
        nut
        + _pull(big, -0.0105, 0.0095, 'mach_al', 0.0002, 1).at(c0)
        + ring(0.0232, 0.0292, 0.0100, 0.0112, 'steel_dark', 44, c=c0)
        + ring(0.0232, 0.0292, -0.0122, -0.0110, 'steel_dark', 44, c=c0)
    )
    bl = M()
    sp = sphere(0.0024, 10, 'mirror')
    for i in range(48):
        a = i * 2 * np.pi / 16
        bl = bl + sp.move(X + 0.0154 * np.cos(a), yb + 0.0030 + i / 16 * 0.0070, Z + 0.0154 * np.sin(a))
    brg = bearing_parts(0.0232, 0.0400 if False else 0.0330, 0.0100, 16, (X, yb + 0.0230, Z))[0]
    brg = brg[0] + brg[1] + brg[2] + brg[3]
    # toothed belt round both wheels
    r1, r2 = 0.0290, 0.0118
    a = np.array([X, Z])
    b = np.array([mx, mz])
    d = np.linalg.norm(b - a)
    hull = Point(*a).buffer(r1, 48).union(Point(*b).buffer(r2, 32)).convex_hull
    bp = hull.buffer(0.0016).difference(hull)
    ex = hull.exterior
    nt = 78
    for i in range(nt):
        q0 = np.array(ex.interpolate(i / nt, normalized=True).coords[0])
        q1 = np.array(ex.interpolate((i + 0.1) / nt, normalized=True).coords[0])
        tv = nrm(q1 - q0)
        nv = np.array([tv[1], -tv[0]])
        nv = nv if hull.contains(Point(*(q0 + nv * 0.001))) else -nv
        bp = bp.union(
            Polygon(
                [
                    q0 - tv * 0.0006 - nv * 0.0003,
                    q0 + tv * 0.0006 - nv * 0.0003,
                    q0 + tv * 0.0004 + nv * 0.0009,
                    q0 - tv * 0.0004 + nv * 0.0009,
                ]
            )
        )
    belt = _pull(bp.simplify(0.00004), yb - 0.0095, yb + 0.0085, 'rubber', 0.0002, 1)
    small = _pull(
        Polygon(gear_outline(26, 0.00088, pts=2)).difference(Point(0, 0).buffer(0.0050, 12)), -0.0105, 0.0095, 'steel', 0.0002, 1
    ).at((mx, yb, mz)) + ring(0.0050, 0.0135, 0.0100, 0.0114, 'steel_dark', 28, c=(mx, yb, mz))
    mot = lathe(
        [(yb + 0.0345, 0), (yb + 0.0345, MR - 0.004), (yb + 0.0385, MR), (-0.0540, MR), (-0.0500, MR - 0.004), (-0.0500, 0)],
        44,
        'cast_al',
        'y',
        34,
        c=(mx, 0, mz),
    ) + cyl(0.0050, 0.046, 16, 0.0006, 'steel', 'y', (mx, yb + 0.0130, mz))
    for i in range(20):
        q = P_(18 * i, MR + 0.0004)
        mot = mot + rbox(0.0024, 0.120, 0.0022, 0.0006, 'cast_al', (0, 0, 0), nb=1, n=1).rot('y', -18 * i).move(
            mx + q[0], -0.132, mz + q[2]
        )
    ecu = (
        union(
            [
                sd_box((1.6515, -0.3030, 0.3035), (0.0320, 0.0250, 0.0450), 0.007),
                sd_box((1.612, yb - 0.0265, 0.285), (0.0490, 0.0042, 0.0490), 0.003),
            ],
            0.005,
        )
        .cut(sd_cyl((X, -0.36, Z), (X, -0.2, Z), 0.0225, 0.001), 0.001)
        .mesh(0.0036, 'cast_al', target=3600)
        + rbox(0.034, 0.020, 0.020, 0.003, 'plastic_black', (1.6515, -0.3360, 0.322), nb=1)
        + rbox(0.026, 0.020, 0.016, 0.003, 'plastic_black', (1.6515, -0.3360, 0.292), nb=1)
    )
    # pinion on its torsion bar
    B = basis(pd)
    pin = helical_gear(8, 0.00215, 0.0300, 12, 0, 'steel', 4, axis='z', hand=1)
    sh = (
        zl(
            [
                (-0.026, 0),
                (-0.026, 0.0052),
                (-0.0175, 0.0052),
                (-0.0170, 0.0075),
                (0.0170, 0.0075),
                (0.0175, 0.0095),
                (0.0560, 0.0095),
                (0.0570, 0.0060),
                (0.0700, 0.0060),
                (0.0710, 0.0090),
                (0.1310, 0.0090),
                (0.1320, 0.0080),
                (0.1360, 0.0080),
                (0.1360, 0),
            ],
            24,
            'steel',
        )
        + zring(0.0095, 0.0165, 0.0240, 0.0340, 'mach_al', 28)
        + zring(0.0092, 0.0150, 0.0760, 0.0980, 'magnet', 28)
    )
    pinion = (pin + sh).xf(B, p0)
    sens = (
        zring(0.0156, 0.0184, 0.0740, 0.1000, 'plastic_black', 32)
        + rbox(0.018, 0.014, 0.016, 0.002, 'plastic_black', (0, -0.0250, 0.087), nb=1)
    ).xf(B, p0)
    yk = (
        lathe(
            [(0.0132, 0.0), (0.0128, 0.0060), (0.0150, 0.0128), (0.0290, 0.0132), (0.0300, 0.0120), (0.0300, 0)],
            28,
            'resin',
            'x',
            40,
            c=(X, yp, Z),
        )
        + coil_spring(0.0072, 0.0012, 0.0130, 4, 6, 14, 'steel').xf(
            np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float), (X + 0.0305, yp, Z)
        )
        + lathe(
            [(0.0440, 0), (0.0440, 0.0138), (0.0520, 0.0138), (0.0520, 0.0090), (0.0560, 0.0090), (0.0560, 0)],
            28,
            'steel_dark',
            'x',
            34,
            c=(X, yp, Z),
        )
    ).rot('y', SS.TILT, (X, 0, Z))

    def boot(s):
        o = [(0.330 + i * 0.011, (0.0300 - i * 0.0016) + (0.0055 if (i * 2) % 2 else 0)) for i in np.arange(0, 9, 0.5)]
        i_ = [(y, r - 0.0016) for y, r in o[::-1]]
        p = o + i_
        return (
            lathe(p + [p[0]], 28, 'hose', 'y', 60, c=(X, 0, Z)) if s > 0 else lathe(p + [p[0]], 28, 'hose', 'y', 60, c=(X, 0, Z)).mir('y')
        )

    N = lambda k, l, m, o, i, h=0: Node('rk_' + k, l, m.move(-0.0125, 0, 0), off=o, info=i, hid=h)
    return Node(
        'rack',
        'Steering rack',
        info='rack',
        view=[60, 28, 34, 24],
        ch=[
            N('hou', 'Rack housing', hou, (0, 0, 0), 'rk_housing'),
            N('bar', 'Rack bar', bar, (0, 0, 0.170), 'rk_bar', 1),
            N('nut', 'Ball nut and belt wheel', nut, (0, 0.060, 0.170), 'rk_nut', 1),
            N('bal', 'Recirculating balls', bl, (0, -0.012, 0.170), 'rk_balls', 1),
            N('brg', 'Nut bearing', brg, (0, 0.120, 0.170), 'rk_bearing', 1),
            N('belt', 'Toothed belt', belt, (0.030, -0.070, 0.230), 'rk_belt', 1),
            N('sm', 'Motor wheel', small, (0.120, -0.050, 0.110), 'rk_small', 1),
            N('mot', 'Assist motor', mot, (0.120, 0.060, 0.110), 'rk_motor'),
            N('ecu', 'Control unit', ecu, (0.060, -0.130, 0), 'rk_ecu'),
            N('pin', 'Pinion and torsion bar', pinion, (-0.030, 0.020, 0.300), 'rk_pinion'),
            N('sen', 'Torque sensor', sens, (-0.110, 0.020, 0.190), 'rk_sensor', 1),
            N('yk', 'Support yoke and spring', yk, (0.120, 0, -0.030), 'rk_yoke', 0),
            N('bl', 'Left boot', boot(1), (0, 0.130, 0), 'rk_boot'),
            N('br', 'Right boot', boot(-1), (0, -0.130, 0), 'rk_boot'),
        ],
    )
