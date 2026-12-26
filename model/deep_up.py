"""Wheel end and suspension, redrawn round fixed joint positions so that nothing runs through anything else.
All positions are final car coordinates of the left side, in metres."""

import numpy as np
from geom import *
from tree import Node
from shapely.geometry import Polygon, Point, box as sbox
from shapely import affinity
from deep_wheel import _pull, loop, ring, P_
from deep_sus import zl, zring, zloop, valve_piston
import chassis as CH

AX, HZ = 1.4375, 0.345
X_ = np.array([1.0, 0, 0])
Y_ = np.array([0, 1.0, 0])
Z_ = np.array([0, 0, 1.0])
FACE = {'f': 0.8850, 'r': 0.8936}  # where the rim's own mounting pad sits
HUBY = {k: v - 0.022 for k, v in FACE.items()}
JOINT = {k: v - 0.0745 for k, v in HUBY.items()}  # origin of the hub, end of the half shaft's joint
F = dict(
    UBJ=(1.4225, 0.6575, 0.7300),
    P1=(1.5325, 0.4800, 0.7330),
    P2=(1.2975, 0.4800, 0.7330),
    LI=(1.4875, 0.3520, 0.2150),
    LO=(1.4655, 0.7385, 0.1870),
    TI=(1.1555, 0.3920, 0.2210),
    TO=(1.4175, 0.7325, 0.1930),
    TB=(1.5695, 0.7131, 0.2570),  # this arm gives Tesla's 11.7 m turning circle with its 2.14 turns of the wheel
    RA=(1.5795, 0.3640, 0.2720),
    FL=(1.4560, 0.6070, 0.2330),
    TM=(1.4055, 0.5480, 0.7640),
)
R = dict(
    UFO=(-1.3225, 0.7135, 0.5080),
    UFI=(-1.2775, 0.4000, 0.5110),
    URO=(-1.5475, 0.7135, 0.5080),
    URI=(-1.5875, 0.4150, 0.5110),
    LFO=(-1.2995, 0.7495, 0.2430),
    LFI=(-1.1925, 0.3650, 0.2410),
    TOO=(-1.6095, 0.7415, 0.3250),
    TOI=(-1.6795, 0.3450, 0.3150),
    SLO=(-1.5395, 0.7475, 0.2180),
    SLI=(-1.6095, 0.3180, 0.2250),
    DL=(-1.4875, 0.6607, 0.2650),
    DT=(-1.4925, 0.5907, 0.7930),
)
F = {k: np.array(v) for k, v in F.items()}
R = {k: np.array(v) for k, v in R.items()}
DU_ = nrm(F['TM'] - F['FL'])
FAX = nrm(X_ - DU_ * (X_ @ DU_))  # axis of the damper, and of the bolt through its fork
cyl_ = lambda c, a, h0, h1, r, b=0.0015: sd_cyl(tuple(c + a * h0), tuple(c + a * h1), r, b)
cap_ = lambda a, b, r0, r1: sd_cap(tuple(a), tuple(b), r0, r1)


# ------------------------------------------------------------------ hub, disc
def hub():
    """origin 22 mm inboard of the rim's face; bore with splines, pocket for the axle nut"""
    p = [
        (-0.0755, 0.0160),
        (-0.0755, 0.0295),
        (-0.0745, 0.0308),
        (-0.0200, 0.0311),
        (-0.0160, 0.0430),
        (-0.0060, 0.0450),
        (-0.0020, 0.0665),
        (0.0000, 0.0690),
        (0.0130, 0.0690),
        (0.0140, 0.0680),
        (0.0140, 0.0322),
        (0.0190, 0.0320),
        (0.0202, 0.0308),
        (0.0202, 0.0240),
        (-0.0080, 0.0236),
        (-0.0080, 0.0160),
    ]
    m = loop(p, 'steel', 64, 34)
    for q in circ(0.0572, 5, a0=54):
        m = m + cyl(0.0070, 0.040, 14, 0.0012, 'steel_dark', 'y', (q[0], 0.032, q[1]))
    for i in range(29):
        m = m + rbox(0.0010, 0.0560, 0.0014, 0.0002, 'steel', (0.0156, -0.0420, 0), nb=1, n=1).rot('y', 360 * (i + 0.5) / 29)
    return m


def disc(Rd, ri, t, yc, hat, vanes=44):
    """one-piece ventilated disc whose hat reaches out to the hub flange"""
    tp = 0.0085
    a = M()
    for y0 in (yc + t / 2 - tp, yc - t / 2):
        a = a + loop(
            [(y0, ri), (y0, Rd - 0.001), (y0 + 0.001, Rd), (y0 + tp - 0.001, Rd), (y0 + tp, Rd - 0.001), (y0 + tp, ri)],
            'brake_iron',
            96,
            40,
        )
    v = Polygon(
        np.vstack(
            [
                [(r, 0.0022 + 0.010 * np.sin((r - ri) * 22)) for r in np.linspace(ri + 0.004, Rd - 0.003, 6)],
                [(r, -0.0022 + 0.010 * np.sin((r - ri) * 22)) for r in np.linspace(Rd - 0.003, ri + 0.004, 6)],
            ]
        )
    )
    va = _pull(v, yc - t / 2 + tp - 0.0002, yc + t / 2 - tp + 0.0002, 'brake_iron', 0, 1)
    for k in range(vanes):
        a = a + va.rot('y', 360 * k / vanes)
    e = yc + t / 2
    a = a + loop(
        [
            (e - 0.0085, ri + 0.002),
            (e - 0.001, ri + 0.002),
            (e + 0.0035, 0.0905),
            (e + 0.0100, 0.0860),
            (hat - 0.0300, 0.0850),
            (hat - 0.0180, 0.0815),
            (hat - 0.0100, 0.0775),
            (hat - 0.0030, 0.0745),
            (hat - 0.0006, 0.0730),
            (hat - 0.0006, 0.0702),
            (hat - 0.0082, 0.0706),
            (hat - 0.0120, 0.0722),
            (hat - 0.0200, 0.0755),
            (hat - 0.0300, 0.0790),
            (e + 0.0060, 0.0800),
            (e - 0.0010, 0.0830),
            (e - 0.0085, 0.0920),
        ],
        'steel_dark',
        72,
        34,
    )
    pl = Point(0, 0).buffer(0.0712, 40).difference(Point(0, 0).buffer(0.0327, 24))
    for q in circ(0.0572, 5, a0=54):
        pl = pl.difference(Point(q[0], q[1]).buffer(0.0078, 10))
    q = P_(18, 0.0572)
    pl = pl.difference(Point(q[0], q[2]).buffer(0.0032, 8))
    return a + _pull(pl, hat - 0.0080, hat, 'steel_dark', 0.0006, 1)


# ------------------------------------------------------------------ uprights
def upright(k, S, cuts, neck_r=0.0680):
    """bearing seat with the arms S; the joint of the half shaft passes through the middle"""
    x = AX if k == 'f' else -AX
    yh = HUBY[k]
    c = np.array([x, 0, HZ])
    face = yh - 0.0401
    s = union([cyl_(c, Y_, face - 0.0880, face, neck_r, 0.004)] + S, 0.020)
    s = s.cut(cyl_(c, Y_, 0.60, yh - 0.0805, 0.0500, 0.001), 0.001).cut(cyl_(c, Y_, 0.60, face + 0.02, 0.0473, 0.0005), 0.0006)
    for q in circ(0.0570, 4, a0=45):
        s = s.cut(cyl_(c + [q[0], 0, q[1]], Y_, face - 0.030, face + 0.01, 0.0046, 0.0003), 0.0004)
    for q in cuts:
        s = s.cut(q, 0.0015)
    return s.mesh(0.0036, 'cast_al', target=14000)


CAL_F = 43.0  # angle of the front caliper's two bolts


def front_upright():
    x0 = np.array([AX, 0, HZ])
    U, L1, L2, T = F['UBJ'], F['LO'], F['TO'], F['TB']
    S = []
    C = []
    path = [
        ((1.4375, 0.736, 0.395), 0.0260),
        ((1.4400, 0.700, 0.480), 0.0215),
        ((1.4390, 0.650, 0.565), 0.0185),
        ((1.4350, 0.634, 0.640), 0.0155),
        ((1.4285, 0.6420, 0.6900), 0.0130),
    ]
    S += [cap_(a, b, r, q) for (a, r), (b, q) in zip(path, path[1:])] + [
        cap_(path[-1][0], U + [0, 0, -0.0360], 0.0130, 0.0115),
        cyl_(U, Z_, -0.0445, -0.0275, 0.0160),
    ]
    C += [cyl_(U, Z_, -0.06, 0, 0.0062, 0.0003), cyl_(U, Z_, -0.0272, 0.02, 0.0185, 0.001), cyl_(U, Z_, -0.0640, -0.0450, 0.0125, 0.001)]
    for p, dx in ((L1, 0.004), (L2, -0.004)):  # lower eyes sit between the joint's boot and its nut
        e = p + [0, 0, 0.0362]
        S += [
            cap_((AX + 7 * dx, 0.734, 0.292), e + [dx * 0.5, 0.0060, 0.0200], 0.0200, 0.0160),
            cap_(e + [dx * 0.5, 0.0060, 0.0200], e, 0.0160, 0.0120),
            cyl_(e, Z_, -0.0092, 0.0092, 0.0160),
        ]
        C += [cyl_(p, Z_, 0, 0.0600, 0.0062, 0.0003), cyl_(p, Z_, 0.0455, 0.0760, 0.0125, 0.002), cyl_(p, Z_, -0.02, 0.0267, 0.0190, 0.001)]
    e = T + [0, 0, 0.0320]
    S += [
        cap_((1.4850, 0.730, 0.325), e + [-0.030, 0.004, 0.006], 0.0200, 0.0145),
        cap_(e + [-0.030, 0.004, 0.006], e, 0.0145, 0.0085),
        cyl_(e, Z_, -0.0080, 0.0080, 0.0155),
    ]
    C += [cyl_(T, Z_, 0, 0.06, 0.0068, 0.0003), cyl_(T, Z_, 0.0400, 0.0600, 0.0125, 0.001), cyl_(T, Z_, -0.02, 0.0240, 0.0190, 0.001)]
    for s in (1, -1):  # lugs for the caliper
        q = np.array([AX - 0.1270 * np.cos(np.radians(CAL_F)) + 0.0175, 0, HZ + s * 0.1270 * np.sin(np.radians(CAL_F))])
        S += [cap_((AX - 0.050, 0.735, HZ + s * 0.045), q + [0.004, 0.7300, 0], 0.0190, 0.0135), cyl_(q, Y_, 0.7185, 0.7440, 0.0150)]
        C += [cyl_(q, Y_, 0.70, 0.76, 0.0062, 0.0003), cyl_(q, Y_, 0.7440, 0.7800, 0.0185, 0.001), cyl_(q, Y_, 0.69, 0.7184, 0.0130, 0.001)]
    return upright('f', S, C)


REAR_A = 12.0  # the rear caliper is turned up by this angle, clear of the lower link
CAL_R = 24.0


def clevis(e, h, er, q, out):
    """two plates either side of a link's eye, open toward the link; returns the solid pieces and what to cut"""
    w = h + 0.0055
    S = [cap_(q, e + X_ * s * w, 0.0135, 0.0100) for s in (1, -1)] + [
        cyl_(e, X_ * s, h + 0.0012, h + 0.0100, 0.0155, 0.002) for s in (1, -1)
    ]
    o = nrm(np.array(out, float))
    C = [
        cyl_(e, X_, -h - 0.0012, h + 0.0012, er + 0.0030, 0.001),
        cyl_(e, X_, -h - 0.02, h + 0.02, 0.0064, 0.0003),
        cyl_(e, X_, h + 0.0100, h + 0.0400, 0.0135, 0.001),
        cyl_(e, X_, -h - 0.0400, -h - 0.0100, 0.0135, 0.001),
    ]
    for d in np.linspace(0.012, 0.072, 6):
        C.append(cyl_(e + o * d, X_, -h - 0.0012, h + 0.0012, er + 0.0030, 0.001))
    return S, C


def rear_upright():
    S, C = [], []

    def arm(e, h, er, a, d, out, r=(0.0220, 0.0165)):  # from the bearing seat (a) to a point q short of the eye, then the clevis
        a = np.array(a)
        q = e + nrm(a - e) * d
        s, c = clevis(e, h, er, q, out)
        S.extend([cap_(a, q, *r)] + s)
        C.extend(c)

    arm(R['UFO'], 0.0220, 0.0230, (-1.4080, 0.7300, 0.3900), 0.0480, R['UFI'] - R['UFO'])
    arm(R['URO'], 0.0220, 0.0230, (-1.4660, 0.7300, 0.3900), 0.0480, R['URI'] - R['URO'])
    arm(R['LFO'], 0.0230, 0.0240, (-1.3900, 0.7300, 0.3150), 0.0480, R['LFI'] - R['LFO'])
    arm(R['TOO'], 0.0200, 0.0190, (-1.4950, 0.7300, 0.3400), 0.0440, R['TOI'] - R['TOO'])
    arm(R['SLO'], 0.0240, 0.0220, (-1.4700, 0.7300, 0.2950), 0.0460, (0, -1, 0))
    arm(R['DL'], 0.0220, 0.0245, (-1.4640, 0.7260, 0.2880), 0.0440, (0, -0.13, 1), (0.0190, 0.0140))
    c = np.array([-AX, 0, HZ])
    for s in (1, -1):
        a = np.radians(REAR_A + s * CAL_R)
        b = np.radians(REAR_A)
        q = np.array([-AX + 0.1140 * np.cos(a) - 0.010 * np.cos(b), 0, HZ + 0.1140 * np.sin(a) - 0.010 * np.sin(b)])
        S += [
            cap_(c + [0.050 * np.cos(a), 0.7340, 0.050 * np.sin(a)], q + [0, 0.7340, 0], 0.0190, 0.0130),
            cyl_(q, Y_, 0.7215, 0.7450, 0.0145),
        ]
        C += [cyl_(q, Y_, 0.70, 0.76, 0.0062, 0.0003), cyl_(q, Y_, 0.7452, 0.7800, 0.0170, 0.001), cyl_(q, Y_, 0.69, 0.7212, 0.0130, 0.001)]
    return upright('r', S, C)


def through_bolts(L, m='steel_dark'):
    """bolts with nuts through eyes along x: (centre, half length, thread radius)"""
    o = M()
    for e, h, r in L:
        o = (
            o
            + cyl(r, 2 * h + 0.024, 16, 0.0008, 'steel', 'x', e + X_ * 0.004)
            + ext_axis(extrude(hexagon(r * 3.1), 0.0080, 0.001, m, 0), 'x').move(e[0] - h - 0.0085, e[1], e[2])
            + ext_axis(extrude(hexagon(r * 3.1), 0.0100, 0.001, m, 0), 'x').move(e[0] + h + 0.0005, e[1], e[2])
        )
    return o


# ------------------------------------------------------------------ front coil-over
def coil_over():
    lo, hi = F['FL'], F['TM']
    L = np.linalg.norm(hi - lo)
    u = (hi - lo) / L
    yl = nrm(X_ - u * (X_ @ u))
    R3 = np.stack([np.cross(yl, u), yl, u], 1)
    pl = lambda m: m.xf(R3, lo)
    ro, r2, rr_ = 0.0245, 0.0170, 0.0078
    zb, zt = 0.1500, 0.3600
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
    zp = zb + (zt - zb) * 0.55
    top = L - 0.0060
    rod = zl(
        [
            (zp - 0.0060, 0),
            (zp - 0.0060, 0.0048),
            (zp + 0.0150, 0.0052),
            (zp + 0.0156, rr_),
            (top - 0.040, rr_),
            (top - 0.0385, 0.0056),
            (top, 0.0056),
            (top, 0),
        ],
        24,
        'mirror',
    ) + zring(rr_, rr_ + 0.0040, zp + 0.030, zp + 0.036, 'steel', 24)
    pis = valve_piston(r2 - 0.0012, zp - 0.0010) + extrude(
        Polygon(hexagon(0.0130)).difference(Point(0, 0).buffer(0.0050)), 0.0050, 0.0004, 'steel_dark', zp - 0.0098, nb=1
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
    mt = (
        zloop(
            [
                (L - 0.0520, 0.0100),
                (L - 0.0520, 0.0300),
                (L - 0.0500, 0.0520),
                (L - 0.0440, 0.0535),
                (L - 0.0400, 0.0500),
                (L - 0.0360, 0.0360),
                (L - 0.0200, 0.0320),
                (L - 0.0170, 0.0290),
                (L - 0.0170, 0.0100),
            ],
            'bracket',
            40,
        )
        + zloop([(L - 0.0480, 0.0062), (L - 0.0480, 0.0098), (L - 0.0210, 0.0098), (L - 0.0210, 0.0062)], 'rubber', 32)
        + extrude(Polygon(hexagon(0.0170)).difference(Point(0, 0).buffer(0.0056)), 0.0080, 0.0008, 'steel', L - 0.0200, nb=1)
    )
    for q in circ(0.0440, 3, a0=30):
        mt = mt + cyl(0.0038, 0.024, 10, 0.0008, 'steel', 'z', (q[0], q[1], L - 0.0320))
    s0 = 0.1920
    seat = zloop(
        [(s0, ro), (s0, 0.0520), (s0 + 0.004, 0.0540), (s0 + 0.012, 0.0540), (s0 + 0.012, 0.0505), (s0 + 0.006, 0.0470), (s0 + 0.006, ro)],
        'mach_al',
        40,
    )
    b0, b1 = zt + 0.0240, L - 0.0530
    bs = lambda t: b0 + (b1 - b0) * t
    bump = zl(
        [
            (bs(0), 0.0090),
            (bs(0), 0.0150),
            (bs(0.13), 0.0188),
            (bs(0.24), 0.0160),
            (bs(0.38), 0.0200),
            (bs(0.50), 0.0170),
            (bs(0.64), 0.0212),
            (bs(0.80), 0.0220),
            (bs(1), 0.0215),
            (bs(1), 0.0090),
        ],
        24,
        'foam',
        50,
    )
    sp = coil_spring(0.0440, 0.0060, (L - 0.0580) - (s0 + 0.0130), 6.0, 10, 18, 'spring').move(0, 0, s0 + 0.0130)
    fk = [cyl_(np.zeros(3), Z_, 0.1420, 0.1860, 0.0335, 0.004)]
    for s in (1, -1):
        P = [(0, s * 0.0290, 0.1560), (0, s * 0.0405, 0.1280), (0, s * 0.0405, 0.0560), (0, s * 0.0312, 0.0180), (0, s * 0.0312, 0.0000)]
        fk += [cap_(a, b, r, q) for a, b, r, q in zip(P, P[1:], (0.0130, 0.0105, 0.0105, 0.0110), (0.0105, 0.0105, 0.0110, 0.0120))] + [
            cyl_(np.zeros(3), Y_ * s, 0.0225, 0.0395, 0.0165, 0.002)
        ]
    ear = [cyl_(np.array([-0.0400, 0, 0.1640]), Y_ * s, 0.0035, 0.0165, 0.0105, 0.002) for s in (1, -1)]
    bridge = [cap_((-0.028, s * 0.0100, 0.1640), (-0.0400, s * 0.0100, 0.1640), 0.0090, 0.0080) for s in (1, -1)]
    fork = (
        union(fk + ear + bridge, 0.007)
        .cut(cyl_(np.zeros(3), Z_, 0.1495, 0.20, 0.0247, 0.0005), 0.0006)
        .cut(cyl_(np.zeros(3), Z_, 0.13, 0.20, 0.0190, 0.0005), 0.001)
        .cut(sd_box((-0.040, 0, 0.170), (0.030, 0.0030, 0.040), 0.0003), 0.0004)
        .cut(cyl_(np.zeros(3), Y_, -0.06, 0.06, 0.0062, 0.0003), 0.0005)
        .cut(cyl_(np.array([-0.0400, 0, 0.1640]), Y_, -0.03, 0.03, 0.0045, 0.0003), 0.0004)
        .mesh(0.0028, 'cast_al', target=6000)
    )
    b = cyl(0.0044, 0.0420, 12, 0.0006, 'steel', 'y', (-0.0400, -0.0010, 0.1640)) + ext_axis(
        extrude(hexagon(0.0130), 0.0070, 0.0008, 'steel_dark', 0), 'y'
    ).move(-0.0400, 0.0170, 0.1640)
    blow = through_bolts([(np.zeros(3), 0.0395, 0.0060)]).rot('z', 90)
    N = lambda s, l, m, o, i, h=0, p='fs_dmp': Node('%s_%s_l' % (p, s), l, pl(m), off=o, info=i, hid=h)
    dm = [
        N('mt', 'Top mount', mt, (0.050, 0, 0.150), 'dmp_mount'),
        N('bump', 'Bump stop', bump, (0.050, 0, 0.085), 'dmp_bump'),
        N('gd', 'Rod guide and seal', gd, (0.050, 0, 0.030), 'dmp_guide', 1),
        N('rod', 'Piston rod', rod, (0.050, 0, 0), 'dmp_rod'),
        N('pis', 'Piston and valve discs', pis, (0.050, 0, -0.055), 'dmp_piston', 1),
        N('in', 'Inner tube', inner, (-0.045, 0, 0), 'dmp_inner', 1),
        N('ft', 'Foot valve', foot, (-0.045, 0, -0.050), 'dmp_foot', 1),
        N('seat', 'Spring seat', seat, (-0.150, 0, 0.110), 'dmp_seat'),
        N('out', 'Outer tube', outer, (-0.150, 0, 0), 'dmp_outer'),
    ]
    return [
        Node('fs_spring_l', 'Coil spring', pl(sp), off=(0, -0.02, 0.42), info='spring'),
        Node('fs_damper_l', 'Damper', off=(0, 0, 0), info='damper', ch=dm),
        Node('fs_fork_l', 'Damper fork', pl(fork), off=(0, 0, -0.16), info='fork'),
        Node('fs_fbolt_l', 'Fork bolts', pl(b + blow), off=(0.10, 0, -0.16), info='fork_bolts'),
    ]


# ------------------------------------------------------------------ front arms
def upper_arm():
    U, P1, P2 = F['UBJ'], F['P1'], F['P2']
    A, B = np.array([1.3400, 0.6000, 0.7315]), np.array([1.4850, 0.6050, 0.7315])
    z = np.array([0, 0, 0.0040])
    s = union(
        [
            cap_(U + z, A, 0.0165, 0.0135),
            cap_(A, P2, 0.0135, 0.0140),
            cap_(U + z, B, 0.0165, 0.0135),
            cap_(B, P1, 0.0135, 0.0140),
            cyl_(U, Z_, -0.0060, 0.0200, 0.0215, 0.003),
        ]
        + [cyl_(p, X_, -0.0205, 0.0205, 0.0215, 0.003) for p in (P1, P2)],
        0.012,
    )
    for p in (P1, P2):
        s = s.cut(cyl_(p, X_, -0.04, 0.04, 0.0180, 0.0005), 0.001)
    s = s.cut(cyl_(U, Z_, -0.02, 0.0150, 0.0163, 0.0005), 0.001)
    arm = s.mesh(0.0032, 'cast_al', target=6500)
    rub, slv = M(), M()
    for p in (P1, P2):
        rub = rub + cyl(0.0152, 0.0400, 24, 0.002, 'rubber', 'x', p, rin=0.0112)
        slv = (
            slv + cyl(0.0179, 0.0430, 24, 0.001, 'steel', 'x', p, rin=0.0153) + cyl(0.0111, 0.0500, 18, 0.001, 'steel', 'x', p, rin=0.0064)
        )
    N = lambda s, l, m, o, i: Node('fs_upper_%s_l' % s, l, m, off=o, info=i)
    return [
        N('arm', 'Arm', arm, (0, 0, 0), 'link_arm'),
        N('rub', 'Rubber bushings', rub, (0.055, 0, 0), 'bush_rubber'),
        N('slv', 'Steel sleeves', slv, (0.110, 0, 0), 'bush_sleeve'),
        N('bj', 'Ball joint', ball(U, -Z_), (0, 0, -0.075), 'ball_joint'),
    ]


def ball(p, a, r=0.0160):
    """ball joint at p with its stud along a: socket, ball, boot, stud and nut"""
    z = lambda pr, n, m, cr=40: lathe(pr, n, m, 'z', cr)
    m = (
        z([(-0.0140, 0), (-0.0140, r - 0.0030), (-0.0110, r), (0.0060, r), (0.0080, r - 0.0020), (0.0080, 0.0090)], 28, 'steel')
        + sphere(0.0098, 16, 'mirror', (0, 0, 0.0020))
        + z(
            [
                (0.0078, 0.0150),
                (0.0090, 0.0165),
                (0.0125, 0.0168),
                (0.0155, 0.0145),
                (0.0185, 0.0142),
                (0.0220, 0.0108),
                (0.0250, 0.0095),
                (0.0262, 0.0070),
            ],
            26,
            'rubber',
            50,
        )
        + z(
            [(0.0080, 0.0060), (0.0260, 0.0068), (0.0450, 0.0056), (0.0460, 0.0052), (0.0580, 0.0050), (0.0590, 0.0042), (0.0590, 0)],
            18,
            'steel',
        )
        + extrude(Polygon(hexagon(0.0170)).difference(Point(0, 0).buffer(0.0050, 12)), 0.0085, 0.0008, 'steel_dark', 0.0458, nb=1)
    )
    return m.xf(basis(a), p)


def lateral_link():
    """carries the damper fork on a lug of its own"""
    a, b, c = F['LI'], F['LO'], F['FL']
    d = nrm(b - a)
    mid = lambda y: a + (b - a) * (y - a[1]) / (b[1] - a[1])
    j = mid(c[1])
    s = union(
        [
            cap_(a + d * 0.010, j, 0.0165, 0.0180),
            cap_(j, b - d * 0.012, 0.0180, 0.0150),
            cyl_(a, X_, -0.0205, 0.0205, 0.0265, 0.003),
            cyl_(b, Z_, -0.0120, 0.0070, 0.0215, 0.003),
            cap_(c, j + [-0.004, 0, 0.002], 0.0140, 0.0160),
            cyl_(c, FAX, -0.0205, 0.0205, 0.0175, 0.003),
        ],
        0.012,
    )
    s = s.cut(cap_(mid(0.41) + [0, 0, 0.021], mid(0.555) + [0, 0, 0.022], 0.0120, 0.0120), 0.005).cut(
        cap_(mid(0.41) - [0, 0, 0.021], mid(0.69) - [0, 0, 0.022], 0.0120, 0.0120), 0.005
    )
    s = (
        s.cut(cyl_(a, X_, -0.04, 0.04, 0.0225, 0.0005), 0.001)
        .cut(cyl_(c, FAX, -0.04, 0.04, 0.0135, 0.0005), 0.001)
        .cut(cyl_(b, Z_, -0.0160, 0.02, 0.0162, 0.0005), 0.001)
    )
    arm = s.mesh(0.0032, 'cast_al', target=6500)
    rub, slv = M(), M()
    for p, r, ax in ((a, 0.0224, X_), (c, 0.0134, FAX)):
        B = basis(ax)
        rub = rub + cyl(r - 0.0026, 0.0390, 24, 0.0015, 'rubber', 'z', rin=0.0098).xf(B, p)
        slv = slv + (cyl(r, 0.0420, 24, 0.001, 'steel', 'z', rin=r - 0.0025) + cyl(0.0097, 0.0440, 18, 0.001, 'steel', 'z', rin=0.0063)).xf(
            B, p
        )
    N = lambda s, l, m, o, i: Node('fs_lat_%s_l' % s, l, m, off=o, info=i)
    return [
        N('arm', 'Arm', arm, (0, 0, 0), 'lat_arm'),
        N('rub', 'Rubber bushings', rub, (0.055, 0, 0), 'bush_rubber'),
        N('slv', 'Steel sleeves', slv, (0.110, 0, 0), 'bush_sleeve'),
        N('bj', 'Ball joint', ball(b, Z_), (0, 0, 0.070), 'ball_joint'),
    ]


def tension_link():
    a, b = F['TI'], F['TO']
    d = nrm(b - a)
    mid = lambda t: a + (b - a) * t
    s = union(
        [
            cap_(a + d * 0.020, b - d * 0.012, 0.0170, 0.0150),
            cyl_(a, Z_, -0.0215, 0.0215, 0.0335, 0.003),
            cyl_(b, Z_, -0.0120, 0.0070, 0.0215, 0.003),
        ],
        0.014,
    )
    for sg in (1, -1):
        s = s.cut(cap_(mid(0.17) + [0, 0, sg * 0.020], mid(0.86) + [0, 0, sg * 0.020], 0.0115, 0.0115), 0.005)
    s = s.cut(cyl_(a, Z_, -0.05, 0.05, 0.0295, 0.0005), 0.001).cut(cyl_(b, Z_, -0.0160, 0.02, 0.0162, 0.0005), 0.001)
    arm = s.mesh(0.0032, 'cast_al', target=5500)
    rub = cyl(0.0262, 0.0400, 30, 0.002, 'rubber', 'z', a, rin=0.0120)
    slv = cyl(0.0294, 0.0430, 30, 0.001, 'steel', 'z', a, rin=0.0264) + cyl(0.0119, 0.0480, 20, 0.001, 'steel', 'z', a, rin=0.0068)
    N = lambda s, l, m, o, i: Node('fs_ten_%s_l' % s, l, m, off=o, info=i)
    return [
        N('arm', 'Arm', arm, (0, 0, 0), 'link_arm'),
        N('rub', 'Rubber bushing', rub, (0, 0, 0.060), 'bush_rubber'),
        N('slv', 'Steel sleeves', slv, (0, 0, 0.120), 'bush_sleeve'),
        N('bj', 'Ball joint', ball(b, Z_), (0, 0, 0.070), 'ball_joint'),
    ]


# ------------------------------------------------------------------ subframes with a real clevis for every link
def _pocket(s, e, h, er, out, ax=X_, n=5, reach=0.075):
    o = nrm(np.array(out, float))
    for d in np.linspace(0, reach, n + 1):
        s = s.cut(cyl_(e + o * d, ax, -h - 0.0012, h + 0.0012, er + 0.0035, 0.001), 0.001)
    return s.cut(cyl_(e, ax, -h - 0.03, h + 0.03, 0.0065, 0.0003), 0.0005)


def subframe_front(holes=(), hr=0.0185):
    """drawn 12.5 mm further forward, like the original"""
    d = np.array([0.0125, 0, 0])
    LI, TI = F['LI'] + d, F['TI'] + d
    pts = {'fl': (1.800, 0.400, 0.262), 'rl': (1.115, 0.455, 0.232)}
    s = [
        cap_(pts['fl'], (1.640, 0.345, 0.232), 0.028, 0.030),
        cap_((1.640, 0.345, 0.232), (1.300, 0.345, 0.205), 0.030, 0.030),
        cap_((1.300, 0.345, 0.205), pts['rl'], 0.030, 0.028),
        cap_((1.655, 0, 0.215), (1.640, 0.345, 0.225), 0.030, 0.029),
        cap_((1.180, 0, 0.190), (1.215, 0.380, 0.205), 0.034, 0.030),
        sd_box((1.180, 0.0, 0.190), (0.052, 0.36, 0.020), 0.010),
    ]
    s = union(s, 0.020)
    for k in ('fl', 'rl'):
        p = np.array(pts[k])
        s = s.union(cyl_(p, Z_, -0.026, 0.026, 0.040, 0.004), 0.016)
    s = s.union(sd_box(tuple(LI + [0, -0.026, -0.002]), (0.0345, 0.034, 0.034), 0.006), 0.012).union(
        sd_box(tuple(TI + [0, -0.004, 0]), (0.040, 0.038, 0.0390), 0.006), 0.012
    )
    s = s.cut(cap_((1.18, 0.06, 0.190), (1.18, 0.27, 0.190), 0.020, 0.020), 0.008)
    s = _pocket(s, LI, 0.0222, 0.0265, (0, 1, 0))
    s = _pocket(s, TI, 0.0242, 0.0335, F['TO'] - F['TI'], Z_, 6, 0.10)
    s = s.cut(cyl_(np.array([1.2913, 0, 0.330]), Y_, -0.225, 0.225, 0.1460, 0.003), 0.006)  # hollow for the round belly of the motor
    s = s.cut(cyl_(np.array([1.592, 0, 0.272]), Y_, 0.318, 0.47, 0.0400, 0.003), 0.006).absy()  # room for the steering boots
    s = s.cut(sd_box((1.612, -0.2560, 0.285), (0.0530, 0.0340, 0.0530), 0.006), 0.005).cut(
        sd_box((1.6515, -0.3030, 0.3035), (0.0360, 0.0300, 0.0490), 0.006), 0.005
    )  # and for the belt drive and its control unit
    for p in holes:
        s = s.cut(sd_cyl(tuple(np.array(p) - [0.09, 0, 0]), tuple(np.array(p) + [0.07, 0, 0]), hr, 0.002), 0.004)
    m = s.mesh(0.0042, 'ecoat', target=18000)
    for k in ('fl', 'rl'):
        m = m + CH.bush_mount(pts[k]).both()
    return m


def subframe_rear():
    d = np.array([-0.0125, 0, 0])
    E = {k: R[k] + d for k in ('LFI', 'SLI', 'TOI', 'UFI', 'URI')}
    s = [
        cap_((-1.085, 0.455, 0.300), (-1.190, 0.400, 0.285), 0.030, 0.032),
        cap_((-1.190, 0.400, 0.285), (-1.385, 0.415, 0.262), 0.032, 0.027),  # the side tube dips under the half shaft
        cap_((-1.385, 0.415, 0.262), (-1.505, 0.415, 0.262), 0.027, 0.027),
        cap_((-1.505, 0.415, 0.262), (-1.700, 0.400, 0.300), 0.027, 0.032),
        cap_((-1.700, 0.400, 0.300), (-1.865, 0.470, 0.330), 0.032, 0.030),
        cap_((-1.175, 0, 0.262), (-1.190, 0.400, 0.285), 0.034, 0.032),
        cap_((-1.735, 0, 0.300), (-1.720, 0.400, 0.300), 0.034, 0.032),
        cap_((-1.300, 0.400, 0.274), (-1.290, 0.372, 0.500), 0.026, 0.022),
        cap_((-1.600, 0.403, 0.284), (-1.600, 0.386, 0.500), 0.026, 0.022),
        cap_((-1.290, 0.372, 0.500), (-1.600, 0.386, 0.500), 0.018, 0.018),
    ]
    s = union(s, 0.024)
    for p in ((-1.085, 0.455, 0.300), (-1.865, 0.470, 0.330)):
        s = s.union(cyl_(np.array(p), Z_, -0.028, 0.028, 0.042, 0.004), 0.016)
    H = dict(LFI=(0.0232, 0.0240), SLI=(0.0262, 0.0240), TOI=(0.0202, 0.0190), UFI=(0.0222, 0.0230), URI=(0.0222, 0.0230))
    O = dict(LFI=R['LFO'] - R['LFI'], SLI=(0, 1, 0), TOI=R['TOO'] - R['TOI'], UFI=R['UFO'] - R['UFI'], URI=R['URO'] - R['URI'])
    for k, (h, er) in H.items():
        s = s.union(sd_box(tuple(E[k] + [0, -0.014, 0.002 if k[0] == 'U' else 0.004]), (h + 0.0112, 0.034, er + 0.008), 0.005), 0.010)
    for k, (h, er) in H.items():
        s = _pocket(s, E[k], h, er, O[k], reach=0.085)
    m = s.absy().mesh(0.0046, 'cast_al', target=19000)
    for p in ((-1.085, 0.455, 0.300), (-1.865, 0.470, 0.330)):
        m = m + CH.bush_mount(p, 0.064, 0.036).both()
    return m


def anti_roll(xf, y, z, drop, back, yc, r=0.0125):
    """U-shaped bar, left half, with its rubber clamp at yc"""
    P = np.array([(xf, 0, z), (xf, y * 0.80, z), (xf - back * 0.25, y * 0.95, z - drop * 0.15), (xf - back, y, z - drop)])
    return (
        pipe(P, r, 12, 'ecoat', 0.060)
        + rbox(0.034, 0.010, 0.024, 0.003, 'ecoat', P[-1])
        + lathe([(-0.018, r), (-0.018, r + 0.012), (0.018, r + 0.012), (0.018, r), (-0.018, r)], 24, 'rubber', 'y', 40).at((xf, yc, z))
        + rbox(0.052, 0.022, 0.014, 0.003, 'bracket', (xf, yc, z + r + 0.016))
    )


def droplink(a, b, da, db, s=0.024):
    """short rod with a ball joint at each end; da, db: the way the studs point"""
    a, b, da, db = (np.array(v, float) for v in (a, b, da, db))
    stud = (
        lambda p, d: seg_cyl(p, p + d * s, 0.0050, 12, 'steel')
        + extrude(hexagon(0.0150), 0.0070, 0.0008, 'steel_dark', s - 0.002, nb=1).xf(basis(d), p)
        + lathe([(0.0050, 0.0110), (0.0085, 0.0118), (0.0110, 0.0085), (0.0120, 0.0055)], 20, 'rubber', 'z', 50).xf(basis(d), p)
    )
    return (
        seg_cyl(a, b, 0.0055, 14, 'steel')
        + sphere(0.0125, 18, 'steel_dark', a)
        + sphere(0.0125, 18, 'steel_dark', b)
        + stud(a, da)
        + stud(b, db)
    )


def link_bolts(front):
    """bolts through the inner eyes, both sides"""
    if front:
        t = F['TI']
        m = (
            through_bolts([(F['LI'], 0.0330, 0.0060)])
            + cyl(0.0062, 0.096, 16, 0.0008, 'steel', 'z', t)
            + extrude(hexagon(0.0190), 0.0100, 0.001, 'steel_dark', 0.0400, nb=1).move(*t)
            + extrude(hexagon(0.0190), 0.0100, 0.001, 'steel_dark', -0.0500, nb=1).move(*t)
        )
    else:
        m = through_bolts(
            [(R[k], h, 0.0060) for k, h in (('LFI', 0.0344), ('SLI', 0.0374), ('TOI', 0.0314), ('UFI', 0.0334), ('URI', 0.0334))]
        )
    return m.both()


def knuckle_bolts():
    return through_bolts(
        [
            (R['UFO'], 0.0320, 0.0060),
            (R['URO'], 0.0320, 0.0060),
            (R['LFO'], 0.0330, 0.0060),
            (R['TOO'], 0.0300, 0.0060),
            (R['SLO'], 0.0340, 0.0060),
            (R['DL'], 0.0320, 0.0060),
        ]
    )
