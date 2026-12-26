"""Driveline, one level deeper: half shafts with both joints, rolling bearings, gearbox shaft, oil pump"""

import numpy as np
from geom import *
from tree import Node
from shapely.geometry import Polygon, Point, box as sbox
from shapely import affinity
from deep_wheel import _pull, loop, ring, P_


def zl_(p, n):
    return lathe(list(p) + [p[0]], n, 'steel', 'z', 34)


# ------------------------------------------------------------------ half shaft (drawn along z from the inner to the outer joint)
def half_shaft(tag, a, b):
    a = np.array(a, float)
    b = np.array(b, float)
    y = np.array([0, 1.0, 0])
    r = 0.0135
    zt = 0.0330
    ci, co = a + y * zt, b - y * 0.0465
    u = (co - ci) / np.linalg.norm(co - ci)
    L = np.linalg.norm(co - ci) + zt + 0.0465
    zc = L - 0.0465
    pl = lambda m: m.xf(basis(u), ci - u * zt)
    pin_ = lambda m: m.xf(basis(y), a)
    pout = lambda m: m.xf(basis(y), co - y * zc)
    h = nrm(u + y)
    pmid = lambda m: m.xf(basis(h), co - h * zc)  # joint angle: cup along the drive unit, outer race along the hub, balls in the plane between
    z = lambda pr, n, m, cr=34: lathe(pr, n, m, 'z', cr)
    # inner joint: cup with three tracks, spider, rollers
    lobe = Point(0, 0).buffer(0.0205, 16)
    for k in range(3):
        lobe = lobe.union(
            affinity.rotate(
                sbox(0, -0.0142, 0.0268, 0.0142).buffer(0.0).union(affinity.scale(Point(0.0268, 0).buffer(0.0142, 12), 0.72, 1)),
                120 * k + 90,
                origin=(0, 0),
            )
        )
    cupo = Point(0, 0).buffer(0.0440, 20)
    cup = (
        extrude(cupo.difference(lobe), 0.0580, 0.0008, 'steel', 0.0040, nb=1)
        + z([(-0.0010, 0.0150), (0.0010, 0.0420), (0.0040, 0.0440), (0.0060, 0.0440)], 48, 'steel')
        + z([(0.0062, 0.0300), (0.0062, 0)], 48, 'steel')
    )
    stub = z(
        [
            (-0.1327, 0),
            (-0.1327, 0.0122),
            (-0.1318, 0.0132),
            (-0.1306, 0.0132),
            (-0.1304, 0.0116),
            (-0.1286, 0.0116),
            (-0.1284, 0.0132),
            (-0.1145, 0.0132),
            (-0.1125, 0.0150),
            (0.0010, 0.0150),
        ],
        40,
        'steel',
    )
    for i in range(28):
        stub = stub + rbox(
            0.0012,
            0.0014,
            0.0130,
            0.0003,
            'steel',
            (0.0134 * np.cos(i * 2 * np.pi / 28), 0.0134 * np.sin(i * 2 * np.pi / 28), -0.1210),
            nb=1,
            n=1,
        ).rot('z', 0)
    clip = extrude(
        Point(0, 0).buffer(0.0144, 16).difference(Point(0, 0).buffer(0.0120, 16)).difference(sbox(-0.004, 0, 0.004, 0.03)),
        0.0014,
        0.0002,
        'steel_dark',
        -0.1302,
        nb=1,
    )
    spi = cyl(0.0165, 0.0200, 32, 0.0010, 'steel', 'z', (0, 0, zt), rin=0.0118)
    rol = M()
    for k in range(3):
        an = np.radians(120 * k + 90)
        d = np.array([np.cos(an), np.sin(an), 0])
        T = basis(d)
        spi = spi + lathe([(0.0140, 0.0090), (0.0170, 0.0075), (0.0365, 0.0075), (0.0375, 0.0065), (0.0375, 0)], 20, 'steel', 'z', 34).xf(
            T, (0, 0, zt)
        )
        rol = rol + lathe(
            [
                (-0.0058, 0.0084),
                (-0.0058, 0.0118),
                (-0.0040, 0.0132),
                (0, 0.0138),
                (0.0040, 0.0132),
                (0.0058, 0.0118),
                (0.0058, 0.0084),
                (-0.0058, 0.0084),
            ],
            28,
            'mirror',
            'z',
            24,
        ).xf(T, d * 0.0275 + [0, 0, zt])
        for i in range(12):
            q = np.radians(30 * i)
            rol = rol + cyl(0.0009, 0.0100, 6, 0, 'steel_dark', 'z', (0.0080 * np.cos(q), 0.0080 * np.sin(q), 0)).xf(T, d * 0.0275 + [0, 0, zt])

    def boot(z0, z1, r0, r1, n=6):
        st = (z1 - z0) / n
        o = [(z0, r0)] + [(z0 + st * (i + f), r0 + (r1 - r0) * (i + f) / n + (0.0054 if f else 0)) for i in range(n) for f in (0.5, 1)]
        i_ = [(q[0], q[1] - 0.0016) for q in o[::-1]]
        return o, i_

    o1, i1 = boot(0.0640, 0.1410, 0.0400, 0.0170)
    bi = z(
        [(0.0480, 0.0441), (0.0480, 0.0458), (0.0600, 0.0458)]
        + o1
        + [(0.1520, 0.0170), (0.1520, 0.0137), (0.1410, 0.0137)]
        + i1
        + [(0.0600, 0.0441), (0.0480, 0.0441)],
        40,
        'hose',
        40,
    )
    o2, i2 = boot(L - 0.1530, L - 0.0760, 0.0170, 0.0395)
    bo = z(
        [(L - 0.1640, 0.0137), (L - 0.1640, 0.0170), (L - 0.1530, 0.0170)]
        + o2[1:]
        + [(L - 0.0740, 0.0448), (L - 0.0600, 0.0448), (L - 0.0600, 0.0431), (L - 0.0720, 0.0431)]
        + i2
        + [(L - 0.1530, 0.0137), (L - 0.1640, 0.0137)],
        40,
        'hose',
        40,
    )
    band = lambda zz, rad: (
        z([(zz - 0.0035, rad), (zz - 0.0035, rad + 0.0009), (zz + 0.0035, rad + 0.0009), (zz + 0.0035, rad), (zz - 0.0035, rad)], 40, 'steel')
        + rbox(0.0060, 0.0090, 0.0066, 0.0010, 'steel', (rad + 0.0024, 0, zz), nb=1)
    )
    cl1 = band(0.0540, 0.0459) + band(0.1465, 0.0171)
    cl2 = band(L - 0.0670, 0.0449) + band(L - 0.1585, 0.0171)
    bar = z(
        [
            (zt - 0.0110, 0),
            (zt - 0.0110, 0.0112),
            (zt + 0.0110, 0.0117),
            (zt + 0.0120, r),
            (zc - 0.0140, r),
            (zc - 0.0130, 0.0112),
            (zc + 0.0110, 0.0112),
            (zc + 0.0115, 0.0100),
            (zc + 0.0115, 0),
        ],
        28,
        'steel_dark',
    )
    # outer joint: six balls held in one plane by a cage
    rb = 0.0082
    rp = 0.0272
    R1 = 0.0222
    R2 = 0.0312
    inn = sd_sph((0, 0, zc), R1).inter(sd_cyl((0, 0, zc - 0.0115), (0, 0, zc + 0.0115), 0.03, 0.001), 0.001)
    out = sd_cyl((0, 0, L - 0.0790), (0, 0, L - 0.0140), 0.0430, 0.004).union(sd_cyl((0, 0, L - 0.03), (0, 0, L - 0.0030), 0.0330, 0.002), 0.006)
    out = out.cut(sd_sph((0, 0, zc), R2 + 0.0004), 0.0008).cut(sd_cyl((0, 0, L - 0.10), (0, 0, zc), R2 + 0.0002, 0.001), 0.001)
    for k in range(6):
        t = np.radians(60 * k + 30)
        d = np.array([np.cos(t), np.sin(t), 0])
        arc = lambda off, ro, w: np.array([d * (ro * np.cos(q)) + [0, 0, zc + off + ro * np.sin(q)] for q in np.linspace(-w, w, 9)])
        inn = inn.cut(sd_tube(arc(0, rp, 0.55), rb * 1.02), 0.0004)
        out = out.cut(
            sd_tube(
                np.vstack([[d * rp + [0, 0, L - 0.09]], arc(0, rp, 0.55)[0:1] * 0 + d * rp + [0, 0, zc - 0.012], arc(0, rp, 0.50)[4:]]),
                rb * 1.03,
            ),
            0.0006,
        )
    inn = inn.cut(sd_cyl((0, 0, zc - 0.02), (0, 0, zc + 0.02), 0.0113, 0.0004), 0.0005).mesh(0.0016, 'steel', target=3600)
    out = out.mesh(0.0021, 'steel', target=7200)
    tail = z(
        [
            (L - 0.0036, 0.0220),
            (L - 0.0030, 0.0156),
            (L + 0.0010, 0.0149),
            (L + 0.0620, 0.0147),
            (L + 0.0635, 0.0118),
            (L + 0.0850, 0.0116),
            (L + 0.0860, 0.0106),
            (L + 0.0860, 0),
        ],
        36,
        'steel',
    )
    nutz = L + 0.0665
    axn = zl_([(nutz, 0.0119), (nutz, 0.0215), (nutz + 0.0018, 0.0215), (nutz + 0.0018, 0.0119)], 32) + extrude(
        Polygon(hexagon(0.0320)).difference(Point(0, 0).buffer(0.0118, 20)), 0.0145, 0.0012, 'steel_dark', nutz + 0.0018, nb=2
    )
    for i in range(29):
        tail = tail + rbox(
            0.0010,
            0.0014,
            0.0540,
            0.0002,
            'steel',
            (0.0152 * np.cos(i * 2 * np.pi / 29), 0.0152 * np.sin(i * 2 * np.pi / 29), L + 0.0325),
            nb=1,
            n=1,
        )
    cage = (
        sd_sph((0, 0, zc), R2)
        .cut(sd_sph((0, 0, zc), R1 + 0.0012), 0.0003)
        .inter(sd_cyl((0, 0, zc - 0.0118), (0, 0, zc + 0.0118), 0.05, 0.001), 0.0006)
    )
    ball = M()
    s = sphere(rb, 16, 'mirror')
    for k in range(6):
        t = np.radians(60 * k + 30)
        d = np.array([np.cos(t), np.sin(t), 0])
        cage = cage.cut(
            sd_box(
                tuple(d * rp + [0, 0, zc]),
                (0.010, 0.0104, 0.0083),
                0.002,
                R=np.array([[np.cos(t), -np.sin(t), 0], [np.sin(t), np.cos(t), 0], [0, 0, 1]]),
            ),
            0.0004,
        )
        ball = ball + s.at(d * rp + [0, 0, zc])
    cage = cage.mesh(0.0014, 'brass', target=3800)
    N = lambda sfx, l, m, o, i, h=0, p=pl: Node('sh_%s_%s_l' % (tag, sfx), l, p(m), off=tuple(u * o), info=i, hid=h)
    return [
        N('cup', 'Inner joint cup', cup + stub, -0.300, 'cv_cup', 0, pin_),
        N('clip', 'Snap ring', clip, -0.400, 'cv_clip', 0, pin_),
        N('spi', 'Three-arm spider', spi, -0.110, 'cv_spider', 1),
        N('rol', 'Rollers on needles', rol, -0.195, 'cv_rollers', 1),
        N('bi', 'Inner boot', bi, -0.010, 'cv_boot'),
        N('ci', 'Boot clamps', cl1 + cl2, 0.0, 'cv_clamps'),
        N('bar', 'Shaft', bar, 0.0, 'cv_bar'),
        N('bo', 'Outer boot', bo, 0.010, 'cv_boot'),
        N('inn', 'Inner race', inn, 0.110, 'cv_inner', 1),
        N('cage', 'Ball cage', cage, 0.185, 'cv_cage', 1, pmid),
        N('ball', 'Six balls', ball, 0.245, 'cv_balls', 1, pmid),
        N('out', 'Outer race and stub', out + tail, 0.345, 'cv_outer', 0, pout),
        N('nut', 'Axle nut', axn, 0.430, 'cv_nut', 0, pout),
    ]


# ------------------------------------------------------------------ ball bearings of the motor and the gearbox, ring by ring
def bearing_parts(ri, ro, w, n, c):
    t = (ro - ri) * 0.26
    rb = (ro - ri) * 0.30
    rm = (ri + ro) / 2
    h = w / 2
    b = 0.0008
    g = lambda s: [(rb * 1.02 * np.sin(a), np.sign(s) * rb * 1.02 * np.cos(a)) for a in np.linspace(0.55, -0.55, 7)]
    out = loop([(-h, ro - t), (-h, ro - b), (-h + b, ro), (h - b, ro), (h, ro - b), (h, ro - t)] + [(y, rm + d) for y, d in g(1)], 'steel', 48)
    inn = loop([(-h, ri), (-h, ri + t)] + [(-y, rm + d) for y, d in g(-1)] + [(h, ri + t), (h, ri)], 'steel', 48)
    bl = M()
    s = sphere(rb, 14, 'mirror')
    cg = loop([(h * 0.30, rm - rb * 0.32), (h * 0.30, rm + rb * 0.32), (h * 0.52, rm + rb * 0.32), (h * 0.52, rm - rb * 0.32)], 'brass', 48)
    for q in circ(rm, n):
        bl = bl + s.move(q[0], 0, q[1])
    for i in range(n):
        a = 360 * (i + 0.5) / n
        q = P_(a, rm)
        cg = cg + rbox(rb * 0.42, h * 0.95, rb * 0.55, 0.0002, 'brass', (0, 0, 0), nb=1, n=1).rot('y', -a).move(q[0], -h * 0.02, q[2])
    return [m.at(c) for m in (out, inn, bl, cg)], 0.5 * (1 - rb / rm)


def bearing_nodes(pre, sets, step, info=('br_outer', 'br_inner', 'br_balls', 'br_cage'), many=True):
    """sets: list of (ri, ro, w, n, centre); all bearings of a shaft open together. returns nodes and the cage speed ratio"""
    L = [bearing_parts(*s) for s in sets]
    j = lambda k: sum((q[0][k] for q in L), M())
    s = 's' if many else ''
    return [
        Node(pre + 'o', 'Outer ring' + s, j(0), off=(0, 0, 0), info=info[0]),
        Node(pre + 'b', 'Balls', j(2), off=(0, step, 0), info=info[2]),
        Node(pre + 'c', 'Cage' + s, j(3), off=(0, 2 * step, 0), info=info[3]),
        Node(pre + 'i', 'Inner ring' + s, j(1), off=(0, 3 * step, 0), info=info[1]),
    ], L[0][1]


# ------------------------------------------------------------------ electric oil pump
def gerotor():
    """six-lobe inner rotor inside a seven-lobe outer rotor; its flanks follow the lobes exactly"""
    N = 7
    Rr = 0.0050
    R = 0.0155
    E = 0.00172
    th = np.linspace(0, 2 * np.pi, 420, endpoint=False)
    ps = np.arctan2(np.sin((1 - N) * th), R / (E * N) - np.cos((1 - N) * th))
    inn = Polygon(
        np.c_[R * np.cos(th) - Rr * np.cos(th + ps) - E * np.cos(N * th), -R * np.sin(th) + Rr * np.sin(th + ps) + E * np.sin(N * th)]
    ).buffer(0)
    inn = affinity.translate(inn, E, 0)
    cav = Point(0, 0).buffer(R - Rr + 2 * E + 0.0002, 48)
    for k in range(N):
        cav = cav.difference(Point(R * np.cos(2 * np.pi * k / N), R * np.sin(2 * np.pi * k / N)).buffer(Rr - 0.00005, 24))
    return inn, Point(0, 0).buffer(0.0212, 40).difference(cav.buffer(-0.0006).buffer(0.0006)), E


def oil_pump():
    """drawn round the old pump's centre line (y), same outside"""
    inn, out, E = gerotor()
    d = 0.0120
    ip = inn.difference(Point(E, 0).buffer(0.0042, 10).difference(sbox(E + 0.0034, -0.01, E + 0.01, 0.01)))
    cap = (
        loop(
            [
                (-0.0480, 0),
                (-0.0480, 0.0240),
                (-0.0440, 0.0280),
                (0.0020, 0.0280),
                (0.0020, 0.0262),
                (-0.0430, 0.0262),
                (-0.0462, 0.0232),
                (-0.0462, 0),
            ],
            'plastic_black',
            40,
        )
        if False
        else lathe(
            [
                (-0.0480, 0),
                (-0.0480, 0.0240),
                (-0.0440, 0.0280),
                (0.0020, 0.0280),
                (0.0020, 0.0262),
                (-0.0430, 0.0262),
                (-0.0462, 0.0232),
                (-0.0462, 0),
            ],
            40,
            'plastic_black',
            'y',
            32,
        )
    )
    cap = cap + rbox(0.024, 0.018, 0.020, 0.003, 'plastic_black', (0, -0.040, 0.030))
    brd = cyl(0.0225, 0.0016, 32, 0.0002, 'pcb', 'y', (0, -0.0405, 0), rin=0.0030)
    for i in range(9):
        q = P_(40 * i, 0.0155)
        brd = brd + rbox(0.006, 0.0022, 0.005, 0.0004, 'chip', q + [0, -0.0388, 0], nb=1, n=1)
    st = Point(0, 0).buffer(0.0258, 32).difference(Point(0, 0).buffer(0.0222, 32))
    core = M()
    cu = M()
    for k in range(6):
        st = st.union(
            affinity.rotate(
                sbox(0.0150, -0.0028, 0.0230, 0.0028).union(
                    Point(0, 0).buffer(0.0155, 32).difference(Point(0, 0).buffer(0.0138, 32)).intersection(sbox(0.0, -0.0060, 0.03, 0.0060))
                ),
                60 * k,
                origin=(0, 0),
            )
        )
    core = _pull(st, -0.0340, -0.0110, 'lamination', 0.0002, 1)
    for k in range(6):
        q = P_(60 * k, 0.0190)
        cu = cu + rbox(0.0062, 0.0290, 0.0118, 0.0024, 'copper', (0, -0.0225, 0), nb=2).rot('y', -60 * k).move(q[0], 0, q[2])
    rot = ring(0.0045, 0.0130, -0.0350, -0.0100, 'magnet', 36) + lathe(
        [(-0.0440, 0), (-0.0440, 0.0032), (-0.0430, 0.0042), (0.0170, 0.0042), (0.0180, 0.0034), (0.0180, 0)], 20, 'steel', 'y', 34
    )
    hs = lathe(
        [(0.0022, 0.0044), (0.0022, 0.0280), (0.0040, 0.0280), (0.0060, 0.0340), (0.0062, 0.0340), (0.0062, 0.0044), (0.0022, 0.0044)],
        44,
        'cast_al',
        'y',
        34,
    ) + _pull(Point(0, 0).buffer(0.0340, 44).difference(Point(-E, 0).buffer(0.0214, 40)), 0.0060, 0.0200, 'cast_al', 0.0006, 1)
    for a in (45, 225):
        p = P_(a, 0.0370)
        hs = hs + cyl(0.0065, 0.0120, 16, 0.0010, 'cast_al', 'y', p + [0, 0.0120, 0], rin=0.0030)
    ov = lathe([(0.0202, 0), (0.0202, 0.0330), (0.0212, 0.0335), (0.0230, 0.0300), (0.0300, 0.0220), (0.0300, 0)], 44, 'cast_al', 'y', 34) + pipe(
        [(0, 0.022, 0), (0, 0.038, 0)], 0.0085, 14, 'mach_al', 0.01
    )
    orr = torus(0.0240, 0.0012, 40, 8, 'rubber', 'y', (0, 0.0262, 0)) + torus(0.0095, 0.0010, 28, 8, 'rubber', 'y', (0, 0.0370, 0))
    bo = M()
    for a in (45, 225):
        p = P_(a, 0.0370)
        bo = bo + bolt(0.0062, 'steel_dark', l=0.024).xf(basis((0, -1, 0))).move(p[0], 0.0062, p[2])
    return [
        ('cap', 'Motor cap and plug', cap, (0, -0.150, 0), 'op_cap', 0),
        ('brd', 'Drive electronics', brd, (0, -0.112, 0), 'op_board', 1),
        ('sta', 'Motor stator', core + cu, (0, -0.064, 0), 'op_stator', 1),
        ('rot', 'Motor rotor and shaft', rot, (0, -0.012, 0), 'op_rotor', 1),
        ('hou', 'Pump housing', hs, (0, 0.038, 0), 'op_housing', 0),
        (
            'go',
            'Outer gerotor',
            _pull(affinity.translate(out, -E, 0), 0.0064, 0.0198, 'steel_dark', 0.0003, 1),
            (0, 0.064, 0),
            'op_outer',
            1,
        ),
        ('gi', 'Inner gerotor', _pull(affinity.translate(ip, -E, 0), 0.0064, 0.0198, 'steel', 0.0003, 1), (0, 0.092, 0), 'op_inner', 1),
        ('cov', 'Pump cover', ov, (0, 0.118, 0), 'op_cover', 0),
        ('ori', 'O-rings', orr, (0, 0.152, 0), 'op_orings', 1),
        ('bol', 'Bolts', bo, (0, -0.040, 0), 'op_bolts', 0),
    ]
