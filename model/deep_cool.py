"""Scroll compressor, eight-port valve, coolant pumps and contactors, one level deeper"""

import numpy as np
from geom import *
from tree import Node
from shapely.geometry import Polygon, Point, box as sbox, LineString
from shapely import affinity
from deep_wheel import _pull, loop, ring, P_
from deep_drive import bearing_parts
from driveunit import pcb_board

# ------------------------------------------------------------------ compressor: two spirals, one of them circling without turning
SA, ST = 0.00240, 0.0034
SP = 2 * np.pi * SA
ORB = SP / 2 - ST  # base circle, wall, pitch, radius of the orbit


def spiral(p0, p1):
    """involute wall of constant thickness"""
    h = ST / 2 / SA
    f = np.linspace(p0, p1, 150)
    w = lambda o: np.c_[SA * (np.cos(f) + (f - o) * np.sin(f)), SA * (np.sin(f) - (f - o) * np.cos(f))]
    return Polygon(np.vstack([w(h), w(-h)[::-1]])).buffer(0)


def compressor(c, mv):
    cx, cy, cz = c
    at = lambda m: mv(m.move(cx, cy, cz))
    L = lambda p, n, m, cr=30: lathe(p, n, m, 'y', cr)
    hou = (
        L(
            [
                (-0.1050, 0),
                (-0.1050, 0.0440),
                (-0.1000, 0.0500),
                (-0.0400, 0.0520),
                (0.0500, 0.0520),
                (0.0540, 0.0570),
                (0.0572, 0.0570),
                (0.0572, 0.0472),
                (-0.0960, 0.0465),
                (-0.0985, 0.0400),
                (-0.0985, 0),
            ],
            48,
            'cast_al',
        )
        + rbox(0.0860, 0.0800, 0.0100, 0.003, 'cast_al', (0, 0.030, 0.0500))
        + cyl(0.0115, 0.040, 20, 0.001, 'mach_al', 'x', (-0.066, -0.066, 0.010), rin=0.008)
    )
    cov = L(
        [(0.0574, 0), (0.0574, 0.0570), (0.0600, 0.0570), (0.0640, 0.0500), (0.0950, 0.0460), (0.1000, 0.0400), (0.1000, 0)], 48, 'cast_al'
    ) + cyl(0.0115, 0.040, 20, 0.001, 'mach_al', 'x', (-0.062, 0.078, 0.010), rin=0.008)
    bo = M()
    for a in range(0, 360, 60):
        q = P_(a, 0.0535)
        bo = bo + bolt(0.0060, 'steel_dark', l=0.012).xf(basis((0, 1, 0))).at((q[0], 0.0610, q[2]))
    fx = spiral(2.35 * np.pi, 5.75 * np.pi)
    # the circling wall ends half a turn earlier than the fixed one, where it seals against the fixed wall's own end; any longer and it would run into the rim
    ob = affinity.translate(affinity.rotate(spiral(2.35 * np.pi, 4.75 * np.pi), 180, origin=(0, 0)), -ORB, 0)
    disc_ = Point(0, 0).buffer(0.0462, 40)
    fp = (
        _pull(disc_.difference(Point(0, 0).buffer(0.0035, 12)), 0.0480, 0.0560, 'mach_al', 0.0006, 1)
        + _pull(disc_.difference(Point(0, 0).buffer(0.0438, 40)), 0.0245, 0.0482, 'mach_al', 0.0004, 1)
        + _pull(fx, 0.0245, 0.0482, 'mach_al', 0.0002, 1)
        + rbox(0.026, 0.0006, 0.008, 0.0002, 'steel', (0.008, 0.0566, 0), nb=1)
        + rbox(0.022, 0.0022, 0.007, 0.0006, 'steel_dark', (0.011, 0.0580, 0), nb=1)
    )
    op = (
        _pull(affinity.translate(Point(0, 0).buffer(0.0400, 40), -ORB, 0), 0.0165, 0.0238, 'mach_al', 0.0005, 1)
        + _pull(ob, 0.0236, 0.0474, 'mach_al', 0.0002, 1)
        + ring(0.0092, 0.0128, 0.0060, 0.0168, 'mach_al', 32, c=(-ORB, 0, 0))
    )
    ar = ring(0.0215, 0.0460, 0.0078, 0.0140, 'steel_dark', 48)
    for k in range(6):
        q = P_(60 * k + 30, 0.0335)
        ar = ar + cyl(0.0026, 0.0110, 14, 0.0005, 'steel', 'y', (q[0], 0.0150, q[2]))
        op = op + ring(0.0068, 0.0088, 0.0141, 0.0166, 'brass', 24, c=(q[0] - ORB, 0, q[2]))
    st = Point(0, 0).buffer(0.0458, 40).difference(Point(0, 0).buffer(0.0400, 40))
    cu = M()
    for k in range(9):
        st = st.union(
            affinity.rotate(
                sbox(0.0268, -0.0036, 0.0420, 0.0036).union(
                    Point(0, 0).buffer(0.0290, 40).difference(Point(0, 0).buffer(0.0266, 40)).intersection(sbox(0, -0.0082, 0.05, 0.0082))
                ),
                40 * k,
                origin=(0, 0),
            )
        )
    core = _pull(st, -0.0680, -0.0240, 'lamination', 0.0003, 1)
    for k in range(9):
        q = P_(40 * k, 0.0345)
        cu = cu + rbox(0.0092, 0.0560, 0.0170, 0.0034, 'copper', (0, 0, 0), nb=2).rot('y', -40 * k).move(q[0], -0.0460, q[2])
    sh = (
        L(
            [(-0.0930, 0), (-0.0930, 0.0060), (-0.0920, 0.0070), (-0.0800, 0.0070), (-0.0798, 0.0085), (0.0020, 0.0085), (0.0022, 0)],
            24,
            'steel',
        )
        + cyl(0.0076, 0.0110, 20, 0.0005, 'steel', 'y', (-ORB, 0.0085, 0))
        + ring(0.0086, 0.0258, -0.0670, -0.0250, 'lamination', 40)
        + ring(0.0086, 0.0250, -0.0690, -0.0672, 'mach_al', 40)
        + ring(0.0086, 0.0250, -0.0248, -0.0230, 'mach_al', 40)
    )
    for k in range(6):
        q = P_(60 * k, 0.0215)
        sh = sh + rbox(0.0030, 0.0410, 0.0150, 0.0004, 'magnet', (0, 0, 0), nb=1, n=1).rot('y', -60 * k).move(q[0], -0.0460, q[2])
    hf = Point(0, 0).buffer(0.0250, 28).intersection(sbox(0.0, -0.03, 0.03, 0.03)).difference(Point(0, 0).buffer(0.0086, 20))
    sh = sh + _pull(hf, -0.0140, -0.0060, 'brass', 0.0004, 1)
    b1, b2 = bearing_parts(0.0070, 0.0170, 0.009, 8, (0, -0.0865, 0))[0], bearing_parts(0.0085, 0.0205, 0.010, 8, (0, -0.0010, 0))[0]
    ic = rbox(0.0860, 0.0800, 0.0220, 0.008, 'cast_al', (0, 0.030, 0.0680)) + rbox(
        0.0340, 0.0360, 0.0240, 0.004, 'hv_orange', (0.010, 0.088, 0.0640)
    )
    ib = pcb_board(0.076, 0.070, 0.0016, seed=33, dens=1.1).move(0, 0.030, 0.0555)
    return [
        ('ic', 'Inverter cover', at(ic), (0, 0, 0.150), 'cmp_invcover', 0),
        ('ib', 'Inverter board', at(ib), (0, 0, 0.085), 'cmp_board', 1),
        ('hou', 'Motor housing', at(hou), (0, -0.0, 0), 'cmp_housing', 0),
        ('sta', 'Motor stator', at(core + cu), (0, 0.150, 0), 'cmp_stator', 1),
        ('sh', 'Crankshaft and rotor', at(sh), (0, 0.270, 0), 'cmp_shaft', 1),
        ('brg', 'Shaft bearings', at(sum(b1, M()) + sum(b2, M())), (0.085, 0.270, 0), 'cmp_bearings', 1),
        ('ar', 'Pin plate', at(ar), (0, 0.335, 0), 'cmp_antirot', 1),
        ('ob', 'Orbiting scroll', at(op), (0, 0.390, 0), 'cmp_orbit', 1),
        ('fx', 'Fixed scroll and outlet valve', at(fp), (0, 0.480, 0), 'cmp_fixed', 1),
        ('cov', 'Discharge cover', at(cov), (0, 0.575, 0), 'cmp_cover', 0),
        ('bo', 'Bolts', at(bo), (0, 0.635, 0), 'bolts', 0),
    ]


# ------------------------------------------------------------------ coolant manifold with the eight-port valve on top
def octovalve(c, mv):
    bx, by, bz = c
    at = lambda m: mv(m.move(bx, by, bz))
    z = lambda p, n, m, cr=34: lathe(p, n, m, 'z', cr)
    # both blocks reach past the valve to the liquid-cooled condenser; hoses plug in from below and from the left, lines from the top
    up = sd_box((0, -0.0425, 0.026), (0.050, 0.1625, 0.026), 0.008).union(sd_cyl((0, 0, 0.04), (0, 0, 0.0560), 0.0440, 0.003), 0.008)
    lo = sd_box((-0.030, -0.0425, -0.028), (0.036, 0.1605, 0.0235), 0.008)
    for y in (-0.071, 0.095, -0.028, 0.064):
        up = up.union(sd_cyl((0.028, y, 0.010), (0.028, y, -0.012), 0.0165, 0.002), 0.004)
    for px in (0.023, -0.031):
        up = up.union(sd_cyl((px, 0.105, 0.024), (px, 0.134, 0.024), 0.0140, 0.002), 0.004)
    for px, y, pr in ((-0.020, -0.193, 0.0125), (-0.040, -0.169, 0.0095), (-0.020, -0.145, 0.0095), (-0.040, -0.121, 0.0140)):
        up = up.union(sd_cyl((px, y, 0.045), (px, y, 0.0575), pr, 0.0015), 0.003)
    for k in range(8):
        a = np.radians(45 * k + 22.5)
        up = up.cut(
            sd_cyl((0.0270 * np.cos(a), 0.0270 * np.sin(a), 0.035), (0.0270 * np.cos(a), 0.0270 * np.sin(a), 0.07), 0.0072, 0.0008), 0.0008
        )
    for y, z_, pr in ((-0.152, -0.036, 0.0130), (-0.182, -0.032, 0.0105)):
        lo = lo.union(sd_cyl((-0.03, y, z_), (-0.0665, y, z_), pr, 0.002), 0.004)
    up = up.mesh(0.0030, 'plastic_black', target=8000)
    lo = lo.mesh(0.0036, 'mach_al', target=4200)
    exv = M()
    for y in (-0.088, 0.088):
        exv = (
            exv
            + z([(0.0520, 0.0150), (0.0560, 0.0175), (0.0800, 0.0175), (0.0840, 0.0150), (0.0840, 0)], 28, 'steel').move(-0.022, y, 0)
            + rbox(0.014, 0.012, 0.012, 0.002, 'plastic_black', (-0.022, y - 0.018 * np.sign(y), 0.070), nb=1)
            + cyl(0.0035, 0.022, 12, 0.0006, 'steel', 'z', (-0.022, y, 0.045))
        )
    holes = [Point(0.0270 * np.cos(np.radians(45 * k + 22.5)), 0.0270 * np.sin(np.radians(45 * k + 22.5))) for k in range(8)]
    pl = Point(0, 0).buffer(0.0400, 40).difference(Point(0, 0).buffer(0.0060, 16))
    for h in holes:
        pl = pl.difference(h.buffer(0.0068, 12))
    seal = extrude(pl, 0.0026, 0.0005, 'rubber', 0.0562, nb=1)
    rp = Point(0, 0).buffer(0.0392, 48)
    for k in range(4):  # four hollows, each joining two neighbouring ports
        a = np.radians(np.linspace(90 * k + 22.5, 90 * k + 67.5, 13))
        rp = rp.difference(LineString(np.c_[0.0270 * np.cos(a), 0.0270 * np.sin(a)]).buffer(0.0074, 10))
    rt = extrude(rp, 0.0098, 0.0008, 'plastic_white', 0.0590, nb=1)
    lid = z(
        [
            (0.0690, 0),
            (0.0690, 0.0384),
            (0.0696, 0.0390),
            (0.0722, 0.0390),
            (0.0730, 0.0380),
            (0.0730, 0.0068),
            (0.0900, 0.0065),
            (0.0905, 0.0060),
            (0.0905, 0),
        ],
        48,
        'plastic_grey',
    ) + cyl(0.0050, 0.0100, 20, 0.0006, 'steel', 'z', (0, 0, 0.0640))
    g1 = extrude(
        Polygon(gear_outline(48, 0.00125, pts=2)).difference(Point(0, 0).buffer(0.0064, 12)), 0.0050, 0.0002, 'plastic_grey', 0.0760, nb=1
    )
    g2 = (
        extrude(Polygon(gear_outline(12, 0.00125, pts=2)), 0.0060, 0.0002, 'brass', 0.0755, nb=1)
        .rot('z', 15)
        .move(0.0375 * 0 + 0.0300 * 0.7071 * 1.25, 0.0300 * 0.7071 * 1.25, 0)
    )
    g3 = extrude(Polygon(gear_outline(36, 0.0009, pts=2)), 0.0040, 0.0002, 'plastic_white', 0.0830, nb=1).move(0.0265, 0.0265, 0)
    gears = g1 + g2 + g3 + cyl(0.0018, 0.0220, 10, 0.0003, 'steel', 'z', (0.0265, 0.0265, 0.083))
    w = extrude(Polygon(gear_outline(10, 0.0009, pts=2)), 0.0050, 0.0002, 'brass', 0.0828, nb=1).rot('z', 9)
    dr = np.array([0.0265, 0.0265]) + np.array([np.cos(np.radians(205)), np.sin(np.radians(205))]) * 0.0207
    mot = (
        w.move(dr[0], dr[1], 0)
        + z([(0.0885, 0), (0.0885, 0.0135), (0.0895, 0.0145), (0.1040, 0.0145), (0.1050, 0.0135), (0.1050, 0)], 28, 'steel').move(
            dr[0], dr[1], 0
        )
        + cyl(0.0014, 0.012, 10, 0.0002, 'steel', 'z', (dr[0], dr[1], 0.086))
    )
    brd = pcb_board(0.030, 0.040, 0.0014, seed=41, dens=1.0).move(-0.018, -0.012, 0.0800)
    cov = (
        z([(0.0585, 0.0405), (0.0585, 0.0440), (0.1060, 0.0440), (0.1090, 0.0410), (0.1090, 0)], 48, 'plastic_black')
        + z([(0.1075, 0), (0.1075, 0.0398), (0.1050, 0.0420), (0.0590, 0.0420), (0.0585, 0.0405)], 48, 'plastic_black')
        + rbox(0.030, 0.018, 0.018, 0.003, 'plastic_grey', (-0.050, 0, 0.092), nb=1)
    )
    bo = M()
    for a in (45, 135, 225, 315):
        q = np.array([0.0485 * np.cos(np.radians(a)), 0.0485 * np.sin(np.radians(a))])
        cov = cov + cyl(0.0062, 0.0070, 16, 0.0010, 'plastic_black', 'z', (q[0], q[1], 0.0620))
        bo = bo + bolt(0.0055, 'steel_dark', l=0.018).at((q[0], q[1], 0.0655))
    valve = Node(
        'th_oct',
        'Octovalve',
        info='octovalve',
        view=[-32, 24, -34, 26],
        ch=[
            Node('oc_' + s, l, at(m), off=o, info=i, hid=h)
            for s, l, m, o, i, h in (
                ('seal', 'Port seal', seal, (0, 0, 0), 'oct_seal', 1),
                ('rot', 'Valve rotor', rt, (0, 0, 0.045), 'oct_rotor', 1),
                ('lid', 'Rotor lid and shaft', lid, (0, 0, 0.085), 'oct_lid', 1),
                ('gear', 'Reduction gears', gears, (0, 0, 0.130), 'oct_gears', 1),
                ('mot', 'Step motor', mot, (0, 0, 0.170), 'oct_motor', 1),
                ('brd', 'Position board', brd, (-0.075, 0, 0.130), 'oct_board', 1),
                ('cov', 'Valve housing', cov, (0, 0, 0.240), 'oct_cover', 0),
                ('bo', 'Four screws', bo, (0, 0, 0.320), 'bolts', 0),
            )
        ],
    )
    return [
        ('up', 'Coolant manifold', at(up), (0, 0, 0), 'man_coolant', 0),
        ('lo', 'Refrigerant manifold', at(lo), (0, 0, -0.110), 'man_refrigerant', 0),
        ('exv', 'Expansion valves', at(exv), (-0.095, 0, 0.050), 'man_exv', 0),
        ('oct', '', valve, (0, 0, 0.110), '', 0),
    ]


# ------------------------------------------------------------------ coolant pumps
def coolant_pump(xc, ys, zc, mv, rep):
    y0 = ys[0]
    at = lambda m: mv(m.move(xc, y0, zc))
    x = lambda p, n, m, cr=34: lathe(p, n, m, 'x', cr)
    vol = x(
        [
            (0.0050, 0.0340),
            (0.0050, 0.0360),
            (0.0220, 0.0360),
            (0.0280, 0.0300),
            (0.0340, 0.0140),
            (0.0560, 0.0125),
            (0.0560, 0.0095),
            (0.0330, 0.0095),
            (0.0265, 0.0275),
            (0.0210, 0.0325),
            (0.0050, 0.0325),
            (0.0050, 0.0340),
        ],
        40,
        'plastic_black',
    ) + cyl(0.0120, 0.034, 18, 0.001, 'plastic_black', 'z', (0.014, 0.024, 0.040), rin=0.0092)
    imp = x(
        [(0.0055, 0.0030), (0.0055, 0.0270), (0.0068, 0.0270), (0.0075, 0.0100), (0.0110, 0.0050), (0.0110, 0.0030), (0.0055, 0.0030)],
        36,
        'plastic_white',
    )
    for k in range(7):
        a = np.linspace(0, 1.15, 9)
        r = np.linspace(0.0085, 0.0268, 9)
        ln = LineString(np.c_[r * np.cos(a), r * np.sin(a)]).buffer(0.0008)
        v = extrude(ln, 0.0085, 0.0002, 'plastic_white', 0, nb=1)
        q = v.copy()
        q.V = np.c_[0.0066 + v.V[:, 2], v.V[:, 0], v.V[:, 1]]
        q.N = v.N[:, [2, 0, 1]]
        imp = imp + q.rot('x', 360 * k / 7)
    rot = x(
        [
            (-0.0360, 0.0022),
            (-0.0360, 0.0118),
            (-0.0350, 0.0125),
            (0.0010, 0.0125),
            (0.0020, 0.0100),
            (0.0056, 0.0100),
            (0.0056, 0.0022),
            (-0.0360, 0.0022),
        ],
        32,
        'magnet',
    )
    sh = cyl(0.0021, 0.0560, 12, 0.0004, 'steel', 'x', (-0.0120, 0, 0))
    can = x(
        [
            (0.0044, 0.0350),
            (0.0044, 0.0136),
            (-0.0385, 0.0136),
            (-0.0400, 0.0120),
            (-0.0400, 0),
            (-0.0392, 0),
            (-0.0392, 0.0118),
            (-0.0378, 0.0129),
            (0.0036, 0.0129),
            (0.0036, 0.0350),
            (0.0044, 0.0350),
        ],
        36,
        'plastic_grey',
    )
    st = Point(0, 0).buffer(0.0254, 32).difference(Point(0, 0).buffer(0.0218, 32))
    cu = M()
    for k in range(6):
        st = st.union(affinity.rotate(sbox(0.0142, -0.0030, 0.0230, 0.0030), 60 * k, origin=(0, 0)))
    a = extrude(st, 0.0220, 0.0002, 'lamination', -0.0300, nb=1)
    core = a.copy()
    core.V = np.c_[a.V[:, 2], a.V[:, 0], a.V[:, 1]]
    core.N = a.N[:, [2, 0, 1]]
    for k in range(6):
        cu = cu + rbox(0.0280, 0.0060, 0.0120, 0.0026, 'copper', (-0.0190, 0.0182, 0), nb=2).rot('x', 60 * k)
    brd = cyl(0.0230, 0.0016, 32, 0.0002, 'pcb', 'x', (-0.0428, 0, 0))
    for k in range(7):
        brd = brd + rbox(0.0022, 0.0060, 0.0050, 0.0004, 'chip', (-0.0445, 0.0145 * np.cos(k * 0.9), 0.0145 * np.sin(k * 0.9)), nb=1, n=1)
    cap = x(
        [
            (-0.0500, 0),
            (-0.0500, 0.0240),
            (-0.0460, 0.0280),
            (0.0040, 0.0280),
            (0.0048, 0.0360),
            (0.0048, 0.0266),
            (-0.0445, 0.0266),
            (-0.0480, 0.0230),
            (-0.0480, 0),
        ],
        40,
        'plastic_black',
    )
    orr = torus(0.0338, 0.0011, 40, 8, 'rubber', 'x', (0.0056, 0, 0))
    P = [
        ('vol', 'Pump housings', vol, (0.150, 0, 0), 'cp_housing', 0),
        ('imp', 'Impellers', imp, (0.098, 0, 0), 'cp_impeller', 1),
        ('rot', 'Rotor magnets and shafts', rot + sh, (0.052, 0, 0), 'cp_rotor', 1),
        ('or', 'O-rings', orr, (0.020, 0, 0), 'cp_oring', 1),
        ('can', 'Separating cans', can, (-0.018, 0, 0), 'cp_can', 1),
        ('st', 'Stators', core + cu, (-0.068, 0, 0), 'cp_stator', 1),
        ('brd', 'Motor boards', brd, (-0.112, 0, 0), 'cp_board', 1),
        ('cap', 'Motor caps', cap, (-0.160, 0, 0), 'cp_cap', 0),
    ]
    ch = []
    for s, l, m, o, i, h in P:
        n = Node('cp_' + s, l, at(m), off=o, info=i, hid=h)
        n.rep = rep
        ch.append(n)
    return ch


# ------------------------------------------------------------------ contactors
def contactors(x, y, zb, rep):
    z = lambda p, n, m, cr=34: lathe(p, n, m, 'z', cr)
    at = lambda m: m.move(x, y, zb)
    shell = (
        z([(-0.0020, 0.0268), (-0.0020, 0.0290), (0.0350, 0.0290), (0.0380, 0.0262), (0.0380, 0)], 36, 'plastic_black')
        + z([(0.0355, 0), (0.0355, 0.0250), (0.0330, 0.0268), (-0.0020, 0.0268)], 36, 'plastic_black')
        + rbox(0.034, 0.010, 0.0004, 0.0001, 'label', (0, -0.018, 0.0384), nb=1)
    )
    base = rbox(0.074, 0.064, 0.0060, 0.002, 'plastic_black', (0, 0, -0.0050), nb=1)
    ter = M()
    for s in (-1, 1):
        ter = (
            ter
            + bolt(0.0090, 'copper').at((s * 0.013, 0, 0.038))
            + cyl(0.0055, 0.0130, 20, 0.0006, 'copper', 'z', (s * 0.013, 0, 0.0320))
            + cyl(0.0068, 0.0016, 20, 0.0004, 'mach_al', 'z', (s * 0.013, 0, 0.0248))
        )
    br = rbox(0.040, 0.013, 0.0030, 0.0008, 'copper', (0, 0, 0.0205), nb=1)
    for s in (-1, 1):
        br = br + cyl(0.0062, 0.0012, 20, 0.0003, 'mach_al', 'z', (s * 0.013, 0, 0.0226))
    pl = (
        cyl(0.0052, 0.0120, 20, 0.0008, 'steel', 'z', (0, 0, 0.0050))
        + cyl(0.0016, 0.0200, 12, 0.0003, 'steel', 'z', (0, 0, 0.0170))
        + extrude(hexagon(0.0052), 0.0016, 0.0002, 'steel_dark', 0.0232, nb=1)
    )
    sp = coil_spring(0.0040, 0.0006, 0.0062, 4, 6, 14, 'steel').move(0, 0, 0.0125)
    coil = z(
        [
            (-0.0015, 0.0070),
            (-0.0015, 0.0200),
            (-0.0005, 0.0200),
            (-0.0005, 0.0105),
            (0.0110, 0.0105),
            (0.0110, 0.0200),
            (0.0122, 0.0200),
            (0.0122, 0.0070),
            (-0.0015, 0.0070),
        ],
        32,
        'plastic_white',
    )
    for i in range(5):
        coil = coil + torus(0.0188 - i * 0.0002, 0.0011, 40, 6, 'copper', 'z', (0, 0, 0.0006 + i * 0.0023))
    bus = sweep(
        fillet_path([(0.013, 0, 0.040), (0.013, -0.055, 0.040), (0.013, -0.075, 0.020), (0.013, -0.112, 0.020)], 0.010, 3),
        rrect(0.0030, 0.016, 0.0008, 1),
        'copper',
        fixed_up=(0, 0.3, 1),
        crease=30,
    )
    P = [
        ('sh', 'Sealed shells', shell, (0, 0, 0.150), 'ct_shell', 0),
        ('ter', 'Fixed contacts', ter, (0, 0, 0.105), 'ct_fixed', 0),
        ('br', 'Moving contact bars', br, (0, 0, 0.070), 'ct_moving', 1),
        ('sp', 'Springs', sp, (0, 0, 0.050), 'ct_spring', 1),
        ('pl', 'Plungers', pl, (0, 0, 0.026), 'ct_plunger', 1),
        ('co', 'Coils', coil, (0, 0, 0), 'ct_coil', 1),
        ('ba', 'Bases', base, (0, 0, -0.030), 'ct_base', 0),
        ('bus', 'Busbars', bus, (0, -0.060, 0.060), 'ct_bus', 0),
    ]
    ch = []
    for s, l, m, o, i, h in P:
        n = Node('ct_' + s, l, at(m), off=o, info=i, hid=h)
        n.rep = rep
        ch.append(n)
    return ch
