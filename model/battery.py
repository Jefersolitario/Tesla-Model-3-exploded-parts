"""Floor battery: shield, tray, four modules of cylindrical cells, busbars, lid, electronics box."""

import numpy as np
from geom import *
from tree import Node, refine
from driveunit import pcb_board
from shapely.geometry import Polygon, LineString, Point, box as sbox
from shapely.ops import unary_union
from shapely import affinity

Z0 = 0.130  # underside of the tray
CELL_R, CELL_H = 0.0105, 0.070
CZ = Z0 + 0.0165  # bottom of the cells
MODS = {'A': (0.1495, 82), 'B': (0.4485, 76)}  # centre y, cells per row
PIT, GAP = 0.0415, 0.0225  # pair pitch; spacing across a cooling ribbon
ROWS = {
    82: [83, 82, 82, 82, 82, 82, 82, 82, 82, 82, 82, 82, 83, 82],
    76: [76, 75, 76, 75, 76, 75, 76, 76, 76, 75, 76, 75, 76, 75],
}  # 25 x 46 = 1,150 and 23 x 46 = 1,058 cells
X_REAR = -0.905
OUT = Polygon(
    [
        (-1.015, 0.600),
        (-0.975, 0.662),
        (0.845, 0.662),
        (0.992, 0.530),
        (1.005, 0.480),
        (1.005, -0.480),
        (0.992, -0.530),
        (0.845, -0.662),
        (-0.975, -0.662),
        (-1.015, -0.600),
    ]
)
OUT = OUT.buffer(0.012, quad_segs=5).buffer(-0.024, quad_segs=5).buffer(0.012, quad_segs=5)


def cell_lo():
    """light cell for the packed arrays"""
    r, h = CELL_R, CELL_H
    return lathe(
        [(0, r), (h - 0.0030, r), (h, r - 0.0016), (h - 0.0004, 0.0054), (h + 0.0010, 0.0046), (h + 0.0010, 0)],
        9,
        ['cell_wrap', 'cell_can', 'cell_can', 'cell_can', 'cell_can'],
        'z',
        50,
    )


def cell_parts():
    """one cell taken apart, detailed. origin at the bottom centre"""
    r, h = CELL_R, CELL_H
    t = 0.00025
    can = lathe(
        [(h - 0.0035, r - t), (h - 0.0060, r - t), (h - 0.0070, r - 0.0014 - t), (h - 0.0080, r - t), (t, r - t), (t, 0)][::-1],
        48,
        'cell_can',
        'z',
        40,
    ).flip() + lathe(
        [
            (0, 0),
            (0, r - 0.0010),
            (0.0010, r),
            (h - 0.0082, r),
            (h - 0.0070, r - 0.0014),
            (h - 0.0058, r),
            (h - 0.0035, r),
            (h - 0.0035, r - t),
        ],
        48,
        'cell_can',
        'z',
        40,
    )
    wrap = lathe(
        [(0.0012, r + 0.00005), (0.0012, r + 0.00016), (h - 0.0090, r + 0.00016), (h - 0.0090, r + 0.00005)], 48, 'cell_wrap', 'z', 30
    )

    # jelly roll: a real spiral, with the outer turn peeling off
    def spiral(r0, r1, turns, z0, z1, mat, off, tail=0.0, th=0.00016, n=26):
        a = np.linspace(0, 2 * np.pi * turns, int(turns * n))
        rr = r0 + (r1 - r0) * a / a[-1] + off
        P = np.stack([rr * np.cos(a), rr * np.sin(a)], 1)
        if tail > 0:
            t0 = nrm(P[-1] - P[-2])
            n0 = np.array([t0[1], -t0[0]])
            k = 22
            s = np.linspace(0, 1, k)[1:]
            P = np.vstack([P, P[-1] + t0 * (tail * s)[:, None] + n0 * (tail * 0.30 * s**1.6)[:, None]])
        tn = nrm(np.gradient(P, axis=0))
        nn = np.stack([tn[:, 1], -tn[:, 0]], 1)
        m = len(P)
        o = M()
        for sg in (1, -1):
            q = P + nn * th / 2 * sg
            V = np.vstack([np.c_[q, np.full(m, z0)], np.c_[q, np.full(m, z1)]])
            N = np.vstack([np.c_[nn * sg, np.zeros(m)]] * 2)
            i = np.arange(m - 1)
            T = np.vstack([np.c_[i, i + 1, i + m], np.c_[i + 1, i + 1 + m, i + m]])
            if sg < 0:
                T = T[:, ::-1]
            fn = np.cross(V[T[0, 1]] - V[T[0, 0]], V[T[0, 2]] - V[T[0, 0]])
            if fn @ N[T[0, 0]] < 0:
                T = T[:, ::-1]
            o = o + M(V, N, T, mat)
        q1 = P + nn * th / 2
        q2 = P - nn * th / 2
        for z, s in ((z1, 1), (z0, -1)):
            V = np.vstack([np.c_[q1, np.full(m, z)], np.c_[q2, np.full(m, z)]])
            i = np.arange(m - 1)
            T = np.vstack([np.c_[i, i + m, i + 1], np.c_[i + 1, i + m, i + 1 + m]])
            fn = np.cross(V[T[0, 1]] - V[T[0, 0]], V[T[0, 2]] - V[T[0, 0]])
            if fn[2] * s < 0:
                T = T[:, ::-1]
            o = o + M(V, np.tile([0, 0, s], (2 * m, 1)).astype(float), T, mat)
        return o

    p = (0.0098 - 0.0022) / 11
    roll = (
        spiral(0.0022, 0.0098, 11, 0.0035, h - 0.0100, 'copper', 0, 0.052)
        + spiral(0.0022, 0.0098, 11, 0.0030, h - 0.0095, 'foam', p * 0.27, 0.040)
        + spiral(0.0022, 0.0098, 11, 0.0040, h - 0.0105, 'mach_al', p * 0.52, 0.030)
        + spiral(0.0022, 0.0098, 11, 0.0030, h - 0.0095, 'foam', p * 0.78, 0.018)
    )
    roll = roll + sweep(
        np.array([(0.004, 0, h - 0.012), (0.004, 0, h - 0.006), (0.002, 0, h - 0.003)]),
        rrect(0.0003, 0.003, 0.0001, 1),
        'mach_al',
        fixed_up=(1, 0, 0),
    )
    cap = lathe(
        [
            (h - 0.0052, 0),
            (h - 0.0052, 0.0076),
            (h - 0.0046, 0.0080),
            (h - 0.0036, 0.0080),
            (h - 0.0032, 0.0050),
            (h - 0.0012, 0.0046),
            (h - 0.0008, 0.0040),
            (h - 0.0008, 0),
        ],
        40,
        'cell_can',
        'z',
        34,
    )
    for k in range(3):
        cap = cap + rbox(0.0022, 0.0012, 0.0004, 0.0001, 'chip', (0.0062, 0, h - 0.0034), nb=1, n=1).rot('z', 120 * k)
    gask = lathe(
        [
            (h - 0.0056, 0.0080),
            (h - 0.0056, 0.0096),
            (h - 0.0026, 0.0098),
            (h - 0.0026, 0.0088),
            (h - 0.0044, 0.0082),
            (h - 0.0056, 0.0080),
        ],
        40,
        'hose',
        'z',
        34,
    )
    return can, wrap, roll, cap, gask


def grid(n):
    """cell centres of a module relative to its own origin (rear end, centre line): seven pairs of rows, a ribbon inside each pair"""
    P = []
    for r, k in enumerate(ROWS[n]):
        y = -(6 * PIT + GAP) / 2 + (r // 2) * PIT + (r % 2) * GAP
        for i in range(k):
            P.append((X_REAR + 0.0125 + i * 0.0222 + (r % 2) * 0.0111, y))
    return np.array(P)


def ribbons(n):
    """seven flat aluminium ribbons, each snaking between two rows of cells"""
    o = M()
    L = X_REAR + 0.0125
    x = np.linspace(L - 0.012, L + (n - 1) * 0.0222 + 0.024, n * 4 + 5)
    sec = np.array([(0.0305, -0.0007), (0.0305, 0.0007), (-0.0305, 0.0007), (-0.0305, -0.0007)])
    for k in range(7):
        y = -(6 * PIT + GAP) / 2 + k * PIT + GAP / 2 + 0.0011 * np.cos(2 * np.pi * (x - L) / 0.0222)
        o = o + sweep(np.stack([x, y, np.full(len(x), CZ + 0.0350)], 1), sec, 'mach_al', fixed_up=(0, 0, 1), crease=30)
    return o


def collector(n):
    """aluminium current collectors: strips over the cell rows with cut-outs at every terminal"""
    o = M()
    L = X_REAR + 0.0125
    z = CZ + CELL_H + 0.0024
    G = grid(n)
    k = 25 if n == 82 else 23
    W = n * 0.0222 + 0.008
    for s in range((k + 1) // 2):  # one strip for every two bricks
        x0 = L - 0.0111 + s * 2 * W / k
        x1 = min(x0 + 2 * W / k, L - 0.0111 + W)
        if x1 - x0 < 0.03:
            continue
        p = sbox(x0 + 0.0014, -0.1420, x1 - 0.0014, 0.1420)
        q = G[(G[:, 0] > x0 - 0.01) & (G[:, 0] < x1 + 0.01)]
        p = p.difference(unary_union([Point(*c).buffer(0.0068, 2) for c in q]))
        for g in (p.geoms if hasattr(p, 'geoms') else [p]):
            if g.area > 1e-5:
                a, c, _ = extrude(g, 0.0007, 0, 'mach_al', z, split=True)
                o = o + a + c
    return o


def module(tag, y0, n, label, side):
    """one battery module as nodes"""
    G = grid(n)
    L = X_REAR
    W = n * 0.0222 + 0.024
    xc = L + W / 2
    zt = CZ + CELL_H
    cells = Node(
        tag + '_cells', '%s cells' % format(len(G), ','), cell_lo(), off=(0, 0, 0), info='cells', hid=1, rep=[(x, y + y0, CZ) for x, y in G]
    )
    rb = Node(tag + '_rib', 'Cooling ribbons', ribbons(n).move(0, y0, 0), off=(0, 0, 0.150), info='ribbons', hid=1)
    co = Node(tag + '_col', 'Current collectors', collector(n).move(0, y0, 0), off=(0, 0, 0.285), info='collectors', hid=1)
    # cover: moulded lid with pockets
    cv = extrude(rrect(W - 0.004, 0.2920, 0.008, 3), 0.0032, 0.0010, 'plastic_grey', zt + 0.0040, nb=1).move(xc, y0, 0)
    for k in range(7):
        cv = cv + rbox(W - 0.06, 0.019, 0.0030, 0.0014, 'plastic_grey', (xc, y0 - 0.1245 + k * PIT, zt + 0.0080), nb=1)
    cv = cv + rbox(0.070, 0.034, 0.0004, 0.0001, 'label', (L + 0.20, y0 - 0.022, zt + 0.0098), nb=1)
    cover = Node(tag + '_cov', 'Module cover', cv, off=(0, 0, 0.400), info='module_cover')
    # frame: side plates and base
    fr = (
        rbox(W, 0.0026, CELL_H + 0.008, 0.0010, 'resin', (xc, y0 - 0.1478, CZ + 0.036), nb=1)
        + rbox(W, 0.0026, CELL_H + 0.008, 0.0010, 'resin', (xc, y0 + 0.1478, CZ + 0.036), nb=1)
        + rbox(W, 0.2955, 0.0040, 0.0010, 'resin', (xc, y0, CZ - 0.0026), nb=1)
    )
    fr = (
        fr
        + rbox(0.0022, 0.2955, CELL_H + 0.008, 0.0008, 'resin', (L - 0.0005, y0, CZ + 0.036), nb=1)
        + rbox(0.0022, 0.2955, CELL_H + 0.008, 0.0008, 'resin', (L + W - 0.0005, y0, CZ + 0.036), nb=1)
    )
    fr = Node(tag + '_fr', 'Module frame', fr, off=(0, 0, -0.0), info='module_frame')
    # manifolds at the ends
    mf = M()
    for x, s in ((L - 0.0060, -1), (L + W + 0.0050, 1)):
        mf = mf + rbox(0.0170, 0.2900, 0.0620, 0.0050, 'plastic_black', (x, y0, CZ + 0.0350), nb=1)
        for k in range(7):
            mf = mf + rbox(0.0040, 0.0050, 0.0560, 0.0010, 'plastic_grey', (x + s * 0.0095, y0 - 0.1245 + k * PIT, CZ + 0.035), nb=1, n=1)
        mf = mf + cyl(0.0085, 0.030, 18, 0.001, 'plastic_black', 'x', (x + s * 0.018, y0 + 0.090, CZ + 0.020), rin=0.0062)
    man = Node(tag + '_man', 'Coolant manifolds', mf, off=(0, 0, 0.150), info='manifolds')
    bm = (
        pcb_board(0.150, 0.046, 0.0016, seed=5, dens=2.2, conn=False)
        .xf(np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float))
        .move(L + W + 0.0150, y0, CZ + 0.034)
    )
    mon = Node(tag + '_mon', 'Cell monitoring board', bm, off=(0.16, 0, 0.060), info='cell_monitor')
    ch = [cells, rb, co, cover, fr, man, mon]
    if tag == 'mA':
        can, wrap, roll, cap, gask = cell_parts()
        p = (L + W + 0.20, y0 + 0.09, CZ)
        ch.append(
            Node(
                'cell',
                'One cell, up close',
                info='one_cell',
                off=(0, 0, 0.20),
                view=[-38, 20],
                hid=2,
                ch=[
                    Node('cell_can', 'Steel can', can.at(p), off=(0, 0, 0), info='cell_can'),
                    Node('cell_wrap', 'Insulating sleeve', wrap.at(p), off=(0.034, 0, 0), info='cell_sleeve'),
                    Node('cell_roll', 'Jelly roll', roll.at(p), off=(0, 0, 0.078), info='jelly_roll'),
                    Node('cell_gask', 'Gasket', gask.at(p), off=(0, 0, 0.092), info='cell_gasket'),
                    Node('cell_cap', 'Positive cap and vent', cap.at(p), off=(0, 0, 0.108), info='cell_cap'),
                ],
            )
        )
    return Node(tag, label, info='module', off=(0, 0, 0.30), ch=ch)


def tray():
    z = Z0
    o = extrude(OUT, 0.0040, 0.0010, 'alu_sheet', z, nb=1)
    rim_ = OUT.difference(OUT.buffer(-0.050, join_style=1))
    # side rails as multi-chamber extrusions
    o = refine(o, 0.16)
    wall = OUT.difference(OUT.buffer(-0.0045))
    inn = OUT.buffer(-0.0500, join_style=1)
    wall2 = inn.buffer(0.0040, join_style=1).difference(inn)
    o = (
        o
        + extrude(wall, 0.094, 0.0010, 'alu_sheet', z + 0.003, nb=1)
        + extrude(wall2, 0.094, 0.0010, 'alu_sheet', z + 0.003, nb=1)
        + extrude(rim_, 0.0045, 0.0012, 'mach_al', z + 0.0940, nb=1)
        + extrude(rim_, 0.0030, 0.0008, 'alu_sheet', z + 0.046, nb=1)
    )
    for y in (0, 0.2990, -0.2990):
        L0, L1 = -0.962, (0.950 if y == 0 else 0.945 if abs(y) < 0.3 else 0.7)
        b = Polygon([(-0.0055, 0), (0.0055, 0), (0.0055, 0.078), (-0.0055, 0.078)])
        o = o + rbox(L1 - L0, 0.0100, 0.078, 0.0016, 'alu_sheet', ((L0 + L1) / 2, y, z + 0.043), nb=1)
    # mounting lugs along the sills
    for x in np.linspace(-0.86, 0.66, 7):
        for s in (1, -1):
            o = (
                o
                + rbox(0.050, 0.034, 0.016, 0.004, 'alu_sheet', (x, s * 0.672, z + 0.088), nb=1)
                + cyl(0.0115, 0.020, 20, 0.0015, 'steel', 'z', (x, s * 0.676, z + 0.089), rin=0.0065)
            )
    # coolant ports
    for y in (-0.090, -0.150):
        o = o + cyl(0.0110, 0.050, 22, 0.0015, 'mach_al', 'x', (1.026, y, z + 0.048), rin=0.0085)
    return o


def shield():
    z = Z0 - 0.0110
    p = OUT.buffer(-0.006)
    o = refine(extrude(p, 0.0032, 0.0010, 'alu_sheet', z, nb=1), 0.16)
    for k in range(9):
        o = o + rbox(1.60 if abs(k - 4) < 3 else 1.40, 0.030, 0.0030, 0.0014, 'alu_sheet', (-0.09, -0.52 + 0.13 * k, z - 0.0012), nb=1)
    ex = p.buffer(-0.020).exterior
    b = bolt(0.007, 'steel_dark').xf(np.diag([1, -1, -1.0]))
    for i in range(28):
        q = ex.interpolate(i / 28, normalized=True)
        o = o + b.at((q.x, q.y, z))
    return o


def lid():
    z = Z0 + 0.1000
    o = refine(extrude(OUT, 0.0016, 0.0004, 'ecoat', z, nb=1), 0.12)
    inn = OUT.buffer(-0.055)
    o = o + refine(extrude(inn, 0.0060, 0.0050, 'ecoat', z + 0.0008, nb=2), 0.12)
    for y in (-0.4485, -0.1495, 0.1495, 0.4485):
        L1 = 0.90 if abs(y) < 0.3 else 0.76
        for d in (-0.082, 0, 0.082):
            o = o + rbox(L1 + 0.58, 0.026, 0.0050, 0.0024, 'ecoat', ((L1 - 0.58) / 2, y + d, z + 0.0082), nb=1)
    ex = OUT.buffer(-0.014).exterior
    b = bolt(0.0060, 'steel')
    for i in range(44):
        q = ex.interpolate(i / 44, normalized=True)
        o = o + b.at((q.x, q.y, z + 0.0016))
    o = (
        o
        + rbox(0.16, 0.09, 0.0004, 0.0001, 'label', (0.38, -0.442, z + 0.0110), nb=1)
        + rbox(0.15, 0.012, 0.0005, 0.0001, 'amber', (0.38, -0.406, z + 0.0112), nb=1)
    )
    return o


def pack_bus():
    """flexible links between modules at the front, covered in orange, and the risers at the back"""
    z = CZ + CELL_H + 0.010
    o = M()

    def flat(P, w=0.020, t=0.0030, m='copper'):
        return sweep(fillet_path(P, 0.020, 4), rrect(t, w, 0.0010, 1), m, fixed_up=(0, 0, 1), crease=30)

    xf = X_REAR + 82 * 0.0222 + 0.030
    xo = X_REAR + 76 * 0.0222 + 0.030
    for s in (1, -1):
        o = o + flat(
            [(xo - 0.020, s * 0.3600, z), (xo + 0.030, s * 0.3600, z), (xo + 0.030, s * 0.2600, z), (xo - 0.020, s * 0.2600, z)],
            m='hv_orange',
        )
    o = o + flat([(xf - 0.022, 0.0650, z), (xf + 0.012, 0.0650, z), (xf + 0.012, -0.0650, z), (xf - 0.022, -0.0650, z)], m='hv_orange')
    for s in (1, -1):
        o = o + flat(
            [
                (X_REAR + 0.010, s * 0.3350, z),
                (X_REAR - 0.034, s * 0.3350, z),
                (X_REAR - 0.034, s * 0.2150, z),
                (X_REAR - 0.034, s * 0.2150, z + 0.030),
            ],
            m='hv_orange',
        )
        for x, y in ((xo - 0.014, 0.3600), (xo - 0.014, 0.2600), (xf - 0.016, 0.0650), (X_REAR + 0.004, 0.3350)):
            o = o + bolt(0.0060, 'steel').at((x, s * y, z + 0.0015)) + rbox(0.024, 0.024, 0.0034, 0.0008, 'copper', (x, s * y, z), nb=1)
    return o


def penthouse():
    """electronics box under the rear seat: charger/DC-DC, contactors, fuse, battery controller"""
    x0, x1, yw, z = -1.000, -0.690, 0.465, Z0 + 0.1090
    cx = (x0 + x1) / 2
    W = x1 - x0
    H = 0.084
    base = Polygon(rrect(W, 2 * yw, 0.022, 5, cx, 0))
    inn = base.buffer(-0.0040)
    bx = (
        extrude(base, 0.0050, 0.0010, 'cast_al', z, nb=1)
        + extrude(base.difference(inn), 0.036, 0.0010, 'cast_al', z + 0.003, nb=1)
        + extrude(base.buffer(0.009).difference(inn), 0.0045, 0.0010, 'mach_al', z + 0.035, nb=1)
    )
    for i in range(16):
        bx = bx + rbox(0.006, 0.0040, 0.030, 0.0010, 'cast_al', (x1 + 0.002, -yw + 0.05 + i * (2 * yw - 0.1) / 15, z + 0.018), nb=1)

    # connectors: orange to the motors and the charge port
    def hv(x, y, d):
        return (
            rbox(0.030, 0.066, 0.034, 0.006, 'hv_orange', (x, y, z + 0.020), nb=1)
            + rbox(0.010, 0.076, 0.040, 0.004, 'plastic_black', (x - d * 0.016, y, z + 0.020), nb=1)
            + cyl(0.0085, 0.040, 18, 0.001, 'hv_orange', 'x', (x + d * 0.030, y - 0.016, z + 0.020))
            + cyl(0.0085, 0.040, 18, 0.001, 'hv_orange', 'x', (x + d * 0.030, y + 0.016, z + 0.020))
        )

    con = (
        hv(x0 - 0.012, 0.10, -1)
        + hv(x0 - 0.012, -0.12, -1)
        + hv(x1 + 0.012, -0.30, 1)
        + rbox(0.028, 0.070, 0.024, 0.004, 'plastic_black', (x1 + 0.014, 0.26, z + 0.018), nb=1)
        + rbox(0.028, 0.046, 0.024, 0.004, 'plastic_black', (x1 + 0.014, 0.34, z + 0.018), nb=1)
    )
    base_n = Node('ph_base', 'Box and connectors', bx + con, off=(0, 0, 0), info='ph_base')
    # power conversion board with magnetics
    pb = pcb_board(0.262, 0.500, 0.0024, seed=11, dens=0.75).move(cx - 0.004, 0.165, z + 0.0110)
    zb = z + 0.0134
    for i in range(3):
        c = (cx - 0.060 + 0.001, 0.010 + 0.0 + 0.085 * i + 0.04, zb)
        pb = (
            pb
            + rbox(0.046, 0.042, 0.030, 0.004, 'ecoat', (c[0], c[1], zb + 0.016), nb=1)
            + cyl(0.0150, 0.026, 24, 0.003, 'copper', 'x', (c[0] + 0.036, c[1], zb + 0.017))
            + rbox(0.022, 0.034, 0.032, 0.003, 'ecoat', (c[0] + 0.058, c[1], zb + 0.017), nb=1)
        )
    for i in range(8):
        pb = (
            pb
            + cyl(0.0110, 0.034, 22, 0.0016, 'chip', 'z', (cx + 0.085, 0.000 + i * 0.0265 - 0.02, zb + 0.017))
            + cyl(0.0088, 0.0006, 18, 0, 'mach_al', 'z', (cx + 0.085, i * 0.0265 - 0.02, zb + 0.0343))
        )
    pcs = Node('ph_pcs', 'Charger and DC-DC converter', pb, off=(0, 0.0, 0.22), info='pcs')

    # contactors, shunt, pyro fuse
    def contactor(x, y):
        return (
            cyl(0.0290, 0.040, 32, 0.003, 'plastic_black', 'z', (x, y, zb + 0.018))
            + rbox(0.074, 0.064, 0.010, 0.003, 'plastic_black', (x, y, zb + 0.003), nb=1)
            + bolt(0.0090, 'copper').at((x - 0.013, y, zb + 0.038))
            + bolt(0.0090, 'copper').at((x + 0.013, y, zb + 0.038))
            + rbox(0.034, 0.010, 0.0004, 0.0001, 'label', (x, y - 0.018, zb + 0.0384), nb=1)
        )

    ct = contactor(cx - 0.060, -0.150) + contactor(cx + 0.040, -0.150)
    for x in (cx - 0.060, cx + 0.040):
        ct = ct + sweep(
            fillet_path(
                [
                    (x + 0.013, -0.150, zb + 0.040),
                    (x + 0.013, -0.205, zb + 0.040),
                    (x + 0.013, -0.225, zb + 0.020),
                    (x + 0.013, -0.262, zb + 0.020),
                ],
                0.010,
                3,
            ),
            rrect(0.0030, 0.016, 0.0008, 1),
            'copper',
            fixed_up=(0, 0.3, 1),
            crease=30,
        )
    fuse = (
        lathe(
            [(-0.026, 0), (-0.026, 0.0160), (-0.022, 0.0185), (0.022, 0.0185), (0.026, 0.0160), (0.026, 0)],
            28,
            'insulation',
            'y',
            34,
            c=(cx + 0.080, -0.330, zb + 0.022),
        )
        + rbox(0.020, 0.100, 0.0040, 0.001, 'copper', (cx + 0.080, -0.330, zb + 0.022), nb=1)
        + cyl(0.0080, 0.026, 18, 0.001, 'amber', 'z', (cx + 0.080, -0.330, zb + 0.046))
        + bolt(0.0070, 'steel').at((cx + 0.080, -0.290, zb + 0.024))
        + bolt(0.0070, 'steel').at((cx + 0.080, -0.370, zb + 0.024))
    )
    import deep_cool as DC

    cont = Node(
        'ph_cont',
        'Contactors',
        off=(0, -0.0, 0.26),
        info='contactors',
        ch=DC.contactors(cx - 0.060, -0.150, zb, [(0.0, 0.0, 0.0), (0.100, 0.0, 0.0)]),
        view=[-60, 18, -52, 20],
    )
    fz = Node('ph_fuse', 'Pyro fuse', fuse, off=(0.10, -0.10, 0.22), info='pyro_fuse')
    bms = Node(
        'ph_bms',
        'Battery controller',
        pcb_board(0.120, 0.150, 0.0016, seed=21, dens=1.6).move(cx - 0.070, -0.350, z + 0.0110),
        off=(-0.10, -0.10, 0.22),
        info='bms',
    )
    cv = extrude(base.buffer(0.009), 0.0030, 0.0008, 'ecoat', z + 0.0395, nb=1) + refine(
        extrude(base.buffer(-0.004), 0.0400, 0.0120, 'ecoat', z + 0.0410, nb=3), 0.10
    )
    for i in range(7):
        cv = cv + rbox(W - 0.07, 0.030, 0.0040, 0.0018, 'ecoat', (cx, -0.36 + 0.12 * i, z + 0.0818), nb=1)
    ex = base.buffer(0.003).exterior
    for i in range(20):
        q = ex.interpolate(i / 20, normalized=True)
        cv = cv + bolt(0.0050, 'steel').at((q.x, q.y, z + 0.0425))
    cover = Node('ph_cov', 'Cover', cv, off=(0, 0, 0.44), info='ph_cover')
    return Node('ph', 'Power electronics box', info='penthouse', off=(0, 0, 0.98), ch=[cover, pcs, cont, fz, bms, base_n])


def battery():
    A = module('mA', MODS['A'][0], 82, 'Battery module, inner left', 1)
    B = module('mB', MODS['B'][0], 76, 'Battery module, outer left', 1)
    A2 = Node(
        'mC', 'Battery module, inner right', info='module', off=(0, 0, 0.30), ch=[c.mirrored('mA_', 'mC_') for c in A.ch if c.id != 'cell']
    )
    B2 = Node('mD', 'Battery module, outer right', info='module', off=(0, 0, 0.30), ch=[c.mirrored('mB_', 'mD_') for c in B.ch])
    return Node(
        'batt',
        'Battery pack',
        info='battery',
        ch=[
            Node('bt_shield', 'Underbody shield', shield(), off=(0, 0, -0.02), info='shield'),
            Node('bt_tray', 'Battery tray', tray(), off=(0, 0, 0.12), info='tray'),
            A,
            B,
            A2,
            B2,
            Node('bt_bus', 'Module busbars', pack_bus(), off=(0, 0, 0.46), info='pack_bus'),
            Node('bt_lid', 'Battery lid', lid(), off=(0, 0, 0.70), info='batt_lid'),
            penthouse(),
        ],
    )
