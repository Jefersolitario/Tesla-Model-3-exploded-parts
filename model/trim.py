"""Lamps, grille, mirrors, wipers, cowl, closures, liners and other exterior pieces."""

import numpy as np
import surf as S
from geom import *
from panels import *
import exterior as X
from exterior import T30, T45, FR, RE, SIDE, TOP, DEG, fr, re, side, top, HEAD_UV, BAR_UV, HOOD, SB, RB, _ys
import structure as ST
from tree import Node, refine
from shapely.geometry import Polygon, LineString, Point, box as sbox
from shapely.ops import unary_union
from shapely import affinity

K = DEG * 0.8


def bucket(poly, chart, d0, d1, mat='plastic_black', sym=False, back=True, bm=None, f=S.F_low):
    """open-fronted box behind an outline: side walls plus a back wall"""
    uv, P, N, T, loops = mesh2(poly, 0.05, 0.034, (), chart, f, -d0, 7, 0.01, 4)
    Q = chart.lift(uv, f, -d1)
    NQ = S.normal(Q, f)
    o = M(Q, NQ, T, bm or mat) if back else M()
    for lp in loops:
        e, s1, both = edge_dirs(P, N, lp, sym)
        k = len(lp)
        i = np.arange(k)[~s1]
        j = (i + 1) % k
        V = np.vstack([P[lp], Q[lp]])
        n = -nrm(np.where(np.linalg.norm(e, axis=1, keepdims=True) > 1e-6, e, N[lp]))
        TT = np.vstack([np.c_[i, i + k, j], np.c_[j, i + k, j + k]])
        fn = np.cross(V[TT[:, 1]] - V[TT[:, 0]], V[TT[:, 2]] - V[TT[:, 0]])
        nn = np.vstack([n, n])
        if (fn * nn[TT[:, 0]]).sum() < 0:
            TT = TT[:, ::-1]
        o = o + M(V, nn, TT, mat) + M(V - nn * 0.002, -nn, TT[:, ::-1], mat)
    return o


def on_skin(chart, uv, off, f=S.F_low):
    P = chart.lift(np.array([uv], float), f, off)[0]
    return P, S.normal(P[None], f)[0]


def headlamp():
    h = HEAD_UV.buffer(-0.0022)
    house = bucket(h, FR, 0.0035, 0.058, 'plastic_black', bm='gloss_black')
    back = M()
    # rear casing with cooling fins
    ph = [27, 34, 41, 48, 55, 62]
    P = np.array([on_skin(FR, (p * K, np.interp(p, [20, 45, 68], [0.603, 0.604, 0.640])), -0.085)[0] for p in ph])
    back = back + tube(P, 0.030, 14, 'plastic_black', n=30, scale=np.interp(np.linspace(0, 1, 30), [0, 0.4, 0.8, 1], [0.35, 1.0, 1.0, 0.5]))
    for t in np.linspace(0.30, 0.80, 10):
        q = P[0] * (1 - t) + P[-1] * t
        q = np.array([np.interp(t, np.linspace(0, 1, 6), P[:, k]) for k in range(3)])
        back = back + rbox(0.050, 0.0030, 0.062, 0.001, 'mach_al', q + [-0.030, 0, 0], nb=1)
    # light guide along the upper edge
    pt = np.linspace(23, 66, 40)
    top_ = np.c_[pt * K, np.interp(pt, X._ht[::-1][:, 0], X._ht[::-1][:, 1]) - 0.0085]
    g = LineString(top_).buffer(0.0026, quad_segs=3)
    g = g.intersection(h.buffer(-0.0014))
    drl = panel(g, FR, S.F_low, off=-0.0085, t=0.008, r=0.0008, gap=0, sym=False, mat='led_white', inner=None)
    # three projector modules
    mod = M()
    for p, w in ((35.0, 0.043), (43.5, 0.046), (52.0, 0.043)):
        z = float(np.interp(p, [30, 45, 60], [0.5985, 0.6005, 0.6060]))
        c, n = on_skin(FR, (p * K, z), -0.024)
        d = nrm(np.array([1.0, 0.22 if p > 50 else 0.10, -0.02]))
        y = nrm(np.cross([0, 0, 1.0], d))
        R = np.stack([y, np.cross(d, y), d], 1)
        bz = extrude(
            Polygon(rrect(w, 0.030, 0.008, 4)).difference(Polygon(rrect(w - 0.007, 0.023, 0.006, 4))), 0.018, 0.0012, 'mirror', -0.012, nb=2
        )
        ln = sd_box((0, 0, -0.004), (w / 2 - 0.0036, 0.0112, 0.010), 0.0065).mesh(0.0022, 'gloss_black', target=700)
        led = M()
        for i in range(4):
            led = led + rbox(
                (w - 0.012) / 4 - 0.0014,
                0.0130,
                0.0012,
                0.0005,
                'led_white',
                (-(w - 0.012) / 2 + (i + 0.5) * (w - 0.012) / 4, 0, 0.0062),
                nb=1,
                n=2,
            )
        mod = mod + (bz + ln + led + rbox(w * 0.8, 0.026, 0.040, 0.004, 'mach_al', (0, 0, -0.034), nb=1)).xf(R, c)
    # turn signal strip
    pt = np.linspace(57, 65.0, 12)
    low = np.c_[pt * K, np.interp(pt, X._hb[:, 0], X._hb[:, 1]) + 0.010]
    amb = panel(
        LineString(low).buffer(0.0030, quad_segs=3).intersection(h.buffer(-0.002)),
        FR,
        S.F_low,
        off=-0.012,
        t=0.006,
        r=0.0008,
        gap=0,
        sym=False,
        mat='amber',
        inner=None,
    )
    return house, back, drl + amb, mod


def front_bar():
    g = BAR_UV.buffer(-0.0030, join_style=2).union(sbox(0, 0.6018, 0.02, 0.6082)).intersection(sbox(0, 0, 5, 5))
    return panel(biggest(g), FR, S.F_low, off=-0.0070, t=0.006, r=0.0007, gap=0, sym=True, mat='led_white', inner=None) + bucket(
        BAR_UV.buffer(-0.0008).union(sbox(0, 0.5995, 0.02, 0.6105)).intersection(sbox(0, 0, 5, 5)),
        FR,
        0.0035,
        0.022,
        'gloss_black',
        sym=True,
    )


def tail_lamp(P):
    t = P['_tail']
    inn = t.buffer(-0.0024).union(sbox(0, 0.9005, 0.02, 0.9415)).intersection(sbox(0, 0, 5, 5))
    inn = biggest(inn)
    house = bucket(inn, RE, 0.0035, 0.040, 'plastic_black', sym=True, bm='gloss_black')
    a = np.linspace(0, 66.0, 70)
    zc = np.interp(a, [0, 60, 66], [0.921, 0.921, 0.917])
    led = M()
    for dz, hh in ((0.0135, 0.0024), (-0.0135, 0.0024)):
        q = (
            LineString(np.c_[a * K, zc + dz * np.interp(a, [0, 58, 66], [1, 1, 0.35])])
            .buffer(hh, quad_segs=3)
            .intersection(sbox(0, 0, 5, 5))
        )
        led = led + panel(biggest(q), RE, S.F_low, off=-0.0095, t=0.007, r=0.0007, gap=0, sym=True, mat='led_red', inner=None)
    # fine vertical segments between the two lines
    seg = M()
    for p in np.arange(1.6, 60, 1.62):
        q = Polygon(
            [((p - 0.42) * K, 0.9130), ((p + 0.42) * K, 0.9130), ((p + 0.42) * K + 0.0035, 0.9290), ((p - 0.42) * K + 0.0035, 0.9290)]
        )
        c, n = on_skin(RE, ((p + 0.1) * K, 0.921), -0.016)
        y = nrm(np.cross([0, 0, 1.0], n))
        R = np.stack([y, np.cross(n, y), n], 1)
        seg = seg + rbox(0.0090, 0.0150, 0.0030, 0.0008, 'led_red', (0, 0, 0), nb=1, n=1).xf(R, c)
    return house, led + seg


def grille(P):
    g = P['_gr']
    ex = lambda q: biggest(q.union(affinity.scale(q, -1, 1, origin=(0, 0))).buffer(1e-4))
    full = ex(g)
    half = sbox(0, 0, 3, 2)
    ring = full.buffer(-0.0015).difference(full.buffer(-0.0100)).intersection(half)
    bez = panel(biggest(ring), FR, S.F_low, off=-0.006, t=0.012, r=0.0018, gap=0, sym=True, mat='gloss_black', inner=None)
    wall = bucket(biggest(full.buffer(-0.002).intersection(half)), FR, 0.004, 0.095, 'plastic_black', sym=True, back=False)
    # air guides: everything beside the radiator is closed off, so no daylight shows between the slats
    side = biggest(full.buffer(-0.003).intersection(sbox(15.0 * K, 0, 60 * K, 2)))
    uv, Pg, Ng, Tg, _ = mesh2(side, 0.06, 0.05, (), FR, S.F_low, -0.092, 7, 0.012, 4)
    wall = wall + M(Pg, Ng, Tg, 'plastic_black') + M(Pg - Ng * 0.003, -Ng, Tg[:, ::-1], 'plastic_black')
    ye = Pg[np.abs(uv[:, 0] - uv[:, 0].min()) < 1e-4]
    x1 = ye[:, 0].max()
    y1 = ye[:, 1].mean()
    wall = wall + rbox(x1 - 2.052 + 0.004, 0.003, 0.205, 0.001, 'plastic_black', ((x1 + 2.052) / 2, y1, 0.300), nb=1)
    sl = M()
    for i, z in enumerate((0.2270, 0.2530, 0.2790, 0.3050, 0.3310, 0.3560)):
        pmax = 33.0 if z < 0.30 else 35.5
        a = np.linspace(-pmax, pmax, 41)
        Q = np.array(fr(np.c_[np.abs(a), np.full(41, z)], S.F_low))
        Q[:, 1] *= np.sign(a) * 1.0
        Q[20, 1] = 0
        n = nrm(Q * [1, 1, 0] - [1.0, 0, 0])
        Q = Q - n * 0.038
        sec = np.array([(0.0015, -0.014), (0.0050, 0.0), (0.0025, 0.013), (-0.0008, 0.015), (-0.0030, 0.004), (-0.0022, -0.012)])
        sl = sl + sweep(Q, sec[::-1], 'plastic_black', fixed_up=(0, 0, 1), crease=50)
    for a in (-24, -8, 8, 24):  # shutter stays
        q = fr([(abs(a), 0.290)], S.F_low)[0]
        q[1] *= np.sign(a)
        sl = sl + rbox(0.018, 0.010, 0.150, 0.003, 'plastic_black', q - nrm(q * [1, 1, 0] - [1.0, 0, 0]) * 0.052, nb=1)
    sl = sl + cyl(0.016, 0.040, 20, 0.002, 'plastic_black', 'y', (2.200, 0, 0.291))
    du = P['_du']
    d2 = panel(
        biggest(du.buffer(-0.0010).difference(du.buffer(-0.0085))),
        FR,
        S.F_low,
        off=-0.005,
        t=0.010,
        r=0.0016,
        gap=0,
        sym=False,
        mat='gloss_black',
        inner=None,
    ) + bucket(du.buffer(-0.0015), FR, 0.004, 0.060, 'plastic_black', bm='plastic_black')
    fin = Polygon(np.array([(50.6, 0.240), (51.6, 0.240), (57.2, 0.490), (56.2, 0.492)]) * [K, 1])
    d2 = d2 + panel(fin, FR, S.F_low, off=-0.014, t=0.030, r=0.0012, gap=0, sym=False, mat='gloss_black', inner=None)
    return bez, wall, sl, d2


def rear_lower(P):
    d = P['_diff']
    dd = panel(d, RE, S.F_low, off=-0.004, mat='plastic_black', inner='plastic_black', gap=0.0012, t=0.004, r=0.0012, sym=True)
    fins = M()
    for a in (11, 24, 35):
        q = np.array(re([(a, 0.345), (a + 1.2, 0.225)], S.F_low))
        m = (q[0] + q[1]) / 2
        e = nrm(m * [1, 1, 0] - [-1.62, 0, 0])
        y = nrm(np.cross([0, 0, 1.0], e))
        u = nrm(q[0] - q[1])
        fins = fins + rbox(0.030, 0.0045, np.linalg.norm(q[0] - q[1]) * 0.82, 0.002, 'plastic_black', (0, 0, 0), nb=1).xf(
            np.stack([np.cross(y, u) * 1.0, y, u], 1), m + e * 0.000 + u * 0.008
        )
    p = P['_plate']
    rec = bucket(
        biggest(p.union(affinity.scale(p, -1, 1, origin=(0, 0))).buffer(-0.0022).intersection(sbox(0, 0, 2, 2))),
        RE,
        0.004,
        0.030,
        'plastic_black',
        sym=True,
    )
    c = np.array([-2.392, 0, 0.600])
    pl = (
        extrude(rrect(0.520, 0.112, 0.008, 4), 0.0022, 0.0008, 'plate', 0, nb=1)
        .xf(np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float))
        .at(c + [-0.001, 0, 0])
    )
    bd = (
        extrude(
            Polygon(rrect(0.532, 0.124, 0.012, 4)).difference(Polygon(rrect(0.514, 0.106, 0.006, 4))), 0.008, 0.0016, 'gloss_black', 0, nb=1
        )
        .xf(np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float))
        .at(c + [0.002, 0, 0])
    )
    lt = M()
    for s in (1, -1):
        lt = lt + rbox(0.012, 0.040, 0.008, 0.002, 'led_white', (-2.392, s * 0.16, 0.668), nb=1)
    return dd + fins.both(), rec + bd + lt, pl


def absorbers():
    ys = np.linspace(-0.56, 0.56, 29)
    f = sweep(
        np.stack([2.250 - 0.20 * ys**2 - 0.16 * ys**4, ys, np.full(29, 0.470)], 1),
        np.array(rrect(0.115, 0.070, 0.018, 3)),
        'foam',
        fixed_up=(0, 0, 1),
    )
    r = sweep(
        np.stack([-2.358 + 0.10 * ys**2 + 0.08 * ys**4, ys, np.full(29, 0.500)], 1),
        np.array(rrect(0.120, 0.034, 0.012, 3)),
        'foam',
        fixed_up=(0, 0, 1),
    )
    for y in np.arange(-0.36, 0.37, 0.12):
        f = f + rbox(0.030, 0.060, 0.070, 0.010, 'foam', (2.290 - 0.20 * y * y, y, 0.470), nb=1)
        r = r + rbox(0.022, 0.060, 0.070, 0.010, 'foam', (-2.374 + 0.12 * y * y, y, 0.500), nb=1)
    return f, r


def mirror():
    c = np.array([0.655, 1.030, 0.990])
    s = sd_ell(c, (0.098, 0.118, 0.072)).inter(sd_box(c + [0.030, 0, 0], (0.080, 0.14, 0.09), 0.016), 0.018)
    s = s.inter(sd_box(c + [0, 0.0, 0.004], (0.12, 0.108, 0.070), 0.030), 0.02)
    cap = s.inter(sd_box(c + [0, 0, 0.060], (0.2, 0.2, 0.062), 0.002), 0.003)
    low = s.grow(-0.0012).inter(sd_box(c + [0, 0, -0.063], (0.2, 0.2, 0.060), 0.002), 0.003)
    a = cap.mesh(0.0050, 'paint', target=3600)
    b = low.mesh(0.0050, 'gloss_black', target=2200)
    arm = union(
        [
            sd_cap((0.688, 0.858, 0.936), (0.672, 0.935, 0.945), 0.018, 0.015),
            sd_cap((0.672, 0.935, 0.945), (0.668, 0.985, 0.960), 0.016, 0.020),
            sd_box((0.695, 0.858, 0.936), (0.060, 0.014, 0.020), 0.010),
        ],
        0.018,
    ).mesh(0.0048, 'gloss_black', target=1500)
    g = extrude(Polygon(circ(1, 40)).buffer(0), 0.0030, 0.0008, 'mirror', 0, nb=1)
    g = (
        extrude(affinity.scale(Polygon(rrect(0.186, 0.108, 0.040, 6)), 1, 1), 0.0030, 0.0008, 'mirror', 0, nb=1)
        .xf(np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float))
        .at(c + [-0.0520, 0, 0.000])
    )
    fr_ = (
        extrude(Polygon(rrect(0.196, 0.118, 0.044, 6)), 0.006, 0.002, 'plastic_black', 0, nb=1)
        .xf(np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float))
        .at(c + [-0.0470, 0, 0.000])
    )
    ind = rbox(0.004, 0.080, 0.0045, 0.0015, 'amber', c + [0.0660, 0.040, -0.006], nb=1)
    return a, b + arm + fr_ + ind, g


def cowl():
    ys = np.linspace(0, 0.730, 30)
    xb = np.interp(ys, _ys, SB)
    q = Polygon(np.vstack([np.c_[xb + 0.0475, ys], np.c_[xb - 0.010, ys][::-1]]))
    m = panel(q, TOP, S.F, off=-0.0100, mat='plastic_black', inner='plastic_black', t=0.004, r=0.0014, gap=0, sym=True)
    for y in np.arange(0.06, 0.66, 0.024):
        x = np.interp(y, _ys, SB) + 0.030
        p = TOP.lift(np.array([[x, y]]), S.F, -0.008)[0]
        m = m + rbox(0.022, 0.0050, 0.0040, 0.0012, 'gloss_black', p, nb=1, n=1).rot('z', np.degrees(np.arctan(-1.0 * y)), p)
    return m


def rear_seal():
    """black gutter that closes the gap between the rear window and the trunk lid"""
    ys = np.linspace(0, 0.630, 26)
    xb = np.interp(ys, np.linspace(0, 0.62, 20), RB)
    q = Polygon(np.vstack([np.c_[xb + 0.030, ys], np.c_[xb - 0.030, ys][::-1]]))
    m = panel(q, TOP, S.F, off=-0.0085, mat='plastic_black', inner='plastic_black', t=0.004, r=0.0014, gap=0, sym=True)
    yb = np.linspace(-0.605, 0.605, 49)
    xs = np.interp(np.abs(yb), np.linspace(0, 0.62, 20), RB) + 0.0085
    B = TOP.lift(np.c_[xs, np.abs(yb)], S.F, -0.0050)
    B[:, 1] = yb
    half = np.abs(yb) == yb
    return m + sweep(B[half], np.array(rrect(0.0075, 0.0110, 0.0030, 3)), 'rubber', fixed_up=(0, 0, 1), crease=50)


def wipers():
    o = M()
    for y0, y1, piv in ((0.630, 0.045, 0.600), (0.000, -0.560, -0.030)):
        ys = np.linspace(y0, y1, 26)
        xb = np.interp(np.abs(ys), _ys, SB) - 0.050 - 0.018 * np.linspace(0, 1, 26)
        P = TOP.lift(np.c_[xb, np.abs(ys)], S.F_gh, 0.0030)
        P[:, 1] = ys
        N = S.normal(P, S.F_gh)
        o = o + sweep(
            P + N * 0.0040,
            np.array(
                [
                    (-0.0035, -0.0012),
                    (-0.0035, 0.0012),
                    (0.0035, 0.0040),
                    (0.0070, 0.0075),
                    (0.0085, 0.0060),
                    (0.0085, -0.0060),
                    (0.0070, -0.0075),
                    (0.0035, -0.0040),
                ]
            ),
            'rubber',
            fixed_up=(0, 0, 1),
            crease=40,
        )
        # arm
        mid = P[13] + N[13] * 0.015
        pv = np.array([np.interp(abs(piv), _ys, SB) + 0.012, piv, 0])
        pv = TOP.lift(np.array([[pv[0], abs(piv)]]), S.F, -0.002)[0]
        pv[1] = piv
        A = np.array([pv + [0, 0, 0.016], pv * 0.75 + mid * 0.25 + [0, 0, 0.012], pv * 0.35 + mid * 0.65 + [0, 0, 0.006], mid])
        o = (
            o
            + sweep(
                spline_pts(A, 16),
                np.array(rrect(0.0075, 0.017, 0.003, 2)),
                'gloss_black',
                fixed_up=(0, 0, 1),
                scale=np.linspace(1.15, 0.72, 16),
            )
            + lathe([(-0.010, 0.016), (0.012, 0.0155), (0.018, 0.012), (0.019, 0)], 24, 'gloss_black', 'z', 40, c=pv)
            + rbox(0.020, 0.034, 0.012, 0.003, 'gloss_black', mid + [0, 0, -0.001], nb=1)
        )
    return o


def door_node(P, front, side_='l'):
    f = 'f' if front else 'r'
    t = 'd' + f + side_
    d = P['_d1' if front else '_d2']
    ch = [
        Node(t + '_skin', 'Outer skin', P['door_%s_skin' % f]['mesh'], off=(0, 0.42, 0), info='door_skin'),
        Node(t + '_handle', 'Flush handle', P['door_%s_handle' % f]['mesh'], off=(0, 0.62, 0), info='door_handle'),
        Node(t + '_glass', 'Side window', P['glass_fd' if front else 'glass_rd']['mesh'], off=(0, 0.10, 0.34), info='side_glass'),
    ]
    if front:
        beam = ST.door_beam(0.80, -0.14, 0.50, 0.42)
        reg = ST.regulator(0.33, 0.42, 0.86)
        lt = ST.latch(-0.165, 0.72)
        sp = ST.speaker(side([(-0.045, 0.400)], S.F_low)[0] - [0, 0.078, 0], 0.076, (0, -1, 0))
    else:
        beam = ST.door_beam(-0.28, -0.96, 0.50, 0.47)
        reg = ST.regulator(-0.66, 0.46, 0.88, False)
        lt = ST.latch(-1.160, 0.76)
        sp = ST.speaker(side([(-0.475, 0.400)], S.F_low)[0] - [0, 0.078, 0], 0.068, (0, -1, 0))
    ch += [
        Node(t + '_beam', 'Side-impact beam', beam, off=(0, 0.22, 0), info='impact_beam'),
        Node(t + '_inner', 'Door frame', ST.door_inner(d, front=front), off=(0, 0, 0), info='door_inner'),
        Node(t + '_reg', 'Window lift', reg, off=(0, -0.19, 0), info='regulator'),
        Node(t + '_latch', 'Latch', lt, off=(-0.14, -0.05, 0), info='latch'),
        Node(t + '_spk', 'Speaker', sp, off=(0, -0.30, 0), info='speaker'),
        Node(t + '_trim', 'Door trim', ST.door_trim(d, front), off=(0, -0.46, 0), info='door_trim'),
    ]
    if front:
        a, b, g = mirror()
        ch.append(
            Node(
                t + '_mir',
                'Door mirror',
                info='mirror',
                off=(0.22, 0.34, 0.10),
                ch=[
                    Node(t + '_mcap', 'Painted cap', a, off=(0.12, 0, 0.06), info='mirror_cap'),
                    Node(t + '_mbody', 'Mirror housing', b, off=(0, 0, 0), info='mirror_body'),
                    Node(t + '_mglass', 'Mirror glass', g, off=(-0.12, 0, 0), info='mirror_glass'),
                ],
            )
        )
    else:
        ch.append(
            Node(t + '_q', 'Quarter window', (P['glass_q']['mesh'] + P['pillar_c']['mesh']), off=(-0.10, 0.10, 0.34), info='quarter_glass')
        )
    if front:
        ch.append(Node(t + '_bp', 'B-pillar cover', P['pillar_b']['mesh'], off=(-0.10, 0.30, 0.30), info='pillar_cover'))
    return Node(t, ('Front' if front else 'Rear') + ' left door', info='door', view=[38, 14, 34, 14], ch=ch)


def mirror_tree(g, a='l', b='r'):
    """right-hand twin of a node tree whose ids contain ...l"""

    def rid(i):
        return i + '__R'

    def go(n):
        r = Node(
            rid(n.id),
            n.label.replace('left', 'right').replace('Left', 'Right').replace('Driver', 'Passenger'),
            n.mesh,
            (n.off[0], -n.off[1], n.off[2]),
            n.win,
            n.info,
            [go(c) for c in n.ch],
            n.sym,
            n.flip ^ (0 if n.sym else 1),
            None if n.view is None else [-v if i % 2 == 0 else v for i, v in enumerate(n.view)],
            n.lift,
            n.rep,
            n.mat,
            n.hid,
            None if n.off2 is None else (n.off2[0], -n.off2[1], n.off2[2]),
            n.win2,
        )
        return r

    return go(g)


def groups(P):
    """exterior groups for the left side and the centre line"""
    ho, ba, drl, mod = headlamp()
    th, tl = tail_lamp(P)
    bez, wall, sl, duct = grille(P)
    df, rec, pl = rear_lower(P)
    af, ar = absorbers()
    lf, lr = ST.liners()
    G = {}
    G['hood'] = Node(
        'hood',
        'Bonnet',
        info='hood',
        ch=[
            Node('hood_skin', 'Bonnet skin', P['hood_skin']['mesh'], off=(0, 0, 0.26), info='hood_skin', sym=True),
            Node('hood_in', 'Bonnet inner frame', ST.hood_inner(), off=(0, 0, 0), info='hood_inner', sym=True),
            Node('hood_hin', 'Hinges', ST.hood_hinge(), off=(-0.16, 0, -0.10), info='hinge', sym=True),
        ],
    )
    G['trunk'] = Node(
        'trunk',
        'Boot lid',
        info='trunk',
        view=[150, 18, 146, 18],
        ch=[
            Node('trunk_skin', 'Boot lid skin', P['trunk_skin']['mesh'], off=(-0.06, 0, 0.26), info='trunk_skin', sym=True),
            Node('trunk_in', 'Boot lid inner frame', ST.trunk_inner(P), off=(0, 0, 0), info='trunk_inner', sym=True),
        ],
    )
    G['fender'] = Node('fend_l', 'Left front fender', P['fender']['mesh'], info='fender')
    G['quarter_l'] = Node('quar_l', 'Left rear quarter', P['quarter_L']['mesh'], info='quarter')
    G['quarter_r'] = Node('quar_r', 'Right rear quarter', P['quarter_R']['mesh'], info='quarter', flip=1)
    G['dlo'] = P['dlo_trim']['mesh']
    G['bump_f'] = Node(
        'bump_f',
        'Front bumper',
        info='bumper_f',
        ch=[
            Node('bf_skin', 'Front bumper skin', P['bumper_f_skin']['mesh'], off=(0.34, 0, 0.02), info='bumper_skin', sym=True),
            Node('bf_split', 'Front splitter', P['splitter']['mesh'], off=(0.34, 0, -0.08), info='splitter', sym=True),
            Node('bf_bez', 'Lower intake', (bez + wall), off=(0.12, 0, -0.03), info='intake', sym=True),
            Node('bf_shut', 'Active shutters', sl, off=(-0.06, 0, -0.03), info='shutters'),
            Node('bf_duct', 'Air curtain ducts', duct, off=(0.12, 0.10, 0), info='air_curtain', sym=True),
            Node('bf_abs', 'Impact foam', af, off=(-0.12, 0, 0.16), info='impact_foam'),
        ],
    )
    G['bump_r'] = Node(
        'bump_r',
        'Rear bumper',
        info='bumper_r',
        view=[150, 16, 142, 16],
        ch=[
            Node(
                'br_skin',
                'Rear bumper skin',
                P['bumper_r_skin']['mesh'] + P['refl']['mesh'],
                off=(-0.34, 0, 0.02),
                info='bumper_skin',
                sym=True,
            ),
            Node('br_diff', 'Diffuser', (df), off=(-0.30, 0, -0.14), info='diffuser', sym=True),
            Node('br_rec', 'Number plate recess', rec, off=(-0.14, 0, 0.02), info='plate_recess', sym=True),
            Node('br_plate', 'Number plate', pl, off=(-0.52, 0, 0.02), info='plate'),
            Node('br_abs', 'Impact foam', ar, off=(0.10, 0, 0.06), info='impact_foam'),
        ],
    )
    G['head'] = Node(
        'head_l',
        'Left headlamp',
        info='headlamp',
        ch=[
            Node('hl_lens', 'Clear outer lens', P['head_lens']['mesh'], off=(0.24, 0.06, 0), info='lamp_lens'),
            Node('hl_drl', 'Daytime light guide', drl, off=(0.15, 0.04, 0.0), info='drl'),
            Node('hl_mod', 'LED projector modules', mod, off=(0.07, 0.02, 0), info='projector'),
            Node('hl_house', 'Lamp housing', ho, off=(0, 0, 0), info='lamp_house'),
            Node('hl_back', 'Heat sink and casing', ba, off=(-0.12, -0.02, 0), info='lamp_heatsink'),
        ],
    )
    G['fbar'] = Node('fbar', 'Front light bar', P['front_bar']['mesh'] + front_bar(), info='light_bar', sym=True)
    G['tail'] = Node(
        'tail',
        'Rear light bar',
        info='tail',
        view=[158, 16, 150, 16],
        ch=[
            Node('tl_lens', 'Red outer lens', P['tail_lens']['mesh'], off=(-0.22, 0, 0), info='tail_lens', sym=True),
            Node('tl_led', 'LED light guides', tl, off=(-0.10, 0, 0), info='tail_led', sym=True),
            Node('tl_house', 'Lamp housing', th, off=(0, 0, 0), info='lamp_house', sym=True),
        ],
    )
    G['cowl'] = Node('cowl', 'Cowl panel', cowl(), info='cowl', sym=True)
    G['wipers'] = Node('wipers', 'Wipers', wipers(), info='wipers')
    G['ws'] = Node('ws', 'Windscreen', P['windscreen']['mesh'], info='windscreen', sym=True)
    G['roof'] = Node('roofg', 'Glass roof', P['roof_glass']['mesh'], info='glass_roof', sym=True)
    G['rg'] = Node('rearg', 'Rear window', P['rear_glass']['mesh'] + rear_seal(), info='rear_window', sym=True)
    G['rock'] = Node('rock_l', 'Left sill cover', P['rocker']['mesh'], info='sill_cover')
    G['lin_f'] = Node('lin_fl', 'Front left arch liner', lf, info='arch_liner')
    G['lin_r'] = Node('lin_rl', 'Rear left arch liner', lr, info='arch_liner')
    G['flap'] = P['charge_flap']['mesh']
    G['door_f'] = door_node(P, True)
    G['door_r'] = door_node(P, False)
    return G
