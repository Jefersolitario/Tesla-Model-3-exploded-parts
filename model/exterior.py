"""Exterior: every painted panel, pane of glass and lamp opening, cut from the analytic skin."""

import numpy as np
from scipy.optimize import brentq
from shapely.geometry import Polygon, LineString, box as sbox, MultiPolygon
from shapely.ops import unary_union
from shapely import affinity
import surf as S
from geom import *
from panels import *
from panels import tilt as _tilt

T30 = _tilt(30)
T45 = _tilt(45)
FR = FRONT
RE = REAR
_d = nrm(np.array([0.42, -0.66, -0.62]))
_u = nrm(np.cross(_d, [0, 0, 1.0])) * -1
TQ = Planar(_d, _u, np.cross(_d, _u) * np.sign(np.cross(_d, _u)[2]))
DEG = np.pi / 180
arr = lambda *a: np.array(a, float)


# ------------------------------------------------------------ construction lines
def belt_xy(x):
    f = lambda y: float(S.hood_z(arr(x), arr(y))[0] * 0 + y - S.glass_y(arr(x), S.hood_z(arr(x), arr(y)))[0])
    y = brentq(f, 0.2, 1.05)
    return y, float(S.hood_z(arr(x), arr(y))[0])


def rail_xy(x):
    g = lambda z: float((z - S.roof_z(arr(x), S.glass_y(arr(x), arr(z))))[0])
    z = brentq(g, 0.70, 1.65)
    return float(S.glass_y(arr(x), arr(z))[0]), z


_xb = np.linspace(1.02, -2.10, 130)
BELT = np.array([(x, *belt_xy(x)) for x in _xb])
_xr = np.linspace(0.82, -2.14, 130)
RAIL = np.array([(x, *rail_xy(x)) for x in _xr])
belt_z = lambda x: np.interp(-np.asarray(x, float), -BELT[:, 0], BELT[:, 2])
belt_y = lambda x: np.interp(-np.asarray(x, float), -BELT[:, 0], BELT[:, 1])
rail_z = lambda x: np.interp(-np.asarray(x, float), -RAIL[:, 0], RAIL[:, 2])

_t = nrm(np.gradient(RAIL, axis=0))


def _froof(p):
    x, y, z = p[..., 0], np.abs(p[..., 1]), p[..., 2]
    sl = S.Rc.d(x)
    return (z - S.roof_z(x, y)) / np.sqrt(1 + sl * sl)


def _fside(p):
    x, y, z = p[..., 0], np.abs(p[..., 1]), p[..., 2]
    return (y - S.glass_y(x, z)) * 0.9


_nr = S.normal(RAIL, _froof)
_ns = S.normal(RAIL, _fside)
_in = nrm(np.cross(_nr, _t))
_in[_in[:, 1] > 0] *= -1
_dn = nrm(np.cross(_ns, _t))
_dn[_dn[:, 2] > 0] *= -1


def rail_offset(w_in=None, w_dn=None):
    """line on the cabin skin at a given distance inboard of, or below, the roof rail"""
    if w_in is not None:
        P = RAIL + _in * np.broadcast_to(np.asarray(w_in, float), len(RAIL))[:, None]
    else:
        P = RAIL + _dn * np.broadcast_to(np.asarray(w_dn, float), len(RAIL))[:, None]
    return S.snap(P, S.F_gh)


X = RAIL[:, 0]
W_IN = np.interp(-X, [-0.8, 0.0, 1.0, 2.1], [0.034, 0.050, 0.052, 0.070])
W_DN = np.interp(-X, [-0.8, 0.0, 1.0, 1.3, 1.62], [0.030, 0.034, 0.036, 0.055, 0.110])
GLASS_EDGE = rail_offset(w_in=W_IN)  # windscreen / roof / rear glass side edge
DLO_TOP = rail_offset(w_dn=W_DN)  # top edge of the side glass


def belt_line(d, f=S.F_low):
    """line on the body skin a distance d outboard of the glass junction"""
    P = BELT.copy()
    P[:, 1] += d
    return S.snap(P, f)


BELT_OUT = belt_line(0.016)


def cutx(L, x0, x1):
    """piece of a construction line between two x stations, ordered from x0 to x1"""
    m = np.argsort(L[:, 0])
    L = L[m]
    xs = np.linspace(x0, x1, max(3, int(abs(x1 - x0) / 0.02)))
    return np.stack([np.interp(xs, L[:, 0], L[:, k]) for k in range(3)], 1)


side = lambda q, f=S.F_low: SIDE.lift(q, f)
top = lambda q, f=S.F: TOP.lift(q, f)


def fr(ph_z, f=S.F_low):
    q = np.asarray(ph_z, float)
    return FR.lift(np.c_[q[:, 0] * DEG * 0.8, q[:, 1]], f)


def re(ph_z, f=S.F_low):
    q = np.asarray(ph_z, float)
    return RE.lift(np.c_[q[:, 0] * DEG * 0.8, q[:, 1]], f)


def arch(xc, a0, a1, r=S.ARCH_R, n=40):
    a = np.radians(np.linspace(a0, a1, n))
    return np.stack([xc + r * np.cos(a), S.WZ + r * np.sin(a)], 1)


# ------------------------------------------------------------ shut lines (3D polylines on the skin)
DOOR_BOT = 0.262
FD_FRONT = curve2([(0.868, DOOR_BOT), (0.889, 0.40), (0.896, 0.56), (0.886, 0.70), (0.858, 0.81), (0.800, 0.882), (0.735, 0.915)], 60)
B_CUT = curve2([(-0.232, DOOR_BOT), (-0.222, 0.45), (-0.216, 0.65), (-0.222, 0.85), (-0.232, 0.985)], 40)
RD_REAR = curve2(
    [(-0.948, DOOR_BOT), (-0.972, 0.350), (-1.030, 0.468), (-1.118, 0.605), (-1.200, 0.740), (-1.252, 0.870), (-1.275, 1.010)], 60
)
HOOD_SIDE = curve2(
    [(2.128, 0.590), (2.010, 0.632), (1.85, 0.660), (1.65, 0.681), (1.45, 0.694), (1.20, 0.706), (0.98, 0.714), (0.852, 0.716)], 70
)
screen_base = lambda y: brentq(lambda x: float((S.roof_z(arr(x), arr(y)) - S.hood_z(arr(x), arr(y)))[0]), 0.5, 1.3)
rear_base = lambda y: brentq(lambda x: float((S.roof_z(arr(x), arr(y)) - S.hood_z(arr(x), arr(y)))[0]), -2.6, -1.5)
_ys = np.linspace(0, 0.716, 24)
SB = np.array([screen_base(y) for y in _ys])
RB = np.array([rear_base(y) for y in np.linspace(0, 0.62, 20)])


def hood_poly():
    f = np.linspace(0, 40, 26)
    front = TOP.to2(fr(np.c_[f, 0.690 + 0.004 * (f / 40) ** 2]))
    rear = np.c_[SB + 0.050, _ys][::-1]
    q = np.vstack([front, HOOD_SIDE, rear])
    p = Polygon(q).buffer(0)
    # round only the outer corners
    big = p.union(affinity.scale(p, 1, -1, origin=(0, 0)))
    big = round_poly(biggest(big), 0.012)
    return biggest(big.intersection(sbox(0, 0, 3, 2)))


HOOD = hood_poly()

FASC = curve2([(1.8065, 0.490), (1.845, 0.535), (1.890, 0.582), (1.930, 0.612)], 20)  # bumper / fender split
# headlamp outline in (phi, z)
HL_BOT = [(20.5, 0.5985), (28, 0.588), (38, 0.577), (48, 0.572), (56, 0.577), (62, 0.594), (66.5, 0.622)]
HL_TOP = [(69.5, 0.668), (66, 0.666), (60, 0.655), (52, 0.643), (42, 0.632), (32, 0.620), (20.5, 0.6115)]
_hb = curve2(HL_BOT, 50)
_ht = curve2(HL_TOP, 50)
HEAD_UV = Polygon(np.vstack([_hb, _ht]) * [DEG * 0.8, 1]).buffer(0)
BAR_UV = Polygon(np.array([(0, 0.5985), (20.5, 0.5985), (20.5, 0.6115), (0, 0.6115)]) * [DEG * 0.8, 1])


def proj(poly, a, b, f=S.F_low):
    """carry a polygon from chart a to chart b through the surface"""
    if poly.geom_type != 'Polygon':
        return unary_union([proj(g, a, b, f) for g in poly.geoms])
    c = resample(np.asarray(poly.exterior.coords), 0.01, True, 25)
    P = a.lift(c, f)
    return Polygon(b.to2(P)).buffer(0)


ARCH_F = Polygon(arch(S.XF, 0, 360, n=121))
ARCH_R_ = Polygon(arch(S.XR, 0, 360, n=121))


def arch_in(chart, xc, a0=-32, a1=212):
    P = side(arch(xc, a0, a1, n=90))
    q = chart.to2(P)
    lo = q[:, 1].min() - 0.6
    return Polygon(np.vstack([q, [q[-1, 0], lo], [q[0, 0], lo]])).buffer(0)


PARTS = {}


def put(name, mesh, **k):
    PARTS[name] = dict(mesh=mesh, **k)


PAINT = dict(mat='paint', inner='paint_in', dev=4.2)


def crease_feats(chart, x0, x1, ds=(-0.022, -0.012, -0.005, 0.002, 0.009, 0.018, 0.030)):
    xs = np.linspace(x0, x1, 90)
    z = S.Zc(xs)
    out = []
    for d in ds:
        out.append(chart.to2(side(np.c_[xs, z + d])))
    return out


def build():
    # ---------------- doors
    fd = np.vstack([FD_FRONT[::-1][:0]])

    def door_polys():
        f3 = side(FD_FRONT)
        b3 = side(B_CUT[B_CUT[:, 1] < 0.93])
        topf = cutx(BELT_OUT, 0.700, -0.231)
        bot = side(np.c_[np.linspace(-0.231, 0.868, 40), np.full(40, DOOR_BOT)])
        P1 = poly_from(T30, f3, topf, b3[::-1], bot)
        r3 = side(RD_REAR[RD_REAR[:, 1] < 0.945])
        topr = cutx(BELT_OUT, -0.231, -1.262)
        bot2 = side(np.c_[np.linspace(-0.948, -0.231, 30), np.full(30, DOOR_BOT)])
        P2 = poly_from(T30, b3, topr, r3[::-1], bot2)
        return P1, P2

    d1, d2 = door_polys()

    def handle_poly(x0, x1, z0, h=0.024):
        n = 24
        xs = np.linspace(x0, x1, 2)
        L = LineString(np.c_[xs, [z0, z0 + (x1 - x0) * -0.035]]).buffer(h / 2, quad_segs=8)
        return L

    h1 = proj(handle_poly(-0.165, 0.035, 0.872), SIDE, T30)
    h2 = proj(handle_poly(-1.175, -0.975, 0.905), SIDE, T30)
    fe = crease_feats(T30, 1.1, -1.4)
    PARTS['_d1'] = d1
    PARTS['_d2'] = d2
    put('door_f_skin', panel(d1.difference(h1.buffer(0.0012)), T30, S.F_low, feats=fe, corner=0.012, **PAINT), mirror=True)
    put('door_r_skin', panel(d2.difference(h2.buffer(0.0012)), T30, S.F_low, feats=fe, corner=0.012, **PAINT), mirror=True)
    put('door_f_handle', panel(h1, T30, S.F_low, gap=0.0012, r=0.0015, t=0.010, sym=False, **PAINT), mirror=True)
    put('door_r_handle', panel(h2, T30, S.F_low, gap=0.0012, r=0.0015, t=0.010, sym=False, **PAINT), mirror=True)

    # ---------------- hood
    hf = []
    for d in (-0.045, -0.030, -0.015, 0, 0.015, 0.030, 0.045):
        xs = np.linspace(2.2, 0.95, 60)
        hl = 0.60 - 0.10 * S.sstep(1.0, 2.25, xs) - 0.115
        hf.append(np.c_[xs, hl + d])
    put('hood_skin', panel(HOOD, TOP, S.F, feats=hf, hem=0.014, lip=0.016, **PAINT), sym=True)

    # ---------------- front fender
    hood45 = Polygon(T45.to2(top(resample(np.asarray(HOOD.exterior.coords), 0.015, True)))).buffer(0)
    foot = cutx(BELT_OUT, 0.705, 1.0)
    # region: arch, bumper split, lamp, hood line, cowl, belt, door edge
    f3 = side(FD_FRONT)
    fas3 = side(FASC)
    lampedge = fr(np.c_[np.linspace(68.0, 41, 40), np.interp(np.linspace(68.0, 41, 40), _ht[::-1][:, 0], _ht[::-1][:, 1])])
    hs3 = top(np.c_[HOOD_SIDE[:, 0], HOOD_SIDE[:, 1]])
    cow = top(np.array([(0.852, 0.716), (0.800, 0.752), (0.765, 0.800)]))
    bl = cutx(BELT_OUT, 0.765, 0.705)
    bot = side(np.c_[np.linspace(0.868, 1.1045, 14), np.full(14, 0.172)])
    dn = side(np.c_[np.full(8, 0.868), np.linspace(DOOR_BOT, 0.172, 8)])
    ar3 = side(arch(S.XF, 206.2, 22.6, n=70))
    fen = poly_from(T45, ar3, fas3, lampedge, hs3, cow, bl, f3[::-1], dn, bot)
    lamp45 = Polygon(T45.to2(fr(np.asarray(resample(np.asarray(HEAD_UV.exterior.coords), 0.01, True)) / [DEG * 0.8, 1])))
    fen = biggest(fen.difference(hood45).difference(lamp45.buffer(0)))
    put('fender', panel(fen, T45, S.F, feats=crease_feats(T45, 1.9, 0.85), corner=0.006, **PAINT), mirror=True)
    PARTS['_fen'] = fen

    # ---------------- windscreen, roof glass, rear glass
    ge = GLASS_EDGE

    def hdr(y, x0):  # transverse joints follow the wrap of the screens
        return x0 - 0.07 * y * y

    def edge_y(x):  # glass side edge in plan
        i = np.argsort(ge[:, 0])
        return np.interp(x, ge[i, 0], ge[i, 1])

    def cross(x0):  # joint from centre out to the edge
        y1 = 0.55
        for _ in range(20):
            y1 = edge_y(hdr(y1, x0))
        ys = np.linspace(0, y1, 16)
        return np.c_[hdr(ys, x0), ys]

    J1 = cross(0.150)
    J2 = cross(-1.02)
    # screen base sits below the bonnet line
    ys = np.linspace(0, 0.74, 24)
    xb = np.interp(ys, _ys, SB) - 0.012
    base = np.c_[xb, ys]
    i = np.argsort(-ge[:, 0])
    eg = ge[i]
    s0 = eg[(eg[:, 0] < 0.80) & (eg[:, 0] > J1[-1, 0])]
    ws = Polygon(np.vstack([base[base[:, 1] < s0[0, 1] + 0.004], s0[:, :2], J1[::-1]])).buffer(0)
    G = dict(mat='glass_dark', inner=None, dev=2.6, t=0.0048, r=0.0014, gap=0.0022, corner=0.012)
    put('windscreen', panel(ws, TOP, S.F_gh, frit=0.045, **{**G, 'mat': 'glass_clear'}), sym=True)
    s1 = eg[(eg[:, 0] < J1[-1, 0]) & (eg[:, 0] > J2[-1, 0])]
    rf = Polygon(np.vstack([J1, s1[:, :2], J2[::-1]])).buffer(0)
    put('roof_glass', panel(rf, TOP, S.F_gh, frit=0.050, **G), sym=True)
    s2 = eg[(eg[:, 0] < J2[-1, 0]) & (eg[:, 0] > -1.985)]
    yr = np.linspace(0, s2[-1, 1], 18)
    xr = np.interp(yr, np.linspace(0, 0.62, 20), RB) + 0.017
    rg = Polygon(np.vstack([J2, s2[:, :2], np.c_[xr, yr][::-1]])).buffer(0)
    put('rear_glass', panel(rg, TOP, S.F_gh, frit=0.045, **G), sym=True)
    PARTS['_ws'] = ws
    PARTS['_rg'] = rg

    # ---------------- side glass (DLO)
    tl = DLO_TOP
    tl2 = SIDE.to2(tl)
    o = np.argsort(tl2[:, 0])
    tl2 = tl2[o]
    xs = np.linspace(0.70, -1.75, 220)
    zt = np.interp(xs, tl2[:, 0], tl2[:, 1])
    zb = belt_z(xs) + 0.013
    ok = zt > zb + 0.004
    xs, zt, zb = xs[ok], zt[ok], zb[ok]
    dlo = Polygon(np.vstack([np.c_[xs, zt], np.c_[xs, zb][::-1]])).buffer(0)
    dlo = biggest(round_poly(dlo, 0.010))
    PARTS['_dlo'] = dlo

    def slab(x0, x1, sl=-0.055):
        return Polygon([(x0 - sl * 0, 0.6), (x1, 0.6), (x1 + sl, 1.6), (x0 + sl, 1.6)])

    pil = lambda xa, xb: Polygon([(xa + 0.010, 0.85), (xb + 0.010, 0.85), (xb - 0.030, 1.45), (xa - 0.030, 1.45)])
    P_B = pil(-0.262, -0.190)
    P_C = pil(-1.200, -1.170)
    g1 = biggest(dlo.difference(P_B).intersection(sbox(-0.26, 0.5, 2, 2)))
    g2 = biggest(dlo.difference(P_B).difference(P_C).intersection(sbox(-1.235, 0.5, -0.19, 2)))
    g3 = biggest(dlo.difference(P_C).intersection(sbox(-3, 0.5, -1.17, 2)))
    SG = dict(mat='glass_dark', inner=None, dev=2.4, t=0.0042, r=0.0012, gap=0.0018, corner=0.008, sym=False)
    low = lambda g: g.union(affinity.translate(g, 0, -0.05)).buffer(0) if False else g
    put('glass_fd', panel(g1, SIDE, S.F_gh, off=-0.004, **SG), mirror=True)
    put('glass_rd', panel(g2, SIDE, S.F_gh, off=-0.004, **SG), mirror=True)
    put('glass_q', panel(g3, SIDE, S.F_gh, off=-0.004, frit=0.020, **SG), mirror=True)
    bp = biggest(dlo.intersection(P_B))
    put(
        'pillar_b',
        panel(bp, SIDE, S.F_gh, off=-0.002, dev=2.0, mat='gloss_black', inner='plastic_black', t=0.003, r=0.001, gap=0.0015, sym=False),
        mirror=True,
    )
    cp = biggest(dlo.intersection(P_C))
    put(
        'pillar_c',
        panel(cp, SIDE, S.F_gh, off=-0.002, dev=2.0, mat='gloss_black', inner='plastic_black', t=0.003, r=0.001, gap=0.0012, sym=False),
        mirror=True,
    )
    # slim black surround
    dl45 = proj(dlo, SIDE, T45, S.F_gh)
    PARTS['_dl45'] = dl45
    trim = dl45.buffer(0.0135, join_style=1).difference(dl45)
    put(
        'dlo_trim',
        panel(trim, T45, S.F, off=0.0006, mat='gloss_black', inner='plastic_black', gap=0.0006, r=0.0014, t=0.006, sym=False),
        mirror=True,
    )

    # ---------------- body side outer: pillars, roof rail, rear quarter
    dtrim45 = dl45.buffer(0.0140, join_style=1)
    d2_45 = proj(d2, T30, T45)
    d1_45 = proj(d1, T30, T45)
    d2q = proj(d2, T30, TQ)
    d1q = proj(d1, T30, TQ)
    dtrimq = proj(dlo, SIDE, TQ, S.F_gh).buffer(0.0140, join_style=1)
    PARTS['_d2_45'] = d2_45
    PARTS['_d1_45'] = d1_45
    TRUNK_SIDE = curve2([(-1.90, 0.612), (-2.03, 0.612), (-2.16, 0.618), (-2.27, 0.627), (-2.325, 0.634)], 30)
    TRUNK_LIP = re(curve2([(42.6, 1.062), (43.6, 1.030), (44.6, 0.990), (45.2, 0.950)], 14))
    wedge = np.vstack([ge[(ge[:, 0] < 0.80) & (ge[:, 0] > -1.985)][np.argsort(-ge[(ge[:, 0] < 0.80) & (ge[:, 0] > -1.985)][:, 0])]])
    tr3 = top(TRUNK_SIDE[TRUNK_SIDE[:, 0] < -1.99])
    tail_uv = np.array([(47.5, 1.010), (50, 0.985), (58, 0.950), (64.5, 0.926)])
    # rear boundary: down the lamp, then the bumper split to the arch
    lampt = re(np.array([(45.2, 0.9475), (50, 0.9475), (54, 0.9475), (58, 0.9475), (62, 0.9474), (65, 0.9465), (68.5, 0.9410)]))
    lampe = re(np.array([(68.5, 0.940), (70.0, 0.915), (68.5, 0.893)]))
    split = side(curve2([(-1.985, 0.885), (-1.945, 0.790), (-1.888, 0.670), (-1.826, 0.555), (-1.800, 0.505)], 30))
    arr_ = side(arch(S.XR, 157.2, -26.0 + 0, n=70))
    bot = side(np.c_[np.linspace(-1.103, -0.948, 8), np.full(8, 0.172)])
    up = side(np.c_[np.full(8, -0.948), np.linspace(0.172, DOOR_BOT, 8)])
    rd = side(RD_REAR[RD_REAR[:, 1] < 0.945])
    q = poly_from(
        TQ,
        wedge,
        tr3,
        TRUNK_LIP,
        lampt,
        lampe,
        split,
        arr_,
        bot,
        up,
        rd,
        cutx(BELT_OUT, -1.262, -1.10),
        cutx(BELT_OUT, -1.10, 0.705),
        cutx(BELT_OUT, 0.705, 0.765),
        top(np.array([(0.80, 0.752), (0.80, 0.735)])),
    )
    q = biggest(q.difference(dtrimq).difference(d2q).difference(d1q))
    PARTS['_q'] = q
    cpd = proj(Polygon(rrect(0.135, 0.115, 0.018, 6, -1.735, 0.905)), SIDE, TQ)  # charge flap (left side only)
    fq = crease_feats(TQ, -1.05, -2.0)
    put('quarter_L', panel(q.difference(cpd.buffer(0.0010)), TQ, S.F, feats=fq, corner=0.004, **PAINT))
    put('quarter_R', panel(q, TQ, S.F, feats=fq, corner=0.004, **PAINT), flip=True)
    put('charge_flap', panel(cpd, TQ, S.F, feats=fq, gap=0.0010, r=0.0015, t=0.006, sym=False, **PAINT))

    # ---------------- trunk lid (wraps over the tail)
    TX = tiltx(45, -1)
    tb = np.c_[np.interp(np.linspace(0, 0.612, 18), np.linspace(0, 0.62, 20), RB) - 0.012, np.linspace(0, 0.612, 18)]
    ts = top(np.vstack([TRUNK_SIDE]))
    low_ = re(np.c_[np.linspace(45.2, 0, 30), np.full(30, 0.950)])
    lip = TRUNK_LIP
    tk = poly_from(TX, top(tb), ts, lip, low_)
    big = round_poly(biggest(tk.union(affinity.scale(tk, -1, 1, origin=(0, 0)))), 0.012)
    half = sbox(0, -5, 5, 5) if TX.to2(np.array([[0, 1.0, 0]]))[0, 0] > 0 else sbox(-5, -5, 0, 5)
    tk = biggest(big.intersection(half))
    put('trunk_skin', panel(tk, TX, S.F_low, hem=0.014, lip=0.016, **PAINT), sym=True)
    PARTS['_tk'] = tk
    PARTS['_TX'] = TX

    # ---------------- front bumper
    ph = np.linspace(0, 1, 30)
    k = DEG * 0.8
    outer = FR.to2(side(np.vstack([FASC[::-1], arch(S.XF, 22.6, -26.2, n=24)])))
    bmp = Polygon(
        np.vstack(
            [
                [(0, 0.180)],
                [(0, 0.690)],
                FR.to2(fr(np.c_[np.linspace(1, 40, 26), 0.690 + 0.004 * (np.linspace(1, 40, 26) / 40) ** 2])),
                [(40.5 * k, 0.716), (47 * k, 0.716), (60 * k, 0.668)],
                outer,
                FR.to2(fr(np.c_[np.linspace(73, 0, 40), np.full(40, 0.180)])),
            ]
        )
    ).buffer(0)
    hoodF = Polygon(FR.to2(top(resample(np.asarray(HOOD.exterior.coords), 0.012, True)[:]))).buffer(0)
    fenF = Polygon(FR.to2(T45.lift(resample(np.asarray(fen.exterior.coords), 0.012, True), S.F))).buffer(0)
    grille = Polygon(
        np.vstack(
            [
                [(0, 0.205)],
                curve2([(0, 0.205), (20, 0.205), (31, 0.212)], 12),
                [(37.5, 0.300)],
                curve2([(34.5, 0.372), (20, 0.366), (0, 0.364)], 12),
            ]
        )
        * [k, 1]
    ).buffer(0)
    grille = biggest(round_poly(grille.union(affinity.scale(grille, -1, 1, origin=(0, 0))), 0.012).intersection(sbox(0, 0, 3, 2)))
    duct = Polygon(np.array([(46.5, 0.235), (55.5, 0.238), (59.5, 0.470), (54.0, 0.505)]) * [k, 1])
    duct = round_poly(duct, 0.014)
    bm = bmp.difference(hoodF.buffer(0.0005)).difference(fenF.buffer(0.0005)).difference(HEAD_UV).difference(BAR_UV.buffer(0.0003))
    bm = bm.difference(grille).difference(duct)
    bms = [g for g in (bm.geoms if hasattr(bm, 'geoms') else [bm]) if g.area > 0.0015]
    PARTS['_bm'] = bm
    PARTS['_gr'] = grille
    PARTS['_du'] = duct
    put('bumper_f_skin', sum(panel(g, FR, S.F_low, hem=0.016, lip=0.008, **PAINT) for g in bms), sym=True)
    lipF = Polygon(
        np.vstack([np.c_[np.linspace(0, 73, 40) * k, np.full(40, 0.180)], np.c_[np.linspace(73, 0, 40) * k, np.full(40, 0.128)]])
    )
    put('splitter', panel(lipF, FR, S.F_low, mat='plastic_black', inner='plastic_black', t=0.004, off=0.003), sym=True)

    # ---------------- lamps (outer lenses)
    put('head_lens', panel(HEAD_UV, FR, S.F_low, mat='lens', inner=None, t=0.003, r=0.0009, gap=0.0016, sym=False, dev=3.5), mirror=True)
    put('front_bar', panel(BAR_UV, FR, S.F_low, mat='lens', inner=None, t=0.003, r=0.0009, gap=0.0012), sym=True)

    # ---------------- rear lamp blade and bumper
    tz0, tz1 = 0.898, 0.944
    tb_ = np.vstack(
        [
            np.c_[np.linspace(0, 58, 40), np.full(40, tz1)],
            curve2([(58, tz1), (64, 0.9435), (68.3, 0.938)], 10),
            [(69.6, 0.915)],
            curve2([(68.3, 0.895), (64, 0.897), (58, tz0)], 10),
            np.c_[np.linspace(58, 0, 40), np.full(40, tz0)],
        ]
    )
    TAIL_UV = Polygon(tb_ * [k, 1]).buffer(0)
    PARTS['_tail'] = TAIL_UV
    put('tail_lens', panel(TAIL_UV, RE, S.F_low, mat='red_lens', inner=None, t=0.003, r=0.0009, gap=0.0016), sym=True)
    qR = Polygon(RE.to2(TQ.lift(resample(np.asarray(q.exterior.coords), 0.012, True), S.F))).buffer(0)
    out_r = RE.to2(
        side(
            np.vstack(
                [
                    curve2([(-1.985, 0.885), (-1.945, 0.790), (-1.888, 0.670), (-1.826, 0.555), (-1.800, 0.505)], 30),
                    arch(S.XR, 157.2, 206, n=24),
                ]
            )
        )
    )
    rb = Polygon(
        np.vstack(
            [
                [(0, 0.892)],
                np.c_[np.linspace(1, 68, 40) * k, np.full(40, 0.892)],
                out_r,
                np.c_[np.linspace(72, 0, 40) * k, np.full(40, 0.215)],
            ]
        )
    ).buffer(0)
    plate = biggest(round_poly(Polygon(rrect(0.58, 0.155, 0.02, 5, 0, 0.600)), 0.02).intersection(sbox(0, 0, 2, 2)))
    diff = Polygon(np.vstack([[(0, 0.215)], np.array([(47, 0.215), (43.5, 0.330), (30, 0.362), (0, 0.366)]) * [k, 1]]))
    diff = biggest(round_poly(diff.union(affinity.scale(diff, -1, 1, origin=(0, 0))), 0.02).intersection(sbox(0, 0, 3, 2)))
    refl = Polygon(LineString(np.array([(50, 0.345), (62, 0.352)]) * [k, 1]).buffer(0.011).exterior)
    rbp = biggest(rb.difference(TAIL_UV.buffer(0.0015)).difference(plate).difference(diff).difference(refl))
    PARTS['_rb'] = rbp
    PARTS['_diff'] = diff
    PARTS['_plate'] = plate
    put('bumper_r_skin', panel(rbp, RE, S.F_low, hem=0.016, lip=0.008, **PAINT), sym=True)
    put('refl', panel(refl, RE, S.F_low, mat='red_lens', inner=None, t=0.003, r=0.0009, gap=0.001, sym=False), mirror=True)
    put(
        'rocker',
        panel(
            Polygon(np.vstack([[(1.090, DOOR_BOT)], [(-1.090, DOOR_BOT)], [(-1.100, 0.150)], [(1.100, 0.150)]])),
            SIDE,
            S.F_low,
            mat='plastic_black',
            inner='plastic_black',
            hem=0.02,
            off=-0.001,
            sym=False,
        ),
        mirror=True,
    )
    return PARTS
