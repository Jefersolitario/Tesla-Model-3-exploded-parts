"""Mesh container, primitives, sweeps, gears, SDF castings."""

import numpy as np
from shapely.geometry import Polygon, LineString, MultiPolygon, Point, box as sbox
from shapely import affinity
from shapely.ops import unary_union
import triangle as tr

MATS = [
    'paint',
    'paint_in',
    'glass_dark',
    'glass_clear',
    'gloss_black',
    'plastic_black',
    'rubber',
    'cast_al',
    'mach_al',
    'steel',
    'steel_dark',
    'copper',
    'hv_orange',
    'alu_sheet',
    'ecoat',
    'leather',
    'leather_dark',
    'carpet',
    'suede',
    'trim_accent',
    'screen',
    'pcb',
    'chip',
    'gold',
    'lamination',
    'magnet',
    'cell_can',
    'cell_wrap',
    'insulation',
    'led_white',
    'led_red',
    'amber',
    'mirror',
    'lens',
    'brake_iron',
    'caliper',
    'spring',
    'foam',
    'plastic_grey',
    'plastic_white',
    'rim_dark',
    'rim_cut',
    'brass',
    'hose',
    'bracket',
    'tread',
    'label',
    'resin',
    'red_lens',
    'plate',
]
MID = {m: i for i, m in enumerate(MATS)}


def nrm(v):
    v = np.asarray(v, float)
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)


class M:
    """triangle mesh with per-vertex normals and one material id per vertex"""

    __slots__ = ('V', 'N', 'T', 'm')

    def __init__(s, V=None, N=None, T=None, m='steel'):
        s.V = np.zeros((0, 3)) if V is None else np.asarray(V, float)
        s.N = np.zeros((0, 3)) if N is None else np.asarray(N, float)
        s.T = np.zeros((0, 3), int) if T is None else np.asarray(T, int).reshape(-1, 3)
        s.m = np.full(len(s.V), MID[m] if isinstance(m, str) else m, np.uint8) if np.ndim(m) == 0 else np.asarray(m, np.uint8)

    def __add__(s, o):
        if o is None or o == 0:
            return s
        r = M()
        r.V = np.vstack([s.V, o.V])
        r.N = np.vstack([s.N, o.N])
        r.T = np.vstack([s.T, o.T + len(s.V)])
        r.m = np.concatenate([s.m, o.m])
        return r

    __radd__ = __add__

    def copy(s):
        r = M()
        r.V = s.V.copy()
        r.N = s.N.copy()
        r.T = s.T.copy()
        r.m = s.m.copy()
        return r

    def move(s, x=0, y=0, z=0):
        r = s.copy()
        r.V += [x, y, z]
        return r

    def at(s, p):
        return s.move(*p)

    def xf(s, R, t=(0, 0, 0)):
        R = np.asarray(R, float)
        r = s.copy()
        r.V = s.V @ R.T + np.asarray(t, float)
        r.N = nrm(s.N @ np.linalg.inv(R))
        if np.linalg.det(R) < 0:
            r.T = r.T[:, ::-1].copy()
        return r

    def rot(s, axis, deg, about=(0, 0, 0)):
        a = np.radians(deg)
        c, si = np.cos(a), np.sin(a)
        if isinstance(axis, str):
            axis = dict(x=(1, 0, 0), y=(0, 1, 0), z=(0, 0, 1))[axis]
        k = nrm(axis)
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        R = np.eye(3) + si * K + (1 - c) * K @ K
        b = np.asarray(about, float)
        return s.xf(R, b - R @ b)

    def scale(s, x, y=None, z=None):
        y = x if y is None else y
        z = x if z is None else z
        return s.xf(np.diag([x, y, z]))

    def mir(s, axis='y'):
        d = {'x': (-1, 1, 1), 'y': (1, -1, 1), 'z': (1, 1, -1)}[axis]
        return s.xf(np.diag(d))

    def both(s, axis='y'):
        return s + s.mir(axis)

    def mat(s, m):
        r = s.copy()
        r.m[:] = MID[m]
        return r

    def flip(s):
        r = s.copy()
        r.N = -r.N
        r.T = r.T[:, ::-1].copy()
        return r

    def ring(s, n, axis='x', about=(0, 0, 0), start=0, span=360):
        out = M()
        for i in range(n):
            out = out + s.rot(axis, start + span * i / n, about)
        return out

    @property
    def tris(s):
        return len(s.T)


def basis(d):
    """rotation whose z column is d"""
    d = nrm(d)
    a = np.array([1.0, 0, 0]) if abs(d[0]) < 0.9 else np.array([0, 1.0, 0])
    x = nrm(np.cross(a, d))
    y = np.cross(d, x)
    return np.stack([x, y, d], 1)


def flat_mesh(V, T, m='steel', crease=35.0):
    """vertex normals from faces, split at creases sharper than `crease` degrees"""
    V = np.asarray(V, float)
    T = np.asarray(T, int)
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    fn = np.cross(b - a, c - a)
    ar = np.linalg.norm(fn, axis=1)
    keep = ar > 1e-14
    T = T[keep]
    fn = fn[keep]
    ar = ar[keep]
    un = fn / ar[:, None]
    # weld by position
    key = np.round(V * 2e5).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    cor = inv[T].ravel()
    fi = np.repeat(np.arange(len(T)), 3)
    # corner angles as weights
    P = V[T]
    ang = np.empty((len(T), 3))
    for k in range(3):
        e1 = nrm(P[:, (k + 1) % 3] - P[:, k])
        e2 = nrm(P[:, (k + 2) % 3] - P[:, k])
        ang[:, k] = np.arccos(np.clip((e1 * e2).sum(1), -1, 1))
    w = ang.ravel()
    order = np.argsort(cor, kind='stable')
    cs = np.cos(np.radians(crease))
    outN = np.empty((len(cor), 3))
    starts = np.flatnonzero(np.r_[True, np.diff(cor[order]) > 0])
    ends = np.r_[starts[1:], len(order)]
    for s0, e0 in zip(starts, ends):
        ids = order[s0:e0]
        f = fi[ids]
        nn = un[f]
        ww = w[ids]
        if len(ids) == 1:
            outN[ids] = nn
            continue
        mask = (nn @ nn.T) > cs
        outN[ids] = (mask * ww[None, :]) @ nn
    outN = nrm(outN)
    VV = V[T.ravel()]
    k2 = np.hstack([np.round(VV * 2e5), np.round(outN * 200)]).astype(np.int64)
    _, idx, inv2 = np.unique(k2, axis=0, return_index=True, return_inverse=True)
    return M(VV[idx], outN[idx], inv2.ravel().reshape(-1, 3), m)


# ------------------------------------------------------------------ 2D outlines
def rrect(w, h, r, n=5, cx=0, cy=0):
    r = min(r, w / 2 - 1e-6, h / 2 - 1e-6)
    p = []
    for sx, sy, a0 in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)):
        for i in range(n + 1):
            a = np.radians(a0 + 90 * i / n)
            p.append((cx + sx * (w / 2 - r) + r * np.cos(a), cy + sy * (h / 2 - r) + r * np.sin(a)))
    return np.array(p)


def circ(r, n=32, cx=0, cy=0, a0=0):
    a = np.radians(a0) + np.arange(n) * 2 * np.pi / n
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], 1)


def spline_pts(P, n=40, closed=False):
    from scipy.interpolate import CubicSpline

    P = np.asarray(P, float)
    if closed:
        P = np.vstack([P, P[:1]])
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1) ** 0.5)]
    cs = CubicSpline(d, P, bc_type='periodic' if closed else 'natural')
    t = np.linspace(0, d[-1], n + (1 if closed else 0))
    return cs(t)[:-1] if closed else cs(t)


def round_poly(poly, r):
    """round every corner of a shapely polygon"""
    if r <= 0:
        return poly
    q = poly.buffer(-r, join_style=1, quad_segs=6).buffer(2 * r, join_style=1, quad_segs=6).buffer(-r, join_style=1, quad_segs=6)
    return q


def as_poly(p, holes=()):
    if isinstance(p, (Polygon, MultiPolygon)):
        return p
    return Polygon(p, [np.asarray(h) for h in holes]).buffer(0)


def tri2d(poly, opts='p'):
    """triangulate a shapely polygon; returns V2,T,loops (ccw outer, cw holes)"""
    loops = []
    pts = []
    seg = []
    hol = []

    def add(c):
        c = np.asarray(c)[:-1]
        keep = np.linalg.norm(c - np.roll(c, 1, 0), axis=1) > 1e-7
        c = c[keep]
        s = len(pts)
        pts.extend(c.tolist())
        k = len(c)
        seg.extend([(s + i, s + (i + 1) % k) for i in range(k)])
        loops.append(np.arange(s, s + k))

    from shapely.geometry.polygon import orient

    poly = orient(poly, 1.0)
    add(poly.exterior.coords)
    for h in poly.interiors:
        add(h.coords)
        hp = Polygon(h).representative_point()
        hol.append((hp.x, hp.y))
    import shapely

    V = np.array(pts)
    # Delaunay triangles that respect the outline (GEOS), mapped back to our vertex numbers
    gg = shapely.constrained_delaunay_triangles(Polygon(V[loops[0]], [V[l] for l in loops[1:]]))
    co = shapely.get_coordinates(gg).reshape(-1, 4, 2)[:, :3].reshape(-1, 2)
    from scipy.spatial import cKDTree

    T = cKDTree(V).query(co)[1].reshape(-1, 3)
    T = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])]
    a = V[T[:, 1]] - V[T[:, 0]]
    b = V[T[:, 2]] - V[T[:, 0]]
    neg = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0] < 0
    T[neg] = T[neg][:, ::-1]
    return V, T, loops


def _loop_normals(c):
    """outward vertex normals of a ccw loop (material on the left), plus corner flags"""
    e = nrm(np.roll(c, -1, 0) - c)
    n = np.stack([e[:, 1], -e[:, 0]], 1)
    return n


def extrude(poly, h, bev=0.0, m='steel', z0=0.0, crease=32.0, nb=2, holes=(), cap=True, side_m=None, split=False):
    """extrude a 2D shape along z from z0 to z0+h, with rounded (bevelled) top and bottom edges"""
    P = as_poly(poly, holes)
    if isinstance(P, MultiPolygon):
        out = M()
        for g in P.geoms:
            out = out + extrude(g, h, bev, m, z0, crease, nb, (), cap, side_m)
        return out
    if P.is_empty:
        return M()
    bev = min(bev, h * 0.49)
    V2, T2, loops = tri2d(P, 'p')
    out = M()
    # inset helper working on vertices of the loops
    cosc = np.cos(np.radians(crease))
    n2 = np.zeros_like(V2)
    sidev = []
    for lp in loops:
        c = V2[lp]
        en = _loop_normals(c)
        ep = np.roll(en, 1, 0)
        mit = nrm(en + ep)
        k = 1 / np.maximum((mit * en).sum(1), 0.35)
        n2[lp] = mit * k[:, None]
        sidev.append((lp, c, ep, en))
    prof = (
        [(0.0, 0.0, 0.0)]
        if bev <= 0
        else [(bev * (1 - np.sin(a)), bev * (1 - np.cos(a)), a) for a in np.linspace(0, np.pi / 2, nb + 1)][::-1]
    )
    # prof: list of (inset, drop, angle) from the cap edge to the wall; angle pi/2 = cap normal
    ins0 = prof[0][0] if bev > 0 else 0
    if cap:
        top = np.c_[V2 - n2 * bev, np.full(len(V2), z0 + h)] if bev > 0 else np.c_[V2, np.full(len(V2), z0 + h)]
        bot = top.copy()
        bot[:, 2] = z0
        capT = M(top, np.tile([0, 0, 1.0], (len(V2), 1)), T2, m)
        capB = M(bot, np.tile([0, 0, -1.0], (len(V2), 1)), T2[:, ::-1], m)
        if not split:
            out = out + capT + capB
    sm = side_m or m
    # rows of the side wall from top to bottom: (inset, z, nz)
    rows = []
    if bev > 0:
        for a in np.linspace(np.pi / 2, 0, nb + 1):
            rows.append((bev * (1 - np.cos(a)), z0 + h - bev * (1 - np.sin(a)), np.sin(a), np.cos(a)))
        for a in np.linspace(0, np.pi / 2, nb + 1):
            rows.append((bev * (1 - np.cos(a)), z0 + bev * (1 - np.sin(a)), -np.sin(a), np.cos(a)))
    else:
        rows = [(0, z0 + h, 0, 1), (0, z0, 0, 1)]
    for lp, c, ep, en in sidev:
        k = len(lp)
        smooth = (ep * en).sum(1) > cosc
        # duplicated vertices at sharp corners
        idx0 = []
        nn = []
        pt = []
        first = np.empty(k, int)
        second = np.empty(k, int)
        for i in range(k):
            if smooth[i]:
                first[i] = second[i] = len(pt)
                pt.append(i)
                nn.append(nrm(ep[i] + en[i]))
            else:
                first[i] = len(pt)
                pt.append(i)
                nn.append(ep[i])
                second[i] = len(pt)
                pt.append(i)
                nn.append(en[i])
        pt = np.array(pt)
        nn = np.array(nn)
        q = len(pt)
        VV = []
        NN = []
        for ins, z, nz, nr in rows:
            VV.append(np.c_[V2[lp][pt] - n2[lp][pt] * ins, np.full(q, z)])
            NN.append(np.c_[nn * nr, np.full(q, nz)])
        TT = []
        for r in range(len(rows) - 1):
            a = second + r * q
            b = np.roll(first, -1) + r * q
            TT.append(np.c_[a, a + q, b])
            TT.append(np.c_[b, a + q, b + q])
        out = out + M(np.vstack(VV), nrm(np.vstack(NN)), np.vstack(TT), sm)
    return (capT, capB, out) if split else out


def ext_axis(mesh, axis):
    """re-orient something built along +z so it points along x or y"""
    if axis == 'x':
        return mesh.xf(np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float))
    if axis == 'y':
        return mesh.xf(np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], float))
    return mesh


def rbox(sx, sy, sz, r=0.004, m='steel', c=(0, 0, 0), rc=None, nb=2, n=3):
    """box with rounded vertical corners rc and bevelled edges r, centred at c"""
    rc = r if rc is None else rc
    e = extrude(rrect(sx, sy, max(rc, 1e-4), n), sz, r, m, -sz / 2, nb=nb)
    return e.at(c)


def lathe(prof, n=48, m='steel', axis='x', crease=30.0, a0=0, a1=360, c=(0, 0, 0)):
    """revolve (along, radius) profile; segments sharper than crease get split normals.
    material may be a list with one entry per segment"""
    P = np.asarray(prof, float)
    d = np.diff(P, axis=0)
    L = np.linalg.norm(d, axis=1)
    keep = L > 1e-9
    if not keep.all():
        idx = np.r_[True, keep]
        P = P[idx]
        if not np.ndim(m) == 0:
            m = [mm for mm, k in zip(m, keep) if k]
        d = np.diff(P, axis=0)
        L = np.linalg.norm(d, axis=1)
    e = d / L[:, None]
    en = np.stack([-e[:, 1], e[:, 0]], 1)  # profile runs so that outside is to the left
    cosc = np.cos(np.radians(crease))
    full = abs(a1 - a0) >= 359.9
    ang = np.radians(np.linspace(a0, a1, n + 1))
    if full:
        ang = ang[:-1]
    na = len(ang)
    ca, sa = np.cos(ang), np.sin(ang)
    out = M()
    k = len(e)
    n0 = en.copy()
    n1 = en.copy()
    for i in range(1, k):
        if (en[i - 1] * en[i]).sum() > cosc:
            a = nrm(en[i - 1] + en[i])
            n1[i - 1] = a
            n0[i] = a
    Vs = []
    Ns = []
    Ts = []
    ms = []
    base = 0
    for i in range(k):
        for pt, nn in ((P[i], n0[i]), (P[i + 1], n1[i])):
            Vs.append(np.stack([np.full(na, pt[0]), pt[1] * ca, pt[1] * sa], 1))
            Ns.append(np.stack([np.full(na, nn[0]), nn[1] * ca, nn[1] * sa], 1))
        mm = m if np.ndim(m) == 0 else m[i]
        ms.append(np.full(2 * na, MID[mm] if isinstance(mm, str) else mm, np.uint8))
        i0 = np.arange(na if full else na - 1)
        i1 = (i0 + 1) % na
        a, b, c0, d0 = base + i0, base + i1, base + na + i0, base + na + i1
        if P[i, 1] > 1e-7:
            Ts.append(np.c_[a, b, c0] if True else None)
        if P[i + 1, 1] > 1e-7:
            Ts.append(np.c_[b, d0, c0])
        base += 2 * na
    r = M(np.vstack(Vs), nrm(np.vstack(Ns)), np.vstack(Ts), 0)
    r.m = np.concatenate(ms)
    # orient triangles to agree with normals
    fn = np.cross(r.V[r.T[:, 1]] - r.V[r.T[:, 0]], r.V[r.T[:, 2]] - r.V[r.T[:, 0]])
    bad = (fn * r.N[r.T].mean(1)).sum(1) < 0
    r.T[bad] = r.T[bad][:, ::-1]
    if axis == 'y':
        r = r.xf(np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], float))
    elif axis == 'z':
        r = r.xf(np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]], float))
    return r.at(c)


def cyl(r, l, n=32, bev=0.0, m='steel', axis='x', c=(0, 0, 0), rin=0.0, nb=2):
    """solid or hollow cylinder centred at c"""
    b = min(bev, l * 0.45, (r - rin) * 0.45)
    h = l / 2
    arc = lambda cx, cr, a0, a1: [(cx + b * np.cos(a), cr + b * np.sin(a)) for a in np.linspace(a0, a1, nb + 1)]
    p = [(-h, rin)] if rin > 0 else [(-h, 0)]
    if rin > 0 and b > 0:
        p = [(-h + b, rin)]
        p = [(-h + b * (1 - np.sin(a)), rin + b * (1 - np.cos(a))) for a in np.linspace(0, np.pi / 2, nb + 1)]
    p += arc(-h + b, r - b, np.pi, np.pi / 2) if b > 0 else [(-h, r)]
    p += arc(h - b, r - b, np.pi / 2, 0) if b > 0 else [(h, r)]
    if rin > 0:
        if b > 0:
            p += [(h - b * (1 - np.cos(a)), rin + b * (1 - np.sin(a))) for a in np.linspace(0, np.pi / 2, nb + 1)]
        else:
            p += [(h, rin)]
        p += [p[0]]
    else:
        p += [(h, 0)]
    return lathe(p, n, m, axis, 30, c=c)


def seg_cyl(a, b, r, n=16, m='steel', bev=0.0, rin=0.0):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    d = b - a
    L = np.linalg.norm(d)
    return cyl(r, L, n, bev, m, 'z', rin=rin).xf(basis(d), (a + b) / 2)


def sphere(r, n=20, m='steel', c=(0, 0, 0), a0=-90, a1=90, axis='z'):
    k = max(4, int(n * (a1 - a0) / 360))
    p = [(r * np.sin(a), r * np.cos(a)) for a in np.radians(np.linspace(a0, a1, k + 1))]
    return lathe(p, n, m, axis, 60, c=c)


def torus(R, r, n=48, k=12, m='rubber', axis='x', c=(0, 0, 0)):
    p = [(r * np.cos(a), R + r * np.sin(a)) for a in np.linspace(np.pi, -np.pi, k + 1)]
    return lathe(p, n, m, axis, 80, c=c)


def frames(P, up=None):
    """parallel-transport frames along a polyline"""
    P = np.asarray(P, float)
    t = np.gradient(P, axis=0)
    t = nrm(t)
    if up is None:
        up = np.array([0, 0, 1.0]) if abs(t[0][2]) < 0.9 else np.array([1.0, 0, 0])
    u = nrm(up - t[0] * (up @ t[0]))
    U = [u]
    for i in range(1, len(P)):
        v1 = P[i] - P[i - 1]
        c1 = v1 @ v1
        if c1 < 1e-16:
            U.append(U[-1])
            continue
        rL = U[-1] - 2 / c1 * (v1 @ U[-1]) * v1
        tL = t[i - 1] - 2 / c1 * (v1 @ t[i - 1]) * v1
        v2 = t[i] - tL
        c2 = v2 @ v2
        r = rL - (2 / c2 * (v2 @ rL) * v2 if c2 > 1e-16 else 0)
        U.append(nrm(r - t[i] * (r @ t[i])))
    U = np.array(U)
    W = np.cross(t, U)
    return t, U, W


def sweep(P, sec, m='steel', up=None, caps=True, scale=None, twist=None, closed_sec=True, crease=40, fixed_up=None):
    """sweep a 2D section (ccw loop, coords = (U,W)) along a 3D polyline"""
    P = np.asarray(P, float)
    sec = np.asarray(sec, float)
    if fixed_up is None:
        t, U, W = frames(P, up)
    else:
        t = nrm(np.gradient(P, axis=0))
        fu = np.asarray(fixed_up, float)
        U = nrm(fu - t * (t @ fu)[:, None])
        W = np.cross(t, U)
    k = len(sec)
    n = len(P)
    sc = np.ones(n) if scale is None else np.asarray(scale, float)
    e = nrm(np.roll(sec, -1, 0) - sec)
    en = np.stack([e[:, 1], -e[:, 0]], 1)
    ep = np.roll(en, 1, 0)
    smooth = (en * ep).sum(1) > np.cos(np.radians(crease))
    pt = []
    nn = []
    first = np.empty(k, int)
    second = np.empty(k, int)
    for i in range(k):
        if smooth[i]:
            first[i] = second[i] = len(pt)
            pt.append(i)
            nn.append(nrm(ep[i] + en[i]))
        else:
            first[i] = len(pt)
            pt.append(i)
            nn.append(ep[i])
            second[i] = len(pt)
            pt.append(i)
            nn.append(en[i])
    pt = np.array(pt)
    nn = np.array(nn)
    q = len(pt)
    S = sec[pt]
    if twist is not None:
        ct, st = np.cos(twist), np.sin(twist)
    V = np.empty((n, q, 3))
    N = np.empty((n, q, 3))
    for i in range(n):
        s2 = S * sc[i]
        n2 = nn
        if twist is not None:
            R = np.array([[ct[i], -st[i]], [st[i], ct[i]]])
            s2 = s2 @ R.T
            n2 = nn @ R.T
        V[i] = P[i] + s2[:, :1] * U[i] + s2[:, 1:] * W[i]
        N[i] = n2[:, :1] * U[i] + n2[:, 1:] * W[i]
    a = second
    b = np.roll(first, -1)
    if not closed_sec:
        a = a[:-1]
        b = b[:-1]
    Ts = []
    for i in range(n - 1):
        o = i * q
        Ts.append(np.c_[a + o, b + o, a + o + q])
        Ts.append(np.c_[b + o, b + o + q, a + o + q])
    r = M(V.reshape(-1, 3), N.reshape(-1, 3), np.vstack(Ts), m)
    if caps and closed_sec:
        V2, T2, _ = tri2d(Polygon(sec).buffer(0), 'p')
        for i, s in ((0, -1), (n - 1, 1)):
            s2 = V2 * sc[i]
            if twist is not None:
                R = np.array([[ct[i], -st[i]], [st[i], ct[i]]])
                s2 = s2 @ R.T
            VV = P[i] + s2[:, :1] * U[i] + s2[:, 1:] * W[i]
            r = r + M(VV, np.tile(t[i] * s, (len(VV), 1)), T2 if s > 0 else T2[:, ::-1], m)
    return r


def tube(P, r, k=10, m='hose', n=None, caps=True, smooth=True, scale=None):
    P = np.asarray(P, float)
    if smooth and len(P) > 2:
        P = spline_pts(P, n or max(12, 6 * len(P)))
    return sweep(P, circ(r, k), m, caps=caps, scale=scale)


def fillet_path(P, r, k=5):
    """polyline with rounded corners"""
    P = np.asarray(P, float)
    out = [P[0]]
    for i in range(1, len(P) - 1):
        a, b, c = P[i - 1], P[i], P[i + 1]
        u = a - b
        v = c - b
        lu, lv = np.linalg.norm(u), np.linalg.norm(v)
        u /= lu
        v /= lv
        cosang = np.clip(u @ v, -1, 1)
        ang = np.arccos(cosang)
        if ang > np.pi - 1e-3:
            out.append(b)
            continue
        d = min(r / np.tan(ang / 2), lu * 0.48, lv * 0.48)
        rr = d * np.tan(ang / 2)
        c0 = b + nrm(u + v) * (rr / np.sin(ang / 2))
        p0 = b + u * d
        p1 = b + v * d
        w0 = p0 - c0
        w1 = p1 - c0
        th = np.arccos(np.clip(nrm(w0) @ nrm(w1), -1, 1))
        for j in range(k + 1):
            s = j / k
            out.append(c0 + (np.sin((1 - s) * th) * w0 + np.sin(s * th) * w1) / max(np.sin(th), 1e-9))
    out.append(P[-1])
    return np.array(out)


def pipe(P, r, k=10, m='hose', bend=0.03, caps=True, kb=5):
    return sweep(fillet_path(P, bend, kb), circ(r, k), m, caps=caps)


# ------------------------------------------------------------------ hardware
def hexagon(af):
    return circ(af / np.sqrt(3), 6, a0=30)


def bolt(d=0.008, m='steel_dark', head=None, l=0.0, washer=True, seg=12):
    """flange bolt, head up along +z with its seat at z=0"""
    af = d * 1.55
    h = d * 0.75
    out = M()
    if washer:
        out = out + cyl(d * 1.12, d * 0.22, seg + 4, d * 0.06, m, 'z', (0, 0, d * 0.11), nb=1)
    out = out + extrude(hexagon(af), h, d * 0.10, m, d * 0.18, nb=1)
    if l > 0:
        out = out + cyl(d / 2, l, seg, d * 0.08, m, 'z', (0, 0, -l / 2), nb=1)
    return out


def bolts_at(pts, d=0.008, direction=(0, 0, 1), m='steel_dark', l=0.0):
    b = bolt(d, m, l=l).xf(basis(direction))
    out = M()
    for p in pts:
        out = out + b.at(p)
    return out


def gear_outline(z, m, clear=0.25, add=1.0, pts=4, back=0.0):
    """involute spur outline (20 deg), centred on the origin"""
    rp = m * z / 2
    rb = rp * np.cos(np.radians(20))
    ra = rp + add * m
    rf = max(rp - (1 + clear) * m, rp * 0.5)
    inv = lambda r: np.sqrt(max(r * r / rb / rb - 1, 0)) - np.arctan(np.sqrt(max(r * r / rb / rb - 1, 0)))
    half = np.pi / 2 / z + inv(rp) - back
    rs = np.linspace(max(rb, rf * 1.001), ra, pts)
    p = []
    for i in range(z):
        a0 = 2 * np.pi * i / z
        L = [(r, a0 - (half - inv(r))) for r in rs]
        R = [(r, a0 + (half - inv(r))) for r in rs[::-1]]
        lo = L[0][1]
        hi = R[-1][1]
        q = [(rf, lo - 0.10 * (2 * np.pi / z - (hi - lo)))] if rb > rf else []
        q2 = [(rf, hi + 0.10 * (2 * np.pi / z - (hi - lo)))] if rb > rf else []
        for r, a in q + L + R + q2:
            p.append((r * np.cos(a), r * np.sin(a)))
    return np.array(p)


def helical_gear(z, m, w, helix=20, bore=0.0, mat='steel', steps=4, web=None, bev=None, axis='x', hand=1, holes=0):
    """helical gear along `axis`, centred. web=(hub_r, rim_r, web_thickness)"""
    prof = gear_outline(z, m)
    rp = m * z / 2
    tw = np.tan(np.radians(helix)) * w / rp * hand
    zs = np.linspace(-w / 2, w / 2, steps + 1)
    c = 0.35 * m if bev is None else bev
    rows = (
        [(-w / 2, 1 - c / rp * 1.2)]
        + [(-w / 2 + c, 1.0)]
        + [(z0, 1.0) for z0 in zs[1:-1]]
        + [(w / 2 - c, 1.0)]
        + [(w / 2, 1 - c / rp * 1.2)]
    )
    k = len(prof)
    e = nrm(np.roll(prof, -1, 0) - prof)
    en = np.stack([e[:, 1], -e[:, 0]], 1)
    ep = np.roll(en, 1, 0)
    # keep flanks crisp: split every vertex
    V = []
    N = []
    for z0, s in rows:
        a = tw * (z0 / w)
        ca, sa = np.cos(a), np.sin(a)
        R = np.array([[ca, -sa], [sa, ca]])
        q = prof * s @ R.T
        V.append(np.c_[q, np.full(k, z0)])
        N.append(np.c_[nrm(en + ep) @ R.T, np.zeros(k)])
    V = np.vstack(V)
    T = []
    i = np.arange(k)
    j = (i + 1) % k
    for r in range(len(rows) - 1):
        T += [np.c_[i + r * k, j + r * k, i + (r + 1) * k], np.c_[j + r * k, j + (r + 1) * k, i + (r + 1) * k]]
    side = flat_mesh(V, np.vstack(T), mat, crease=38)
    out = side
    rf = rp - 1.25 * m
    # end faces
    s = rows[0][1]
    for z0, sg in ((-w / 2, -1), (w / 2, 1)):
        a = tw * (z0 / w)
        ca, sa = np.cos(a), np.sin(a)
        R = np.array([[ca, -sa], [sa, ca]])
        inner = web[1] if web else max(bore, 1e-4)
        ring = Polygon(prof * s @ R.T, [circ(inner, 64)] if inner > 1e-3 else [])
        V2, T2, _ = tri2d(ring.buffer(0), 'p')
        out = out + M(np.c_[V2, np.full(len(V2), z0)], np.tile([0, 0, sg], (len(V2), 1)).astype(float), T2 if sg > 0 else T2[:, ::-1], mat)
    if web:
        hub, rim, tw_ = web
        f = min(0.006, (rim - hub) * 0.25)
        for sg in (-1, 1):
            p = [
                (w / 2, rim),
                (w / 2 - 0.002, rim - 0.0015),
                (tw_ / 2 + f, rim - 0.003),
                (tw_ / 2, rim - 0.003 - f),
                (tw_ / 2, hub + f + 0.002),
                (tw_ / 2 + f, hub + 0.002),
                (w / 2 - 0.0015, hub),
                (w / 2, hub - 0.0015),
                (w / 2, max(bore, 0)),
            ]
            q = lathe(p, 64, mat, 'z', 35)
            fn = q if sg > 0 else q.mir('z')
            out = out + fn
        if holes:
            pass
    if bore > 0:
        out = out + lathe([(w / 2, bore), (-w / 2, bore)], 48, mat, 'z')
    return ext_axis(out, axis)


def coil_spring(R, r, h, turns, k=10, n_per=20, m='spring', flat_ends=True):
    """helical compression spring along z, from 0 to h"""
    n = int(turns * n_per)
    t = np.linspace(0, 1, n + 1)
    a = 2 * np.pi * turns * t
    e = 0.75 / turns
    f = np.interp(t, [0, e, 1 - e, 1], [r / h, (r * 2.1) / h, 1 - (r * 2.1) / h, 1 - r / h]) if flat_ends else t
    # monotone pitch
    P = np.stack([R * np.cos(a), R * np.sin(a), f * h], 1)
    return sweep(P, circ(r, k), m, up=np.array([1.0, 0, 0]))


# ------------------------------------------------------------------ signed distance castings
def _smin(a, b, k):
    if k <= 0:
        return np.minimum(a, b)
    h = np.maximum(k - np.abs(a - b), 0) / k
    return np.minimum(a, b) - h * h * h * k / 6


class SDF:
    """tiny signed-distance toolkit; f maps (n,3)->(n,)"""

    def __init__(s, f, lo, hi):
        s.f = f
        s.lo = np.asarray(lo, float)
        s.hi = np.asarray(hi, float)

    def __or__(s, o):
        return s.union(o, 0)

    def union(s, o, k=0.01):
        return SDF(lambda p: _smin(s.f(p), o.f(p), k), np.minimum(s.lo, o.lo), np.maximum(s.hi, o.hi))

    def cut(s, o, k=0.004):
        return SDF(lambda p: -_smin(-s.f(p), o.f(p), k), s.lo, s.hi)

    def inter(s, o, k=0.004):
        return SDF(lambda p: -_smin(-s.f(p), -o.f(p), k), np.maximum(s.lo, o.lo), np.minimum(s.hi, o.hi))

    def shell(s, t):
        return SDF(lambda p: np.maximum(s.f(p), -(s.f(p) + t)), s.lo, s.hi)

    def grow(s, r):
        return SDF(lambda p: s.f(p) - r, s.lo - r, s.hi + r)

    def move(s, t):
        t = np.asarray(t, float)
        return SDF(lambda p: s.f(p - t), s.lo + t, s.hi + t)

    def disp(s, g, pad=0.01):
        return SDF(lambda p: s.f(p) - g(p), s.lo - pad, s.hi + pad)

    def mirror(s, k=0.0):
        """union with the mirror image in y"""
        lo = s.lo.copy()
        hi = s.hi.copy()
        a = max(abs(lo[1]), abs(hi[1]))
        lo[1] = -a
        hi[1] = a
        return SDF(lambda p: _smin(s.f(p), s.f(p * [1, -1, 1]), k), lo, hi)

    def absy(s):
        lo = s.lo.copy()
        hi = s.hi.copy()
        a = max(abs(lo[1]), abs(hi[1]))
        lo[1] = -a
        hi[1] = a

        def g(p):
            q = p.copy()
            q[:, 1] = np.abs(q[:, 1])
            return s.f(q)

        return SDF(g, lo, hi)

    def mesh(s, h=0.004, m='cast_al', target=None, pad=None, clip=None, crease=None, keep=None):
        from skimage.measure import marching_cubes

        pad = 2.5 * h if pad is None else pad
        lo = s.lo - pad
        hi = s.hi + pad
        n = np.maximum(np.ceil((hi - lo) / h).astype(int) + 1, 4)
        # coarse pass to skip empty blocks
        B = 8
        nb = np.ceil((n - 1) / B).astype(int)
        n = nb * B + 1
        vol = np.full(n, 1.0, np.float32)
        cx = [lo[i] + (np.arange(nb[i]) + 0.5) * B * h for i in range(3)]
        C = np.stack(np.meshgrid(*cx, indexing='ij'), -1).reshape(-1, 3)
        dc = np.empty(len(C))
        for i in range(0, len(C), 200000):
            dc[i : i + 200000] = s.f(C[i : i + 200000])
        rad = B * h * np.sqrt(3) / 2 * 1.35 + h
        act = np.nonzero(np.abs(dc) < rad)[0]
        sgn = np.sign(dc).reshape(nb)
        ii = np.stack(np.unravel_index(np.arange(len(C)), nb), 1)
        for q in np.nonzero(np.abs(dc) >= rad)[0]:
            a = ii[q] * B
            vol[a[0] : a[0] + B + 1, a[1] : a[1] + B + 1, a[2] : a[2] + B + 1] = sgn[tuple(ii[q])] * 1.0
        off = np.stack(np.meshgrid(*[np.arange(B + 1)] * 3, indexing='ij'), -1).reshape(-1, 3)
        CH = 256
        for i in range(0, len(act), CH):
            a = ii[act[i : i + CH]] * B
            idx = (a[:, None, :] + off[None]).reshape(-1, 3)
            v = s.f(lo + idx * h)
            vol[idx[:, 0], idx[:, 1], idx[:, 2]] = v
        V, T, _, _ = marching_cubes(vol, 0.0)
        V = lo + V * h
        T = T[:, ::-1]
        if keep is not None:
            pass
        if target or True:
            import fast_simplification as fs

            tgt = target or int(len(T) * 0.25)
            if len(T) > tgt:
                V, T = fs.simplify(V.astype(np.float32), T.astype(np.int32), target_count=int(tgt), agg=3)
                V = V.astype(float)
        g = s.g(V, h * 0.35)
        V = V - nrm(g) * (np.clip(s.f(V), -h, h) / np.maximum(np.linalg.norm(g, axis=1), 0.3))[:, None]
        N = nrm(s.g(V, h * 0.30))
        # drop slivers and fix orientation
        fn = np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]])
        ok = np.linalg.norm(fn, axis=1) > 1e-13
        T = T[ok]
        fn = fn[ok]
        if ((fn * N[T].mean(1)).sum(1) < 0).mean() > 0.5:
            T = T[:, ::-1]
        r = M(V, N, T, m)
        if crease:
            r = flat_mesh(V, T, m, crease)
        return r

    def g(s, p, h):
        o = np.empty_like(p)
        for i in range(3):
            d = np.zeros(3)
            d[i] = h
            o[:, i] = s.f(p + d) - s.f(p - d)
        return o / (2 * h)


def sd_box(c, half, r=0.003, R=None):
    c = np.asarray(c, float)
    half = np.asarray(half, float)
    b = half - r
    Ri = None if R is None else np.asarray(R, float).T

    def f(p):
        q = p - c
        if Ri is not None:
            q = q @ Ri.T
        q = np.abs(q) - b
        return np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(1), 0) - r

    ext = half if R is None else np.abs(np.asarray(R)) @ half
    return SDF(f, c - ext, c + ext)


def sd_cyl(a, b, r, rd=0.003):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    d = b - a
    L = np.linalg.norm(d)
    u = d / L

    def f(p):
        q = p - a
        t = q @ u
        rad = np.linalg.norm(q - t[:, None] * u, axis=1)
        dx = rad - (r - rd)
        dy = np.abs(t - L / 2) - (L / 2 - rd)
        return np.minimum(np.maximum(dx, dy), 0) + np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) - rd

    e = r * np.sqrt(np.maximum(1 - u * u, 0))
    return SDF(f, np.minimum(a, b) - e, np.maximum(a, b) + e)


def sd_cap(a, b, r0, r1=None):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    r1 = r0 if r1 is None else r1
    d = b - a
    L2 = d @ d

    def f(p):
        t = np.clip((p - a) @ d / L2, 0, 1)
        return np.linalg.norm(p - a - t[:, None] * d, axis=1) - (r0 + (r1 - r0) * t)

    rr = max(r0, r1)
    return SDF(f, np.minimum(a, b) - rr, np.maximum(a, b) + rr)


def sd_sph(c, r):
    c = np.asarray(c, float)
    return SDF(lambda p: np.linalg.norm(p - c, axis=1) - r, c - r, c + r)


def sd_ell(c, r):
    c = np.asarray(c, float)
    r = np.asarray(r, float)

    def f(p):
        q = p - c
        k0 = np.linalg.norm(q / r, axis=1)
        k1 = np.linalg.norm(q / (r * r), axis=1)
        return k0 * (k0 - 1) / np.maximum(k1, 1e-9)

    return SDF(f, c - r, c + r)


def sd_ext(poly, axis, a0, a1, rd=0.003, res=0.002):
    """extrusion of a shapely polygon along an axis; polygon coords are the two other axes in xyz order"""
    from scipy.ndimage import distance_transform_edt, map_coordinates
    import cv2

    ax = 'xyz'.index(axis)
    oth = [i for i in range(3) if i != ax]
    x0, y0, x1, y1 = poly.bounds
    pad = 0.06
    W = int((x1 - x0 + 2 * pad) / res) + 1
    H = int((y1 - y0 + 2 * pad) / res) + 1
    SS = 8
    img = np.zeros((H, W), np.uint8)

    def tp(c):
        return np.round((np.asarray(c)[:, :2] - [x0 - pad, y0 - pad]) / res * SS).astype(np.int32)

    polys = poly.geoms if hasattr(poly, 'geoms') else [poly]
    for g in polys:
        cv2.fillPoly(img, [tp(g.exterior.coords)], 1, shift=3)
        for h in g.interiors:
            cv2.fillPoly(img, [tp(h.coords)], 0, shift=3)
    d = (distance_transform_edt(1 - img) - distance_transform_edt(img)) * res
    d = cv2.GaussianBlur(d.astype(np.float32), (0, 0), 1.0)
    lo = np.empty(3)
    hi = np.empty(3)
    lo[ax], hi[ax] = a0, a1
    lo[oth] = [x0, y0]
    hi[oth] = [x1, y1]
    mid, hl = (a0 + a1) / 2, (a1 - a0) / 2

    def f(p):
        u = (p[:, oth[0]] - (x0 - pad)) / res
        v = (p[:, oth[1]] - (y0 - pad)) / res
        uc = np.clip(u, 0, W - 1.001)
        vc = np.clip(v, 0, H - 1.001)
        e = map_coordinates(d, [vc, uc], order=1, mode='nearest') + np.hypot(u - uc, v - vc) * res
        dx = e + rd
        dy = np.abs(p[:, ax] - mid) - (hl - rd)
        return np.minimum(np.maximum(dx, dy), 0) + np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) - rd

    return SDF(f, lo, hi)


def sd_tube(P, r):
    """round tube through a polyline"""
    P = np.asarray(P, float)
    A = P[:-1]
    D = P[1:] - P[:-1]
    L2 = (D * D).sum(1)

    def f(p):
        best = np.full(len(p), 1e9)
        for a, d, l in zip(A, D, L2):
            t = np.clip((p - a) @ d / l, 0, 1)
            q = p - a - t[:, None] * d
            best = np.minimum(best, (q * q).sum(1))
        return np.sqrt(best) - r

    return SDF(f, P.min(0) - r, P.max(0) + r)


def union(items, k=0.01):
    r = items[0]
    for i in items[1:]:
        r = r.union(i, k)
    return r


def polar(n, r, a0=0, axis='x', c=(0, 0, 0)):
    a = np.radians(a0) + np.arange(n) * 2 * np.pi / n
    u, v = r * np.cos(a), r * np.sin(a)
    z = np.zeros(n)
    P = {'x': np.stack([z, u, v], 1), 'y': np.stack([u, z, v], 1), 'z': np.stack([u, v, z], 1)}[axis]
    return P + np.asarray(c, float)


def refine_edges(m, L):
    from tree import refine

    return refine(m, L)


def warp(m, fn, crease=40):
    """displace vertices with fn(V)->V and rebuild normals, keeping materials"""
    out = M()
    for k in np.unique(m.m):
        T = m.T[m.m[m.T[:, 0]] == k]
        q = flat_mesh(fn(m.V), T, 0, crease)
        q.m[:] = k
        out = out + q
    return out


def arc_pts(r, a0, a1, n, c=(0, 0)):
    a = np.radians(np.linspace(a0, a1, n))
    return np.stack([c[0] + r * np.cos(a), c[1] + r * np.sin(a)], 1)


def bushing(c, axis, r=0.024, l=0.05, m='rubber', sleeve='steel', rin=0.007):
    """rubber bush: steel outer can, rubber, inner sleeve"""
    R = basis(axis)
    a = (
        cyl(r, l * 0.86, 24, 0.0015, sleeve, 'z', rin=r - 0.003)
        + cyl(r - 0.003, l * 0.8, 24, 0.002, m, 'z', rin=rin + 0.004)
        + cyl(rin + 0.004, l, 18, 0.001, sleeve, 'z', rin=rin)
    )
    return a.xf(R, c)


def link(a, b, r0=0.018, w=0.020, m='cast_al', bush=(True, True), axis=((1, 0, 0), (1, 0, 0)), er=0.028, el=0.046, bend=0.0, flat=0.6):
    """forged suspension link with eyes at both ends"""
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    d = nrm(b - a)
    L = np.linalg.norm(b - a)
    s = sd_cap(a + d * er * 0.5, b - d * er * 0.5, w * 0.8, w * 0.8)
    up = nrm(np.cross(d, [1, 0, 0]))
    side = np.cross(up, d)
    # I-section: two pockets
    p0 = a + d * (er + 0.02)
    p1 = b - d * (er + 0.02)
    s2 = s
    for sg in (1, -1):
        s2 = s2.cut(sd_cap(p0 + up * sg * w * 1.05, p1 + up * sg * w * 1.05, w * 0.62), 0.006)
    eyes = [
        sd_cyl(a - nrm(axis[0]) * el * 0.43, a + nrm(axis[0]) * el * 0.43, er, 0.003),
        sd_cyl(b - nrm(axis[1]) * el * 0.43, b + nrm(axis[1]) * el * 0.43, er, 0.003),
    ]
    s2 = union([s2] + eyes, 0.016)
    for p, ax, bu in zip((a, b), axis, bush):
        s2 = s2.cut(sd_cyl(p - nrm(ax) * el, p + nrm(ax) * el, er - 0.0055, 0.001), 0.002)
    out = s2.mesh(0.0042, m, target=2200)
    for p, ax, bu in zip((a, b), axis, bush):
        if bu:
            out = out + bushing(p, ax, er - 0.0055, el)
        else:
            out = out + ball_joint(p, ax)
    return out


def ball_joint(p, axis, r=0.018):
    R = basis(axis)
    a = lathe(
        [(-0.020, 0), (-0.020, r * 1.05), (-0.004, r * 1.1), (0.004, r * 0.95), (0.014, r * 0.78), (0.024, r * 0.52), (0.026, 0.0062)],
        20,
        ['steel', 'steel', 'steel', 'hose', 'hose', 'hose'],
        'z',
        40,
    ) + cyl(0.0062, 0.05, 14, 0.001, 'steel', 'z', (0, 0, 0.03))
    a = a + extrude(hexagon(0.017), 0.009, 0.001, 'steel_dark', 0.046)
    return a.xf(R, p)
