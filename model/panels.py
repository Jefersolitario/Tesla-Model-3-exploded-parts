"""Cut the analytic skin into real panels: trimmed, adaptively meshed, with rolled edges."""

import numpy as np
import triangle as tr
from shapely.geometry import Polygon, LineString, MultiPolygon, box as sbox
from shapely.geometry.polygon import orient
from shapely import affinity
import surf as S
from geom import M, nrm, MID, tri2d, round_poly


# ---------------------------------------------------------------- charts
class Chart:
    def lift(s, uv, f=S.F, off=0.0):
        uv = np.asarray(uv, float).reshape(-1, 2)
        o, d = s.ray(uv)
        P, ok = S.project_ray(o, d, f, 0.0, s.far, 90, off)
        if not ok.all():
            bad = ~ok
            good = np.nonzero(ok)[0]
            if len(good) == 0:
                raise ValueError('chart misses the surface')
            for i in np.nonzero(bad)[0]:
                j = good[np.argmin(((uv[good] - uv[i]) ** 2).sum(1))]
                t = np.linalg.norm(P[j] - o[j])
                P[i] = o[i] + d[i] * t
            s.missed = getattr(s, 'missed', 0) + bad.sum()
        return P


class Planar(Chart):
    """parallel projection: d = viewing direction, u,v = in-plane axes"""

    def __init__(s, d, u, v, back=3.0, far=2.78):
        s.d = nrm(d)
        s.u = nrm(u)
        s.v = nrm(v)
        s.back = back
        s.far = far

    def ray(s, uv):
        o = uv[:, :1] * s.u + uv[:, 1:] * s.v - s.d * s.back
        return o, np.broadcast_to(s.d, o.shape)

    def to2(s, P):
        P = np.asarray(P, float)
        return np.stack([P @ s.u, P @ s.v], -1)


class Cyl(Chart):
    """rays towards a vertical axis at (x0,0); u = R*phi, v = z. sgn=+1 front, -1 rear"""

    def __init__(s, x0, R=0.8, sgn=1, far=2.0, tilt=0.0):
        s.x0 = x0
        s.R = R
        s.sgn = sgn
        s.far = far
        s.tl = tilt

    def ray(s, uv):
        ph = uv[:, 0] / s.R
        e = np.stack([s.sgn * np.cos(ph), np.sin(ph), 0 * ph], 1)
        o = np.array([s.x0, 0, 0]) + e * s.far + np.c_[0 * ph, 0 * ph, uv[:, 1]]
        return o, -e

    def to2(s, P):
        P = np.asarray(P, float)
        ph = np.arctan2(P[..., 1], s.sgn * (P[..., 0] - s.x0))
        return np.stack([ph * s.R, P[..., 2]], -1)


SIDE = Planar((0, -1, 0), (1, 0, 0), (0, 0, 1))
TOP = Planar((0, 0, -1), (1, 0, 0), (0, 1, 0))


def tilt(a):
    a = np.radians(a)
    return Planar((0, -np.cos(a), -np.sin(a)), (1, 0, 0), (0, -np.sin(a), np.cos(a)))


def tiltx(a, sgn=-1):
    """looking forward-and-down (sgn=-1: from behind, +1: from the front)"""
    a = np.radians(a)
    d = np.array([-sgn * np.cos(a), 0, -np.sin(a)])
    return Planar(
        d,
        (0, 1, 0),
        (-sgn * np.sin(a) * -1 * -1, 0, np.cos(a)) if False else np.cross(d, (0, 1, 0)) * (-1 if np.cross(d, (0, 1, 0))[2] < 0 else 1),
    )


FRONT = Cyl(1.50, 0.80, 1)
REAR = Cyl(-1.62, 0.80, -1)


# ---------------------------------------------------------------- outline helpers
def resample(P, h, closed=False, keep_deg=20):
    """resample a polyline at spacing h keeping its corners"""
    P = np.asarray(P, float)
    if closed and np.linalg.norm(P[0] - P[-1]) > 1e-9:
        P = np.vstack([P, P[:1]])
    d = np.linalg.norm(np.diff(P, axis=0), axis=1)
    P = P[np.r_[True, d > 1e-9]]
    e = nrm(np.diff(P, axis=0))
    turn = np.degrees(np.arccos(np.clip((e[1:] * e[:-1]).sum(1), -1, 1)))
    cor = [0] + [i + 1 for i in np.nonzero(turn > keep_deg)[0]] + [len(P) - 1]
    out = []
    for a, b in zip(cor[:-1], cor[1:]):
        q = P[a : b + 1]
        L = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
        n = max(1, int(np.ceil(L[-1] / h - 0.3)))
        t = np.linspace(0, L[-1], n + 1)
        out.append(np.stack([np.interp(t, L, q[:, k]) for k in range(q.shape[1])], 1)[:-1])
    r = np.vstack(out)
    return r if closed else np.vstack([r, P[-1:]])


def curve2(pts, n=60):
    """smooth open curve through points (centripetal spline)"""
    from geom import spline_pts

    return spline_pts(np.asarray(pts, float), n)


def poly_from(chart, *segs3):
    """polygon in a chart from consecutive 3D polylines"""
    q = np.vstack([chart.to2(s) for s in segs3])
    p = Polygon(q)
    return p if p.is_valid else p.buffer(0)


def biggest(p):
    if isinstance(p, MultiPolygon) or p.geom_type == 'GeometryCollection':
        gs = [g for g in p.geoms if g.geom_type == 'Polygon']
        return max(gs, key=lambda g: g.area)
    return p


# ---------------------------------------------------------------- mesher
def _dp3(P, N, tol, hmax, ang, closed):
    """thin a dense 3D polyline: chord error, segment length and normal change all bounded. Returns indices"""
    n = len(P)
    cn = np.cos(np.radians(ang))

    def span(i0, i1, out):
        st = [(i0, i1)]
        while st:
            a, b = st.pop()
            if b - a < 2:
                continue
            A, B = P[a % n], P[b % n]
            ids = np.arange(a + 1, b)
            q = P[ids % n]
            d = B - A
            L2 = d @ d
            t = np.clip((q - A) @ d / max(L2, 1e-18), 0, 1)
            e = np.linalg.norm(q - A - t[:, None] * d, axis=1)
            k = int(np.argmax(e))
            if e[k] > tol:
                c = ids[k]
            elif np.sqrt(L2) > hmax or (N[a % n] @ N[b % n]) < cn:
                c = (a + b) // 2
            else:
                continue
            out.append(c)
            st += [(a, c), (c, b)]

    e = nrm(np.diff(np.vstack([P, P[:1]]) if closed else P, axis=0))
    if closed:
        turn = np.degrees(np.arccos(np.clip((e * np.roll(e, 1, 0)).sum(1), -1, 1)))
        cor = list(np.nonzero(turn > 25)[0])
        if len(cor) < 2:
            cor = sorted(set(cor + [0, n // 3, 2 * n // 3]))
        out = list(cor)
        for i0, i1 in zip(cor, cor[1:] + [cor[0] + n]):
            span(i0, i1, out)
        return np.array(sorted(set(int(i) % n for i in out)))
    out = [0, n - 1]
    span(0, n - 1, out)
    return np.array(sorted(set(int(i) for i in out)))


def mesh2(poly, h=0.04, hb=0.034, feats=(), chart=None, f=S.F, off=0.0, dev=4.5, hmin=0.006, it=7, tol=0.00016, dense=0.004):
    """adaptive triangulation of a chart-space polygon. Returns uv, P, N, T, loops"""
    from scipy.spatial import cKDTree

    poly = orient(biggest(poly), 1.0)
    pts = []
    seg = []
    loops = []
    hol = []
    PP = []
    NN = []

    def ev(uv):
        P = chart.lift(uv, f, off)
        return P, S.normal(P, f)

    def add(c, closed=True):
        q = resample(np.asarray(c), dense, closed)
        P, N = ev(q)
        k = _dp3(P, N, tol, hb, dev * 1.5, closed)
        s0 = len(pts)
        pts.extend(q[k].tolist())
        PP.append(P[k])
        NN.append(N[k])
        m = len(k)
        if closed:
            seg.extend([(s0 + i, s0 + (i + 1) % m) for i in range(m)])
            loops.append(np.arange(s0, s0 + m))
        else:
            seg.extend([(s0 + i, s0 + i + 1) for i in range(m - 1)])

    add(poly.exterior.coords)
    for hh in poly.interiors:
        add(hh.coords)
        r = Polygon(hh).representative_point()
        hol.append((r.x, r.y))
    inner = poly.buffer(-0.0055)
    for ft in feats:
        g = LineString(ft).intersection(inner)
        for l in (g.geoms if hasattr(g, 'geoms') else [g]):
            if l.geom_type == 'LineString' and l.length > 0.03:
                add(l.coords, False)
    base = np.array(pts)
    P = np.vstack(PP)
    N = np.vstack(NN)
    seg = np.array(seg)
    # hexagonal interior points
    x0, y0, x1, y1 = poly.bounds
    gy = np.arange(y0, y1 + h, h * 0.866)
    G = np.vstack(
        [
            np.c_[np.arange(x0 + (i % 2) * h / 2, x1 + h, h), np.full(len(np.arange(x0 + (i % 2) * h / 2, x1 + h, h)), yy)]
            for i, yy in enumerate(gy)
        ]
    )
    import shapely

    G = G[shapely.contains_xy(inner, G[:, 0], G[:, 1])]
    # keep clear of lines
    dl = []
    for a, b in seg:
        k = max(1, int(np.linalg.norm(base[a] - base[b]) / 0.008))
        t = np.linspace(0, 1, k + 1)[:, None]
        dl.append(base[a] * (1 - t) + base[b] * t)
    tree = cKDTree(np.vstack(dl))
    if len(G):
        G = G[tree.query(G)[0] > h * 0.42]
    uv = base
    if len(G):
        P1, N1 = ev(G)
        uv = np.vstack([uv, G])
        P = np.vstack([P, P1])
        N = np.vstack([N, N1])

    def cdt(uv):
        d = dict(vertices=uv, segments=seg)
        if hol:
            d['holes'] = np.array(hol)
        t = tr.triangulate(d, 'pYY')
        return t['triangles']

    T = cdt(uv)
    for _ in range(it):
        a, b, c = N[T[:, 0]], N[T[:, 1]], N[T[:, 2]]
        cs = np.stack([(a * b).sum(1), (b * c).sum(1), (c * a).sum(1)], 1)
        ed = np.degrees(np.arccos(np.clip(cs, -1, 1)))
        L = np.stack([np.linalg.norm(P[T[:, (k + 1) % 3]] - P[T[:, k]], axis=1) for k in range(3)], 1)
        score = np.where(L > hmin * 1.6, ed, 0)
        k = score.argmax(1)
        bad = score[np.arange(len(T)), k] > dev
        if bad.sum() < 3:
            break
        i = np.nonzero(bad)[0]
        q = (uv[T[i, k[i]]] + uv[T[i, (k[i] + 1) % 3]]) / 2
        # nudge points that fall on constrained segments towards the triangle centre
        cen = uv[T[i]].mean(1)
        dq = tree.query(q)[0]
        q = np.where((dq < hmin * 0.55)[:, None], cen, q)
        # thin
        order = np.argsort(-score[i, k[i]])
        q = q[order]
        t2 = cKDTree(uv)
        near = t2.query(q)[0]
        q = q[near > hmin * 0.55]
        keep = []
        t3 = cKDTree(q) if len(q) else None
        dead = np.zeros(len(q), bool)
        for j in range(len(q)):
            if dead[j]:
                continue
            keep.append(j)
            for m in t3.query_ball_point(q[j], hmin * 0.9):
                if m > j:
                    dead[m] = True
        q = q[keep]
        if len(q) == 0:
            break
        q = q[shapely.contains_xy(inner, q[:, 0], q[:, 1])]
        if len(q) == 0:
            break
        P1, N1 = ev(q)
        uv = np.vstack([uv, q])
        P = np.vstack([P, P1])
        N = np.vstack([N, N1])
        T = cdt(uv)
    U = uv[T]
    ar = (U[:, 1, 0] - U[:, 0, 0]) * (U[:, 2, 1] - U[:, 0, 1]) - (U[:, 1, 1] - U[:, 0, 1]) * (U[:, 2, 0] - U[:, 0, 0])
    T = T[np.abs(ar) > 1e-12]
    ar = ar[np.abs(ar) > 1e-12]
    T = np.where(ar[:, None] < 0, T[:, ::-1], T)
    fn = np.cross(P[T[:, 1]] - P[T[:, 0]], P[T[:, 2]] - P[T[:, 0]])
    if (fn * N[T[:, 0]]).sum(1).sum() < 0:
        T = T[:, ::-1]
        loops = [l[::-1] for l in loops]
    return uv, P, N, T, loops


def edge_dirs(P, N, lp, symy=True):
    """outward in-surface direction at each boundary vertex, plus symmetry-plane flags"""
    p = P[lp]
    n = N[lp]
    on = np.abs(p[:, 1]) < 1e-6
    nx = np.roll(p, -1, 0)
    pv = np.roll(p, 1, 0)
    e1 = nrm(nx - p)
    e0 = nrm(p - pv)
    o1 = nrm(np.cross(e1, n))
    o0 = nrm(np.cross(e0, n))
    if symy:
        s1 = on & np.roll(on, -1)  # segment i->i+1 lies on the centre plane
        s0 = np.roll(s1, 1)
        o0 = np.where((s0 & ~s1)[:, None], o1, o0)
        o1 = np.where((s1 & ~s0)[:, None], o0, o1)
        both = s0 & s1
    else:
        s1 = np.zeros(len(lp), bool)
        both = s1
    m = nrm(o0 + o1)
    k = 1 / np.clip((m * o0).sum(1), 0.5, 1)
    o = m * k[:, None]
    if symy:
        on2 = on
        o[on2, 1] = 0.0
        o[both] = 0
    return o, s1, both


def round_sym(poly, r, chart, f, off):
    """round the corners of a half panel, but not where it meets its mirror image"""
    c = np.asarray(poly.exterior.coords)
    on = np.abs(chart.lift(c, f, off)[:, 1]) < 1e-5
    if on.sum() < 2:
        return biggest(round_poly(poly, r))
    a = c[on]
    d = a.max(0) - a.min(0)
    ax = 1 if d[0] > d[1] else 0
    w0 = a[:, ax].mean()
    up = c[:, ax].mean() > w0
    o = [0, 0]
    o[ax] = w0
    big = poly.union(affinity.scale(poly, -1 if ax == 0 else 1, 1 if ax == 0 else -1, origin=tuple(o)).buffer(1e-7))
    b = [-9, -9, 9, 9]
    b[ax if up else ax + 2] = w0
    return biggest(round_poly(biggest(big), r).intersection(sbox(*b)))


def panel(
    poly,
    chart,
    f=S.F,
    mat='paint',
    inner='paint_in',
    h=0.050,
    hb=0.036,
    feats=(),
    gap=0.0020,
    r=0.0020,
    hem=0.011,
    lip=0.010,
    t=None,
    off=0.0,
    dev=5.0,
    back=True,
    hmin=0.008,
    sym=True,
    corner=0.0,
    frit=0.0,
    frit_mat='gloss_black',
    nr=3,
    bh=0.09,
):
    """sheet panel (t None: hemmed sheet metal) or solid plate of thickness t (glass, plastic)"""
    poly = biggest(poly)
    if corner > 0:
        poly = round_sym(poly, corner, chart, f, off) if sym else biggest(round_poly(poly, corner))
    uv, P, N, T, loops = mesh2(poly, h, hb, feats, chart, f, off, dev, hmin)
    out = M()
    base = P.copy()
    rings = []
    for lp in loops:
        o, s1, both = edge_dirs(P, N, lp, sym)
        e = P[lp] - o * gap  # finished edge
        base[lp] = P[lp] - o * (gap + r)
        rings.append((lp, o, s1, e, N[lp]))
    out = M(base, N, T, mat)
    for lp, o, s1, e, n in rings:
        k = len(lp)
        rows = []
        c = e - o * r - n * r
        on = nrm(np.where(np.linalg.norm(o, axis=1, keepdims=True) > 1e-6, o, n))
        for a in np.linspace(0, np.pi / 2, nr + 1):
            rows.append((c + r * (np.cos(a) * n + np.sin(a) * o), np.cos(a) * n + np.sin(a) * on))
        segm = ~s1
        i = np.arange(k)[segm]
        j = (i + 1) % k

        def strip(rows, mt, flip=False):
            V = np.vstack([q[0] for q in rows])
            NN = nrm(np.vstack([q[1] for q in rows]))
            TT = []
            for q in range(len(rows) - 1):
                a0, b0 = i + q * k, j + q * k
                TT += [np.c_[a0, a0 + k, b0], np.c_[b0, a0 + k, b0 + k]]
            return M(V, NN if not flip else -NN, np.vstack(TT) if not flip else np.vstack(TT)[:, ::-1], mt)

        s = strip(rows, mat)
        fn = np.cross(s.V[s.T[:, 1]] - s.V[s.T[:, 0]], s.V[s.T[:, 2]] - s.V[s.T[:, 0]])
        if (fn * s.N[s.T[:, 0]]).sum() < 0:
            s.T = s.T[:, ::-1]
            fl = True
        else:
            fl = False
        out = out + s
        dp = hem if t is None else t - 2 * r
        p0 = c + r * on * (np.linalg.norm(o, axis=1, keepdims=True) > 1e-6) + 0 * n
        p1 = p0 - n * dp
        w = strip([(p0, on), (p1, on)], mat if t is None else mat)
        if fl:
            w.T = w.T[:, ::-1]
        out = out + w
        if t is None:
            if lip > 0:
                q1 = p1 - on * lip
                l1 = strip([(p1, -n), (q1, -n)], inner)
                if fl:
                    l1.T = l1.T[:, ::-1]
                out = out + l1
                # inside faces of the hem so it reads as folded sheet
                l2 = strip([(q1 + n * 0.001, n), (p1 - on * 0.001 + n * 0.001, n)], inner)
                if fl:
                    l2.T = l2.T[:, ::-1]
                l3 = strip([(p1 - on * 0.001 + n * 0.001, -on), (p0 - on * 0.001, -on)], inner)
                if fl:
                    l3.T = l3.T[:, ::-1]
                out = out + l2 + l3
        else:
            rows = []
            c2 = p1 - r * on
            for a in np.linspace(np.pi / 2, np.pi, nr + 1):
                rows.append((c2 + r * (np.cos(a) * n + np.sin(a) * on), np.cos(a) * n + np.sin(a) * on))
            s2 = strip(rows, mat)
            if fl:
                s2.T = s2.T[:, ::-1]
            out = out + s2
    if back:
        th = 0.0036 if t is None else t
        if t is not None:
            b = M(base - N * th, -N, T[:, ::-1], mat if inner is None or t is not None else inner)
        else:
            # coarser inner skin
            q = biggest(poly.buffer(-(gap + r) * 0.8))
            uv2, P2, N2, T2, _ = mesh2(q, bh, 0.09, (), chart, f, off, dev * 1.9, hmin * 2.5, 4, tol=0.0010)
            b = M(P2 - N2 * th, -N2, T2[:, ::-1], inner)
        out = out + b
    if frit > 0:
        # printed black border on the inside of the glass
        ring = poly.difference(poly.buffer(-frit, join_style=1))
        # do not run the border along the symmetry plane
        c = np.asarray(poly.exterior.coords)
        g = biggest(ring)
        uv2, P2, N2, T2, _ = mesh2(ring_open(poly, frit, chart, f, off), h, 0.05, (), chart, f, off, dev * 1.5, hmin * 2, 3, tol=0.0004)
        z = M(P2 - N2 * (0.0007 if t is None else t * 0.35), N2, T2, frit_mat)
        zb = M(P2 - N2 * ((0.0009 if t is None else t) + 0.0004), -N2, T2[:, ::-1], frit_mat)
        out = out + z + zb
    return out


def ring_open(poly, w, chart, f, off):
    """band of width w inside poly, open where the outline runs along y=0"""
    c = np.asarray(poly.exterior.coords)
    P = chart.lift(c, f, off)
    on = np.abs(P[:, 1]) < 1e-5
    inner = poly.buffer(-w, join_style=1)
    if on.sum() >= 2:
        # extend the hole across the symmetry line
        a = c[on]
        lo = a.min(0)
        hi = a.max(0)
        ax = 0 if (hi - lo)[0] > (hi - lo)[1] else 1
        e = np.asarray(inner.exterior.coords)
        big = inner.buffer(1e-6)
        if ax == 0:  # symmetry line is along u, at v = const
            v0 = a[:, 1].mean()
            far = e[:, 1].max() if e[:, 1].mean() > v0 else e[:, 1].min()
            sl = [p for p in e if abs(p[1] - (v0 + np.sign(far - v0) * w)) < w * 0.02]
            u0 = min(p[0] for p in sl)
            u1 = max(p[0] for p in sl)
            big = big.union(
                sbox(
                    u0,
                    min(v0, v0 + np.sign(far - v0) * w * 1.02) - (1 if far > v0 else 0),
                    u1,
                    max(v0, v0 + np.sign(far - v0) * w * 1.02) + (0 if far > v0 else 1),
                )
            )
        else:
            u0_ = a[:, 0].mean()
            far = e[:, 0].max() if e[:, 0].mean() > u0_ else e[:, 0].min()
            sl = [p for p in e if abs(p[0] - (u0_ + np.sign(far - u0_) * w)) < w * 0.02]
            v0 = min(p[1] for p in sl)
            v1 = max(p[1] for p in sl)
            big = big.union(
                sbox(
                    min(u0_, u0_ + np.sign(far - u0_) * w * 1.02) - (1 if far > u0_ else 0),
                    v0,
                    max(u0_, u0_ + np.sign(far - u0_) * w * 1.02) + (0 if far > u0_ else 1),
                    v1,
                )
            )
        inner = big
    return poly.difference(inner)
