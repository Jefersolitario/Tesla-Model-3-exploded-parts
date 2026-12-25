"""Part tree + binary export"""

import numpy as np, json, zlib, gzip, base64, itertools
from geom import M, MATS, MID, nrm

GLASSY = {MID[m] for m in ('glass_dark', 'glass_clear', 'lens', 'red_lens')}


class Node:
    def __init__(
        s,
        id,
        label,
        mesh=None,
        off=(0, 0, 0),
        win=(0, 1),
        info='',
        ch=None,
        sym=False,
        flip=False,
        view=None,
        lift=0.0,
        rep=None,
        mat=None,
        hid=0,
        off2=None,
        win2=(0, 1),
    ):
        s.id = id
        s.label = label
        s.mesh = mesh
        s.off = tuple(float(v) for v in off)
        s.win = tuple(win)
        s.info = info
        s.ch = list(ch or [])
        s.sym = sym
        s.flip = int(flip)
        s.view = view
        s.lift = lift
        s.mat = mat
        s.rep = rep
        s.hid = hid
        s.off2 = None if off2 is None else tuple(float(v) for v in off2)
        s.win2 = tuple(win2)

    def add(s, *n):
        s.ch += [x for x in n if x is not None]
        return s

    def mirrored(s, frm, to, lab=None):
        """right-hand copy sharing the same geometry"""
        r = Node(
            s.id.replace(frm, to),
            lab(s.label) if lab else s.label,
            s.mesh,
            (s.off[0], -s.off[1], s.off[2]),
            s.win,
            s.info,
            [c.mirrored(frm, to, lab) for c in s.ch],
            s.sym,
            s.flip ^ 1,
            None if s.view is None else [-v if i % 2 == 0 else v for i, v in enumerate(s.view)],
            s.lift,
            rep=s.rep,
            mat=s.mat,
            hid=s.hid,
            off2=None if s.off2 is None else (s.off2[0], -s.off2[1], s.off2[2]),
            win2=s.win2,
        )
        return r

    def turned(s):
        """same parts turned half a revolution about the vertical axis through the origin"""
        s.flip ^= 3
        s.off = (-s.off[0], -s.off[1], s.off[2])
        for c in s.ch:
            c.turned()
        return s

    def walk(s, parent=None):
        yield s, parent
        for c in s.ch:
            yield from c.walk(s)

    def tris(s):
        return sum(
            (n.mesh.tris * (2 if n.sym else 1) * (len(n.rep) if n.rep is not None else 1)) for n, _ in s.walk() if n.mesh is not None
        )


def weld(m):
    """merge identical vertices, drop unused and degenerate"""
    if len(m.V) == 0:
        return m
    bad = ~(np.linalg.norm(m.N, axis=1) > 0.5)
    if bad.any():  # fall back to face normals
        fn = np.cross(m.V[m.T[:, 1]] - m.V[m.T[:, 0]], m.V[m.T[:, 2]] - m.V[m.T[:, 0]])
        acc = np.zeros_like(m.V)
        for k in range(3):
            np.add.at(acc, m.T[:, k], fn)
        m = m.copy()
        m.N[bad] = nrm(acc[bad] + 1e-15)
        z = np.linalg.norm(m.N, axis=1) < 0.5
        m.N[z] = [0, 0, 1]
    k = np.hstack([np.round(m.V * 1e5), np.round(m.N * 400), m.m[:, None]]).astype(np.int64)
    _, idx, inv = np.unique(k, axis=0, return_index=True, return_inverse=True)
    inv = inv.ravel()
    T = inv[m.T]
    ok = (T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])
    T = T[ok]
    a = m.V[idx]
    ar = np.linalg.norm(np.cross(a[T[:, 1]] - a[T[:, 0]], a[T[:, 2]] - a[T[:, 0]]), axis=1)
    T = T[ar > 1e-12]
    used = np.unique(T)
    re = np.full(len(idx), -1)
    re[used] = np.arange(len(used))
    r = M(m.V[idx][used], m.N[idx][used], re[T], 0)
    r.m = m.m[idx][used]
    return r


def simp(m, err=0.00025, nw=0.0022, keep=0.12):
    """quadric simplification that also respects normals; err in metres"""
    import meshoptimizer as mo

    if len(m.T) < 150:
        return m
    import ctypes as C
    from meshoptimizer._loader import lib

    sz = C.c_size_t
    fp = C.POINTER(C.c_float)
    up = C.POINTER(C.c_uint)
    dst = np.empty(m.T.size, np.uint32)
    idx = np.ascontiguousarray(m.T.astype(np.uint32).ravel())
    V = np.ascontiguousarray(m.V.astype(np.float32))
    at = np.ascontiguousarray(np.hstack([m.N, (m.m[:, None] * 1.0)]).astype(np.float32))
    w = np.array([nw, nw, nw, 0.5], np.float32)
    lib.meshopt_simplifyWithAttributes.restype = sz
    n = int(
        lib.meshopt_simplifyWithAttributes(
            dst.ctypes.data_as(up),
            idx.ctypes.data_as(up),
            sz(idx.size),
            V.ctypes.data_as(fp),
            sz(len(V)),
            sz(12),
            at.ctypes.data_as(fp),
            sz(16),
            w.ctypes.data_as(fp),
            sz(4),
            None,
            sz(int(m.T.size * keep) // 3 * 3),
            C.c_float(err),
            C.c_uint(4),
            None,
        )
    )
    r = M(m.V, m.N, dst[:n].reshape(-1, 3).astype(np.int64), 0)
    r.m = m.m
    return weld(r)


def refine(m, L=0.10, wide=0.014):
    """split long edges so per-vertex lighting has enough samples (conforming); slim slivers are left alone"""
    for _ in range(7):
        T = m.T
        n = len(T)
        P = m.V[T]
        el = np.stack(
            [
                np.linalg.norm(P[:, 1] - P[:, 0], axis=1),
                np.linalg.norm(P[:, 2] - P[:, 1], axis=1),
                np.linalg.norm(P[:, 0] - P[:, 2], axis=1),
            ],
            1,
        )
        ar2 = np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1)
        broad = ar2 / np.maximum(el.max(1), 1e-9) > wide
        E = np.sort(np.vstack([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]), 1)
        U, inv = np.unique(E, axis=0, return_inverse=True)
        inv = inv.ravel()
        e3 = inv.reshape(3, n).T
        # cut an edge when it is long and is (nearly) the longest of a broad triangle
        want = (el > L) & (el > el.max(1, keepdims=True) * 0.72) & broad[:, None]
        cut = np.zeros(len(U), bool)
        cut[e3[want]] = True
        if not cut.any():
            break
        # vertices split by normal or material share positions: cut the twins as well
        key = np.round((m.V[U[:, 0]] + m.V[U[:, 1]]) * 5e4).astype(np.int64)
        _, g = np.unique(key, axis=0, return_inverse=True)
        g = g.ravel()
        gc = np.zeros(g.max() + 1, bool)
        gc[g[cut]] = True
        cut = gc[g]
        mid = np.full(len(U), -1)
        ids = np.nonzero(cut)[0]
        mid[ids] = len(m.V) + np.arange(len(ids))
        V = np.vstack([m.V, (m.V[U[ids, 0]] + m.V[U[ids, 1]]) / 2])
        N = np.vstack([m.N, nrm(m.N[U[ids, 0]] + m.N[U[ids, 1]])])
        mm = np.concatenate([m.m, m.m[U[ids, 0]]])
        out = []
        c = mid[e3]
        k = (c >= 0).sum(1)
        out.append(T[k == 0])
        for r in range(3):
            q = np.nonzero((k == 1) & (c[:, r] >= 0))[0]
            a, b, d = T[q, r], T[q, (r + 1) % 3], T[q, (r + 2) % 3]
            x = c[q, r]
            out += [np.c_[a, x, d], np.c_[x, b, d]]
            q = np.nonzero((k == 2) & (c[:, r] < 0))[0]
            a, b, d = T[q, r], T[q, (r + 1) % 3], T[q, (r + 2) % 3]
            y, z = c[q, (r + 1) % 3], c[q, (r + 2) % 3]
            sw = np.linalg.norm(V[a] - V[y], axis=1) < np.linalg.norm(V[b] - V[z], axis=1)
            out += [
                np.c_[z, y, d],
                np.where(sw[:, None], np.c_[a, b, y], np.c_[a, b, z]),
                np.where(sw[:, None], np.c_[a, y, z], np.c_[z, b, y]),
            ]
        q = np.nonzero(k == 3)[0]
        a, b, d = T[q].T
        x, y, z = c[q].T
        out += [np.c_[a, x, z], np.c_[x, b, y], np.c_[z, y, d], np.c_[x, y, z]]
        r = M(V, N, np.vstack(out), 0)
        r.m = mm
        m = r
    return m


GLOSSY = {MID[k] for k in ('paint', 'glass_dark', 'glass_clear', 'lens', 'red_lens', 'mirror', 'gloss_black')}


def donors(m, dist=0.05, K=24):
    """index of the vertex to take light from (itself unless it is buried under other geometry of the same part)"""
    from embreex import rtcore_scene as rtcs
    from embreex.mesh_construction import TriangleMesh
    from scipy.spatial import cKDTree

    n = len(m.V)
    d = np.arange(n)
    if len(m.T) < 24:
        return d
    sc = rtcs.EmbreeScene()
    TriangleMesh(sc, m.V.astype(np.float32), m.T.astype(np.int32))
    rng = np.random.default_rng(1)
    hit = np.zeros(n)
    for k in range(K):
        r = rng.normal(size=3)
        r /= np.linalg.norm(r)
        w = nrm(m.N + r * 0.97)
        t = np.full(n, 1e6, np.float32)
        o = (m.V + m.N * 6e-4).astype(np.float32)
        q = sc.run(o, w.astype(np.float32), dists=np.full(n, dist, np.float32))
        hit += q >= 0
    bad = hit > K * 0.90
    if not bad.any() or bad.all():
        return d
    ok = np.nonzero(~bad)[0]
    ib = np.nonzero(bad)[0]
    A = np.hstack([m.V, m.N * 0.06])
    D, j = cKDTree(A[ok]).query(A[ib], distance_upper_bound=0.30)
    g = np.isfinite(D)
    d[ib[g]] = ok[j[g]]
    return d


def oct16(n):
    n = n / np.abs(n).sum(1, keepdims=True)
    xy = n[:, :2].copy()
    neg = n[:, 2] < 0
    s = np.where(n[:, :2] >= 0, 1.0, -1.0)
    xy[neg] = ((1 - np.abs(n[:, 1::-1])) * s)[neg]
    return np.clip(np.round(xy * 32767), -32767, 32767).astype(np.int16)


def order_mesh(m):
    """vertex cache + locality order"""
    import meshoptimizer as mo

    T = m.T.astype(np.uint32).ravel()
    out = np.empty_like(T)
    mo.optimize_vertex_cache(out, T, len(T), len(m.V))
    T = out
    _, first = np.unique(T, return_index=True)
    seq = T[np.sort(first)]
    re = np.empty(len(m.V), np.int64)
    re[seq] = np.arange(len(seq))
    r = M(m.V[seq], m.N[seq], re[T].reshape(-1, 3), 0)
    r.m = m.m[seq]
    return r


def zz(a):
    a = a.astype(np.int64)
    return np.where(a >= 0, a * 2, -a * 2 - 1).astype(np.uint32)


def export(root, path, L=0.12, meta=None, verbose=True):
    protos = {}
    plist = []
    nodes = []
    index = {}
    pos = []
    nor = []
    mat = []
    idx = []
    don = []
    vbase = 0
    for n, par in root.walk():
        rec = dict(id=n.id, n=n.label, p=index[par.id] if par else -1)
        if any(n.off):
            rec['o'] = [round(v, 4) for v in n.off]
        if n.win != (0, 1):
            rec['w'] = [round(v, 3) for v in n.win]
        if n.off2 is not None:
            rec['o2'] = [round(v, 4) for v in n.off2]
            rec['w2'] = [round(v, 3) for v in n.win2]
        if n.info:
            rec['d'] = n.info
        if n.mat:
            rec['m'] = n.mat
        if n.view:
            rec['v'] = [round(float(v), 3) for v in n.view]
        if n.lift:
            rec['l'] = n.lift
        if n.hid:
            rec['x'] = n.hid
        assert n.id not in index, n.id
        index[n.id] = len(nodes)
        if n.mesh is not None and len(n.mesh.T):
            k = id(n.mesh)
            if k not in protos:
                m0 = weld(n.mesh)
                gl = np.isin(m0.m, list(GLOSSY)).mean()
                ext_ = float(np.ptp(m0.V, axis=0).max())
                e_ = n.err if getattr(n, 'err', None) else float(np.clip(ext_ * 0.0007, 0.00006, 0.00042))
                m = m0 if gl > 0.30 else simp(m0, e_)
                m = weld(refine(m, L if gl > 0.30 else L * 1.45))
                g = np.isin(m.m[m.T[:, 0]], list(GLASSY))
                subs = []
                for sel in (~g, g):
                    if sel.any():
                        q = M(m.V, m.N, m.T[sel], 0)
                        q.m = m.m
                        subs.append(order_mesh(weld(q)))
                    else:
                        subs.append(None)
                V = np.vstack([q.V for q in subs if q])
                lo = V.min(0)
                hi = V.max(0)
                ext = np.maximum(hi - lo, 1e-6)
                p = dict(lo=[round(float(v), 6) for v in lo], ex=[round(float(v), 6) for v in ext], s=[])
                for q in subs:
                    if q is None:
                        p['s'].append([0, 0])
                        continue
                    pos.append(np.round((q.V - lo) / ext * 65535).astype(np.uint16))
                    nor.append(oct16(q.N))
                    mat.append(q.m)
                    idx.append(q.T.astype(np.uint32).ravel())
                    don.append(donors(q) - np.arange(len(q.V)))
                    p['s'].append([len(q.V), len(q.T)])
                protos[k] = len(plist)
                plist.append(p)
            rec['g'] = protos[k]
            if n.sym:
                rec['s'] = 1
            if n.flip:
                rec['f'] = n.flip
            if n.rep is not None:
                rec['r'] = [int(round(v * 10000)) for q in n.rep for v in q]
        nodes.append(rec)
    P = np.vstack(pos)
    N = np.vstack(nor)
    Mt = np.concatenate(mat)
    streams = []

    def planes(a16):
        a16 = a16.astype(np.uint16)
        return [(a16 & 255).astype(np.uint8), (a16 >> 8).astype(np.uint8)]

    # per-submesh delta coding
    off = np.r_[0, np.cumsum([len(p) for p in pos])]
    for c in range(3):
        d = np.concatenate([np.diff(p[:, c].astype(np.int32), prepend=0) for p in pos])
        z = zz(((d + 32768) % 65536) - 32768)
        streams += planes(z)
    for c in range(2):
        d = np.concatenate([np.diff(p[:, c].astype(np.int32), prepend=0) for p in nor])
        z = zz(((d + 32768) % 65536) - 32768)
        streams += planes(z)
    streams.append(Mt)
    dz = zz(np.concatenate(don))
    streams += [(dz & 255).astype(np.uint8), ((dz >> 8) & 255).astype(np.uint8), ((dz >> 16) & 255).astype(np.uint8)]
    # indices: distance from the running maximum (small numbers after ordering)
    ii = []
    for t in idx:
        hw = np.maximum.accumulate(np.r_[0, t[:-1].astype(np.int64) + 1]) if len(t) else t
        ii.append(hw - t.astype(np.int64))
    I = np.concatenate(ii)
    assert I.min() >= 0, I.min()
    I = I.astype(np.uint32)
    streams += [(I & 255).astype(np.uint8), ((I >> 8) & 255).astype(np.uint8), ((I >> 16) & 255).astype(np.uint8)]
    raw = b''.join(s.tobytes() for s in streams)
    gz = gzip.compress(raw, 9, mtime=0)
    man = dict(v=1, nv=int(len(P)), ni=int(len(I)), protos=plist, nodes=nodes, mats=MATS, **(meta or {}))
    open(path + '.bin.gz', 'wb').write(gz)
    J = lambda v: json.dumps(v, separators=(',', ':'))  # one part per line, easy to read and to change
    open(path + '.json', 'w').write(
        '{'
        + ',\n'.join('"%s":%s' % (k, '[\n' + ',\n'.join(map(J, v)) + '\n]' if k in ('nodes', 'protos') else J(v)) for k, v in man.items())
        + '}\n'
    )
    if verbose:
        ex = sum(
            (n.mesh is not None)
            * (2 if n.sym else 1)
            * (len(n.rep) if n.rep is not None else 1)
            * (plist[protos[id(n.mesh)]]['s'][0][1] + plist[protos[id(n.mesh)]]['s'][1][1])
            for n, _ in root.walk()
            if n.mesh is not None and len(n.mesh.T)
        )
        print(
            f'{len(nodes)} nodes, {len(plist)} meshes, stored {len(P)} verts / {len(I)//3} tris, expanded {ex} tris; raw {len(raw)/1e6:.2f} MB -> gz {len(gz)/1e6:.2f} MB, manifest {len(json.dumps(man))/1e3:.0f} kB'
        )
    return man
