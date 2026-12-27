"""The rear motor's field in all three dimensions, with the space past the end of the steel, where the copper turns around.

    python3 model/field3d.py        about 40 minutes on two cores; needs a C compiler. The results are kept in .cache/ends.npz

motor_solver.py works on a flat slice. That is right in the middle of the motor, where every slice looks like the next, and wrong at the
ends: there flux leaks out into the air, and the currents run around the motor instead of along it. This solves half the length of the
motor (the other half mirrors it) and one pole, 272,000 prisms and 142,000 unknowns, for 12 pairs of currents at 7 rotor positions.

A second way to write Maxwell's equations serves here, which also checks the first. The field strength is split into H = T0 - grad(W).
T0 is easy to write down: any field whose curl is the current, here one that points outwards and only exists where copper is. The rest,
W, is one unknown per node, and it follows from div B = 0. On a flat slice both ways agree within about 1 %."""

import base64
import ctypes
import gzip
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pypardiso
import scipy.sparse as sp
from scipy.interpolate import PchipInterpolator
from scipy.spatial import cKDTree

import motor_solver as MS
from motor_geom import *
from motor_solver import AIR, ALPHA0, BAR0, BR, IRON, KFE, MAGN, MAGP, MU0, MUR, PATHS, SHAFT, mesh_rotor, mesh_stator
from paths import CACHE, WEB

HERE = Path(__file__).resolve().parent
num = ctypes.c_double
NM = 135  # nodes per pole on the circle in the air gap: the rotor turns in steps of 60/135 degrees
D0 = np.radians(70.0)  # electrical angle at which the rotor's pole faces phase A
# the end turns: 8 mm straight out of the slot, then sideways by half a pole pitch, 41 mm high. Neighbouring layers lean opposite ways
LOW, TOP, TURN = 0.008, 0.041, np.radians(30)
# planes along the shaft (mm): from the middle of the motor to the end of the steel, and from there into the end space
INSIDE = np.array([0, 13, 25, 35.5, 44, 51, 56.5, 60.5, 63.3, 65.2, 66.3, 67]) / 1e3
BEYOND = np.array([0, 0.8, 1.8, 3.1, 4.8, 7, 10, 13.5, 17.5, 22, 27, 32, 37, 41, 47, 55]) / 1e3


def library():
    """compiles field3d.c when it is new"""
    src, out = HERE / "field3d.c", CACHE / "field3d.so"
    if not out.exists() or out.stat().st_mtime < src.stat().st_mtime:
        subprocess.run(["cc", "-O3", "-march=native", "-ffast-math", "-fopenmp", "-shared", "-fPIC", "-o", str(out), str(src), "-lm"], check=True)
    lib = ctypes.CDLL(str(out))
    lib.assemble.restype = lib.couple.restype = num
    # the steel curve, finely listed
    curve = PchipInterpolator(MS._B, MS._H)
    b, far = np.linspace(0, 2.3, 4000), np.linspace(2.3, 6, 400)[1:]
    H, B = np.r_[curve(b), MS._H[-1] + (far - 2.3) / MU0], np.r_[b, far]
    h0, n, top = 20.0, 6001, np.arcsinh(2.0e6 / 20.0)
    h = h0 * np.sinh(np.linspace(0, top, n))
    bb = np.interp(h, H, B)
    d = np.gradient(bb, h)
    d[0] = d[1]
    w = np.r_[0, np.cumsum((bb[1:] + bb[:-1]) / 2 * np.diff(h))]
    lib.table(n, num(top), num(h0), *(at(q) for q in (bb, np.maximum(d, MU0), w)))
    return lib


def at(a):
    assert a.flags["C_CONTIGUOUS"]
    return a.ctypes.data_as(ctypes.c_void_p)


class Prisms:
    """a flat mesh pulled along the shaft: V, T, R are its points, triangles and regions, dz the thickness of the layers, the first nin of them
    with steel. mat says for every layer and triangle: 0 air or copper, 1 steel sheets, 2 solid steel, 3 magnet"""

    def __init__(s, V, T, R, dz, nin, mat, push=None):
        s.lib, s.V, s.T, s.R = library(), V, np.ascontiguousarray(T, np.int32), R
        x, y = V[T, 0], V[T, 1]
        b = np.stack([y[:, 1] - y[:, 2], y[:, 2] - y[:, 0], y[:, 0] - y[:, 1]], 1)
        c = np.stack([x[:, 2] - x[:, 1], x[:, 0] - x[:, 2], x[:, 1] - x[:, 0]], 1)
        s.area = 0.5 * (x * b).sum(1)
        assert (s.area > 0).all()
        s.b, s.c = (np.ascontiguousarray(q / 2 / s.area[:, None]) for q in (b, c))
        s.E, s.edge, s.es = edges(T, len(V))
        s.dz = np.ascontiguousarray(dz, float)
        s.nin, s.nl, s.z = nin, len(dz), np.r_[0, np.cumsum(dz)]
        s.mat = np.ascontiguousarray(mat)
        push = np.zeros((len(T), 2)) if push is None else push  # what the magnets add to B (T)
        s.mx, s.my = (np.ascontiguousarray(push[:, k]) for k in (0, 1))
        s.direct = None

    def number(s, rep, sg):
        """which node stands for which (and with which sign): gives every free one a number and lists what the matrix looks like"""
        n = len(s.V)
        for _ in range(3):
            sg = sg * np.where(rep != rep[rep], sg[rep], 1)
            rep = rep[rep]
        free = rep == np.arange(n)
        num = -np.ones(n, np.int32)
        num[free] = np.arange(free.sum())
        s.nf, s.rep, s.sg = int(free.sum()), num[rep].astype(np.int32), sg.astype(float)
        t = s.rep[s.T]
        r, c = np.repeat(t, 3, 1).ravel(), np.tile(t, 3).ravel()
        A = sp.csr_matrix((np.ones(len(r)), (r, c)), (s.nf, s.nf))
        A.sum_duplicates()
        A.sort_indices()
        s.p2, i2 = A.indptr.astype(np.int32), A.indices.astype(np.int32)
        A.data = np.arange(A.nnz) + 1.0
        s.pos = np.ascontiguousarray((np.asarray(A[r, c]).ravel().astype(np.int64) - 1 - s.p2[r]).astype(np.int32))
        s.nnz, s.n = int((3 * (s.nl + 1) - 2) * A.nnz), (s.nl + 1) * s.nf
        ptr, ind, s.K = np.zeros(s.n + 1, np.int64), np.zeros(s.nnz, np.int32), np.zeros(s.nnz)
        s.lib.pattern(s.nl, s.nf, at(s.p2), at(i2), at(ptr), at(ind))
        s.full = (np.arange(s.nl + 1)[:, None] * s.nf + s.rep).ravel()
        s.sf = np.tile(s.sg, s.nl + 1)
        # the direct solver wants the upper half of the matrix
        row = np.repeat(np.arange(s.n), np.diff(ptr))
        up = np.where(ind >= row)[0]
        up = up[np.lexsort((ind[up], row[up]))]
        s.up, s.ui, s.uj = up, np.r_[0, np.cumsum(np.bincount(row[up], minlength=s.n))].astype(np.int32), ind[up].astype(np.int32)
        if s.direct:
            s.direct.free_memory(everything=True)
        s.direct, s.new = pypardiso.PyPardisoSolver(mtype=2), True

    def _mesh(s):
        return len(s.V), len(s.T), s.nl, len(s.E), at(s.T), at(s.edge), at(s.es), at(s.b), at(s.c), at(s.area), at(s.dz), at(s.mat)

    def energy(s, W, want=0, B=None):
        """the energy, how it changes with every unknown and, if wanted, its second derivatives (in s.K) and B in every prism"""
        r = np.zeros_like(W)
        F = s.lib.assemble(
            *s._mesh(), at(s.mx), at(s.my), num(MUR), num(KFE), num(MU0 / (1 - KFE)), at(s.t), at(W), at(r), want, at(s.rep), at(s.sg), s.nf, at(s.p2),
            at(s.pos), at(s.K), ctypes.c_long(s.nnz), at(B) if B is not None else None,
        )  # fmt: skip
        return F, np.bincount(s.full, weights=r * s.sf, minlength=s.n)

    def invert(s, rhs, afloat=False):
        """solves the linear equations of one step for one or more right-hand sides. afloat: W has no fixed point, so one is chosen"""
        A = sp.csr_matrix((s.K[s.up], s.uj, s.ui), (s.n, s.n))
        A.has_sorted_indices = True
        if afloat:
            A.data[0] *= 2
        s.direct.set_phase(12 if s.new else 22)
        s.direct._call_pardiso(A, np.zeros((s.n, 1)))
        s.new = False
        s.direct.set_phase(33)
        return s.direct._call_pardiso(A, np.asfortranarray(rhs))

    def far(s, slope, f):
        """how far to go along a step: to where the energy stops falling. slope: how fast it falls at the start, f: the same further on"""
        lo, flo, hi, fhi, a = 0.0, slope, None, None, 1.0
        for _ in range(8):
            g = f(a)
            if abs(g) <= 0.25 * abs(slope):
                break
            if g < 0:
                lo, flo = a, g
            else:
                hi, fhi = a, g
            a = 2 * a if hi is None else lo + (hi - lo) * min(0.9, max(0.1, flo / (flo - fhi)))
        return a

    def couple(s, W, patterns, q=-1):
        """how the field meets currents of one ampere, given as T0 along the edges: the flux each pattern catches. For pattern q also what one more
        ampere of it changes in the equations, and in its own flux"""
        flux, r, patterns = np.zeros(len(patterns)), np.zeros_like(W), np.ascontiguousarray(patterns)
        own = s.lib.couple(*s._mesh(), num(KFE), num(MU0 / (1 - KFE)), at(s.t), at(W), len(patterns), at(patterns), at(flux), q, at(r))
        return flux, own, np.bincount(s.full, weights=r * s.sf, minlength=s.n) if q >= 0 else None

    def finish(s, W):
        s.W, B = W, np.zeros((s.nl * len(s.T), 3))
        s.energy(W, 0, B)
        s.B = B.reshape(s.nl, -1, 3)

    def shear(s, bore, middle, rotor, stator):
        """torque (Nm) of every layer: the magnetic shear stress averaged over the air gap. stator: which triangles belong to it"""
        c = s.V[s.T].mean(1)
        r, T, gap = np.hypot(*c.T), np.zeros(s.nl), s.R == s.GAP
        for q, w in ((gap & stator & (r < bore), bore - middle), (gap & ~stator & (r > rotor), middle - rotor)):
            br = (s.B[:, q, 0] * c[q, 0] + s.B[:, q, 1] * c[q, 1]) / r[q]
            bt = (-s.B[:, q, 0] * c[q, 1] + s.B[:, q, 1] * c[q, 0]) / r[q]
            T += (r[q] * br * bt * s.area[q]).sum(1) * s.dz / w / MU0 / 2
        return T

    def around(s, sides, sign, angle):
        """B at the nodes of the planes past the steel, from the prisms that meet there: averages weighted by size, first in the plane, then between
        the layers. sides: pairs of edges of the sector that are the same place, `angle` apart; sign: whether the next sector has the other sign"""
        n, E, dz = len(s.V), s.B[s.nin :], s.dz[s.nin :]
        size = np.bincount(s.T.ravel(), np.repeat(s.area, 3), n)
        N_ = np.stack([np.stack([np.bincount(s.T.ravel(), np.repeat(e[:, c] * s.area, 3), n) for c in range(3)], 1) for e in E])
        co, si = np.cos(angle), np.sin(angle)
        turn = np.array([[co, -si, 0], [si, co, 0], [0, 0, 1]])
        total = size.copy()
        for a, b in sides:
            Na, Nb = N_[:, a].copy(), N_[:, b].copy()
            N_[:, a] += sign * Nb @ turn
            N_[:, b] += sign * Na @ turn.T
            total[a], total[b] = size[a] + size[b], size[a] + size[b]
        N_ /= total[None, :, None]
        return np.concatenate([N_[:1], (N_[:-1] * dz[1:, None, None] + N_[1:] * dz[:-1, None, None]) / (dz[1:] + dz[:-1])[:, None, None], N_[-1:]])


def edges(T, n):
    """every edge of a flat mesh once (its two nodes, the lower number first), which three belong to each triangle, and whether they run along or against it"""
    E = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]).astype(np.int64)
    u, back = np.unique(E.min(1) * n + E.max(1), return_inverse=True)
    return np.stack([u // n, u % n], 1), np.ascontiguousarray(back.reshape(3, -1).T, np.int32), np.ascontiguousarray(np.where(E[:, 0] < E[:, 1], 1.0, -1.0).reshape(3, -1).T)


class Motor3D(Prisms):
    """inside, beyond: thickness of the layers with and without steel. flat: a slice of an endless motor, 1 m thick, for comparison"""

    GAP = AIR

    def __init__(s, inside, beyond, flat=False, br=BR):
        vs, ts, rs = mesh_stator(0.0016, NM, True)
        vr, tr, rr = mesh_rotor(0.0016 * 1.1, NM, True)
        s.ns, s.nts, s.flat = len(vs), len(ts), flat
        R = np.r_[rs, rr]
        mat = np.zeros((len(inside) + len(beyond), len(R)), np.uint8)  # past the steel everything is air, except the shaft
        mat[: len(inside)][:, R == IRON] = 1
        mat[: len(inside)][:, (R == MAGP) | (R == MAGN)] = 3
        mat[:, R == SHAFT] = 2
        push = np.zeros((len(R), 2))
        push[R == MAGP], push[R == MAGN] = N * br, N * [br, -br]
        super().__init__(np.vstack([vs, vr]), np.vstack([ts, tr + s.ns]), R, np.r_[inside, beyond], len(inside), mat, push)
        s.t1 = s._currents()
        s._edges()
        s.W = np.zeros((s.nl + 1) * len(s.V))

    def _edges(s):
        def ray(V, deg, first):
            r, t = np.hypot(*V.T), np.degrees(np.arctan2(V[:, 1], V[:, 0]))
            k = np.where(np.abs(t - deg) < 1e-6)[0]
            return first + k[np.argsort(r[k])]

        def ring(V, first):
            r, t = np.hypot(*V.T), np.degrees(np.arctan2(V[:, 1], V[:, 0]))
            k = np.where(np.abs(r - RM) < 1e-9)[0]
            return first + k[np.argsort(t[k])]

        vs, vr = s.V[: s.ns], s.V[s.ns :]
        s.sides = [(ray(vs, ALPHA0, 0), ray(vs, ALPHA0 + 60, 0)), (ray(vr, -30, s.ns), ray(vr, 30, s.ns))]
        s.cs, s.cr = ring(vs, 0), ring(vr, s.ns)
        assert len(s.cs) == NM + 1 == len(s.cr) and all(len(a) == len(b) for a, b in s.sides)

    def _currents(s):
        """T0 along every edge in every plane, for 1 A in the bars of each phase"""
        P = s.V[s.E]
        r, th = np.hypot(P[..., 0], P[..., 1]), np.arctan2(P[..., 1], P[..., 0])
        th[:, 1] = th[:, 0] + (th[:, 1] - th[:, 0] + np.pi) % (2 * np.pi) - np.pi
        out = np.zeros((3, s.nl + 1, len(s.E)))
        gx, gw = np.polynomial.legendre.leggauss(6)
        end = 1e9 if s.flat else s.z[s.nin]
        for layer, rb in enumerate(BAR_R):
            a, b = rb - BAR_H / 2, rb + BAR_H / 2
            dr = r[:, 1] - r[:, 0]
            q0, q1 = np.clip(r[:, 0], a, b), np.clip(r[:, 1], a, b)  # the piece of the edge that lies between the bar's inner and outer face
            use = (np.abs(dr) > 1e-9) & (np.abs(q1 - q0) > 1e-12)
            rr = (q0 + q1)[use, None] / 2 + (q1 - q0)[use, None] / 2 * gx
            tt = th[use, 0, None] + (th[use, 1] - th[use, 0])[:, None] * (rr - r[use, 0, None]) / dr[use, None]
            for k, z in enumerate(s.z):
                up = z - end
                if up > TOP + 1e-9:
                    continue
                lean = (0 if up <= LOW else (up - LOW) / (TOP - LOW) * TURN) * (1 if layer % 2 == 0 else -1)
                for ph in range(3):
                    # current passed on the way around the motor, starting two poles back and half a pole's current down,
                    # so that it changes sign from pole to pole
                    passed = -sum(phase_of(q)[1] for q in range(-18, -9) if phase_of(q)[0] == ph) / 2 + np.zeros_like(tt)
                    for slot in range(-18, 36):
                        p, sg = phase_of(slot)
                        if p == ph:
                            y = rr * np.sin(np.clip(tt - np.radians(slot * 20 / 3) - lean, -1.5, 1.5))
                            passed += sg * np.clip((y + BAR_W / 2) / BAR_W, 0, 1)
                    out[ph, k, use] -= (passed * gw).sum(1) * (q1 - q0)[use] / 2 / BAR_H
        return out

    def tie(s, step):
        """turns the rotor by step * 60/135 degrees: decides which unknown stands for which node, and what the matrix looks like"""
        n = len(s.V)
        rep, sg = np.arange(n), np.ones(n)
        off = round((-30 - ALPHA0) / (60 / NM))
        for a, b in s.sides:
            rep[b], sg[b] = a, -1
        for j in range(NM):
            k = j + step + off
            m = k // NM
            on = s.cs[k - m * NM]
            rep[s.cr[j]], sg[s.cr[j]] = rep[on], (1 - 2 * (m % 2)) * sg[on]
        rep[s.cr[NM]], sg[s.cr[NM]] = rep[s.cr[0]], -sg[s.cr[0]]
        s.number(rep, sg)

    def currents(s, step, d, q):
        """currents in the bars of the three phases for peak phase currents d and q"""
        a = 3 * np.radians(step * 60 / NM) + D0 - np.array([0, 2, 4]) * np.pi / 3
        return (d * np.cos(a) - q * np.sin(a)) / PATHS

    def solve(s, bars, tol=1e-7):
        """Newton's method: the energy has its lowest point where no flux is lost anywhere"""
        s.t = np.ascontiguousarray(np.tensordot(np.asarray(bars, float), s.t1, 1))
        first = np.zeros(s.n)
        first[s.full] = s.W * s.sf
        W = first[s.full] * s.sf
        F, g = s.energy(W, 1)
        for s.its in range(1, 61):
            x = s.invert(g[:, None]).ravel()
            slope, dW = -g @ x, x[s.full] * s.sf
            a = s.far(slope, lambda a: -s.energy(W + a * dW)[1] @ x)
            W = W + a * dW
            if -slope / abs(F) < tol:
                break
            F, g = s.energy(W, 1)
        s.finish(W)

    def linkage(s, length):
        """flux caught by the three phases (Wb)"""
        return s.couple(s.W, s.t1)[0] * NP / PATHS * length

    def torque(s):
        """the magnetic shear stress averaged over the air gap, whole motor (Nm): along the steel, and past its ends"""
        T = s.shear(RSI, RM, RRO, np.arange(len(s.T)) < s.nts)
        return T[: s.nin].sum() * 2 * NP, T[s.nin :].sum() * 2 * NP


# ---------------------------------------------------------------- the space past the steel, as the turning rotor sees it

GRID_R = np.r_[np.linspace(0.0270, 0.0350, 4)[:-1], np.linspace(0.0350, 0.0735, 13), RRO + 0.00035, np.linspace(0.0772, 0.1120, 14)]
GRID_T = 48  # angles over one pole


def locate(V, T, P):
    """the triangle each point lies in, and the weights of its corners"""
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    d = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1])
    _, near = cKDTree((a + b + c) / 3).query(P, k=30)
    best, K, W = np.full(len(P), -1e9), np.zeros(len(P), int), np.zeros((len(P), 3))
    for k in near.T:
        p = P - a[k]
        u = (p[:, 0] * (c[k, 1] - a[k, 1]) - (c[k, 0] - a[k, 0]) * p[:, 1]) / d[k]
        v = ((b[k, 0] - a[k, 0]) * p[:, 1] - p[:, 0] * (b[k, 1] - a[k, 1])) / d[k]
        w = np.stack([1 - u - v, u, v], 1)
        m = w.min(1) > best + 1e-12
        best[m], K[m], W[m] = w.min(1)[m], k[m], w[m]
    return T[K], np.clip(W, 0, 1)


def beyond(m, step):
    """B outwards, along the angle and along the shaft, on a grid of heights over the steel, radii and angles that turns with the rotor"""
    P = m.around(m.sides, -1, np.pi / 3)
    out, th, ph = np.zeros((len(P), len(GRID_R), GRID_T, 3), np.float32), step * 60 / NM, -30 + 60 * np.arange(GRID_T) / GRID_T
    for i, r in enumerate(GRID_R):
        rotor = r < RM
        a, lo = (ph, -30) if rotor else (ph + th, ALPHA0)
        k = np.floor((a - lo) / 60)
        c, sn = np.cos(np.radians(a - 60 * k)), np.sin(np.radians(a - 60 * k))
        V, T, X = (m.V[m.ns :], m.T[m.nts :] - m.ns, P[:, m.ns :]) if rotor else (m.V[: m.ns], m.T[: m.nts], P[:, : m.ns])
        corner, w = locate(V, T, np.stack([r * c, r * sn], 1))
        B = (X[:, corner] * w[None, :, :, None]).sum(2) * (1 - 2 * (k % 2))[None, :, None]
        out[:, i] = np.stack([B[..., 0] * c + B[..., 1] * sn, -B[..., 0] * sn + B[..., 1] * c, B[..., 2]], -1)
    return out


def pack(X, ids, iqs, z, r, pairs, start, orders, name):
    """The field past the end of the steel for the page, as waves around the shaft. X: B for every current d and q, height, radius, angle over one
    pole from `start` on, and direction. Writes web/<name> and returns what the page has to know about it"""
    n = X.shape[4]
    ph = pairs * (start + np.pi / pairs * np.arange(n) / n)
    C = np.zeros((*X.shape[:4], len(orders), 6))
    for i, h in enumerate(orders):
        for k in range(3):
            C[..., i, 2 * k] = 2 / n * (X[..., k] * np.cos(h * ph)).sum(-1)
            C[..., i, 2 * k + 1] = -2 / n * (X[..., k] * np.sin(h * ph)).sum(-1)
    scale = np.abs(C).max((0, 1, 3, 4, 5))
    raw = np.round(C / scale[None, None, :, None, None, None] * 32767).astype("<i2").tobytes()
    packed = base64.b64encode(gzip.compress(raw, 9, mtime=0))
    (WEB / name).write_bytes(packed)
    print(f"{name}: {len(packed) / 1e6:.2f} MB as sent")
    r5 = lambda x: np.round(x, 5).tolist()
    return dict(id=np.asarray(ids).tolist(), iq=np.asarray(iqs).tolist(), z=r5(z), r=r5(r), waves=orders, angles=n, pairs=pairs, scale=[float(f"{v:.6g}") for v in scale])


# ---------------------------------------------------------------- all currents and positions

ID, IQ = [0, -200, -480, -950], [0, 250, 750]  # peak amperes; braking (negative IQ) mirrors driving
STEPS = [0, 5, 10, 15, 20, 30, 40]  # rotor positions, over 20 degrees; after that the picture repeats


def main(steps=STEPS, ids=ID, iqs=IQ, save=True):
    m, f = Motor3D(np.diff(INSIDE), np.diff(BEYOND)), Motor3D([1.0], [], flat=True)
    n2, t0, shape = len(m.V), time.time(), (len(ids), len(iqs), len(steps))
    F = np.zeros((*shape, len(BEYOND), len(GRID_R), GRID_T, 3), np.float32)
    LF, L3, TF, T3, TE = (np.zeros(shape, t) for t in (complex, complex, float, float, float))
    for c, step in enumerate(steps):
        th = 3 * np.radians(step * 60 / NM) + D0
        dq = lambda L: 2 / 3 * (L * np.exp(2j * np.pi / 3 * np.arange(3))).sum() * np.exp(-1j * th)
        for x in (m, f):
            x.tie(step)
            x.W[:] = 0
        for b in range(len(iqs)):
            for a in range(len(ids)) if b % 2 == 0 else range(len(ids) - 1, -1, -1):
                f.solve(f.currents(step, ids[a], iqs[b]))
                LF[a, b, c], TF[a, b, c] = dq(f.linkage(STACK)), f.torque()[0] / 2 * STACK
                m.W[: (m.nin + 1) * n2] = np.tile(f.W[:n2], m.nin + 1)  # the flat slice is a good first guess along the steel
                m.solve(m.currents(step, ids[a], iqs[b]))
                L3[a, b, c], F[a, b, c] = dq(m.linkage(2)), beyond(m, step)
                TE[a, b, c] = m.torque()[1]
                T3[a, b, c] = sum(m.torque())
                print(
                    f"{time.time() - t0:5.0f} s  position {step}, {ids[a]} / {iqs[b]} A: flat {abs(LF[a, b, c]):.4f} Wb {TF[a, b, c]:.1f} Nm, "
                    f"3D {abs(L3[a, b, c]):.4f} Wb {T3[a, b, c]:.1f} Nm, {TE[a, b, c]:.1f} of them past the ends ({m.its} steps)",
                    flush=True,
                )
    out = dict(F=F, LF=LF, L3=L3, TF=TF, T3=T3, TE=TE, ID=np.array(ids), IQ=np.array(iqs), ST=np.array(steps), z=BEYOND, r=GRID_R)
    if save:
        np.savez(CACHE / "ends.npz", **out)
    return out


if __name__ == "__main__":
    main()
