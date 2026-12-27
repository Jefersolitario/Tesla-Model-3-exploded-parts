"""The rear motor's field in all three dimensions, with the space past the end of the steel, where the copper turns around.

    python3 model/field3d.py        about 40 minutes on two cores; needs a C compiler. The results are kept in .cache/ends.npz

motor_solver.py works on a flat slice. That is right in the middle of the motor, where every slice looks like the next, and wrong at the
ends: there flux leaks out into the air, and the currents run around the motor instead of along it. This solves half the length of the
motor (the other half mirrors it) and one pole, 272,000 prisms and 142,000 unknowns, for 12 pairs of currents at 7 rotor positions.

A second way to write Maxwell's equations serves here, which also checks the first. The field strength is split into H = T0 - grad(W).
T0 is easy to write down: any field whose curl is the current, here one that points outwards and only exists where copper is. The rest,
W, is one unknown per node, and it follows from div B = 0. On a flat slice both ways agree within about 1 %."""

import ctypes
import subprocess
import sys
import time

import numpy as np
import pypardiso
import scipy.sparse as sp
from scipy.interpolate import PchipInterpolator
from scipy.spatial import cKDTree

import motor_solver as MS
from motor_geom import *
from motor_solver import AIR, ALPHA0, BAR0, BR, IRON, KFE, MAGN, MAGP, MU0, MUR, PATHS, SHAFT, mesh_rotor, mesh_stator
from paths import CACHE

HERE = __import__("pathlib").Path(__file__).resolve().parent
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
    lib.assemble.restype = ctypes.c_double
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
    lib.table(n, ctypes.c_double(top), ctypes.c_double(h0), *(at(q) for q in (bb, np.maximum(d, MU0), w)))
    return lib


def at(a):
    assert a.flags["C_CONTIGUOUS"]
    return a.ctypes.data_as(ctypes.c_void_p)


class Motor3D:
    """inside, beyond: thickness of the layers with and without steel. flat: a slice of an endless motor, 1 m thick, for comparison"""

    def __init__(s, inside, beyond, flat=False, br=BR):
        s.lib = library()
        vs, ts, rs = mesh_stator(0.0016, NM, True)
        vr, tr, rr = mesh_rotor(0.0016 * 1.1, NM, True)
        s.ns, s.nts = len(vs), len(ts)
        s.V, s.T, s.R = np.vstack([vs, vr]), np.vstack([ts, tr + s.ns]).astype(np.int32), np.r_[rs, rr]
        x, y = s.V[s.T, 0], s.V[s.T, 1]
        b = np.stack([y[:, 1] - y[:, 2], y[:, 2] - y[:, 0], y[:, 0] - y[:, 1]], 1)
        c = np.stack([x[:, 2] - x[:, 1], x[:, 0] - x[:, 2], x[:, 1] - x[:, 0]], 1)
        s.area = 0.5 * (x * b).sum(1)
        assert (s.area > 0).all()
        s.b, s.c = (np.ascontiguousarray(q / 2 / s.area[:, None]) for q in (b, c))
        # every edge of the flat mesh once
        nt, E = len(s.T), np.concatenate([s.T[:, [0, 1]], s.T[:, [1, 2]], s.T[:, [2, 0]]])
        u, back = np.unique(E.min(1).astype(np.int64) * len(s.V) + E.max(1), return_inverse=True)
        s.edge = np.ascontiguousarray(back.reshape(3, nt).T.astype(np.int32))
        s.es = np.ascontiguousarray(np.where(E[:, 0] < E[:, 1], 1.0, -1.0).reshape(3, nt).T)
        s.E = np.stack([u // len(s.V), u % len(s.V)], 1)
        s.dz = np.r_[inside, beyond].astype(float)
        s.nin, s.nl, s.z, s.flat = len(inside), len(s.dz), np.r_[0, np.cumsum(s.dz)], flat
        s.mat = np.zeros((s.nl, nt), np.uint8)  # past the steel everything is air, except the shaft
        s.mat[: s.nin][:, s.R == IRON] = 1
        s.mat[: s.nin][:, (s.R == MAGP) | (s.R == MAGN)] = 3
        s.mat[:, s.R == SHAFT] = 2
        push = np.zeros((nt, 2))
        push[s.R == MAGP], push[s.R == MAGN] = N, N * [1, -1]
        s.mx, s.my = (np.ascontiguousarray(push[:, k] * br) for k in (0, 1))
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
        s.direct, s.new = pypardiso.PyPardisoSolver(mtype=2), True

    def currents(s, step, d, q):
        """currents in the bars of the three phases for peak phase currents d and q"""
        a = 3 * np.radians(step * 60 / NM) + D0 - np.array([0, 2, 4]) * np.pi / 3
        return (d * np.cos(a) - q * np.sin(a)) / PATHS

    def energy(s, W, want=0, B=None):
        r = np.zeros_like(W)
        num = ctypes.c_double
        F = s.lib.assemble(
            len(s.V), len(s.T), s.nl, len(s.E), at(s.T), at(s.edge), at(s.es), at(s.b), at(s.c), at(s.area), at(s.dz), at(s.mat), at(s.mx), at(s.my),
            num(MUR), num(KFE), num(MU0 / (1 - KFE)), at(s.t), at(W), at(r), want, at(s.rep), at(s.sg), s.nf, at(s.p2), at(s.pos), at(s.K), ctypes.c_long(s.nnz),
            at(B) if B is not None else None,
        )  # fmt: skip
        return F, np.bincount(s.full, weights=r * s.sf, minlength=s.n)

    def solve(s, bars, tol=1e-7):
        """Newton's method: the energy has its lowest point where no flux is lost anywhere"""
        s.t = np.ascontiguousarray(np.tensordot(np.asarray(bars, float), s.t1, 1))
        first = np.zeros(s.n)
        first[s.full] = s.W * s.sf
        W = first[s.full] * s.sf
        F, g = s.energy(W, 1)
        for s.its in range(1, 61):
            A = sp.csr_matrix((s.K[s.up], s.uj, s.ui), (s.n, s.n))
            A.has_sorted_indices = True
            s.direct.set_phase(12 if s.new else 22)
            s.direct._call_pardiso(A, np.zeros((s.n, 1)))
            s.new = False
            s.direct.set_phase(33)
            x = s.direct._call_pardiso(A, g[:, None]).ravel()
            slope, dW = -g @ x, x[s.full] * s.sf
            lo, flo, hi, fhi, a = 0.0, slope, None, None, 1.0
            for _ in range(8):  # the lowest energy along the step: its slope must vanish there
                f = -s.energy(W + a * dW)[1] @ x
                if abs(f) <= 0.25 * abs(slope):
                    break
                if f < 0:
                    lo, flo = a, f
                else:
                    hi, fhi = a, f
                a = 2 * a if hi is None else lo + (hi - lo) * min(0.9, max(0.1, flo / (flo - fhi)))
            W = W + a * dW
            if -slope / abs(F) < tol:
                break
            F, g = s.energy(W, 1)
        s.W, B = W, np.zeros((s.nl * len(s.T), 3))
        s.energy(W, 0, B)
        s.B = B.reshape(s.nl, -1, 3)

    def linkage(s, length):
        """flux caught by the three phases (Wb). A little more current changes the energy by flux times current"""
        e, base, out = 1e-4, s.t.copy(), []
        for ph in range(3):
            v = []
            for x in (-e, e):
                s.t = np.ascontiguousarray(base + x * s.t1[ph])
                v.append(s.energy(s.W)[0])
            out.append((v[1] - v[0]) / (2 * e))
        s.t = base
        return np.array(out) * NP / PATHS * length

    def torque(s):
        """the magnetic shear stress averaged over the air gap, whole motor (Nm): along the steel, and past its ends"""
        c = s.V[s.T].mean(1)
        r, stator, T = np.hypot(*c.T), np.arange(len(s.T)) < s.nts, np.zeros(s.nl)
        for q, w in (((s.R == AIR) & stator & (r < RSI), RSI - RM), ((s.R == AIR) & ~stator & (r > RRO), RM - RRO)):
            br = (s.B[:, q, 0] * c[q, 0] + s.B[:, q, 1] * c[q, 1]) / r[q]
            bt = (-s.B[:, q, 0] * c[q, 1] + s.B[:, q, 1] * c[q, 0]) / r[q]
            T += (r[q] * br * bt * s.area[q]).sum(1) * s.dz / w / MU0 / 2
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
    n, E, dz = len(m.V), m.B[m.nin :], m.dz[m.nin :]
    # from the prisms to the nodes: averages weighted by size, first in the plane, then between the layers
    size = np.bincount(m.T.ravel(), np.repeat(m.area, 3), n)
    N_ = np.stack([np.stack([np.bincount(m.T.ravel(), np.repeat(e[:, c] * m.area, 3), n) for c in range(3)], 1) for e in E])
    co, si = np.cos(np.pi / 3), np.sin(np.pi / 3)
    turn = np.array([[co, -si, 0], [si, co, 0], [0, 0, 1]])
    total = size.copy()
    for a, b in m.sides:  # the two edges of the sector are the same place one pole apart
        Na, Nb = N_[:, a].copy(), N_[:, b].copy()
        N_[:, a] -= Nb @ turn
        N_[:, b] -= Na @ turn.T
        total[a], total[b] = size[a] + size[b], size[a] + size[b]
    N_ /= total[None, :, None]
    P = np.concatenate([N_[:1], (N_[:-1] * dz[1:, None, None] + N_[1:] * dz[:-1, None, None]) / (dz[1:] + dz[:-1])[:, None, None], N_[-1:]])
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
