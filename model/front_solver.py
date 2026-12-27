"""The front motor's magnetic field: Maxwell's equations on its cross-section, for steel that saturates and currents in the rotor bars.

Nobody feeds the rotor of an induction motor. Its bars get their current from the turning field: the field runs a little faster than the
rotor, so the flux through the cage keeps changing, and that drives a current through the bars. In steady driving the picture stands still
when you turn with the field, so one solution is enough for one load. The unknowns are the vector potential A and one more number, the size
of the wave of bar currents. The extra equation says that this wave leaves the rotor's flux pointing along the field (rotor flux
orientation), which is what a steady field demands. How fast the field must pass the bars to drive such a current, the slip, follows."""

import numpy as np
import scipy.sparse as sp

import front_geom as FG
from front_geom import *
from motor_solver import MU0, Outline, arc, fine, polar, steel, turned

try:
    import pypardiso
except ImportError:
    pypardiso = None
import scipy.sparse.linalg as sla

DEG = np.pi / 180
HALF = 180.0  # half the motor is solved: two poles, 30 slots, 37 bars. After that everything repeats
SA, RA = -3.0, -180 / NB  # where the two sectors begin: in the middle of a tooth
AIR, IRON, SHAFT, WIRE, BAR = 0, 1, 2, 100, 300  # regions: wires 100 + 2 * slot + layer, bars 300 + number
NM = 720  # nodes on the circle in the air gap
AXIS = np.radians(-84.0)  # electrical angle at which phase A alone would magnetize the motor


def mesh_stator(h):
    q, regions = Outline(), []
    q.line(arc(RM, SA, SA + HALF, NM + 1))
    radii = np.unique(np.r_[RM, RSI, np.linspace(RSI, SLOT_IN, 4)[1:], np.linspace(SLOT_IN, SLOT_OUT, 14)[1:], np.linspace(SLOT_OUT, RSO, 9)[1:]])
    for a in (SA, SA + HALF):
        q.line([polar(r, a) for r in radii])
    q.line(arc(RSO, SA, SA + HALF, 91))
    s, o = slot(), SLOT_OPEN / 2
    x0, half = np.sqrt(RSI**2 - o**2), np.degrees(np.arcsin(o / RSI))
    side = np.vstack([[(x0, -o)], s[1:-1], [(x0, o)]])
    n = NS // 2
    q.line(arc(RSI, SA, -half, 6))
    for k in range(n):
        c = 6.0 * k
        q.line(turned(fine(side, 0.0011), c))
        q.line(arc(RSI, c - half, c + half, 7))
        q.line(arc(RSI, c + half, c + 6 - half if k < n - 1 else SA + HALF, 11 if k < n - 1 else 6))
        for layer in (0, 1):
            w = wires(layer)
            q.line(turned(fine(np.vstack([w, w[:1]]), 0.0016), c))
            regions.append((*polar(w[:, 0].mean(), c), WIRE + 2 * k + layer, h * h))
        regions.append((*polar(RSI + 0.0004, c), AIR, 0.0004**2))
        regions.append((*polar((SLOT_IN + wires(0)[0, 0]) / 2, c), AIR, 0.0006**2))
    regions += [(*polar(RSO - 0.004, 10), IRON, h * h), (*polar((RM + RSI) / 2, SA + 0.5), AIR, 0.0002**2)]
    return q.mesh(regions)


def mesh_rotor(h):
    q, regions = Outline(), []
    q.line(arc(RM, RA, RA + HALF, NM + 1))
    radii = np.unique(np.r_[RM, RRO, np.linspace(BAR_IN, RRO, 20), np.linspace(RRI, BAR_IN, 10), np.linspace(SHAFT_IN, RRI, 9)])
    for a in (RA, RA + HALF):
        q.line([polar(r, a) for r in radii])
    q.line(arc(RRO, RA, RA + HALF, 541))
    q.line(arc(RRI, RA, RA + HALF, 61))
    q.line(arc(SHAFT_IN, RA, RA + HALF, 21))
    b = bar(7)
    for k in range(NB // 2):
        c = 360 * k / NB
        q.line(turned(fine(np.vstack([b, b[:1]]), 0.0011), c))
        regions.append((*polar((BAR_IN + BAR_OUT) / 2, c), BAR + k, 0.0011**2))
    regions += [(*polar(RRI + 0.003, 0.3), IRON, h * h), (*polar((SHAFT_IN + RRI) / 2, 0.3), SHAFT, (2.2 * h) ** 2), (*polar((RM + RRO) / 2, RA + 0.4), AIR, 0.0002**2)]
    return q.mesh(regions)


class Direct:
    """solves H x = b for a few right-hand sides, with PARDISO when it is installed"""

    def __init__(s):
        s.p = None

    def __call__(s, H, B):
        if pypardiso is None:
            return sla.splu(H.tocsc(), permc_spec="MMD_AT_PLUS_A").solve(B)
        U = sp.triu(H, format="csr")
        U.sort_indices()
        if s.p is None:
            s.p = pypardiso.PyPardisoSolver(mtype=2)
        s.p.set_phase(13)
        return s.p._call_pardiso(U, np.asfortranarray(B))


class Induction:
    def __init__(s, h=0.0018):
        s.vs, s.ts, s.rs = mesh_stator(h)
        s.vr, s.tr, s.rr = mesh_rotor(h)
        s.ns, s.nr = len(s.vs), len(s.vr)
        s.V, s.T, s.R = np.vstack([s.vs, s.vr]), np.vstack([s.ts, s.tr + s.ns]), np.r_[s.rs, s.rr]
        x, y = s.V[s.T, 0], s.V[s.T, 1]
        s.b = np.stack([y[:, 1] - y[:, 2], y[:, 2] - y[:, 0], y[:, 0] - y[:, 1]], 1)
        s.c = np.stack([x[:, 2] - x[:, 1], x[:, 0] - x[:, 2], x[:, 1] - x[:, 0]], 1)
        s.area = 0.5 * (x * s.b).sum(1)
        assert (s.area > 0).all()
        s.b /= 2 * s.area[:, None]
        s.c /= 2 * s.area[:, None]
        s.fe = (s.R == IRON) | (s.R == SHAFT)
        s.solver, s.last = Direct(), None
        n = len(s.V)

        def ray(V, deg, first):
            r, t = np.hypot(*V.T), np.degrees(np.arctan2(V[:, 1], V[:, 0]))
            k = np.where(np.abs((t - deg + 180) % 360 - 180) < 1e-6)[0]
            return first + k[np.argsort(r[k])]

        def ring(V, a, first):
            r, t = np.hypot(*V.T), (np.degrees(np.arctan2(V[:, 1], V[:, 0])) - a + 1e-6) % 360
            k = np.where(np.abs(r - RM) < 1e-9)[0]
            return first + k[np.argsort(t[k])]

        s.edges = [(ray(s.vs, SA, 0), ray(s.vs, SA + HALF, 0)), (ray(s.vr, RA, s.ns), ray(s.vr, RA + HALF, s.ns))]
        s.cs, s.cr = ring(s.vs, SA, 0), ring(s.vr, RA, s.ns)
        assert all(len(a) == len(b) for a, b in s.edges) and len(s.cs) == NM + 1 == len(s.cr)
        r = np.hypot(*s.V.T)
        s.zero = (r > RSO - 1e-9) | (r < SHAFT_IN + 1e-9)
        # what one ampere in the wires of each phase, and a wave of bar currents of one ampere, push into every node
        size = lambda k: s.area[s.R == k].sum()
        s.fp = np.zeros((3, n))
        for k in range(NS // 2):
            for layer in (0, 1):
                p, sg = phase_of(k, layer)
                q = s.R == WIRE + 2 * k + layer
                np.add.at(s.fp[p], s.T[q].ravel(), np.repeat(sg * WIRES / 2 / PATHS / size(WIRE + 2 * k + layer) * s.area[q] / 3, 3))
        s.fb = np.zeros((NB // 2, n))
        for k in range(NB // 2):
            q = s.R == BAR + k
            np.add.at(s.fb[k], s.T[q].ravel(), np.repeat(s.area[q] / 3 / size(BAR + k), 3))
        s.at = 360 / NB * np.arange(NB // 2) * DEG  # the bars, in the rotor's frame

    def tie(s, turn):
        """matrix from the free unknowns to all nodes, with the rotor turned by any angle (degrees)"""
        n = len(s.V)
        rep, own = np.arange(n), np.ones(n, bool)
        for a, b in s.edges:
            rep[b] = a
            own[b] = False
        own[s.zero] = False
        own[s.cr] = False
        number = -np.ones(n, int)
        number[own] = np.arange(own.sum())
        rows, cols, w = [], [], []
        plain = np.ones(n, bool)
        plain[s.cr] = False
        k = np.where(plain & (number[rep] >= 0))[0]
        rows.append(k)
        cols.append(number[rep[k]])
        w.append(np.ones(len(k)))
        x = (RA + turn - SA) / (HALF / NM) + np.arange(NM + 1)  # where the rotor's nodes meet the stator's circle
        j, f = np.floor(x).astype(int), x - np.floor(x)
        for e, share in ((0, 1 - f), (1, f)):
            rows.append(s.cr)
            cols.append(number[rep[s.cs[(j + e) % NM]]])
            w.append(share)
        return sp.csr_matrix((np.concatenate(w), (np.concatenate(rows), np.concatenate(cols))), (n, own.sum()))

    def phases(s, d, q, angle):
        """the three currents (peak A) for a field that points at the electrical angle (rad), with d along it and q across"""
        a = angle - AXIS - np.array([0, 2, 4]) * np.pi / 3
        return d * np.cos(a) - q * np.sin(a)

    def _force(s, A):
        Ae = A[s.T]
        gu, gv = (Ae * s.b).sum(1), (Ae * s.c).sum(1)
        nu, slope = np.full(len(s.T), 1 / MU0), np.zeros(len(s.T))
        nu[s.fe], slope[s.fe] = steel((gu**2 + gv**2)[s.fe])
        G = gu[:, None] * s.b + gv[:, None] * s.c
        return nu, slope, G, nu[:, None] * G * s.area[:, None]

    def solve(s, turn, d, q, angle, A=None, size=None, tol=1e-6):
        """field for stator currents d, q (peak A), field direction angle (rad, electrical), rotor turned by `turn` degrees.
        Returns A at every node and the size of the wave of bar currents (A)"""
        P, n = s.tie(turn), len(s.V)
        f = s.phases(d, q, angle) @ s.fp
        th = turn * DEG + s.at
        wave = np.cos(2 * th - angle) @ s.fb  # the bar currents push against q
        # the rotor's flux wave across the field direction, as a weighted sum of A: it must vanish
        across = -(2 / len(th)) * np.cos(2 * th - angle) @ s.fb
        along = (2 / len(th)) * np.sin(2 * th - angle) @ s.fb
        I = 0.9 * q * NS * WIRES / PATHS * 0.91 / NB if size is None else size
        A = np.zeros(n) if A is None else A.copy()
        if A.any():  # the old solution belongs to another rotor position: make it fit this one
            A = P @ sla.spsolve((P.T @ P).tocsc(), P.T @ A)
        row, col = np.repeat(s.T, 3, 1).ravel(), np.tile(s.T, 3).ravel()
        BB = s.b[:, :, None] * s.b[:, None] + s.c[:, :, None] * s.c[:, None]
        nu, slope, G, F = s._force(A)
        Pt = P.T.tocsr()
        gather = lambda F, I: Pt @ (f + I * wave - np.bincount(s.T.ravel(), F.ravel(), n))
        scale = np.linalg.norm(Pt @ (f + I * wave)) + 1e-9
        r = gather(F, I)
        pw, pa = Pt @ wave, Pt @ across
        for k in range(40):
            K = (nu[:, None, None] * BB + 2 * slope[:, None, None] * G[:, :, None] * G[:, None]) * s.area[:, None, None]
            H = Pt @ sp.csr_matrix((K.ravel(), (row, col)), (n, n)) @ P
            x = s.solver(H.tocsr(), np.stack([r, pw], 1))
            dI = -(across @ A + pa @ x[:, 0]) / (pa @ x[:, 1])
            dA = P @ (x[:, 0] + dI * x[:, 1])
            err, step = np.linalg.norm(r), 1.0
            for _ in range(6):
                nu, slope, G, F = s._force(A + step * dA)
                new = gather(F, I + step * dI)
                if np.linalg.norm(new) < err or err < tol * scale:
                    break
                step *= 0.5
            A, I, r = A + step * dA, I + step * dI, new
            if np.linalg.norm(r) < tol * scale and abs(across @ A) < 1e-7:
                break
        s.err, s.its, s.along = np.linalg.norm(r) / scale, k + 1, along @ A
        return A, I

    def field(s, A):
        Ae = A[s.T]
        return (Ae * s.c).sum(1), -(Ae * s.b).sum(1)

    def torque(s, A):
        """the magnetic shear stress averaged over the whole gap (Nm)"""
        bu, bv = s.field(A)
        c = s.V[s.T].mean(1)
        r, stator = np.hypot(*c.T), np.arange(len(s.T)) < len(s.ts)
        br, bt = (bu * c[:, 0] + bv * c[:, 1]) / r, (-bu * c[:, 1] + bv * c[:, 0]) / r
        out, inn = (s.R == AIR) & stator & (r < RSI), (s.R == AIR) & ~stator & (r > RRO)
        t = sum((r * br * bt * s.area)[k].sum() / w for k, w in ((out, RSI - RM), (inn, RM - RRO)))
        return t * 2 * STACK / MU0 / 2

    def linkage(s, A):
        """flux caught by each phase (Wb)"""
        return s.fp @ A * 2 * STACK

    def seen(s, A, angle):
        """the same flux as one complex number: along the field, and across it"""
        return 2 / 3 * (s.linkage(A) * np.exp(2j * np.pi / 3 * np.arange(3))).sum() * np.exp(-1j * (angle - AXIS))
