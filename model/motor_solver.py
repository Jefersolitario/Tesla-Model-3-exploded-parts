"""Magnetic field of the rear motor: Maxwell's equations for slow fields on its cross-section, by finite elements.

The unknown is A, the part of the vector potential that points along the shaft (Wb/m). It obeys

    d/du (nu dA/du) + d/dv (nu dA/dv) = -J - (sources of the magnets),      B = (dA/dv, -dA/du)

with nu = 1/permeability. In steel nu depends on B, so the equations are not linear and Newton's method solves them.
One pole (60 degrees) is enough: the next one is the same with the opposite sign. The stator and the rotor have their own
meshes, which meet on a circle in the middle of the air gap. Turning the rotor only changes which nodes meet there.

Plane: u is forward and v is down when you look along the shaft towards +y, so a positive current flows away from you."""

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as sla
import triangle
from scipy.interpolate import PchipInterpolator

from motor_geom import *

MU0 = 4e-7 * np.pi
DEG = np.pi / 180
NM = 243  # nodes per pole on the circle in the gap: a multiple of the 9 slots
DM = 60 / NM  # their spacing in degrees: the smallest turn of the rotor
KFE = 0.95  # share of the stack that is steel; the insulation between the sheets takes the rest
TURNS, PATHS = 2, 3  # turns per coil, two layers (so 4 bars per slot), 3 parallel paths
ALPHA0 = -10 / 3  # the stator's sector starts in the middle of a tooth
BR20, MUR = 1.30, 1.05  # magnets: assumed to be N42SH, 1.30 T at 20 C, which gives the voltage MotorXP measured
BR = BR20 * (1 - 0.0012 * 40)  # a warm rotor: 60 C
AIR, IRON, MAGP, MAGN, SHAFT, BAR0 = 1, 2, 3, 4, 5, 100

# M-19 electrical steel, the curve published with FEMM: B every 0.05 T against H in A/m
_B = np.arange(0, 2.3001, 0.05)
_H = np.array([
    0, 15.120714, 22.718292, 27.842733, 31.871434, 35.365044, 38.600588, 41.736202, 44.873979, 48.087807, 51.437236, 54.975221,
    58.752993, 62.823644, 67.245285, 72.084406, 77.420100, 83.350021, 89.999612, 97.537353, 106.201406, 116.348464, 128.547329,
    143.765431, 163.754169, 191.868158, 234.833507, 306.509769, 435.255202, 674.911968, 1108.325569, 1813.085468, 2801.217421,
    4053.653117, 5591.106890, 7448.318413, 9708.815670, 12486.931615, 16041.483644, 21249.420624, 31313.495878, 53589.446877,
    88477.484601, 124329.410540, 159968.569300, 197751.604272, 234024.751347,
])  # fmt: skip
_M = KFE * _B + (1 - KFE) * MU0 * _H  # the same steel stacked in sheets: the flux mostly takes the steel, a little the gaps between
_TOP = _M[-1]
_hb = PchipInterpolator(_M, _H)
_dhb = _hb.derivative()


def steel(b2):
    """nu = H/B and its slope against B squared, for stacked sheets"""
    b = np.sqrt(np.maximum(b2, 1e-12))
    low, c = b < _TOP, np.minimum(b, _TOP)
    h = np.where(low, _hb(c), _H[-1] + (b - _TOP) / MU0)
    dh = np.where(low, _dhb(c), 1 / MU0)
    b_ = np.maximum(b, 0.02)
    nu = np.where(b < 0.02, _hb(0.02) / 0.02, h / b_)
    return nu, np.where(b < 0.02, 0, (dh - nu) / (2 * b_ * b_))


# ---------------------------------------------------------------- meshes


class Outline:
    """collects points and lines for the mesher"""

    def __init__(s):
        s.points, s.lines, s.known = [], [], {}

    def point(s, p):
        k = (round(p[0] * 1e8), round(p[1] * 1e8))
        if k not in s.known:
            s.known[k] = len(s.points)
            s.points.append((float(p[0]), float(p[1])))
        return s.known[k]

    def line(s, pts):
        i = [s.point(p) for p in pts]
        s.lines += [(a, b) for a, b in zip(i[:-1], i[1:]) if a != b]

    def mesh(s, regions):
        d = triangle.triangulate(dict(vertices=np.array(s.points), segments=np.array(s.lines), regions=np.array(regions)), "pq28aAY")
        return d["vertices"], d["triangles"], d["triangle_attributes"].ravel().astype(int)


def polar(r, deg):
    return r * np.cos(deg * DEG), r * np.sin(deg * DEG)


def arc(r, a, b, n):
    return [polar(r, t) for t in np.linspace(a, b, n)]


def fine(pts, h):
    """the same line with a point at least every h"""
    out = [np.array(pts[0], float)]
    for a, b in zip(pts[:-1], pts[1:]):
        a, b = np.array(a, float), np.array(b, float)
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / h)))
        out += [a + (b - a) * k / n for k in range(1, n + 1)]
    return out


def turned(pts, deg):
    c, s = np.cos(deg * DEG), np.sin(deg * DEG)
    return np.asarray(pts) @ np.array([[c, s], [-s, c]])


def mesh_stator(h, nm=NM, rough=False):
    """rough: about a third of the triangles, for the solution in three dimensions"""
    of = lambda fine_, rough_: rough_ if rough else fine_
    q, regions = Outline(), []
    a0, a1 = ALPHA0, ALPHA0 + 60
    q.line(arc(RM, a0, a1, nm + 1))
    body = np.linspace(SLOT_IN, SLOT_OUT, of(14, 9))[1:]
    radii = np.unique(np.r_[RM, RSI, np.linspace(RSI, SLOT_IN, 4)[1:], body, np.linspace(SLOT_OUT, RSO, of(14, 9))[1:]])
    for a in (a0, a1):
        q.line([polar(r, a) for r in radii])
    q.line(arc(RSO, a0, a1, of(75, 37)))
    w, o = SLOT_W / 2, SLOT_OPEN / 2
    x0, half = np.sqrt(RSI**2 - o**2), np.degrees(np.arcsin(o / RSI))
    side = [(x0, -o), (RSI + SLOT_TIP, -o), (SLOT_IN, -w), (SLOT_OUT - 0.0010, -w), (SLOT_OUT - 0.0003, -w + 0.0006), (SLOT_OUT, -w + 0.0013)]
    q.line(arc(RSI, a0, -half, of(9, 6)))
    for k in range(9):
        c = k * 20 / 3
        q.line(turned(fine(side + [(x, -y) for x, y in side[::-1]], of(0.0006, 0.0012)), c))
        q.line(arc(RSI, c - half, c + half, of(9, 6)))
        q.line(arc(RSI, c + half, c + 20 / 3 - half if k < 8 else a1, of(18, 11) if k < 8 else of(9, 6)))
        for r in BAR_R:
            i, e, b = r - BAR_H / 2, r + BAR_H / 2, BAR_W / 2
            q.line(turned(fine([(i, -b), (e, -b), (e, b), (i, b), (i, -b)], of(0.0010, 0.0020)), c))
            regions.append((*polar(r, c), BAR0 + k, h * h * 0.5))
        regions.append((*polar(RSI + 0.0006, c), AIR, of(0.0004, 0.0006) ** 2))
        regions.append((*polar((SLOT_IN + BAR_R[0] - BAR_H / 2) / 2, c), AIR, of(0.0005, 0.0014) ** 2))
    regions += [(*polar(RSO - 0.004, 10), IRON, h * h * 0.8), (*polar((RM + RSI) / 2, a0 + 1), AIR, of(0.0003, 0.00045) ** 2)]
    return q.mesh(regions)


R_IN = 0.0250  # the field is held at zero here, deep in the shaft


def mesh_rotor(h, nm=NM, rough=False):
    of = lambda fine_, rough_: rough_ if rough else fine_
    q, regions = Outline(), []
    q.line(arc(RM, -30, 30, nm + 1))
    radii = np.unique(np.r_[RM, RRO, np.linspace(RRI, RRO, of(40, 24)), np.linspace(R_IN, RRI, of(9, 5))])
    for a in (-30, 30):
        q.line([polar(r, a) for r in radii])
    q.line(arc(RRO, -30, 30, of(201, 121)))
    q.line(arc(RRI, -30, 30, of(41, 25)))
    q.line(arc(R_IN, -30, 30, of(25, 13)))
    m, (outer, inner) = magnet(), pockets()
    for s in (1, -1):
        f = np.array([1, s])
        q.line(np.array(fine([*m, m[0]], of(0.0007, 0.0013))) * f)
        q.line(np.array(fine([*outer], of(0.0005, 0.0008))) * f)
        q.line(np.array(fine([*inner], of(0.0004, 0.0006))) * f)
        regions.append((*(MAG_C * f), MAGP if s > 0 else MAGN, of(0.0008, 0.0014) ** 2))
        regions.append((*(outer.mean(0) * f), AIR, 0.0006**2))
        regions.append((*(inner.mean(0) * f), AIR, of(0.0004, 0.0006) ** 2))
    q.line([(HOLE_R + HOLE * np.cos(t), HOLE * np.sin(t)) for t in np.linspace(0, 2 * np.pi, of(29, 15))])
    regions += [(HOLE_R, 0, AIR, of(0.0010, 0.0020) ** 2), (RRI + 0.001, 0.004, IRON, h * h), (RRO - 0.0008, 0, IRON, h * h * 0.5)]
    regions += [((R_IN + RRI) / 2, 0.001, SHAFT, of(0.0016, 0.0030) ** 2), (*polar((RM + RRO) / 2, -29.9), AIR, of(0.0003, 0.00045) ** 2)]
    return q.mesh(regions)


# ---------------------------------------------------------------- the solver


class Motor:
    def __init__(s, h=0.0009):
        s.vs, s.ts, s.rs = mesh_stator(h)
        s.vr, s.tr, s.rr = mesh_rotor(h * 1.1)
        s.ns, s.nr = len(s.vs), len(s.vr)
        s.V, s.T, s.R = np.vstack([s.vs, s.vr]), np.vstack([s.ts, s.tr + s.ns]), np.r_[s.rs, s.rr]
        x, y = s.V[s.T, 0], s.V[s.T, 1]
        # slopes of the three shape functions of every triangle, and its area
        s.b = np.stack([y[:, 1] - y[:, 2], y[:, 2] - y[:, 0], y[:, 0] - y[:, 1]], 1)
        s.c = np.stack([x[:, 2] - x[:, 1], x[:, 0] - x[:, 2], x[:, 1] - x[:, 0]], 1)
        s.area = 0.5 * (x * s.b).sum(1)
        assert (s.area > 0).all()
        s.b /= 2 * s.area[:, None]
        s.c /= 2 * s.area[:, None]
        s.fe = (s.R == IRON) | (s.R == SHAFT)
        s.nu0 = np.where((s.R == MAGP) | (s.R == MAGN), 1 / (MUR * MU0), 1 / MU0)
        s.M = np.zeros((len(s.T), 2))  # the magnets push across their thin side
        s.M[s.R == MAGP] = N
        s.M[s.R == MAGN] = N * [1, -1]
        s._edges()

    def _edges(s):
        def ray(V, deg, first):
            r, t = np.hypot(*V.T), np.degrees(np.arctan2(V[:, 1], V[:, 0]))
            k = np.where(np.abs(t - deg) < 1e-6)[0]
            return first + k[np.argsort(r[k])]

        def ring(V, first):
            r, t = np.hypot(*V.T), np.degrees(np.arctan2(V[:, 1], V[:, 0]))
            k = np.where(np.abs(r - RM) < 1e-9)[0]
            return first + k[np.argsort(t[k])]

        s.st0, s.st1 = ray(s.vs, ALPHA0, 0), ray(s.vs, ALPHA0 + 60, 0)
        s.ro0, s.ro1 = ray(s.vr, -30, s.ns), ray(s.vr, 30, s.ns)
        s.cs, s.cr = ring(s.vs, 0), ring(s.vr, s.ns)
        assert len(s.st0) == len(s.st1) and len(s.ro0) == len(s.ro1) and len(s.cs) == NM + 1 == len(s.cr)
        r = np.hypot(*s.V.T)
        s.zero = np.where((r > RSO - 1e-9) | (r < R_IN + 1e-9))[0]

    def tie(s, step):
        """matrix from the free unknowns to all nodes, with the rotor turned by step * DM degrees"""
        n = len(s.V)
        rep, sign = np.arange(n), np.ones(n)
        for a, b in ((s.st0, s.st1), (s.ro0, s.ro1)):  # one pole further, the field is the same with the other sign
            rep[b], sign[b] = a, -1
        for j in range(NM):
            k = j + step - 108
            m = k // NM
            on = s.cs[k - m * NM]
            rep[s.cr[j]], sign[s.cr[j]] = rep[on], (1 - 2 * (m % 2)) * sign[on]
        rep[s.cr[NM]], sign[s.cr[NM]] = rep[s.cr[0]], -sign[s.cr[0]]
        for _ in range(3):
            sign = sign * np.where(rep != rep[rep], sign[rep], 1)
            rep = rep[rep]
        free = rep == np.arange(n)
        free[s.zero] = False
        number = -np.ones(n, int)
        number[free] = np.arange(free.sum())
        k = number[rep] >= 0
        return sp.csr_matrix((sign[k], (np.where(k)[0], number[rep][k])), (n, free.sum()))

    def currents(s, th, i_d, i_q):
        """the three phase currents (A) at electrical angle th, from peak values along d and q"""
        a = th - np.array([0, 2, 4]) * np.pi / 3
        return i_d * np.cos(a) - i_q * np.sin(a)

    def _force(s, A):
        """what the steel, air and copper answer to a guess of A, per triangle corner"""
        Ae = A[s.T]
        gu, gv = (Ae * s.b).sum(1), (Ae * s.c).sum(1)
        nu, slope = s.nu0.copy(), np.zeros(len(s.T))
        nu[s.fe], slope[s.fe] = steel((gu**2 + gv**2)[s.fe])
        G = gu[:, None] * s.b + gv[:, None] * s.c
        return nu, slope, G, nu[:, None] * G * s.area[:, None]

    def solve(s, step, iabc, A=None, tol=2e-5):
        """A at every node, for one rotor position and three phase currents"""
        P, n = s.tie(step), len(s.V)
        J = np.zeros(len(s.T))
        for k in range(9):
            phase, sign = phase_of(k)
            J[s.R == BAR0 + k] = sign * iabc[phase] / PATHS / (BAR_H * BAR_W)
        f = np.zeros(n)
        np.add.at(f, s.T.ravel(), np.repeat(J * s.area / 3, 3))
        pull = (BR * s.nu0 * s.area)[:, None] * (s.M[:, :1] * s.c - s.M[:, 1:] * s.b)
        np.add.at(f, s.T.ravel(), pull.ravel())
        size = np.linalg.norm(P.T @ f)
        A = np.zeros(n) if A is None else P @ sla.spsolve((P.T @ P).tocsc(), P.T @ A)
        row, col = np.repeat(s.T, 3, 1).ravel(), np.tile(s.T, 3).ravel()
        BB = s.b[:, :, None] * s.b[:, None] + s.c[:, :, None] * s.c[:, None]

        def rest(F):
            r = f.copy()
            np.add.at(r, s.T.ravel(), -F.ravel())
            r = P.T @ r
            return r, np.linalg.norm(r) / size

        nu, slope, G, F = s._force(A)
        r, err = rest(F)
        for _ in range(40):
            if err < tol:
                break
            K = (nu[:, None, None] * BB + 2 * slope[:, None, None] * G[:, :, None] * G[:, None]) * s.area[:, None, None]
            H = (P.T @ sp.csr_matrix((K.ravel(), (row, col)), (n, n)) @ P).tocsc()
            dA = P @ sla.splu(H, permc_spec="MMD_AT_PLUS_A", options=dict(SymmetricMode=True), diag_pivot_thresh=0.01).solve(r)
            step_size = 1.0
            for _ in range(7):  # the longest step that lowers the error
                nu, slope, G, F = s._force(A + step_size * dA)
                r, new = rest(F)
                if new < err:
                    break
                step_size *= 0.5
            A, err = A + step_size * dA, new
        s.err = err
        return A

    def field(s, A):
        Ae = A[s.T]
        return (Ae * s.c).sum(1), -(Ae * s.b).sum(1)

    def torque(s, A):
        """Arkkio's method: the magnetic shear stress averaged over the whole gap, all six poles (Nm)"""
        bu, bv = s.field(A)
        c = s.V[s.T].mean(1)
        r, stator = np.hypot(*c.T), np.arange(len(s.T)) < len(s.ts)
        br, bt = (bu * c[:, 0] + bv * c[:, 1]) / r, (-bu * c[:, 1] + bv * c[:, 0]) / r
        out = (s.R == AIR) & stator & (r < RSI)
        inn = (s.R == AIR) & ~stator & (r > RRO)
        t = sum((r * br * bt * s.area)[k].sum() / w for k, w in ((out, RSI - RM), (inn, RM - RRO)))
        return t * NP * STACK / MU0 / 2

    def linkage(s, A):
        """magnetic flux caught by each phase (Wb)"""
        L = np.zeros(3)
        for k in range(9):
            phase, sign = phase_of(k)
            q = s.R == BAR0 + k
            L[phase] += sign * (A[s.T[q]].mean(1) * s.area[q]).sum() / s.area[q].sum()
        return L * NP * STACK * 2 * TURNS / PATHS
