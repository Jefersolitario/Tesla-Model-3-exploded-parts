"""The front motor's field in all three dimensions, with the space past the end of the steel.

    python3 model/front_3d.py        about half an hour on two cores; needs a C compiler. The results are kept in .cache/front_ends.npz

An induction motor needs its ends more than one with magnets. Every ampere in a bar has to come back through the aluminium ring at the end
of the rotor. The rings make over 40 % of the rotor's heat, and with the copper that turns around outside the steel they put up a field of
their own. A flat slice knows nothing of that. This solves half the length (the other half mirrors it) and half the circumference (two
poles, 30 slots, 37 bars): 330,000 prisms and 185,000 unknowns, for 30 pairs of currents at 4 moments each.

The equations are those of field3d.py, H = T0 - grad(W) and div B = 0. New is the current in the cage, which nobody feeds. Its pattern is a wave
(cage.py says how it spreads), its size is one more unknown. The rotor's flux must point along the field, so the flux that the wave of
currents itself catches must be zero. That is just what makes the energy smallest, so Newton's method finds W and the current together."""

import sys
import time

import numpy as np

from cage import FIRST, profile, spread
from field3d import Prisms, locate, num
from front_geom import *
from front_solver import AXIS, HALF, RA, SA
from motor_solver import MU0, Outline, arc, fine, polar, turned
from paths import CACHE

AIR, IRON, THICK, CORE = 0, 1, 2, 3  # regions; the shaft is thick inside the steel and thinner further out
NM = 360  # nodes on half the circle in the air gap: the rotor turns in steps of half a degree
SHAFT_OUT, SHAFT_END = 0.0265, 0.010  # radius of the thinner part, and how far past the steel it begins
# the coil ends, as they are drawn: 6 mm straight out, then sideways in an arc by half a coil. At the top each coil crosses to the other layer
LOW, TOP, LEAN = 0.006, 0.0225, np.radians(PITCH * 6 / 2)
GAP = 0.0008  # between the steel and the ring
# planes along the shaft (mm): from the middle of the motor to the end of the steel, and from there into the end space
INSIDE = np.array([0, 12, 22, 30, 36, 40, 42.6, 44.2, 45]) / 1e3
BEYOND = np.array([0, 0.8, 2.0, 3.6, 5.6, 8.0, 10.8, 13.8, 16.5, 19.5, 22.5, 26, 31, 38, 48]) / 1e3

# ---------------------------------------------------------------- flat meshes, coarser than those of front_solver.py


def mesh_stator(h=0.0035):
    q, regions = Outline(), []
    q.line(arc(RM, SA, SA + HALF, NM + 1))
    radii = np.unique(np.r_[RM, RSI, 0.0706, np.linspace(SLOT_IN, SLOT_OUT, 8), np.linspace(SLOT_OUT, RSO, 6)[1:]])
    for a in (SA, SA + HALF):
        q.line([polar(r, a) for r in radii])
    q.line(arc(RSO, SA, SA + HALF, 61))
    s, o = slot(), SLOT_OPEN / 2
    x0, half = np.sqrt(RSI**2 - o**2), np.degrees(np.arcsin(o / RSI))
    side = np.vstack([[(x0, -o)], s[1:-1], [(x0, o)]])
    n = NS // 2
    q.line(arc(RSI, SA, -half, 5))
    for k in range(n):
        c, last = 6.0 * k, k == n - 1
        q.line(turned(fine(side, 0.0024), c))
        q.line(arc(RSI, c - half, c + half, 5))
        q.line(arc(RSI, c + half, SA + HALF if last else c + 6 - half, 5 if last else 9))
        regions.append((*polar((SLOT_IN + SLOT_OUT) / 2, c), AIR, 0.0024**2))
    regions += [(*polar(RSO - 0.004, 10), IRON, h * h), (*polar((RM + RSI) / 2, SA + 0.5), AIR, 0.0004**2)]
    return q.mesh(regions)


def mesh_rotor(h=0.0035):
    q, regions = Outline(), []
    r0, r1 = RING[1:]
    q.line(arc(RM, RA, RA + HALF, NM + 1))
    radii = np.unique(np.r_[RM, RRO, np.linspace(r0, r1, 9), np.linspace(RRI, r0, 5), (SHAFT_OUT + RRI) / 2, SHAFT_OUT, (SHAFT_OUT + SHAFT_IN) / 2, SHAFT_IN])
    for a in (RA, RA + HALF):
        q.line([polar(r, a) for r in radii])
    for r, n in ((RRO, 10 * 37), (r1, 8 * 37), (r0, 4 * 37), (RRI, 45), (SHAFT_OUT, 30), (SHAFT_IN, 12)):
        q.line(arc(r, RA, RA + HALF, n + 1))
    b = bar(5)
    for k in range(NB // 2):
        c = 360 * k / NB
        q.line(turned(fine(np.vstack([b, b[:1]]), 0.0021), c))
        regions.append((*polar((BAR_IN + BAR_OUT) / 2, c), FIRST + k, 0.0021**2))
        regions.append((*polar((BAR_IN + BAR_OUT) / 2, c + 180 / NB), IRON, 0.0026**2))
    regions += [(*polar((RRI + r0) / 2, 0.3), IRON, h * h), (*polar(RRI - 0.003, 0.3), THICK, 2.5 * h * h), (*polar(SHAFT_OUT - 0.003, 0.3), CORE, 2.5 * h * h)]
    regions += [(*polar((r1 + RRO) / 2, 0.3), IRON, 0.0009**2), (*polar((RM + RRO) / 2, RA + 0.4), AIR, 0.0004**2)]
    return q.mesh(regions)


# ---------------------------------------------------------------- the solver


def lean(z):
    """how far around the motor (rad) the wires have moved at a height z over the steel, along the arc that is drawn"""
    return LEAN * 2 / np.pi * np.arcsin(np.clip((z - LOW) / (TOP - LOW), 0, 1) ** (1 / 0.62))


class Front3D(Prisms):
    """flat: a slice of an endless motor, 1 m thick, for comparison"""

    GAP = AIR

    def __init__(s, inside=INSIDE, beyond=BEYOND, flat=False):
        vs, ts, rs = mesh_stator()
        vr, tr, rr = mesh_rotor()
        s.ns, s.nts = len(vs), len(ts)
        V, T, R = np.vstack([vs, vr]), np.vstack([ts, tr + s.ns]).astype(np.int32), np.r_[rs, rr]
        dz, nin = np.r_[np.diff(inside), np.diff(beyond)], len(inside) - 1
        mat, top = np.zeros((len(dz), len(T)), np.uint8), np.r_[np.full(nin, -1.0), beyond[1:]]
        mat[: nin, R == IRON] = 1
        mat[:, R == CORE] = 2
        mat[np.ix_(top < SHAFT_END + 0.001, R == THICK)] = 2
        super().__init__(V, T, R, dz, nin, mat)
        s._sides()
        s.coils = s._coils(beyond, nin)
        s.wave = s._cage(beyond, nin)
        if flat:
            dz, mat = np.ones(1), mat[:1]
            super().__init__(V, T, R, dz, 1, mat)
            s.coils, s.wave = (np.ascontiguousarray(np.repeat(q[:, :1], 2, 1)) for q in (s.coils, s.wave))
        s.whole = 2 * STACK if flat else 4  # from the piece that is solved to the whole motor
        s.W, s.I = np.zeros((s.nl + 1) * len(V)), 0.0

    def _sides(s):
        def ray(V, deg, first):
            r, t = np.hypot(*V.T), np.degrees(np.arctan2(V[:, 1], V[:, 0]))
            k = np.where(np.abs((t - deg + 180) % 360 - 180) < 1e-6)[0]
            return first + k[np.argsort(r[k])]

        def ring(V, a, first):
            r, t = np.hypot(*V.T), (np.degrees(np.arctan2(V[:, 1], V[:, 0])) - a + 1e-6) % 360
            k = np.where(np.abs(r - RM) < 1e-9)[0]
            return first + k[np.argsort(t[k])]

        vs, vr = s.V[: s.ns], s.V[s.ns :]
        s.sides = [(ray(vs, SA, 0), ray(vs, SA + HALF, 0)), (ray(vr, RA, s.ns), ray(vr, RA + HALF, s.ns))]
        s.cs, s.cr = ring(vs, SA, 0), ring(vr, RA, s.ns)
        assert len(s.cs) == NM + 1 == len(s.cr) and all(len(a) == len(b) for a, b in s.sides)

    def _cage(s, up, nin):
        """T0 for two waves of bar currents, cos and sin of twice the angle, 1 A at the peak"""
        gap, top = (int(np.argmin(np.abs(up - x))) for x in (GAP, GAP + RING[0]))
        assert abs(up[gap] - GAP) < 1e-9 and abs(up[top] - GAP - RING[0]) < 1e-9
        V, T, n = s.V[s.ns :], s.T[s.nts :] - s.ns, len(s.V)
        t0, heat, J, E = spread(V, T, s.R[s.nts :], [q - s.ns for q in s.sides[1]], s.dz[: nin + top], nin, gap)
        s.heat = heat.mean() / (NB / 4) * 2  # a bar with its share of both rings has this resistance, for 1 ohm m
        s.ring = profile(V, T, J, s.dz[: nin + top], nin + gap)
        out = np.zeros((2, s.nl + 1, len(s.E)))
        k = np.searchsorted(s.E[:, 0] * n + s.E[:, 1], (E[:, 0] + s.ns) * n + E[:, 1] + s.ns)  # its edges in the list of all
        out[:, : nin + top + 1, k] = t0
        return out

    def _coils(s, up, nin):
        """T0 along every edge in every plane, for 1 A in each phase"""
        P, first = s.V[s.E], np.radians(SA)
        r, th = np.hypot(P[..., 0], P[..., 1]), np.arctan2(P[..., 1], P[..., 0])
        th[:, 1] = th[:, 0] + (th[:, 1] - th[:, 0] + np.pi) % (2 * np.pi) - np.pi
        rn, tn = np.hypot(*s.V.T), np.arctan2(s.V[:, 1], s.V[:, 0])
        out, cross = np.zeros((3, s.nl + 1, len(s.E))), np.zeros((3, len(s.V)))
        gx, gw = np.polynomial.legendre.leggauss(6)
        top, amps = int(np.argmin(np.abs(up - TOP))), WIRES / 2 / PATHS
        for layer, way in ((0, 1), (1, -1)):
            w = wires(layer)
            xs = np.unique(np.round(w[:, 0], 9))
            ws = np.array([2 * np.abs(w[np.abs(w[:, 0] - x) < 1e-8, 1]).max() for x in xs])  # width of the layer at these radii
            size, a, b = np.trapezoid(ws, xs), xs[0], xs[-1]

            def passed(t, r, wide, phase):
                """current passed on the way around, for 1 A in every slot. The mean is taken off, so that none circles the shaft"""
                t, q = (t - first) % np.pi + first, np.zeros_like(t)
                for k in range(NS // 2):
                    p, sign = phase_of(k, layer)
                    if p == phase:
                        c = np.radians(6 * k)
                        q += sign * (np.clip(r * np.sin(np.clip(t - c, -1.5, 1.5)) / wide + 0.5, 0, 1) - (first + np.pi - c) / np.pi)
                return q

            dr = r[:, 1] - r[:, 0]
            q0, q1 = np.clip(r[:, 0], a, b), np.clip(r[:, 1], a, b)  # the piece of the edge inside the layer
            use = (np.abs(dr) > 1e-9) & (np.abs(q1 - q0) > 1e-12)
            rr = (q0 + q1)[use, None] / 2 + (q1 - q0)[use, None] / 2 * gx
            tt = th[use, 0, None] + (th[use, 1] - th[use, 0])[:, None] * (rr - r[use, 0, None]) / dr[use, None]
            wide = np.interp(rr, xs, ws)
            grid = np.linspace(a, b, 200)
            part = np.interp(grid, xs, ws)
            share = np.interp(rn, grid, np.r_[0, np.cumsum((part[1:] + part[:-1]) / 2)] / ((part[1:] + part[:-1]) / 2).sum(), 0, 1)
            for ph in range(3):
                for k, z in enumerate(np.r_[np.zeros(nin), up[: top + 1]]):
                    out[ph, k, use] -= amps * (passed(tt - way * lean(z), rr, wide, ph) * wide * gw).sum(1) * (q1 - q0)[use] / 2 / size
                cross[ph] -= amps * share * passed(tn - way * LEAN, 0.082, 0.0045, ph)
        # adding a slope to T0 changes no current as long as it is the same in every plane. Ending it at the top turns the last
        # layer's current outwards, from one layer of wire to the other
        out[:, : nin + top + 1] -= (cross[:, s.E[:, 1]] - cross[:, s.E[:, 0]])[:, None]
        return out

    def tie(s, step):
        """turns the rotor so that its nodes meet those of the stator, `step` half degrees further"""
        rep = np.arange(len(s.V))
        for a, b in s.sides:
            rep[b] = a
        rep[s.cr[:-1]] = rep[s.cs[(np.arange(NM) + step) % NM]]
        rep[s.cr[-1]] = rep[s.cr[0]]
        s.number(rep, np.ones(len(rep)))
        s.turn = np.radians(SA - RA + step * HALF / NM)

    def phases(s, d, q, angle):
        a = angle - AXIS - np.array([0, 2, 4]) * np.pi / 3
        return d * np.cos(a) - q * np.sin(a)

    def solve(s, d, q, angle, tol=1e-7):
        """for currents d along and q across the field (peak A), which points at the electrical angle `angle`"""
        beta = angle - 2 * s.turn  # the field as the rotor sees it
        push = np.cos(beta) * s.wave[0] + np.sin(beta) * s.wave[1]  # bar currents against q
        base = np.tensordot(s.phases(d, q, angle), s.coils, 1)
        first = np.zeros(s.n)
        first[s.full] = s.W
        W, I = first[s.full], s.I
        load = lambda i: np.ascontiguousarray(base + i * push)
        s.t, left = load(I), 1.0
        for s.its in range(1, 61):
            s.lib.soften(num(0.6 if left > 1e-2 else 0.2 if left > 1e-4 else 0))  # saves half of the steps
            F, g = s.energy(W, 1)
            (flux,), own, c = s.couple(W, push[None], 0)
            x = s.invert(np.stack([g, c], 1), True)
            dI = (c @ x[:, 0] - flux) / (own - c @ x[:, 1])
            dx = x[:, 0] + dI * x[:, 1]
            dW, slope = dx[s.full], -g @ dx + flux * dI

            def f(a):
                s.t = load(I + a * dI)
                return -s.energy(W + a * dW)[1] @ dx + s.couple(W + a * dW, push[None])[0][0] * dI

            a = s.far(slope, f)
            W, I = W + a * dW, I + a * dI
            s.t, left = load(I), -slope / abs(F)
            if left < tol:
                break
        s.finish(W)
        s.I = I
        along = np.cos(beta) * s.wave[1] - np.sin(beta) * s.wave[0]
        flux = s.couple(W, np.stack([*s.coils, along]))[0] * s.whole
        seen = 2 / 3 * (flux[:3] * np.exp(2j * np.pi / 3 * np.arange(3))).sum() * np.exp(-1j * (angle - AXIS))
        T = s.shear(RSI, RM, RRO, np.arange(len(s.T)) < s.nts) * s.whole
        return seen, flux[3] * 2 / NB, I, T[: s.nin].sum(), T[s.nin :].sum()


# ---------------------------------------------------------------- the space past the steel, as the turning field sees it

GRID_R = np.r_[0.0285, 0.0320, np.linspace(0.0355, 0.0485, 5), np.linspace(0.0510, 0.0675, 7), RRO + 0.00025, np.linspace(0.0715, 0.1115, 14)]
GRID_T = 48  # angles over one pole


def beyond(m, angle):
    """B outwards, along the angle and along the shaft, on a grid of heights over the steel, radii and angles that turns with the field"""
    P = m.around(m.sides, 1, np.pi)
    ph = 90 * np.arange(2 * GRID_T) / GRID_T  # both poles: the second has the other sign
    out = np.zeros((len(P), len(GRID_R), 2 * GRID_T, 3))
    for i, r in enumerate(GRID_R):
        rotor = r < RM
        a = ph + np.degrees(angle / 2) - (np.degrees(m.turn) if rotor else 0)
        lo = RA if rotor else SA
        a = (a - lo) % 180 + lo  # half a turn further round everything repeats
        c, sn = np.cos(np.radians(a)), np.sin(np.radians(a))
        V, T, X = (m.V[m.ns :], m.T[m.nts :] - m.ns, P[:, m.ns :]) if rotor else (m.V[: m.ns], m.T[: m.nts], P[:, : m.ns])
        corner, w = locate(V, T, np.stack([r * c, r * sn], 1))
        B = (X[:, corner] * w[None, :, :, None]).sum(2)
        out[:, i] = np.stack([B[..., 0] * c + B[..., 1] * sn, -B[..., 0] * sn + B[..., 1] * c, B[..., 2]], -1)
    return ((out[:, :, :GRID_T] - out[:, :, GRID_T:]) / 2).astype(np.float32)


# ---------------------------------------------------------------- all currents, at four moments

ID, IQ = [12, 26, 48, 84, 144], [0, 100, 220, 400, 620, 900]  # peak amperes, as in front_field.py; braking (negative IQ) mirrors driving
SHOTS = 4


def moments():
    """field angles and rotor positions at which slots and bars take turns, so that their ripple averages out"""
    out, used = [], []
    for k in range(SHOTS):
        angle = 60 * (k + 0.5) / SHOTS
        phase = lambda step: (37 * (angle - 2 * (SA - RA + step * HALF / NM)) - 360 * k / SHOTS + 180) % 360 - 180
        step = min((s for s in range(3 * k, 3 * k + 40) if s not in used), key=lambda s: abs(phase(s)))
        used.append(step)
        out.append((np.radians(angle), step))
    return out


def main(shots=None, ids=ID, iqs=IQ, save=True):
    shots = shots or moments()
    m, f = Front3D(), Front3D(flat=True)
    n, t0, shape = len(m.V), time.time(), (len(ids), len(iqs), len(shots))
    fade = np.exp(-np.maximum(m.z - m.z[m.nin], 0) / 0.008)[:, None]
    F = np.zeros((*shape, len(BEYOND), len(GRID_R), GRID_T, 3), np.float32)
    flat, solid = np.zeros((*shape, 4), complex), np.zeros((*shape, 5), complex)
    print(f"{len(m.T) * m.nl} prisms, {n * (m.nl + 1)} unknowns", flush=True)
    for c, (angle, step) in enumerate(shots):
        for x in (m, f):
            x.tie(step)
            x.W[:], x.I = 0, 0.0
        old, new = np.zeros(n), True
        for b in range(len(iqs)):
            for a in range(len(ids)) if b % 2 == 0 else range(len(ids) - 1, -1, -1):
                z, along, I, T, _ = f.solve(ids[a], iqs[b], angle)
                flat[a, b, c] = z, along, I, T
                # a good first guess: what changed on the flat slice has changed here too, and fades away outside
                m.W += (fade * (f.W[:n] - old)).ravel()
                m.I = m.I + f.I - last if not new else f.I
                old, last, new = f.W[:n].copy(), f.I, False
                solid[a, b, c] = m.solve(ids[a], iqs[b], angle)
                F[a, b, c] = beyond(m, angle)
                p, q = flat[a, b, c], solid[a, b, c]
                print(
                    f"{time.time() - t0:5.0f} s  moment {c}, {ids[a]} / {iqs[b]} A: flat {abs(p[0]):.4f} Wb, bar {p[2].real:.0f} A, {p[3].real:.1f} Nm; "
                    f"3D {abs(q[0]):.4f} Wb, {q[2].real:.0f} A, {(q[3] + q[4]).real:.1f} Nm, {q[4].real:.1f} of them past the ends ({m.its} steps)",
                    flush=True,
                )
    out = dict(F=F, flat=flat, solid=solid, ID=np.array(ids), IQ=np.array(iqs), z=BEYOND, r=GRID_R, heat=m.heat, ring_r=m.ring[0], ring_J=m.ring[1], moments=np.array(shots))
    if save:
        np.savez(CACHE / "front_ends.npz", **out)
    return out


if __name__ == "__main__":
    main()
