"""Solves the rear motor's field for 91 pairs of currents at 27 rotor positions and packs it for the page.

    python3 model/motor_field.py         about 10 minutes on two cores; the solutions are kept in .cache/

The page can't solve the equations itself 60 times a second, and 2,457 stored pictures would be far too big. So the pictures are
split into a few dozen patterns (proper orthogonal decomposition: the patterns that together miss the least of B). The page adds
them up again with the right weights for any current and any rotor angle.

Writes web/motor.json (sizes, geometry, weights, operating points) and web/motor.bin.txt (the patterns)."""

import base64
import gzip
import json
import sys
import time
from multiprocessing import Pool

import numpy as np
from scipy.interpolate import RectBivariateSpline
from scipy.spatial import cKDTree

from losses import VOLTS, inverter, steel_loss
from motor_geom import SKEW
from motor_solver import *
from paths import CACHE, WEB

ID = np.array([0, -90, -200, -330, -480, -680, -950.0])  # peak amperes along the magnets
IQ = np.array([-750, -520, -370, -250, -150, -70, 0, 70, 150, 250, 370, 520, 750.0])  # and across them, which makes the torque
STEPS = np.arange(0, 81, 3)  # rotor positions over 20 degrees; after that the picture repeats, one step further round
NR, NT = 96, 193  # the picture grid: radius by angle, over one pole
D0 = np.radians(70.0)  # electrical angle at which the rotor's pole faces phase A
MODES = dict(stator=32, rotor=24)
WIDE = 8  # this many patterns get 16 bits, the rest 8
RP = 0.00475 * (1 + 0.0039 * 60)  # ohms per phase: measured by MotorXP at 20 C, here for windings at 80 C
VDC = 355.0
PEAK = 194e3  # W, the most the car asks of this motor

# ---------------------------------------------------------------- solving


def grid(r0, r1, a0):
    r, t = np.meshgrid(np.linspace(r0, r1, NR), (a0 + np.linspace(0, 60, NT)) * DEG, indexing="ij")
    return np.stack([(r * np.cos(t)).ravel(), (r * np.sin(t)).ravel()], 1)


def locate(V, T, P):
    """the triangle each point lies in, and the weights of its corners"""
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    d = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1])
    _, near = cKDTree((a + b + c) / 3).query(P, k=24)
    best, K, W = np.full(len(P), -1e9), np.zeros(len(P), int), np.zeros((len(P), 3))
    for k in near.T:
        p = P - a[k]
        u = (p[:, 0] * (c[k, 1] - a[k, 1]) - (c[k, 0] - a[k, 0]) * p[:, 1]) / d[k]
        v = ((b[k, 0] - a[k, 0]) * p[:, 1] - p[:, 0] * (b[k, 1] - a[k, 1])) / d[k]
        w = np.stack([1 - u - v, u, v], 1)
        q = w.min(1)
        m = q > best + 1e-12
        best[m], K[m], W[m] = q[m], k[m], w[m]
    return T[K], W


def start():
    global M, AT
    M = Motor(0.0006)
    AT = locate(M.vs, M.ts, grid(RM, RSO, ALPHA0)), locate(M.vr, M.tr, grid(RRI, RM, -30))
    c = M.vs[M.ts].mean(1)
    r, t = np.hypot(*c.T), np.degrees(np.arctan2(c[:, 1], c[:, 0]))
    M.teeth = [(M.rs == IRON) & (r > 0.081) & (r < 0.092) & (np.floor(t / (20 / 3)) == k) for k in range(8)]
    M.yoke = (M.rs == IRON) & (r > 0.098)


def one(job):
    """one pair of currents at every rotor position"""
    i_d, i_q = job
    A, out, area = None, [], M.area[: len(M.ts)]
    for step in STEPS:
        th = step * DM * NP / 2 * DEG + D0
        A = M.solve(step, M.currents(th, i_d, i_q), A)
        L = M.linkage(A)
        dq = 2 / 3 * (L * np.exp(2j * np.pi / 3 * np.arange(3))).sum() * np.exp(-1j * th)
        b = np.hypot(*M.field(A))[: len(M.ts)]
        tooth = max((b * area)[k].sum() / area[k].sum() for k in M.teeth)
        yoke = np.sqrt((b**2 * area)[M.yoke].sum() / area[M.yoke].sum())
        pics = [(part[T] * W).sum(1).astype(np.float32) for part, (T, W) in zip((A[: M.ns], A[M.ns :]), AT)]
        out.append((dq, M.torque(A), tooth, yoke, *pics))
    return out


def solve():
    f = CACHE / "motor_fields.npz"
    if f.exists():
        return dict(np.load(f))
    jobs, t0, done = [(a, b) for a in ID for b in IQ], time.time(), []
    with Pool(2, start) as pool:
        for r in pool.imap(one, jobs):
            done.append(r)
            print(f"\r{len(done)} of {len(jobs)}, {time.time() - t0:.0f} s", end="", file=sys.stderr)
    shape = (len(ID), len(IQ), len(STEPS))
    get = lambda k: np.array([[p[k] for p in r] for r in done])
    out = {n: get(k).reshape(shape) for k, n in enumerate(("lam", "torque", "tooth", "yoke"))}
    out |= {n: get(k).reshape(*shape, NR, NT) for k, n in ((4, "stator"), (5, "rotor"))}
    np.savez(f, **out)
    return out


# ---------------------------------------------------------------- patterns


def flux(A, r0, r1):
    """B from A on the picture grid"""
    r = np.linspace(r0, r1, NR)[:, None]
    return np.gradient(A, 60 / (NT - 1) * DEG, axis=-1) / r, np.gradient(A, (r1 - r0) / (NR - 1), axis=-2)


def patterns(X, n, r0, r1, name):
    """mean picture, n patterns and the weights that rebuild every solution"""
    S = X.reshape(-1, NR, NT)
    mean = S.mean(0)
    D = S - mean
    B = np.concatenate([b.reshape(len(S), -1) for b in flux(D, r0, r1)], 1).astype(np.float32)
    w, V = np.linalg.eigh(B @ B.T.astype(np.float64))
    w, V = w[::-1][:n], V[:, ::-1][:, :n]
    U = np.tensordot(V.T, D, 1) / np.sqrt(w)[:, None, None]
    C = V * np.sqrt(w)
    size = abs(U).max((1, 2))  # so that every pattern fills its range
    U, C = U / size[:, None, None], C * size
    U = np.stack([np.round(u * m) / m for u, m in zip(U, [32767] * WIDE + [127] * (n - WIDE))])
    k = np.random.default_rng(0).choice(len(S), 80, False)
    e = np.hypot(*(a - b for a, b in zip(flux(mean + np.tensordot(C[k], U, 1), r0, r1), flux(S[k], r0, r1))))
    print(f"{name}: {n} patterns, B is off by {np.sqrt((e**2).mean()):.3f} T rms, 99.9 % of points within {np.quantile(e, 0.999):.2f} T")
    return mean, U, C.reshape(*X.shape[:-2], n)


def roll(X, k):
    """the picture k thirds of a pole further round: the next pole has the other sign"""
    n = (NT - 1) // 3 * k
    one = np.concatenate([X[..., :-1], -X[..., :-1]], -1)
    return np.concatenate([np.roll(one, n, -1), -np.roll(one, n, -1)], -1)[..., :NT]


# ---------------------------------------------------------------- operating points


def turned_by(z, a):
    return z * np.exp(1j * a)


class Whole:
    """The whole motor out of slices: two kinds of rotor blocks, half a slot apart, and the ends that only the 3D solution knows.
    d and q are the currents as the middle of the rotor sees them (peak A)."""

    def __init__(s, F):
        up = lambda Z: RectBivariateSpline(-ID, IQ, Z, kx=3, ky=3)
        s.lam = [up(F["lam"].mean(2).real), up(F["lam"].mean(2).imag)]
        s.tq, s.tooth, s.yoke = up(F["torque"].mean(2)), up(F["tooth"].max(2)), up(F["yoke"].mean(2))
        E = ends()
        q = np.r_[-E["IQ"][:0:-1], E["IQ"]]
        both = lambda Z, odd: np.concatenate([(-1 if odd else 1) * Z[:, :0:-1], Z], 1)  # braking mirrors driving
        up = lambda Z, odd: RectBivariateSpline(-E["ID"], q, both(Z, odd), kx=3, ky=3)
        dl, dt = (E["L3"] - E["LF"]).mean(2), (E["T3"] - E["TF"]).mean(2)
        s.dl, s.dt = [up(dl.real, False), up(dl.imag, True)], up(dt, True)

    def at(s, D, Q, solid=True):
        """flux linkage (Wb, complex: along the magnets and across) and torque (Nm)"""
        lam, tq = 0, 0
        for side in (1, -1):  # the inner blocks sit ahead of the mean position, the outer ones behind it
            a = NP / 2 * side * SKEW / 2
            i = turned_by(D + 1j * Q, -a)
            f = lambda g: g.ev(-i.real, i.imag)
            lam = lam + turned_by(f(s.lam[0]) + 1j * f(s.lam[1]), a) / 2
            tq = tq + f(s.tq) / 2
            if solid and side < 0:  # the ends belong to the outer blocks
                lam = lam + turned_by(f(s.dl[0]) + 1j * f(s.dl[1]), a)
                tq = tq + f(s.dt)
        return lam, tq


def ends():
    f = CACHE / "ends.npz"
    if not f.exists():
        sys.exit("run python3 model/field3d.py first: the voltages need the 3D solution of the ends")
    return dict(np.load(f))


COLS = "d q torque volt copper iron inverter tooth flat".split()


def operating(F):
    """for each torque and speed, the currents that give it with the least loss inside the inverter's voltage"""
    W = Whole(F)
    d, q = np.linspace(0, 950, 381), np.linspace(-750, 750, 601)
    D, Q = np.meshgrid(-d, q, indexing="ij")
    lam, tq = W.at(D, Q)
    flat = W.at(D, Q, False)[1]
    tooth, yoke = W.tooth(d, q), W.yoke(d, q)
    torques, speeds = np.arange(-340, 341, 20.0), np.arange(0, 18001, 500.0)
    imax = 1000.0
    kg_t, kg_y = 7650 * KFE * STACK * 54 * 0.0170 * 0.00435, 7650 * KFE * STACK * np.pi * (RSO**2 - 0.0945**2)
    amps = np.hypot(D, Q)
    copper = 1.5 * RP * amps**2
    out = np.zeros((len(torques), len(speeds), len(COLS)))
    for j, rpm in enumerate(speeds):
        w = rpm * np.pi / 30 * NP / 2
        V = np.hypot(RP * D - w * lam.imag, RP * Q + w * lam.real)
        f = w / 2 / np.pi
        iron, inv = steel_loss(f, tooth, kg_t) + steel_loss(f, yoke, kg_y), inverter(amps, V)
        ok = (V <= VOLTS * VDC) & (amps <= imax)
        for i, want in enumerate(torques):
            sign = np.sign(want) or 1
            side = (Q * sign >= 0) & ok
            most = (tq * sign)[side].max() if side.any() else 0
            t = min(abs(want), most, PEAK / (w / NP * 2) if w else np.inf)
            near = side & (abs(tq * sign - t) < 2.2)
            cost = np.where(near, copper + iron + inv + 40 * (tq * sign - t) ** 2, np.inf)
            k = np.unravel_index(np.argmin(cost), cost.shape)
            out[i, j] = D[k], Q[k], tq[k] if t < abs(want) else want, V[k], copper[k], iron[k], inv[k], tooth[k], flat[k] + (0 if t < abs(want) else want - tq[k])
    return torques, speeds, out


# ---------------------------------------------------------------- writing


def pack_ends():
    """B in the space past the end of the steel, as the turning rotor sees it: waves around the shaft, for every pair of currents"""
    E = ends()
    X, r, z = E["F"].mean(2), E["r"], E["z"]
    keep, high = r > 0.034, z < 0.050
    X, r, z = X[:, :, high][:, :, :, keep], r[keep], z[high]
    n, orders = X.shape[4], [1, 3, 5, 7, 9, 11]
    ph = np.radians(-30 + 60 * np.arange(n) / n)
    C = np.zeros((*X.shape[:4], len(orders), 6))
    for i, h in enumerate(orders):
        for k in range(3):
            C[..., i, 2 * k] = 2 / n * (X[..., k] * np.cos(3 * h * ph)).sum(-1)
            C[..., i, 2 * k + 1] = -2 / n * (X[..., k] * np.sin(3 * h * ph)).sum(-1)
    scale = np.abs(C).max((0, 1, 3, 4, 5))
    raw = np.round(C / scale[None, None, :, None, None, None] * 32767).astype("<i2").tobytes()
    packed = base64.b64encode(gzip.compress(raw, 9, mtime=0))
    (WEB / "ends.bin.txt").write_bytes(packed)
    print(f"ends: {len(packed) / 1e6:.2f} MB as sent")
    r5 = lambda x: np.round(x, 5).tolist()
    return dict(id=E["ID"].tolist(), iq=E["IQ"].tolist(), z=r5(z), r=r5(r), waves=orders, angles=n, scale=[float(f"{v:.6g}") for v in scale])


def main():
    F = solve()
    A_s, A_r = F["stator"], F["rotor"]
    # one position before and two after, so that the page can draw a smooth curve through the weights
    A_s = np.concatenate([roll(A_s[:, :, -1:], -1), A_s, roll(A_s[:, :, :2], 1)], 2)
    ms, us, cs = patterns(A_s, MODES["stator"], RM, RSO, "stator")
    mr, ur, cr = patterns(A_r, MODES["rotor"], RRI, RM, "rotor")
    cr = np.concatenate([cr[:, :, -1:], cr, cr[:, :, :2]], 2)
    raw, scales = b"", {}
    for name, mean, U, C in (("stator", ms, us, cs), ("rotor", mr, ur, cr)):
        top, c = abs(mean).max(), abs(C).max((0, 1, 2))
        i16 = lambda x: np.round(x * 32767).astype("<i2")
        head = np.concatenate([i16(mean / top)[None], i16(U[:WIDE])])
        # neighbours differ little, so store the steps between them: that packs better
        raw += np.diff(head, axis=-1, prepend=np.int16(0)).tobytes()
        raw += np.diff(np.round(U[WIDE:] * 127).astype(np.int8), axis=-1, prepend=np.int8(0)).tobytes()
        raw += i16(C / c).tobytes()
        scales[name] = dict(mean=float(top), c=[float(x) for x in c], modes=len(U))
    torques, speeds, op = operating(F)
    outer, inner = pockets()
    r5 = lambda x: np.round(np.asarray(x, float), 6).tolist()
    info = dict(
        nr=NR, nt=NT, wide=WIDE, id=ID.tolist(), iq=IQ.tolist(), pos=len(STEPS), parts=scales, d0=float(D0), a0=ALPHA0,
        r=dict(rm=RM, rso=RSO, rsi=RSI, rro=RRO, rri=RRI), magnet=r5(magnet()), outer=r5(outer), inner=r5(inner), hole=[HOLE_R, HOLE],
        slot=dict(open=SLOT_OPEN, tip=SLOT_TIP, r0=SLOT_IN, r1=SLOT_OUT, w=SLOT_W, bars=BAR_R.tolist(), h=BAR_H, b=BAR_W),
        op=dict(torque=torques.tolist(), speed=speeds.tolist(), cols=COLS, rows=[[[round(float(v), dict(d=1, q=1, torque=1, volt=1, flat=1, tooth=2).get(c, 0)) for c, v in zip(COLS, p)] for p in r] for r in op]),
        length=STACK, skew=float(SKEW), paths=PATHS, turns=TURNS, vdc=VDC, rp=RP, br=BR, ends=pack_ends(),
    )  # fmt: skip
    (WEB / "motor.json").write_text(json.dumps(info, separators=(",", ":")))
    packed = base64.b64encode(gzip.compress(raw, 9, mtime=0))
    (WEB / "motor.bin.txt").write_bytes(packed)
    print(f"{len(raw) / 1e6:.2f} MB of patterns and weights, {len(packed) / 1e6:.2f} MB as sent; motor.json {(WEB / 'motor.json').stat().st_size / 1e3:.0f} kB")


if __name__ == "__main__":
    main()
