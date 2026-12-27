"""Solves the front motor for 55 loads and packs the results for the page.

    python3 model/front_field.py        a few minutes on two cores; the solutions are kept in .cache/

An induction motor has a handy symmetry. Every rotor bar sees the same field as its neighbour, only a little later, and so does every
group of five stator slots. So the field of one bar and of five slots is enough, written as a sum of waves in time (1st, 3rd, 5th, ...).
The page puts the whole motor together from that for any field angle and any rotor angle.

Writes web/front.json (sizes, weights, operating points) and web/front.bin.txt (the waves)."""

import base64
import gzip
import json
import sys
import time
from multiprocessing import Pool

import numpy as np
from scipy.interpolate import RectBivariateSpline
from scipy.spatial import cKDTree

import front_geom as FG
from field3d import pack
from front_3d import GAP
from front_solver import *
from losses import VOLTS, inverter, steel_loss
from paths import CACHE, WEB

ID = np.array([12.0, 26, 48, 84, 144])  # peak amperes that magnetize the motor
IQ = np.array([-900, -620, -400, -220, -100, 0, 100, 220, 400, 620, 900.0])  # and that make torque
SHOTS = 8  # solutions per load, at different field and rotor angles
NR, NTS, NTR = 96, 96, 16  # picture grid: radii, angles over five slots, angles over one bar
GROUP, BARS = 30.0, 360 / NB  # degrees between two groups of slots, and between two bars
WAVES = dict(stator=(1, 3, 5, 7, 9, 11, 13), rotor=(1, 3, 5, 7))
KEEP = dict(stator=(8, 4, 3, 2, 2, 1, 1), rotor=(8, 4, 3, 2))  # patterns per wave
# resistances when warm: copper at 80 C, cast aluminium at 120 C
R_WIRE = 1.72e-8 * (1 + 0.0039 * 60)
R_CAST = 3.0e-8 * (1 + 0.0040 * 100)
VDC, PEAK = 355.0, 137e3


def resistance():
    """ohms per phase of the stator, and per bar of the cage with its share of both end rings"""
    from shapely.geometry import Polygon

    copper = sum(Polygon(wires(k)).area for k in (0, 1)) * FILL / WIRES
    turn = 2 * (STACK + 1.35 * (RSI + RSO) / 2 * PITCH * 6 * DEG + 0.02)
    turns = WIRES * NS / 6 / PATHS
    return R_WIRE * turn * turns / copper / PATHS, R_CAST * float(ends()["heat"])


def textbook():
    """the usual estimates for what lies outside the steel, to compare with the 3D solution: ohms of a bar with its share of both rings"""
    from shapely.geometry import Polygon

    one = R_CAST * (STACK + 0.010) / Polygon(bar()).area
    seg = R_CAST * 2 * np.pi * (RING[1] + RING[2]) / 2 / NB / (RING[0] * (RING[2] - RING[1]))
    return one + 2 * seg / (4 * np.sin(np.pi * NP / 2 / NB) ** 2)


def ends():
    f = CACHE / "front_ends.npz"
    if not f.exists():
        sys.exit("run python3 model/front_3d.py first: torque, slip and voltage need the 3D solution of the ends")
    return dict(np.load(f))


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
    M = Induction()
    out = []
    for V, T, a0, n, r0, r1 in ((M.vs, M.ts, SA, 6 * NTS, RM, RSO), (M.vr, M.tr, RA, NB // 2 * NTR, RRI, RM)):
        r, t = np.meshgrid(np.linspace(r0, r1, NR), (a0 + HALF * (np.arange(n) + 0.0) / n) * DEG, indexing="ij")
        out.append(locate(V, T, np.stack([(r * np.cos(t)).ravel(), (r * np.sin(t)).ravel()], 1)))
    AT = out
    c = M.vs[M.ts].mean(1)
    r, t = np.hypot(*c.T), np.degrees(np.arctan2(c[:, 1], c[:, 0]))
    M.teeth = [(M.rs == IRON) & (r > 0.075) & (r < 0.090) & (np.floor(t / 6) % 60 == k) for k in range(30)]
    M.yoke = (M.rs == IRON) & (r > 0.0945)


def waves(P, phase, ms):
    """fits a sum of waves to pictures P taken at different phases: one complex amplitude per wave and point"""
    X = np.concatenate([np.stack([np.cos(m * phase), -np.sin(m * phase)], 1) for m in ms], 1)
    a = np.linalg.lstsq(X, P.reshape(len(P), -1), rcond=None)[0]
    left = np.sqrt(((P.reshape(len(P), -1) - X @ a) ** 2).mean())
    return (a[0::2] + 1j * a[1::2]).reshape(len(ms), *P.shape[1:]), left


def one(job):
    """one load at several angles"""
    d, q = job
    A, I, s_p, s_f, r_p, r_f, rows = None, None, [], [], [], [], []
    area = M.area[: len(M.ts)]
    for k in range(SHOTS):
        angle = np.radians(60 * (k + 0.5) / SHOTS)
        turn = 0.6180339887 * k * BARS + 6.0 * k / SHOTS
        A, I = M.solve(turn, d, q, angle, A, I)
        b = np.hypot(*M.field(A))[: len(M.ts)]
        tooth = max((b * area)[t].sum() / area[t].sum() for t in M.teeth)
        yoke = np.sqrt((b**2 * area)[M.yoke].sum() / area[M.yoke].sum())
        z = M.seen(A, angle)
        rows.append((z.real, z.imag, M.torque(A), M.along, I, tooth, yoke))
        S, R = ((part[T] * W).sum(1).reshape(NR, -1) for part, (T, W) in zip((A[: M.ns], A[M.ns :]), AT))
        for g in range(6):
            s_p.append(angle - g * np.radians(60))
            s_f.append(S[:, g * NTS : (g + 1) * NTS])
        beta = angle - 2 * turn * DEG  # the field, seen by the rotor
        for g in range(NB // 2):
            r_p.append(beta - 2 * g * BARS * DEG)
            r_f.append(R[:, g * NTR : (g + 1) * NTR])
    ws, es = waves(np.array(s_f), np.array(s_p), WAVES["stator"])
    wr, er = waves(np.array(r_f), np.array(r_p), WAVES["rotor"])
    return np.mean(rows, 0), ws.astype(np.complex64), wr.astype(np.complex64), es, er


def solve():
    f = CACHE / "front_fields.npz"
    if f.exists():
        return dict(np.load(f))
    jobs, t0, done = [(a, b) for a in ID for b in IQ], time.time(), []
    with Pool(2, start) as pool:
        for r in pool.imap(one, jobs):
            done.append(r)
            print(f"\r{len(done)} of {len(jobs)}, {time.time() - t0:.0f} s", end="", file=sys.stderr)
    shape = (len(ID), len(IQ))
    out = {n: np.array([r[k] for r in done]).reshape(*shape, *np.shape(done[0][k])) for k, n in enumerate(("rows", "stator", "rotor", "es", "er"))}
    np.savez(f, **out)
    return out


# ---------------------------------------------------------------- patterns


def patterns(X, n, r0, r1, span):
    """n complex patterns (and their real weights) for one wave of all loads, chosen so that B is missed least"""
    S = X.reshape(-1, NR, X.shape[-1])
    r = np.linspace(r0, r1, NR)[:, None]
    step = span * DEG / S.shape[-1]
    B = np.concatenate([(np.gradient(S, step, axis=-1) / r).reshape(len(S), -1), np.gradient(S, (r1 - r0) / (NR - 1), axis=-2).reshape(len(S), -1)], 1)
    G = (B @ B.conj().T).real.astype(np.float64)
    w, V = np.linalg.eigh(G)
    w, V = np.maximum(w[::-1][:n], 1e-30), V[:, ::-1][:, :n]
    U = np.tensordot(V.T, S, 1) / np.sqrt(w)[:, None, None]
    C = V * np.sqrt(w)
    size = np.maximum(abs(U.real), abs(U.imag)).max((1, 2))
    return U / size[:, None, None], (C * size).reshape(*X.shape[:-2], n), 1 - w.sum() / np.trace(G)


# ---------------------------------------------------------------- outside the steel


def pack_ends():
    """B in the space past the end of the steel, as the turning field sees it. Twelve of the thirty loads are enough for the picture"""
    E = ends()
    r, a, b = E["r"] > 0.035, [0, 1, 2, 4], [0, 2, 5]
    return pack(E["F"].mean(2)[a][:, b][:, :, :, r], E["ID"][a], E["IQ"][b], E["z"], E["r"][r], NP // 2, 0.0, [1, 3, 5, 7], "front3d.bin.txt")


def pack_cage():
    """how the current spreads in the end rings, for the picture: A/mm2 for bars that carry 1 A at the peak (around the shaft, outwards, along it)"""
    from shapely.geometry import Polygon

    E, area = ends(), Polygon(bar(5)).area
    up = (E["z"][1:] + E["z"][:-1])[1 : 1 + len(E["ring_J"])] / 2
    inside = STACK / area / float(E["heat"])
    print(f"cage: a bar and its share of both rings has {R_CAST * float(E['heat']) * 1e6:.1f} micro-ohms ({textbook() * 1e6:.1f} by the textbook); {100 - inside * 100:.0f} % of the heat arises outside the steel")
    return dict(r=np.round(E["ring_r"], 5).tolist(), z=np.round(up, 5).tolist(), j=np.round(E["ring_J"] / 1e6, 5).tolist(), area=round(area * 1e6, 3), gap=GAP, ring=RING, inside=round(inside, 4))


# ---------------------------------------------------------------- operating points


def beyond_flat():
    """what the 3D solution adds to the flat one, for every pair of currents: flux along the field and across it (Wb), flux per bar (Wb),
    current of the bars (A), torque (Nm). Braking mirrors driving"""
    E = ends()
    assert (E["ID"] == ID).all() and (E["IQ"] == IQ[IQ >= 0]).all()
    f, s = E["flat"].mean(2), E["solid"].mean(2)
    both = lambda z, odd: np.concatenate([(-1 if odd else 1) * z[:, :0:-1], z], 1)
    seen, flux, size, torque = s[..., 0] - f[..., 0], (s[..., 1] - f[..., 1]).real, (s[..., 2] - f[..., 2]).real, (s[..., 3] + s[..., 4] - f[..., 3]).real
    return both(seen.real, False), both(seen.imag, True), both(flux, False), both(size, True), both(torque, True)


def operating(F):
    """for each torque and speed, the currents that give it with the least loss inside the inverter's voltage"""
    rs, rb = resistance()
    up = lambda Z: RectBivariateSpline(ID, IQ, Z, kx=3, ky=3)
    d, q = np.linspace(ID[0], ID[-1], 221), np.linspace(IQ[0], IQ[-1], 609)
    ld, lq, tq, flux, size, tooth, yoke = (up(F["rows"][..., k])(d, q) for k in range(7))
    D, Q = np.meshgrid(d, q, indexing="ij")
    dld, dlq, dflux, dsize, dtq = (up(z)(d, q) for z in beyond_flat())
    ld, lq, tq, flux, size = ld + dld, lq + dlq, tq + dtq, STACK * flux + dflux, size + dsize
    slip = size * rb / flux  # rad/s, electrical: how much faster the field turns than the rotor
    cage = NB / 2 * size**2 * rb
    torques, speeds = np.arange(-220, 221, 20.0), np.arange(0, 18001, 500.0)
    kg_t = 7650 * 0.95 * STACK * NS * (SLOT_OUT - SLOT_IN) * 0.0039
    kg_y = 7650 * 0.95 * STACK * np.pi * (RSO**2 - SLOT_OUT**2)
    out = np.zeros((len(torques), len(speeds), 11))
    for j, rpm in enumerate(speeds):
        wm = rpm * np.pi / 30
        we = 2 * wm + slip
        V = np.hypot(rs * D - we * lq, rs * Q + we * ld)
        f = abs(we) / 2 / np.pi
        iron = steel_loss(f, tooth, kg_t) + steel_loss(f, yoke, kg_y) + 0.005 * abs(tq * wm)
        amps = np.hypot(D, Q)
        copper, inv = 1.5 * rs * amps**2 + cage, inverter(amps, V)
        ok = (V <= VOLTS * VDC) & (amps <= 900)
        for i, want in enumerate(torques):
            sign = np.sign(want) or 1
            side = (Q * sign >= -1e-9) & ok
            most = (tq * sign)[side].max() if side.any() else 0
            t = min(abs(want), most, PEAK / wm if wm else np.inf)
            near = side & (abs(tq * sign - t) < 1.6)
            cost = np.where(near, copper + iron + inv + 60 * (tq * sign - t) ** 2, np.inf)
            k = np.unravel_index(np.argmin(cost), cost.shape)
            out[i, j] = D[k], Q[k], tq[k] if t < abs(want) else want, V[k], copper[k], iron[k], inv[k], slip[k], size[k], tooth[k], cage[k]
    return torques, speeds, out


COLS = "d q torque volt copper iron inverter slip bar tooth cage".split()


def main():
    F = solve()
    print(f"\nwhat the waves leave out: {F['es'].max() * 1e3:.2f} and {F['er'].max() * 1e3:.2f} mWb/m rms")
    raw, parts = b"", {}
    for name, r0, r1, span in (("stator", RM, RSO, GROUP), ("rotor", RRI, RM, BARS)):
        waves_, size = [], []
        for k, (m, n) in enumerate(zip(WAVES[name], KEEP[name])):
            U, C, left = patterns(F[name][:, :, k], n, r0, r1, span)
            top = abs(C).max((0, 1))
            wide = int((top > 1.5e-3).sum())  # 16 bits for the strong patterns, 8 for the rest
            for i, u in enumerate(U):
                z = np.stack([u.real, u.imag])
                fine = i < wide
                v = np.round(z * (32767 if fine else 127)).astype("<i2" if fine else np.int8)
                raw += np.diff(v, axis=-1, prepend=v.dtype.type(0)).astype(v.dtype).tobytes()
            waves_.append(dict(m=m, n=n, wide=wide, c=np.round(C, 7).transpose(2, 0, 1).tolist()))
            size.append(left)
            assert top.min() > 0
        parts[name] = waves_
        print(name, "share of the field energy left out, wave by wave:", np.round(size, 5))
    torques, speeds, op = operating(F)
    r5 = lambda x: np.round(np.asarray(x, float), 6).tolist()
    digits = dict(d=1, q=1, torque=1, volt=0, copper=0, iron=0, inverter=0, slip=2, bar=0, tooth=2, cage=0)
    info = dict(
        nr=NR, nts=NTS, ntr=NTR, id=ID.tolist(), iq=IQ.tolist(), parts=parts, bars=NB, slots=NS, axis=float(AXIS), sa=SA, paths=PATHS, wires=WIRES, length=STACK, rs=resistance()[0], rb=resistance()[1], ends=pack_ends(), cage=pack_cage(),
        r=dict(rm=RM, rso=RSO, rsi=RSI, rro=RRO, rri=RRI), slot=r5(slot()), wire=[r5(wires(0)), r5(wires(1))], bar=r5(bar(5)), phase=[[list(phase_of(k, n)) for k in range(NS)] for n in (0, 1)],
        op=dict(cols=COLS, torque=torques.tolist(), speed=speeds.tolist(), rows=[[[round(float(v), digits[c]) for c, v in zip(COLS, p)] for p in r] for r in op]),
    )  # fmt: skip
    text = json.dumps(info, separators=(",", ":"), default=int)
    (WEB / "front.json").write_text(text)
    packed = base64.b64encode(gzip.compress(raw, 9, mtime=0))
    (WEB / "front.bin.txt").write_bytes(packed)
    print(f"{len(raw) / 1e6:.2f} MB of patterns, {len(packed) / 1e6:.2f} MB as sent; front.json {len(text) / 1e3:.0f} kB")
    for t, n in ((219, 3000), (219, 6000), (100, 6000), (50, 10000), (20, 12000)):
        i, j = np.argmin(abs(torques - t)), np.argmin(abs(speeds - n))
        r = dict(zip(COLS, op[i, j]))
        wm = speeds[j] * np.pi / 30
        loss = r["copper"] + r["iron"] + r["inverter"]
        print(f"{torques[i]:.0f} Nm at {speeds[j]:.0f} rpm: {r['torque']:.0f} Nm, {r['torque'] * wm / 1e3:.0f} kW, {np.hypot(r['d'], r['q']) / 2**.5:.0f} A rms, {r['volt'] / 2**.5:.0f} V, slip {r['slip'] / 2 / np.pi:.1f} Hz ({r['slip'] / (2 * wm) * 100:.1f} %), bars {r['bar']:.0f} A, efficiency {r['torque'] * wm / (r['torque'] * wm + loss) * 100:.1f} %")


if __name__ == "__main__":
    main()
