"""How the current runs through the cage of the front motor: along the bars, and back through the ring at each end.

The bars of one pole all push their current into the same ring, and it leaves again through the bars of the next pole. So the ring carries
the sum of many bars. How it spreads there follows from two laws: no current is lost anywhere (div J = 0), and it spreads so that it makes
the least heat (which is Ohm's law). The unknowns are the currents through every face of every little prism of aluminium. That way the first
law holds exactly, and front_3d.py can use the result as it is.

The slip is only a few turns per second. At that pace the current fills the whole bar, so there is no skin effect to care about."""

import numpy as np
import pypardiso
import scipy.sparse as sp

from field3d import edges
from front_geom import NB, RING

FIRST = 300  # the regions of the bars in the flat mesh: 300, 301, ...


def spread(V, T, R, sides, dz, nin, ngap):
    """V, T, R: flat mesh of half the rotor; sides: the nodes along its two straight edges; dz: layers from the middle of the motor to the outer
    face of the ring, nin of them in the steel and ngap in the small gap before the ring.

    Solved for two waves of bar currents, cos and sin of twice the bar's angle, with a peak of 1 A.
    Returns T0 along the edges in every plane (its curl is the current), the heat for 1 ohm m, and J in every prism"""
    n, nl, nt = len(V), len(dz), len(T)
    E, edge, es = edges(T, n)
    P = V[T]
    x, y = P[..., 0], P[..., 1]
    area = 0.5 * ((x[:, 1] - x[:, 0]) * (y[:, 2] - y[:, 0]) - (x[:, 2] - x[:, 0]) * (y[:, 1] - y[:, 0]))
    r = np.hypot(*P.mean(1).T)
    bars = R >= FIRST
    metal = np.zeros((nl, nt), bool)
    metal[: nin + ngap], metal[nin + ngap :] = bars, (r > RING[1]) & (r < RING[2])
    # an edge on one side of the sector is the same as its partner on the other side
    twin, key = np.arange(len(E)), {tuple(e): i for i, e in enumerate(E.tolist())}
    a, b = sides
    for a0, a1, b0, b1 in zip(a[:-1], a[1:], b[:-1], b[1:]):
        assert (a0 < a1) == (b0 < b1)
        twin[key[tuple(sorted((b0, b1)))]] = key[tuple(sorted((a0, a1)))]
    # unknowns: currents through upright faces between two pieces of metal, through level faces, and one potential per prism
    count = np.zeros((nl, len(E)), int)
    for l in range(nl):
        np.add.at(count[l], twin[edge][metal[l]].ravel(), 1)
    side = -np.ones((nl, len(E)), int)
    side[count == 2] = np.arange((count == 2).sum())
    level, free = -np.ones((nl + 1, nt), int), np.zeros((nl + 1, nt), bool)
    free[0], free[1:nl] = metal[0], metal[1:] & metal[:-1]
    nq = side.max() + 1
    level[free] = nq + np.arange(free.sum())
    nx, ne = nq + free.sum(), metal.sum()
    prism = -np.ones((nl, nt), int)
    prism[metal] = np.arange(ne)
    # in the plane J is a sum of three simple flows, each through one edge: (x - opposite corner) / 2A
    flow = ((P + np.roll(P, -1, 1)) / 2)[:, :, None] - np.roll(P, -2, 1)[:, None]
    G = np.einsum("tpax,tpbx->tab", flow, flow) / (12 * area)[:, None, None]
    I, J, X, bi, bj, bx = [], [], [], [], [], []
    for l in range(nl):
        t, h = np.where(metal[l])[0], dz[l]
        q, s = side[l][twin[edge[t]]], -es[t]  # what leaves the prism through an edge is s times the unknown
        for i in range(3):
            for j in range(3):
                k = (q[:, i] >= 0) & (q[:, j] >= 0)
                I.append(q[k, i]), J.append(q[k, j]), X.append((s[:, i] * s[:, j] * G[t, i, j] / h)[k])
            k = q[:, i] >= 0
            bi.append(prism[l][t[k]]), bj.append(q[k, i]), bx.append(s[k, i])
        lo, hi = level[l][t], level[l + 1][t]
        for i, j, w in ((lo, lo, 1 / 3), (hi, hi, 1 / 3), (lo, hi, 1 / 6), (hi, lo, 1 / 6)):
            k = (i >= 0) & (j >= 0)
            I.append(i[k]), J.append(j[k]), X.append((w * h / area[t])[k])
        for i, w in ((lo, -1.0), (hi, 1.0)):
            k = i >= 0
            bi.append(prism[l][t[k]]), bj.append(i[k]), bx.append(np.full(k.sum(), w))
    cat = np.concatenate
    M = sp.csr_matrix((cat(X), (cat(I), cat(J))), (nx, nx))
    B = sp.csr_matrix((cat(bx), (cat(bi), cat(bj))), (ne, nx))
    # the turning field pushes along the bars, inside the steel only
    push, t = np.zeros((nx, 2)), np.where(bars)[0]
    turn = 4 * np.pi / NB * (R[t] - FIRST)
    for l in range(nin):
        for plane in (l, l + 1):
            i = level[plane][t]
            np.add.at(push, i[i >= 0], (np.stack([np.cos(turn), np.sin(turn)], 1) * dz[l] / 2)[i >= 0])
    big = M.diagonal().mean()
    rhs = np.vstack([push / big, np.zeros((ne, 2))])
    K = sp.triu(sp.bmat([[M / big, B.T], [B, None]]), format="coo")
    N, d = nx + ne, np.arange(nx + ne)
    A = sp.csr_matrix((np.r_[K.data, np.zeros(N)], (np.r_[K.row, d], np.r_[K.col, d])), (N, N))
    A.sum_duplicates()
    A.sort_indices()
    solver = pypardiso.PyPardisoSolver(mtype=-2)
    for i, v in ((1, 1), (2, 2), (8, 8), (10, 8), (11, 1), (13, 1), (24, 0)):
        solver.set_iparm(i, v)
    solver.set_phase(13)
    x = solver._call_pardiso(A, np.asfortranarray(rhs))[:nx]
    solver.free_memory(everything=True)
    # make the waves 1 A high
    got, k = np.zeros((NB // 2, 2)), level[0][t]
    np.add.at(got, R[t] - FIRST, x[k])
    at_ = 4 * np.pi / NB * np.arange(NB // 2)
    wave = np.stack([np.cos(at_), np.sin(at_)], 1)
    x /= (got * wave).sum(0) / (wave**2).sum(0)
    heat = np.einsum("ij,ij->j", x, M @ x)
    # T0 has no part along the shaft, so what crosses an edge between two planes is the change of T0 from one to the other.
    # Outside the ring there is nothing. From there it is added up, plane by plane, inwards
    t0 = np.zeros((2, nl + 1, len(E)))
    for l in range(nl - 1, -1, -1):
        t0[:, l] = t0[:, l + 1] - np.where(side[l] >= 0, x[np.maximum(side[l], 0)].T, 0.0)
    # J in the middle of every prism
    Jm = np.zeros((2, nl, nt, 3))
    out = np.where(side >= 0, 1, 0)[..., None] * x[np.maximum(side, 0)]
    centre = P.mean(1)[:, None] - np.roll(P, -2, 1)
    for l in range(nl):
        q = -es[:, :, None] * out[l][twin[edge]]
        Jm[:, l, :, :2] = np.einsum("tij,tix->jtx", q, centre) / (2 * area * dz[l])[None, :, None]
        p = [np.where(level[m] >= 0, 1, 0)[:, None] * x[np.maximum(level[m], 0)] for m in (l, l + 1)]
        Jm[:, l, :, 2] = ((p[0] + p[1]) / 2 / area[:, None]).T
    return t0[:, :, twin], heat, Jm * metal[None, :, :, None], E


def profile(V, T, Jm, dz, first, nr=9):
    """the current in the ring as a smooth wave around the shaft, over radius and height: around the shaft (goes with the sine of twice the angle),
    outwards and along the shaft (with the cosine). A/m2 for bars that carry 1 A at the peak"""
    P = V[T]
    x, y = P[..., 0], P[..., 1]
    area = 0.5 * ((x[:, 1] - x[:, 0]) * (y[:, 2] - y[:, 0]) - (x[:, 2] - x[:, 0]) * (y[:, 1] - y[:, 0]))
    c = P.mean(1)
    r, th = np.hypot(*c.T), np.arctan2(c[:, 1], c[:, 0])
    er, et = np.stack([np.cos(th), np.sin(th)], 1), np.stack([-np.sin(th), np.cos(th)], 1)
    rim = np.linspace(RING[1], RING[2], nr + 1)
    out = np.zeros((len(dz) - first, nr, 3))
    for l in range(first, len(dz)):
        jt, jr, jz = ((Jm[:, l, :, :2] * et).sum(-1), (Jm[:, l, :, :2] * er).sum(-1), Jm[:, l, :, 2])
        co, si = np.cos(2 * th), np.sin(2 * th)
        parts = jt[0] * si - jt[1] * co, jr[0] * co + jr[1] * si, jz[0] * co + jz[1] * si
        for i in range(nr):
            k = (r > rim[i]) & (r < rim[i + 1])
            out[l - first, i] = [(p[k] * area[k]).sum() / area[k].sum() for p in parts]
    return (rim[1:] + rim[:-1]) / 2, out
