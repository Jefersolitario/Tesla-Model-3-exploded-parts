"""Groups triangles that join smoothly, so that a body drawn as a few big meshes can be sorted into separate parts"""

import pickle, numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from paths import scene

R = scene()


def weld(V, tol=2e-5):
    k = np.round(V / tol).astype(np.int64)
    u, ix, inv = np.unique(k, axis=0, return_index=True, return_inverse=True)
    return V[ix], inv.ravel()


def crease(q, deg=28, sel=None):
    """groups triangles that join smoothly; a fold sharper than deg, or a change of material, ends a group"""
    V, inv = weld(q['V'])
    T = inv[q['T']]
    ids = np.arange(len(T)) if sel is None else np.nonzero(sel)[0]
    T = T[ids]
    M = q['M'][ids]
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    n = np.cross(b - a, c - a)
    ar = np.linalg.norm(n, axis=1)
    n /= ar[:, None] + 1e-20
    E = np.sort(np.vstack([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]), 1)
    f = np.tile(np.arange(len(T)), 3)
    o = np.lexsort((E[:, 1], E[:, 0]))
    E = E[o]
    f = f[o]
    s = (E[1:] == E[:-1]).all(1)
    i = f[:-1][s]
    j = f[1:][s]
    good = ((n[i] * n[j]).sum(1) > np.cos(np.radians(deg))) & (M[i] == M[j])
    small = (ar[i] < 1e-9) | (ar[j] < 1e-9)
    good |= small & (M[i] == M[j])
    g = connected_components(coo_matrix((np.ones(good.sum()), (i[good], j[good])), shape=(len(T), len(T))), directed=False)[1]
    return ids, g, ar / 2
