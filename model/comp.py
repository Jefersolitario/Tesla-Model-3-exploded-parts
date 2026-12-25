"""Splits a mesh into the pieces that are not connected to each other"""

import pickle, numpy as np, sys
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from paths import scene

R = scene()


def comps(q, tol=1e-5):
    V = q['V']
    k = np.round(V / tol).astype(np.int64)
    _, inv = np.unique(k, axis=0, return_inverse=True)
    inv = inv.ravel()
    T = inv[q['T']]
    n = inv.max() + 1
    e = np.vstack([T[:, :2], T[:, 1:]])
    c = connected_components(coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(n, n)), directed=False)[1]
    return c[T[:, 0]]
