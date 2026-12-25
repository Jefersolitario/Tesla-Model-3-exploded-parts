"""The finished car as plain triangles, for the checks. Needs one build first (python3 model/car.py)."""

import pickle, sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'model'))
if not (ROOT / '.cache' / 'root.pkl').exists():
    raise SystemExit('Nothing built yet. Run first:  python3 model/car.py')
CAR = pickle.load(open(ROOT / '.cache' / 'root.pkl', 'rb'))
META = pickle.load(open(ROOT / '.cache' / 'meta.pkl', 'rb'))
NODES = {n.id: n for n, _ in CAR.walk()}
PARENT = {n.id: p for n, p in CAR.walk()}


def copies(n):
    """every place where one part is drawn: mirrored, repeated or flipped"""
    used, T = np.unique(n.mesh.T, return_inverse=True)  # some parts were cut from a bigger mesh and still carry its other points
    V, T = n.mesh.V[used], T.reshape(-1, 3)
    out = [(V, T)]
    if n.sym:
        out.append((V * [1, -1, 1], T))
    if n.rep is not None:
        out = [(V + np.array(r), T) for V, T in out for r in n.rep]
    flip = np.array([-1 if n.flip & 2 else 1, -1 if n.flip & 1 else 1, 1])
    return [(V * flip, T) for V, T in out]


def parts(n, closed=False):
    """(id, vertices, triangles) of everything below n; closed=True leaves out what is only drawn once its group is open"""
    out = [(n.id, V, T) for V, T in copies(n)] if n.mesh is not None and len(n.mesh.T) else []
    for c in n.ch:
        if not (closed and c.hid == 1):
            out += parts(c, closed)
    return out


def extent(name, axis):
    """how far a part reaches along one axis"""
    v = copies(NODES[name])[0][0][:, axis]
    return v.min(), v.max()


def section(V, T, axis, at):
    """where the triangles cross a plane: line pieces, shape (n, 2, 3)"""
    s = (V[:, axis] - at)[T]
    k = (s.min(1) < 0) & (s.max(1) > 0)
    P, s, out = V[T[k]], s[k], []
    for p, d in zip(P, s):
        ends = [p[i] + (p[j] - p[i]) * d[i] / (d[i] - d[j]) for i, j in ((0, 1), (1, 2), (2, 0)) if d[i] * d[j] < 0]
        if len(ends) == 2:
            out.append(ends)
    return np.array(out).reshape(-1, 2, 3)
