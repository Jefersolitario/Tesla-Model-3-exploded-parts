"""Which parts cut into each other while everything is closed, and how deep?

python3 checks/overlap.py fsus_l               inside one group
python3 checks/overlap.py wheel_fl+fsus_l      between groups that sit next to each other
"""

import sys

import numpy as np
from embreex import rtcore_scene
from embreex.mesh_construction import TriangleMesh
from finished import NODES, parts

WAYS = [(1, 0.013, 0.007), (-1, 0.011, -0.017), (0.019, 1, 0.005), (-0.007, -1, 0.013), (0.003, 0.017, 1), (-0.011, 0.005, -1)]


def ray_scene(V, T):
    s = rtcore_scene.EmbreeScene()
    TriangleMesh(s, V.astype(np.float32), T.astype(np.int32))
    return s


def depth_inside(P, V, T, scene):
    """how far each point sits below the surface, 0 when it is outside: inside means that six rays in six directions all leave through a back face"""
    F = np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]])
    backs, depth = np.zeros(len(P), int), np.full(len(P), 9.0)
    for way in WAYS:
        D = np.tile((np.array(way) / np.linalg.norm(way)).astype(np.float32), (len(P), 1))
        hit = scene.run(P.astype(np.float32), D, query='INTERSECT')
        far = scene.run(P.astype(np.float32), D, query='DISTANCE')
        k = hit >= 0
        backs[k] += (F[hit[k]] * D[k]).sum(1) > 0
        depth = np.where(k, np.minimum(depth, far), depth)
    return np.where(backs == len(WAYS), depth, 0)


if len(sys.argv) < 2:
    raise SystemExit(__doc__)
for job in sys.argv[1:]:
    groups = job.split('+')
    items = [(g, *p) for g in groups for p in parts(NODES[g])]
    scenes = [ray_scene(V, T) for _, _, V, T in items]
    found = []
    for (g, a, V, T), scene in zip(items, scenes):
        for h, b, W, _ in items:
            if a == b or (len(groups) > 1 and g == h):
                continue
            lo, hi = np.maximum(V.min(0), W.min(0)) - 1e-4, np.minimum(V.max(0), W.max(0)) + 1e-4
            P = W[((W > lo) & (W < hi)).all(1)] if (hi > lo).all() else W[:0]
            if not len(P):
                continue
            P = np.unique(np.round(P, 6), axis=0)
            P = P[:: max(1, len(P) // 6000)]
            d = depth_inside(P, V, T, scene)
            if (d > 0).sum() >= 3 and d.max() > 3e-4:
                found.append((d.max() * 1e3, (d > 0).sum(), b, a, P[d > 0].mean(0)))
    print(f'{job}: {len(items)} parts, {len(found)} overlaps deeper than 0.3 mm')
    for mm, points, b, a, at in sorted(found, key=lambda f: -f[0])[:25]:
        print(f'  {mm:5.1f} mm  {b} inside {a}, {points} points near {np.round(at, 3)}')
