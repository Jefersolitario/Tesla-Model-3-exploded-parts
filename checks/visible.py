"""Closed car: which groups can somebody standing outside see, and where? Mechanical parts should only show inside the wheels and arches."""

import numpy as np
from embreex import rtcore_scene
from embreex.mesh_construction import TriangleMesh
from finished import CAR, parts

items = [(top.id, V, T) for top in CAR.ch if top.hid != 1 for _, V, T in parts(top, closed=True)]
V = np.vstack([v for _, v, _ in items])
T = np.vstack([t + o for (_, _, t), o in zip(items, np.cumsum([0] + [len(v) for _, v, _ in items]))])
owner = np.repeat([g for g, _, _ in items], [len(t) for _, _, t in items])
scene = rtcore_scene.EmbreeScene()
TriangleMesh(scene, V.astype(np.float32), T.astype(np.int32))

random, seen, spots = np.random.default_rng(0), [], []
for az in np.radians(range(0, 360, 12)):
    for el in np.radians((4, 14, 30, 55, 80)):
        view = np.array([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)])
        right = np.array([-np.sin(az), np.cos(az), 0])
        across = random.random((9000, 2)) * [5.2, 2.4] - [2.6, 1.2]
        start = np.array([0, 0, 0.65]) + view * 8 + across[:, :1] * right + across[:, 1:] * np.cross(view, right)
        ways = np.tile(-view, (len(start), 1)).astype(np.float32)
        hit = scene.run(start.astype(np.float32), ways, query='INTERSECT')
        far = scene.run(start.astype(np.float32), ways, query='DISTANCE')
        seen.append(owner[hit[hit >= 0]])
        spots.append((start + ways * far[:, None])[hit >= 0])
seen, spots = np.concatenate(seen), np.vstack(spots)
names, count = np.unique(seen, return_counts=True)
for i in np.argsort(-count):
    lo, hi = np.percentile(spots[seen == names[i]], [1, 99], axis=0)
    print(
        f'{names[i]:10s} {100 * count[i] / len(seen):6.2f}%   ' + '   '.join(f'{c} {a:5.2f} to {b:5.2f}' for c, a, b in zip('xyz', lo, hi))
    )
