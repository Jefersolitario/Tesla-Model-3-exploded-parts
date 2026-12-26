"""Turns every pair of gears, rotors and scrolls the way the page does, through one turn or more of the driving shaft, and measures whether they ever cut into each other."""

import numpy as np
from embreex import rtcore_scene
from embreex.mesh_construction import TriangleMesh
from finished import META, NODES, PARENT, copies, extent, section
from shapely import affinity
from shapely.geometry import LineString, Polygon
from shapely.ops import polygonize, unary_union

SPIN = {s[0]: s[1:] for s in META['spin']}  # part: (axis x, axis z, speed, orbit x, orbit z, orbit speed)
LIMIT = 0.1  # mm2; touching flanks are drawn with short straight edges, which overlap by a hair


def outline(name, y):
    """the solid cross-section of a part at one y"""
    return across(*copies(NODES[name])[0], y)


def across(V, T, y, filled=False):
    y += 0.000137  # keeps the cut away from the corners of the mesh
    lines = [LineString(s) for s in np.round(section(V, T, 1, y)[:, :, [0, 2]], 7) if (s[0] != s[1]).any()]
    if filled:  # everything inside the outline, holes too; lines a few microns wide close the seams between the pieces of a part
        shape = unary_union([s.buffer(3e-6) for s in lines])
        return unary_union([Polygon(g.exterior) for g in getattr(shape, 'geoms', [shape])])
    scene = rtcore_scene.EmbreeScene()
    TriangleMesh(scene, V.astype(np.float32), T.astype(np.int32))
    F = np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]])

    def solid(face):  # metal, not a hole: rays from inside leave through a back face
        p, votes = face.representative_point(), 0
        for way in [(1, 0.013, 0.007), (-1, 0.011, -0.017), (0.019, 1, 0.005), (-0.007, -1, 0.013), (0.003, 0.017, 1), (-0.011, 0.005, -1)]:
            d = np.array([way], np.float32) / np.float32(np.linalg.norm(way))
            hit = scene.run(np.array([[p.x, y, p.y]], np.float32), d, query='INTERSECT')[0]
            votes += hit >= 0 and F[hit] @ d[0] > 0
        return votes >= 4

    return unary_union([f for f in polygonize(unary_union(lines)) if solid(f)])


def motion(name):
    while name not in SPIN and PARENT.get(name) is not None:
        name = PARENT[name].id
    return SPIN.get(name)


def turned(shape, m, angle):
    if not m:
        return shape
    x, z, speed = m[:3]
    shape = affinity.rotate(shape, -np.degrees(angle * speed), origin=(x, z))
    if len(m) > 5 and m[5]:  # carried round another axis as well
        ox, oz, orbit = m[3:6]
        c, s = np.cos(angle * orbit), np.sin(angle * orbit)
        dx, dz = x - ox, z - oz
        shape = affinity.translate(shape, c * dx + s * dz - dx, c * dz - s * dx - dz)
    return shape


def check(a, b, y):
    A, B, worst, gaps = outline(a, y), outline(b, y), 0, []
    if A.is_empty or B.is_empty:
        raise SystemExit(f'{a} or {b} is not there at y = {y:.4f}')
    for angle in np.linspace(0, 2 * np.pi, 73):
        P, Q = turned(A, motion(a), angle), turned(B, motion(b), angle)
        worst = max(worst, P.intersection(Q).area * 1e6)
        gaps.append(P.distance(Q) * 1e3)
    good = worst < LIMIT and max(gaps) < 1  # apart is as wrong as too deep
    print(
        f'{"ok  " if good else "FAIL"} {NODES[a].label} / {NODES[b].label} ({a}, {b}): overlap {worst:.3f} mm2, gap {min(gaps):.2f} to {max(gaps):.2f} mm'
    )
    return good


def bevel(unit, n=33):
    """Left side gear against spider gear 1, turned against each other through one tooth. Both are cones with their tips in the
    middle of the differential, so the cut goes across the slanted line where they touch."""
    ratio, C = META['diff'][1], np.array([sum(extent(unit + '_xpin', k)) / 2 for k in range(3)])
    lean = np.arctan(1 / ratio)
    c, s = np.cos(lean), np.sin(lean)
    line = np.array([[1, 0, 0], [0, s, c], [0, -c, s]])  # turns that slanted line into the y axis
    (Vs, Ts), (Vp, Tp) = (copies(NODES[unit + k])[0] for k in ('_sgl', '_sp1'))
    worst, gaps = 0, []
    for a in np.linspace(0, 2 * np.pi / 16, n):
        cs, ss, cp, sp = np.cos(a), np.sin(a), np.cos(-a * ratio), np.sin(-a * ratio)
        side = (Vs - C) @ np.array([[cs, 0, ss], [0, 1, 0], [-ss, 0, cs]]).T
        small = (Vp - C) @ np.array([[cp, -sp, 0], [sp, cp, 0], [0, 0, 1]]).T
        P, Q = across(side @ line.T, Ts, 0.0272, True), across(small @ line.T, Tp, 0.0272, True)  # bores filled: only the teeth matter here
        worst = max(worst, P.intersection(Q).area * 1e6)
        gaps.append(P.distance(Q) * 1e3)
    good = worst < LIMIT and max(gaps) < 1
    print(
        f'{"ok  " if good else "FAIL"} Side gear / Spider gear ({unit}_sgl, {unit}_sp1): overlap {worst:.3f} mm2, gap {min(gaps):.2f} to {max(gaps):.2f} mm'
    )
    return good


def middle(name):
    return sum(extent(name, 1)) / 2


results = [check(a, f'epb_pl{i}_rl', middle('epb_sun_rl') + 0.0005) for i in (1, 2, 3) for a in ('epb_sun_rl', 'epb_rin_rl')]
results.append(check('epb_pin_rl', 'epb_big_rl', middle('epb_big_rl')))
results.append(check('th_comp_ob', 'th_comp_fx', extent('th_comp_ob', 1)[1] - 0.010))
for unit in ('dur', 'duf'):
    for a, b in (('_shaft', '_ibig'), ('_ipin', '_ring'), ('_op_go', '_op_gi')):
        results.append(check(unit + a, unit + b, middle(unit + b)))
    results.append(bevel(unit))
print(f'{sum(results)} of {len(results)} pairs run clear')
raise SystemExit(not all(results))
