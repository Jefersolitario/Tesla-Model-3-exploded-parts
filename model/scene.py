"""Reads the Blender scene (see read_blend.py) into the frame used here: x forward, y left, z up, origin midway between the axles.
Panels are only sorted into groups here; no vertex is moved."""

import sys, pickle, numpy as np
from geom import M, MID, nrm
from seg import R, crease, weld as pweld
from comp import comps
import geom, tree

if 'glass_smoke' not in geom.MATS:
    geom.MATS.append('glass_smoke')
    MID['glass_smoke'] = len(geom.MATS) - 1  # side windows and windshield: lightly tinted
if 'felt' not in geom.MATS:
    geom.MATS.append('felt')
    MID['felt'] = len(geom.MATS) - 1
tree.GLASSY.add(MID['glass_smoke'])
tree.GLOSSY.add(MID['glass_smoke'])
DX = 0.0455
B = 'Body panels and glass  /  '
C = 'Passenger cabin  /  '
W = {k: 'Wheel \u2022 %s  /  ' % v for k, v in dict(fl='front left', fr='front right', rl='rear left', rr='rear right').items()}
MAP = {
    'Ultra Red': 'paint',
    'Piano black': 'gloss_black',
    'Smoked glass': 'glass_smoke',
    'Solar glass': 'glass_dark',
    'Bright chrome': 'mirror',
    'Rubber': 'plastic_black',
    'Charcoal': 'plastic_black',
    'Graphite': 'plastic_black',
    'Satin aluminium': 'mach_al',
    'Optical lens': 'lens',
    'LED array': 'led_white',
    'Tail light': 'led_red',
    'Soft touch': 'leather_dark',
    'Porcelain upholstery': 'leather',
    'Centre display': 'screen',
    'Rear display': 'gloss_black',
    'Tyre compound': 'rubber',
    'Diamond cut alloy': 'rim_cut',
    'Black oxide': 'steel_dark',
    'Cast alloy': 'cast_al',
    'Hardened steel': 'steel',
    'Machined steel': 'mach_al',
}


def tab(name, deg=28):
    """one row per smooth patch of an object: component, bounds, area, material (in the file's own axes)"""
    q = R[name]
    c = comps(q)
    ids, g, ar = crease(q, deg)
    P = q['V'][q['T']]
    n = g.max() + 1
    lo = np.full((n, 3), 9.0)
    hi = np.full((n, 3), -9.0)
    cen = P.mean(1)
    for k in range(3):
        np.minimum.at(lo, g, P[:, k])
        np.maximum.at(hi, g, P[:, k])
    A = np.bincount(g, ar, n)
    ce = np.stack([np.bincount(g, ar * cen[:, k], n) for k in range(3)], 1) / np.maximum(A, 1e-12)[:, None]
    first = np.unique(g, return_index=True)[1]
    return dict(
        q=q, g=g, comp=c, lo=lo, hi=hi, cen=ce, A=A, mat=np.array([q['mats'][q['M'][f]] for f in first]), pc=c[first], ccount=np.bincount(c)
    )


def take(q, sel, mp=None):
    """triangles -> the mesh type in geom.py, normals as stored in the file"""
    t = np.nonzero(sel)[0]
    if len(t) == 0:
        return M()
    P = q['V'][q['T'][t]]
    N = q['N'][t]
    # stored normals decide the facing
    fn = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    bad = (fn * N.sum(1)).sum(1) < 0
    P = P.copy()
    N = N.copy()
    P[bad] = P[bad][:, ::-1]
    N[bad] = N[bad][:, ::-1]
    mm = {**MAP, **(mp or {})}
    ids = np.array([MID[mm.get(a, 'plastic_black')] for a in q['mats']])[q['M'][t]]
    V = P.reshape(-1, 3) * [-1, -1, 1] - [DX, 0, 0]
    N = N.reshape(-1, 3) * [-1, -1, 1]
    r = M(V, nrm(N), np.arange(len(V)).reshape(-1, 3), 0)
    r.m = np.repeat(ids, 3).astype(np.uint8)
    return r


class Around:
    """how much room there is behind a surface before the next surface of the file"""

    sc = None

    @classmethod
    def room(cls, P, D):
        from embreex import rtcore_scene as rtcs
        from embreex.mesh_construction import TriangleMesh

        if cls.sc is None:
            cls.sc = rtcs.EmbreeScene()
            for k, q in R.items():
                if q['sys'] in ('body', 'cabin', 'thermal'):
                    TriangleMesh(cls.sc, (q['V'] * [-1, -1, 1] - [DX, 0, 0]).astype(np.float32), q['T'].astype(np.int32))
        d = cls.sc.run((P + D * 3e-5).astype(np.float32), D.astype(np.float32), query='DISTANCE')
        return np.where(d > 9, 9.0, d + 3e-5)


def calm_paint(q, it=6, near=16, most=4.0):
    """the paint's stored normals carry a little noise, which shows as ripples in reflections: average each one with its
    neighbours on the same smooth surface, never turning it more than `most` degrees and never across a fold"""
    sel = np.nonzero(np.isin(np.array(q['mats'])[q['M']], ['Ultra Red']))[0]
    if len(sel) == 0:
        return
    T = q['T'][sel]
    P = q['V'][T]
    N = nrm(q['N'][sel].astype(float))
    ar = np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1)
    _, inv = pweld(q['V'])
    k = np.hstack([inv[T].reshape(-1, 1), np.round(N.reshape(-1, 3) * 60)]).astype(np.int64)
    _, first, g = np.unique(k, axis=0, return_index=True, return_inverse=True)
    g = g.ravel()
    n = len(first)
    G = g.reshape(-1, 3)
    acc = np.zeros((n, 3))
    np.add.at(acc, g, N.reshape(-1, 3))
    n0 = nrm(acc)
    cur = n0.copy()
    cl = np.cos(np.radians(near))
    w = np.sqrt(np.maximum(ar, 1e-9))
    for _ in range(it):
        a = cur * 1e-3
        for i, j in ((0, 1), (1, 2), (2, 0), (1, 0), (2, 1), (0, 2)):
            d = (cur[G[:, i]] * cur[G[:, j]]).sum(1)
            u = w * np.clip((d - cl) / (1 - cl), 0, 1)
            np.add.at(a, G[:, i], cur[G[:, j]] * u[:, None])
            np.add.at(a, G[:, i], cur[G[:, i]] * (u * 0.5)[:, None])
        cur = nrm(a)
        c = (cur * n0).sum(1)
        lim = np.cos(np.radians(most))
        far = c < lim
        if far.any():
            t = nrm(cur[far] - n0[far] * c[far][:, None])
            cur[far] = n0[far] * lim + t * np.sin(np.radians(most))
    q['N'][sel] = cur[G].astype(q['N'].dtype)
    ang = np.degrees(np.arccos(np.clip((cur * n0).sum(1), -1, 1)))
    return float(np.median(ang)), float(np.percentile(ang, 95))


for _k in ('Shell', 'Left', 'Right', 'Hood'):
    if B + _k in R:
        R[B + _k]['smoothed'] = calm_paint(R[B + _k])
