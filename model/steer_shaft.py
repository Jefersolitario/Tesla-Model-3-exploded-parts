"""The shaft from the steering column to the rack: one joint under the dashboard, a double one above the pinion.

Two universal joints that bend by the same angle cancel each other's unevenness, so the lower bend is split in two equal halves.
Layout chosen to clear the front motor, the half shaft and the battery cables: no source gives the real one."""

import numpy as np
from geom import *
from tree import Node

COL = np.array([0.362, 0.3752, 0.8477])  # middle of the steering wheel
DC = np.array([0.94205, 0, -0.33550])  # down the column, away from the driver
BAR = np.array([1.5795, 0.0, 0.272])  # axis of the rack bar
YP, TILT = 0.235, -12.0  # where along the bar the pinion sits, and how far its top leans back
ARM = 0.0150  # half the length of a joint's cross


def _ry(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])


PD = _ry(TILT) @ nrm(np.array([-0.020, 0.015, 0.128]))  # up along the pinion
P0 = BAR + [0, YP, 0] + _ry(TILT) @ np.array([-0.0202, 0, 0])  # middle of its teeth
J1 = COL + DC * 0.405
J3 = P0 + PD * 0.158


def _middle():
    j2 = J3 + PD * 0.050
    for _ in range(40):
        j2 = J3 + nrm(PD + nrm(J1 - j2)) * 0.050
    return j2


J2 = _middle()
B, MD, Q = nrm(J2 - J1), nrm(J3 - J2), -PD  # the three axes below the column, all pointing down
U0 = np.array([0, 1.0, 0])  # arm of the column's fork
V0 = nrm(np.cross(B, U0))  # arm of the fork on the long shaft
W0 = nrm(np.array([0, 1.0, 0]) - B * B[1])  # arm of its lower fork
C0 = nrm(np.cross(MD, W0))  # both forks of the short middle piece
R0 = nrm(np.cross(Q, C0))  # fork on the pinion
FRAME = dict(col=COL, dc=DC, j1=J1, j2=J2, j3=J3, b=B, m=MD, q=Q, u=U0, v=V0, w=W0, c=C0, r=R0, p0=P0, pd=PD)


def fork(axis, arm, at, l=0.034, r=0.0125):
    """a fork whose ears hold the cross at `at`, on a shaft that leaves along `axis`"""
    e = ARM + 0.0015
    s = sd_cyl((0, 0, 0.020), (0, 0, l), r + 0.0030, 0.002)
    for k in (1, -1):
        s = s.union(sd_box((k * e, 0, 0.0095), (0.0032, 0.0082, 0.0135), 0.002), 0.006).union(
            sd_cyl((k * (e - 0.0032), 0, 0), (k * (e + 0.0032), 0, 0), 0.0092, 0.001), 0.002
        )
    s = s.union(sd_box((0, 0, 0.0215), (e + 0.001, 0.0075, 0.0045), 0.003), 0.006)
    s = s.cut(sd_cyl((-0.03, 0, 0), (0.03, 0, 0), 0.0066, 0.0004), 0.0005).cut(sd_box((0, 0, 0.004), (ARM - 0.0020, 0.03, 0.0125), 0.003), 0.002)
    return s.mesh(0.0015, 'steel', target=1500).xf(np.stack([arm, np.cross(axis, arm), axis], 1), at)


def cross(a, b, at):
    """four pins with their bearing caps"""
    o = sphere(0.0082, 16, 'steel_dark')
    for ax in 'xy':
        o = o + cyl(0.0048, 2 * ARM + 0.0040, 16, 0.0006, 'steel_dark', ax)
        for k in (1, -1):
            c = [0, 0, 0]
            c['xy'.index(ax)] = k * (ARM + 0.0016)
            o = o + cyl(0.0064, 0.0068, 20, 0.0008, 'mach_al', ax, tuple(c))
    return o.xf(np.stack([a, b, np.cross(a, b)], 1), at)


def parts():
    along = lambda p, a, s0, s1, r, m, n=24, b=0.0008: seg_cyl(p + a * s0, p + a * s1, r, n, m, b)
    L = np.linalg.norm(J2 - J1)
    inner = along(COL, DC, 0.050, 0.405 - 0.030, 0.0105, 'steel') + fork(-DC, U0, J1)
    mid = (
        fork(B, V0, J1)
        + fork(-B, W0, J2)
        + along(J1, B, 0.030, L * 0.60, 0.0125, 'steel_dark', 28)
        + along(J1, B, L * 0.55, L - 0.030, 0.0098, 'steel', 24)
    )
    mid = mid + along(J1, B, L * 0.60 - 0.012, L * 0.60 + 0.004, 0.0150, 'plastic_black', 28)
    for k in range(6):  # flutes of the sliding half
        a = np.radians(60 * k)
        n1 = V0 * np.cos(a) + np.cross(B, V0) * np.sin(a)
        mid = mid + seg_cyl(J1 + B * L * 0.62 + n1 * 0.0094, J2 - B * 0.040 + n1 * 0.0094, 0.0014, 8, 'steel')
    k = (1.062 - J1[0]) / B[0]
    seal = lathe(
        [(-0.030, 0.0140), (-0.030, 0.0165), (-0.022, 0.0190), (-0.016, 0.0165), (-0.010, 0.0220), (-0.003, 0.0200), (0.002, 0.0420), (0.002, 0.0480), (0.012, 0.0480), (0.012, 0.0270), (0.020, 0.0230), (0.030, 0.0165), (0.030, 0.0140), (-0.030, 0.0140)],
        40, 'hose', 'z', 40,
    ).xf(basis(B), J1 + B * k)  # fmt: skip
    short = fork(MD, C0, J2, 0.0265) + fork(-MD, C0, J3, 0.0265)
    out = fork(Q, R0, J3, 0.030, 0.0100)
    N = lambda i, l, m, o, info: Node(i, l, m, off=tuple(np.asarray(o, float)), info=info)
    return [
        N('sw_in', 'Column shaft', inner, DC * 0.16, 'st_inner'),
        N('sw_x1', 'Upper joint cross', cross(U0, V0, J1), DC * 0.215, 'st_cross'),
        N('sw_mid', 'Intermediate shaft', mid, DC * 0.27, 'st_mid'),
        N('sw_seal', 'Firewall seal', seal, DC * 0.27 + np.array([0, 0, 0.12]), 'st_seal'),
        N('sw_x2', 'Lower joint, first cross', cross(W0, C0, J2), DC * 0.325, 'st_cross'),
        N('sw_cy', 'Middle fork', short, DC * 0.365, 'st_middle'),
        N('sw_x3', 'Lower joint, second cross', cross(C0, R0, J3), DC * 0.405, 'st_cross'),
        N('sw_out', 'Pinion fork', out, DC * 0.445, 'st_out'),
    ]
