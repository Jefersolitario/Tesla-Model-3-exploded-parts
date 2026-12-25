"""Cabin: seats, dash, screen, steering wheel, console, trim."""

import numpy as np
import surf as S
from geom import *
from panels import *
from exterior import T45, SIDE, side, top, proj, rail_offset, W_IN, W_DN, cutx, BELT_OUT
from tree import Node, refine
from shapely.geometry import Polygon, LineString, Point, box as sbox
from shapely.ops import unary_union
from shapely import affinity

YS = 0.375  # seat centre line


def smooth01(x, a, b):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def seat_cushion():
    """origin: hip point projected to the floor of the cushion; +x forward"""
    base = sd_box((0.02, 0, 0.050), (0.255, 0.245, 0.058), 0.045)
    bol = [sd_cap((-0.18, s * 0.205, 0.100), (0.235, s * 0.215, 0.110), 0.048, 0.042) for s in (1, -1)]
    nose = sd_cap((0.245, -0.175, 0.062), (0.245, 0.175, 0.062), 0.050)
    s = union([base, nose] + bol, 0.050)

    def pleat(p):
        inn = (
            smooth01(0.158 - np.abs(p[:, 1]), 0, 0.018)
            * smooth01(p[:, 0], -0.21, -0.17)
            * smooth01(0.225 - p[:, 0], 0, 0.03)
            * smooth01(p[:, 2], 0.06, 0.09)
        )
        g = np.abs(np.sin(np.pi * (p[:, 0] + 0.005) / 0.052)) ** 0.45
        seam = (
            -0.0065
            * np.exp(-(((np.abs(p[:, 1]) - 0.163) / 0.0045) ** 2))
            * smooth01(p[:, 2], 0.05, 0.08)
            * smooth01(p[:, 0], -0.22, -0.18)
            * smooth01(0.262 - p[:, 0], 0, 0.02)
        )
        cross_ = (
            -0.006
            * np.exp(-(((p[:, 0] - 0.222) / 0.0045) ** 2))
            * smooth01(0.165 - np.abs(p[:, 1]), 0, 0.01)
            * smooth01(p[:, 2], 0.06, 0.09)
        )
        return inn * (-0.0105 + 0.0075 * g) + seam + cross_

    return s.disp(pleat).mesh(0.0062, 'leather', target=11000)


def seat_back():
    """upright in local axes: z up along the back, front face towards +x"""
    core = sd_box((0, 0, 0.310), (0.052, 0.215, 0.300), 0.046)
    bol = [sd_cap((0.045, s * 0.205, 0.070), (0.050, s * 0.200, 0.400), 0.046, 0.040) for s in (1, -1)] + [
        sd_cap((0.050, s * 0.200, 0.400), (0.012, s * 0.150, 0.590), 0.040, 0.036) for s in (1, -1)
    ]
    top_ = sd_cap((0.0, -0.120, 0.600), (0.0, 0.120, 0.600), 0.046)
    lum = sd_ell((0.030, 0, 0.150), (0.044, 0.170, 0.130))
    s = union([core, top_, lum] + bol, 0.050)

    def pleat(p):
        inn = (
            smooth01(0.142 - np.abs(p[:, 1]) + 0.02 * (p[:, 2] < 0.45), 0, 0.018)
            * smooth01(p[:, 2], 0.055, 0.09)
            * smooth01(0.545 - p[:, 2], 0, 0.03)
            * smooth01(p[:, 0], 0.0, 0.025)
        )
        g = np.abs(np.sin(np.pi * (p[:, 2] + 0.01) / 0.054)) ** 0.45
        seam = (
            -0.0065
            * np.exp(-(((np.abs(p[:, 1]) - 0.150) / 0.0045) ** 2))
            * smooth01(p[:, 0], 0.0, 0.02)
            * smooth01(p[:, 2], 0.04, 0.07)
            * smooth01(0.57 - p[:, 2], 0, 0.02)
        )
        return inn * (-0.0105 + 0.0075 * g) + seam

    return s.disp(pleat).mesh(0.0062, 'leather', target=13000)


def headrest():
    s = union([sd_box((0, 0, 0), (0.036, 0.125, 0.070), 0.034), sd_cap((0.012, -0.085, 0.010), (0.012, 0.085, 0.010), 0.036)], 0.03)
    seam = lambda p: -0.004 * np.exp(-(((np.abs(p[:, 1]) - 0.092) / 0.004) ** 2)) * (p[:, 0] > 0)
    m = s.disp(seam).mesh(0.0055, 'leather', target=3200)
    for y in (0.055, -0.055):
        m = m + cyl(0.0065, 0.18, 14, 0.001, 'mirror', 'z', (-0.004, y, -0.120))
    return m


def seat_shell():
    """hard back panel"""
    s = sd_box((-0.046, 0, 0.330), (0.022, 0.205, 0.270), 0.020).union(sd_box((-0.040, 0, 0.10), (0.020, 0.190, 0.060), 0.018), 0.03)
    m = s.mesh(0.0070, 'plastic_black', target=2600)
    pk = rbox(0.004, 0.30, 0.17, 0.008, 'leather_dark', (-0.070, 0, 0.20), nb=1)
    return m + pk


def seat_frame():
    """pressed-steel frame, rails, motors"""
    o = M()
    for y in (0.200, -0.200):  # floor rails
        o = (
            o
            + rbox(0.52, 0.034, 0.016, 0.003, 'steel', (0.02, y, -0.118), nb=1)
            + rbox(0.46, 0.020, 0.014, 0.003, 'steel_dark', (0.02, y, -0.102), nb=1)
        )
        for x in (-0.22, 0.26):
            o = o + rbox(0.040, 0.044, 0.010, 0.002, 'steel', (x, y, -0.124), nb=1) + bolt(0.010, 'steel_dark').at((x, y, -0.119))
        side_ = (
            Polygon(
                [
                    (-0.225, -0.085),
                    (0.225, -0.085),
                    (0.255, -0.020),
                    (0.225, 0.010),
                    (-0.150, 0.004),
                    (-0.215, 0.060),
                    (-0.255, 0.050),
                    (-0.255, -0.040),
                ]
            )
            .buffer(-0.008)
            .buffer(0.008)
        )
        o = o + extrude(
            side_.difference(unary_union([Point(x, -0.040).buffer(0.022, 6) for x in (-0.10, -0.02, 0.06, 0.14)])),
            0.0030,
            0.0008,
            'steel_dark',
            0,
            nb=1,
        ).xf(np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]], float)).move(0, y * 1.02, 0)
    for x, z in ((0.215, -0.055), (-0.215, -0.055)):
        o = o + cyl(0.0125, 0.40, 18, 0.001, 'steel_dark', 'y', (x, 0, z))
    o = o + rbox(0.090, 0.30, 0.003, 0.001, 'steel_dark', (0.190, 0, -0.010), nb=1)
    for k in range(6):
        o = o + tube(
            [
                (-0.17 + 0.055 * k, -0.19, -0.018),
                (-0.16 + 0.055 * k, -0.10, -0.030),
                (-0.17 + 0.055 * k, 0, -0.018),
                (-0.16 + 0.055 * k, 0.10, -0.030),
                (-0.17 + 0.055 * k, 0.19, -0.018),
            ],
            0.0020,
            6,
            'steel',
        )
    o = (
        o
        + cyl(0.021, 0.080, 24, 0.003, 'steel', 'x', (0.02, 0.130, -0.095))
        + rbox(0.036, 0.044, 0.044, 0.005, 'plastic_black', (0.075, 0.130, -0.092), nb=2)
        + cyl(0.021, 0.080, 24, 0.003, 'steel', 'x', (0.02, -0.130, -0.095))
        + rbox(0.036, 0.044, 0.044, 0.005, 'plastic_black', (0.075, -0.130, -0.092), nb=2)
    )
    return o


def back_frame():
    P = [
        (-0.010, 0.175, 0.02),
        (-0.010, 0.185, 0.30),
        (-0.012, 0.165, 0.52),
        (-0.014, 0.100, 0.585),
        (-0.014, -0.100, 0.585),
        (-0.012, -0.165, 0.52),
        (-0.010, -0.185, 0.30),
        (-0.010, -0.175, 0.02),
    ]
    o = pipe(np.array(P), 0.0125, 12, 'steel_dark', 0.06)
    for z in (0.12, 0.46):
        o = o + rbox(0.004, 0.345, 0.055, 0.0014, 'steel_dark', (-0.010, 0, z), nb=1)
    for k in range(5):
        o = o + tube(
            [
                (-0.006, -0.165, 0.19 + 0.05 * k),
                (0.004, -0.08, 0.20 + 0.05 * k),
                (-0.006, 0, 0.19 + 0.05 * k),
                (0.004, 0.08, 0.20 + 0.05 * k),
                (-0.006, 0.165, 0.19 + 0.05 * k),
            ],
            0.0018,
            6,
            'steel',
        )
    o = (
        o
        + cyl(0.030, 0.020, 28, 0.003, 'steel', 'y', (-0.010, 0.195, 0.02))
        + cyl(0.030, 0.020, 28, 0.003, 'steel', 'y', (-0.010, -0.195, 0.02))
        + rbox(0.034, 0.060, 0.15, 0.008, 'foam', (-0.004, 0.205, 0.33), nb=2)
    )
    return o


def front_seat(tag, y, label, x=0.02):
    base = np.array([x + 0.105, y, 0.4150])
    R = 21  # recline
    hinge = base + [-0.215, 0, 0.035]
    bk = lambda m: m.rot('y', -R).at(hinge)
    ch = [
        Node(tag + '_cush', 'Seat cushion', seat_c().at(base), off=(0.26, 0, 0.05), info='cushion'),
        Node(tag + '_frame', 'Seat frame and motors', seat_f().at(base), off=(0, 0, 0), info='seat_frame'),
        Node(tag + '_back', 'Backrest', bk(seat_b()), off=(0.13, 0, 0.34), info='backrest'),
        Node(tag + '_bfr', 'Backrest frame', bk(back_f()), off=(-0.06, 0, 0.30), info='back_frame', hid=1),
        Node(tag + '_shell', 'Back shell', bk(seat_s()), off=(-0.27, 0, 0.27), info='seat_shell'),
        Node(tag + '_head', 'Headrest', bk(head_r().at((0.004, 0, 0.735))), off=(0.03, 0, 0.56), info='headrest'),
    ]
    return Node(tag, label, info='front_seat', ch=ch)


import functools

_c = functools.lru_cache(None)
seat_c = _c(seat_cushion)
seat_b = _c(seat_back)
seat_s = _c(seat_shell)
seat_f = _c(seat_frame)
back_f = _c(back_frame)
head_r = _c(headrest)


def rear_bench():
    c = [sd_box((-0.755, 0, 0.425), (0.250, 0.640, 0.060), 0.048), sd_cap((-0.530, -0.560, 0.430), (-0.530, 0.560, 0.430), 0.054)]
    c += [sd_cap((-0.93, s * y, 0.478), (-0.55, s * y, 0.482), 0.034, 0.030) for s in (1, -1) for y in (0.605, 0.150)]
    s = union(c, 0.045)

    def pl(p):
        ay = np.abs(np.abs(p[:, 1]) - 0.375)
        inn = (
            smooth01(0.170 - ay, 0, 0.02)
            * smooth01(p[:, 2], 0.44, 0.47)
            * smooth01(-0.56 - p[:, 0], 0, 0.03)
            * smooth01(p[:, 0], -0.97, -0.94)
        )
        g = np.abs(np.sin(np.pi * p[:, 0] / 0.054)) ** 0.45
        seam = -0.006 * np.exp(-(((ay - 0.176) / 0.0045) ** 2)) * smooth01(p[:, 2], 0.44, 0.46)
        return inn * (-0.0105 + 0.0075 * g) + seam

    cush = s.disp(pl).mesh(0.0078, 'leather', target=15000)
    # back in local axes then reclined
    b = [sd_box((0, 0, 0.270), (0.050, 0.630, 0.275), 0.045)] + [
        sd_cap((0.046, s * y, 0.06), (0.044, s * y, 0.44), 0.034, 0.028) for s in (1, -1) for y in (0.595, 0.150)
    ]
    s = union(b, 0.045)

    def pl2(p):
        ay = np.abs(np.abs(p[:, 1]) - 0.375)
        inn = (
            smooth01(0.165 - ay, 0, 0.02) * smooth01(p[:, 2], 0.06, 0.09) * smooth01(0.485 - p[:, 2], 0, 0.03) * smooth01(p[:, 0], 0, 0.025)
        )
        g = np.abs(np.sin(np.pi * p[:, 2] / 0.054)) ** 0.45
        seam = -0.006 * np.exp(-(((ay - 0.172) / 0.0045) ** 2)) * smooth01(p[:, 0], 0, 0.02)
        return inn * (-0.0105 + 0.0075 * g) + seam

    back = s.disp(pl2).mesh(0.0078, 'leather', target=16000)
    hr = M()
    for y in (0.375, 0, -0.375):
        hr = hr + head_r().scale(0.92, 0.92, 0.80).at((-0.004, y, 0.610))
    hg = np.array([-0.985, 0, 0.440])
    f = lambda m: m.rot('y', -25).at(hg)
    belts = M()
    for y in (0.33, -0.33, 0.06):
        belts = (
            belts
            + rbox(0.030, 0.022, 0.060, 0.004, 'plastic_black', (-0.965, y, 0.500), nb=1).rot('y', -20, (-0.965, y, 0.50))
            + rbox(0.016, 0.014, 0.004, 0.001, 'red_lens' if False else 'amber', (-0.952, y, 0.531), nb=1)
        )
    return Node(
        'rbench',
        'Rear seats',
        info='rear_seats',
        ch=[
            Node('rb_cush', 'Rear cushion', cush, off=(0.30, 0, 0.02), info='cushion'),
            Node('rb_back', 'Rear backrest', f(back), off=(-0.06, 0, 0.26), info='backrest'),
            Node('rb_head', 'Rear headrests', f(hr), off=(-0.06, 0, 0.46), info='headrest'),
            Node('rb_belt', 'Belt buckles', belts, off=(0.10, 0, 0.30), info='buckles'),
        ],
    )


def dash_curve(n=41, y0=-0.700, y1=0.700, x=0.700, bow=0.115):
    ys = np.linspace(y0, y1, n)
    return ys, x + bow * (1 - (ys / 0.72) ** 2) - 0.035 + 0 * ys


def dashboard():
    ys, xs = dash_curve()

    def run(sec, mat, crease=30, ds=(0, 0)):
        P = np.stack([xs + ds[0], ys, np.full(len(ys), ds[1])], 1)
        s = np.array(sec, float)
        s = s[:, ::1]
        return sweep(P, np.stack([s[:, 1], s[:, 0]], 1), mat, fixed_up=(0, 0, 1), crease=crease)  # section given as (x,z), x forward

    r = lambda pts, k: np.array(round_poly(Polygon(pts), k).exterior.coords)[:-1]
    topp = run(
        r([(-0.165, 0.852), (-0.150, 0.872), (0.040, 0.905), (0.265, 0.888), (0.265, 0.850), (-0.140, 0.832)], 0.012), 'leather_dark'
    )
    vent = run(r([(-0.150, 0.834), (-0.010, 0.846), (-0.010, 0.812), (-0.140, 0.806)], 0.003), 'gloss_black')
    acc = run(r([(-0.158, 0.808), (-0.010, 0.814), (-0.010, 0.770), (-0.166, 0.764)], 0.006), 'trim_accent')
    low = run(r([(-0.168, 0.766), (0.02, 0.772), (0.10, 0.560), (0.02, 0.540), (-0.105, 0.640)], 0.020), 'leather')
    chrome = run(r([(-0.1655, 0.8105), (-0.150, 0.8105), (-0.150, 0.8075), (-0.1655, 0.8075)], 0.0008), 'mirror')
    o = topp + vent + acc + low + chrome
    # vent vanes
    for y in np.arange(-0.60, 0.61, 0.030):
        x = np.interp(y, ys, xs)
        o = o + rbox(0.040, 0.0016, 0.018, 0.0004, 'plastic_black', (x - 0.128, y, 0.8200), nb=1, n=1)
    # glovebox shut line
    return o


def screen():
    """one wide curved display in front of the driver and centre"""
    ys, xs = dash_curve(33, -0.170, 0.640)
    z0, h = 0.800, 0.128
    x = xs - 0.192
    P = np.stack([x, ys, np.full(len(ys), z0 + h / 2)], 1)
    sec = np.array(rrect(h, 0.0060, 0.0028, 2))
    body = sweep(P, sec, 'gloss_black', fixed_up=(0.16, 0, 1), crease=30)
    gl = np.array([(h / 2 - 0.004, 0.0), (-h / 2 + 0.004, 0.0)])
    # active face, a hair in front of the glass
    n = len(ys)
    t = nrm(np.gradient(P, axis=0))
    up = nrm(np.array([0.16, 0, 1.0]) - t * (t @ np.array([0.16, 0, 1.0]))[:, None])
    nn = np.cross(t, up)
    nn = nn * np.sign((nn @ np.array([-1.0, 0, 0])))[:, None]
    V = np.vstack([P + up * (h / 2 - 0.005) + nn * 0.0033, P - up * (h / 2 - 0.005) + nn * 0.0033])
    N = np.vstack([nn, nn])
    i = np.arange(1, n - 2)
    T = np.vstack([np.c_[i, i + 1, i + n], np.c_[i + 1, i + 1 + n, i + n]])
    fn = np.cross(V[T[0, 1]] - V[T[0, 0]], V[T[0, 2]] - V[T[0, 0]])
    if fn @ N[T[0, 0]] < 0:
        T = T[:, ::-1]
    face = M(V, N, T, 'screen')
    back = sweep(P - nn * 0.010, np.array(rrect(h * 0.72, 0.014, 0.005, 2)), 'plastic_black', fixed_up=(0.16, 0, 1), crease=30)
    st = rbox(0.050, 0.16, 0.030, 0.006, 'plastic_black', (np.interp(0.36, ys, x) + 0.030, 0.36, z0 + 0.026)) + rbox(
        0.050, 0.16, 0.030, 0.006, 'plastic_black', (np.interp(-0.02, ys, x) + 0.030, -0.02, z0 + 0.026)
    )
    return body + face + back + st


def steering_wheel():
    """local: axis +z towards the driver, then tilted"""
    n = 96
    a = np.linspace(0, 2 * np.pi, n + 1)
    q = 2.35
    R = 0.183
    rr = R * (np.abs(np.cos(a)) ** q + np.abs(np.sin(a)) ** q) ** (-1 / q)
    P = np.stack([rr * np.cos(a), rr * np.sin(a) * 0.965, 0 * a], 1)
    rim = sweep(
        P[:-1].tolist() + [P[0].tolist()],
        np.array([(0.0135 * np.cos(t), 0.0170 * np.sin(t)) for t in np.linspace(0, 2 * np.pi, 15)[:-1]]),
        'leather_dark',
        fixed_up=(0, 0, 1),
        caps=False,
        crease=60,
    )
    hub = union([sd_box((0, -0.006, -0.018), (0.072, 0.052, 0.020), 0.018), sd_cap((-0.04, 0, -0.012), (0.04, 0, -0.012), 0.026)], 0.02)
    h = hub.mesh(0.0045, 'leather_dark', target=3000)
    sp = M()
    for s in (1, -1):
        b = union(
            [
                sd_cap((s * 0.060, 0.0, -0.016), (s * 0.176, 0.010, -0.004), 0.017, 0.012),
                sd_cap((s * 0.060, -0.02, -0.016), (s * 0.120, 0.0, -0.012), 0.012, 0.010),
            ],
            0.02,
        ).inter(sd_box((s * 0.115, 0.0, -0.012), (0.075, 0.05, 0.0120), 0.006), 0.006)
        sp = sp + b.mesh(0.0042, 'gloss_black', target=1300) + cyl(0.0085, 0.020, 20, 0.002, 'mirror', 'x', (s * 0.108, 0.002, 0.004))
    low = sweep(
        np.array([(-0.030, -0.050, -0.018), (-0.022, -0.110, -0.012), (-0.018, -0.174, -0.002)]),
        np.array(rrect(0.008, 0.018, 0.003, 2)),
        'gloss_black',
        fixed_up=(0, 0, 1),
    ) + sweep(
        np.array([(0.030, -0.050, -0.018), (0.022, -0.110, -0.012), (0.018, -0.174, -0.002)]),
        np.array(rrect(0.008, 0.018, 0.003, 2)),
        'gloss_black',
        fixed_up=(0, 0, 1),
    )
    return rim, h, sp + low


SW_C = np.array([0.392, YS, 0.742])
SW_D = nrm(np.array([-0.93, 0, 0.385]))


def sw_place(m):
    # local x -> car -y (driver's right), local y -> up, local z -> towards the driver
    z = SW_D
    x = np.array([0, -1.0, 0])
    y = np.cross(z, x)
    return m.xf(np.stack([x, y, z], 1), SW_C)


def steering():
    rim, hub, sp = steering_wheel()
    col = (
        seg_cyl(SW_C - SW_D * 0.035, SW_C - SW_D * 0.30, 0.022, 24, 'steel_dark')
        + seg_cyl(SW_C - SW_D * 0.05, SW_C - SW_D * 0.16, 0.040, 28, 'plastic_black', 0.006)
        + seg_cyl(SW_C - SW_D * 0.30, np.array([1.05, 0.30, 0.47]), 0.012, 18, 'steel')
        + sphere(0.024, 20, 'steel_dark', SW_C - SW_D * 0.31)
        + sphere(0.022, 20, 'steel_dark', (1.05, 0.30, 0.47))
    )
    col = (
        col
        + seg_cyl((1.05, 0.30, 0.47), (1.545, 0.142, 0.435), 0.011, 18, 'steel')
        + seg_cyl(SW_C - SW_D * 0.20 + [0, -0.045, -0.02], SW_C - SW_D * 0.29 + [0, -0.045, -0.02], 0.024, 22, 'steel', 0.003)
    )
    for s in (1, -1):
        col = col + seg_cyl(
            SW_C - SW_D * 0.072 + [0, s * 0.03, 0], SW_C - SW_D * 0.066 + [0, s * 0.135, 0.012], 0.0058, 12, 'plastic_black', 0.002
        )
    air = (
        lathe([(0, 0), (0, 0.030), (0.004, 0.034), (0.030, 0.034), (0.034, 0.030), (0.034, 0)], 32, 'mach_al', 'z', 34)
        + cyl(0.046, 0.003, 32, 0.001, 'steel', 'z', (0, 0, 0.004))
        + sd_box((0, 0, 0.052), (0.055, 0.045, 0.016), 0.014).mesh(0.005, 'insulation', target=700)
    )
    return Node(
        'steer',
        'Steering wheel and column',
        info='steering',
        off=(0.16, 0.0, 0.18),
        view=[128, 16, 122, 14],
        ch=[
            Node('st_rim', 'Wheel rim', sw_place(rim), off=tuple(SW_D * 0.16), info='sw_rim'),
            Node('st_spk', 'Spokes and controls', sw_place(sp), off=tuple(SW_D * 0.02), info='sw_spokes'),
            Node('st_hub', 'Airbag cover', sw_place(hub), off=tuple(SW_D * 0.50), info='sw_cover'),
            Node('st_air', 'Driver airbag', sw_place(air.at((0, 0, -0.060))), off=tuple(SW_D * 0.33), info='airbag', hid=1),
            Node('st_col', 'Steering column', col, off=tuple(-SW_D * 0.14), info='column'),
        ],
    )


def console():
    b = union([sd_box((0.18, 0, 0.420), (0.440, 0.105, 0.118), 0.024), sd_box((-0.16, 0, 0.520), (0.130, 0.100, 0.040), 0.030)], 0.03)
    b = (
        b.cut(sd_box((0.38, 0, 0.555), (0.150, 0.078, 0.045), 0.014), 0.006)
        .cut(sd_cyl((0.130, 0.040, 0.500), (0.130, 0.040, 0.600), 0.0385, 0.004), 0.003)
        .cut(sd_cyl((0.130, -0.040, 0.500), (0.130, -0.040, 0.600), 0.0385, 0.004), 0.003)
    )
    m = b.mesh(0.0062, 'leather_dark', target=9000)
    m = (
        m
        + rbox(0.290, 0.150, 0.004, 0.001, 'gloss_black', (0.38, 0, 0.514), nb=1)
        + rbox(0.120, 0.064, 0.006, 0.003, 'suede', (0.40, 0.037, 0.518), nb=1)
        + rbox(0.120, 0.064, 0.006, 0.003, 'suede', (0.40, -0.037, 0.518), nb=1)
    )
    for y in (0.040, -0.040):
        m = m + lathe(
            [(-0.002, 0.0375), (0.002, 0.0410), (0.0035, 0.0410), (0.0035, 0.0380), (-0.002, 0.0370)],
            32,
            'mirror',
            'z',
            34,
            c=(0.130, y, 0.5395),
        )
    m = m + sd_box((-0.165, 0, 0.575), (0.120, 0.092, 0.020), 0.016).mesh(0.006, 'leather', target=1500)
    m = (
        m
        + rbox(0.62, 0.006, 0.010, 0.002, 'trim_accent', (0.24, 0.1065, 0.505), nb=1)
        + rbox(0.62, 0.006, 0.010, 0.002, 'trim_accent', (0.24, -0.1065, 0.505), nb=1)
    )
    return m


def carpet():
    pl = Polygon([(1.010, 0.690), (-0.585, 0.690), (-0.585, -0.690), (1.010, -0.690)]).buffer(-0.04).buffer(0.04)
    o = refine(extrude(pl, 0.010, 0.004, 'carpet', 0.356, nb=1), 0.12)
    # toe board
    o = o + refine(extrude(Polygon(rrect(1.36, 0.30, 0.04, 5)), 0.012, 0.004, 'carpet', 0, nb=1), 0.12).xf(
        np.array([[0, 0.60, 0.80], [1, 0, 0], [0, 0.80, -0.60]], float)
    ).move(0.955, 0, 0.480)
    for x, y in ((0.62, 0.375), (0.62, -0.375), (-0.36, 0.375), (-0.36, -0.375)):
        o = o + extrude(Polygon(rrect(0.46 if x > 0 else 0.28, 0.42, 0.05, 5, x, y)), 0.008, 0.003, 'plastic_black', 0.3655, nb=1)
    return o


def pedals():
    o = M()

    def pd(y, w, h, L):
        P = np.array([(0.985, y, 0.640), (0.945, y, 0.560), (0.880, y, 0.470)])
        a = sweep(P, np.array(rrect(0.008, 0.018, 0.003, 1)), 'steel_dark', fixed_up=(0, 1, 0)).__add__(None)
        a = sweep(P, np.array([(-0.009, -0.004), (0.009, -0.004), (0.009, 0.004), (-0.009, 0.004)]), 'steel_dark', fixed_up=(0, 1, 0))
        q = extrude(rrect(w, h, 0.008, 3), 0.010, 0.003, 'mach_al', 0, nb=1)
        for i in range(4):
            q = q + rbox(w * 0.78, 0.005, 0.004, 0.0015, 'rubber', (0, -h * 0.32 + i * h * 0.21, 0.011), nb=1)
        R = np.stack([np.array([0, -1.0, 0]), nrm(np.array([0.55, 0, 0.83])), nrm(np.cross([0, -1.0, 0], [0.55, 0, 0.83]))], 1)
        return a + q.xf(R, (0.872, y, 0.455))

    return pd(0.40, 0.080, 0.058, 1) + pd(0.27, 0.048, 0.120, 1)


def hvac():
    s = union(
        [
            sd_box((0.880, 0, 0.620), (0.110, 0.190, 0.130), 0.030),
            sd_box((0.830, 0, 0.500), (0.090, 0.150, 0.070), 0.026),
            sd_cyl((0.900, -0.180, 0.620), (0.900, -0.370, 0.620), 0.095, 0.012),
            sd_box((0.840, 0.0, 0.760), (0.060, 0.30, 0.034), 0.016),
            sd_box((0.800, 0.33, 0.770), (0.045, 0.10, 0.026), 0.012),
            sd_box((0.800, -0.33, 0.770), (0.045, 0.10, 0.026), 0.012),
        ],
        0.028,
    )
    m = s.mesh(0.0072, 'plastic_grey', target=8000)
    m = m + rbox(0.012, 0.26, 0.19, 0.004, 'mach_al', (0.995, 0, 0.620), nb=1)
    for k in range(22):
        m = m + rbox(0.006, 0.0022, 0.17, 0.0004, 'mach_al', (1.003, -0.115 + k * 0.011, 0.620), nb=1, n=1)
    m = (
        m
        + pipe([(1.00, 0.08, 0.56), (1.08, 0.08, 0.56), (1.12, 0.10, 0.52)], 0.010, 12, 'mach_al', 0.03)
        + pipe([(1.00, 0.04, 0.56), (1.08, 0.04, 0.56), (1.12, 0.04, 0.50)], 0.010, 12, 'mach_al', 0.03)
    )
    return m


def cross_beam():
    ys = np.linspace(-0.715, 0.715, 31)
    o = cyl(0.0290, 1.43, 32, 0.001, 'mach_al', 'y', (0.830, 0, 0.700), rin=0.0255)
    for s in (1, -1):
        o = o + rbox(0.10, 0.008, 0.13, 0.003, 'alu_sheet', (0.830, s * 0.716, 0.700), nb=1)
    for y in (0.12, -0.12):
        o = o + sweep(
            np.array([(0.830, y, 0.690), (0.80, y * 1.1, 0.56), (0.78, y * 1.15, 0.37)]),
            np.array(rrect(0.028, 0.018, 0.004, 2)),
            'alu_sheet',
            fixed_up=(1, 0, 0),
        )
    o = (
        o
        + rbox(0.14, 0.10, 0.050, 0.010, 'cast_al', (0.760, 0.375, 0.690), nb=2)
        + rbox(0.09, 0.18, 0.10, 0.012, 'plastic_black', (0.770, -0.370, 0.730), nb=2)
    )
    return o


def pillar_trim(P):
    """soft trim over the pillars and roof rail"""
    q = None
    ge = rail_offset(w_in=W_IN + 0.012)
    o = np.argsort(-ge[:, 0])
    ge = ge[o]
    a = ge[(ge[:, 0] < 0.60) & (ge[:, 0] > -1.80)]
    low = rail_offset(w_dn=W_DN + 0.010)
    o = np.argsort(-low[:, 0])
    low = low[o]
    b = low[(low[:, 0] < 0.56) & (low[:, 0] > -1.20)]
    poly = poly_from(T45, a, b[::-1]).buffer(0)
    band = lambda pts: proj(Polygon(pts), SIDE, T45, S.F)
    bp = band([(-0.150, 0.955), (-0.300, 0.955), (-0.330, 1.40), (-0.185, 1.40)])
    u = biggest(unary_union([poly, bp]).buffer(0.004).buffer(-0.004))
    return panel(u, T45, S.F, off=-0.079, t=0.004, r=0.0014, gap=0, sym=False, dev=9, h=0.08, hb=0.06, mat='suede', inner=None)


def _o(n, o):
    n.off = tuple(float(v) for v in o)
    return n


def cabin_group(P):
    pt = pillar_trim(P)
    return Node(
        'cabin',
        'Cabin',
        info='cabin',
        ch=[
            _o(front_seat('seat_l', YS, 'Driver seat'), (0, 0.34, 0.10)),
            _o(front_seat('seat_r', -YS, 'Passenger seat'), (0, -0.34, 0.10)),
            _o(rear_bench(), (-0.50, 0, 0.10)),
            Node('dash', 'Dashboard', dashboard(), off=(0.34, 0, 0.26), info='dashboard'),
            Node('scr', 'Display', screen(), off=(0.16, 0, 0.52), info='display'),
            steering(),
            Node('hvac', 'Climate unit', hvac(), off=(0.78, 0, 0.06), info='hvac'),
            Node('ccb', 'Cross-car beam', cross_beam(), off=(0.50, 0, 0.04), info='cross_beam'),
            Node('cons', 'Centre console', console(), off=(0.10, 0, 0.02), info='console'),
            Node('ped', 'Pedals', pedals(), off=(0.42, 0.10, -0.18), info='pedals'),
            Node('carp', 'Carpet and mats', carpet(), off=(0, 0, -0.34), info='carpet'),
            Node('ptrim', 'Pillar trim', pt, off=(0, 0, 0.52), info='pillar_trim', sym=True),
        ],
    )
