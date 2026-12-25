"""Analytic body surface for an original electric sedan.

Everything is in metres. +x forward, +y left, +z up, ground at z=0, x=0 mid-wheelbase.
The outer skin is the zero level of F(p): smooth-max / smooth-min of a few
curve-driven surfaces, so normals are exact and highlights flow cleanly.
"""

import numpy as np
from scipy.interpolate import PchipInterpolator, CubicSpline
from scipy.ndimage import gaussian_filter1d

WB = 2.90
XF = 1.45  # front axle
XR = -1.45  # rear axle
WR = 0.342  # tyre radius
WZ = WR
ARCH_R = 0.380


class Curve:
    """Smooth function of one variable through design points (no overshoot, C2)."""

    def __init__(self, pts, s=0.05, n=900):
        pts = np.array(sorted(pts), float)
        x, y = pts[:, 0], pts[:, 1]
        pad = 6 * s + 0.4
        gx = np.linspace(x[0] - pad, x[-1] + pad, n)
        p = PchipInterpolator(x, y)
        d0, d1 = p.derivative()(x[0]), p.derivative()(x[-1])
        gy = np.where(gx < x[0], y[0] + d0 * (gx - x[0]), np.where(gx > x[-1], y[-1] + d1 * (gx - x[-1]), p(np.clip(gx, x[0], x[-1]))))
        h = gx[1] - gx[0]
        if s > 0:
            gy = gaussian_filter1d(gy, s / h, mode='nearest')
        self.lo, self.hi = gx[0], gx[-1]
        self.cs = CubicSpline(gx, gy)
        self.d = self.cs.derivative()

    def __call__(self, x):
        return self.cs(np.clip(x, self.lo, self.hi))


def smax(a, b, k):
    return 0.5 * (a + b + np.sqrt((a - b) ** 2 + k * k))


def smin(a, b, k):
    return 0.5 * (a + b - np.sqrt((a - b) ** 2 + k * k))


def sstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0, 1)
    return t * t * t * (t * (6 * t - 15) + 10)


# ---------------------------------------------------------------- design curves
# hood / belt / deck height on the centre line
Hc = Curve(
    [
        (2.42, 0.590),
        (2.30, 0.682),
        (2.14, 0.740),
        (1.90, 0.795),
        (1.60, 0.850),
        (1.30, 0.892),
        (1.00, 0.925),
        (0.80, 0.945),
        (0.40, 0.955),
        (0.0, 0.955),
        (-0.6, 0.962),
        (-1.2, 0.990),
        (-1.65, 1.035),
        (-1.95, 1.066),
        (-2.20, 1.088),
        (-2.42, 1.112),
    ],
    0.09,
)
# half width at the crease
Wp = Curve(
    [
        (2.42, 0.800),
        (2.20, 0.862),
        (1.95, 0.905),
        (1.70, 0.928),
        (1.45, 0.938),
        (1.10, 0.930),
        (0.75, 0.921),
        (0.35, 0.916),
        (0.0, 0.916),
        (-0.4, 0.921),
        (-0.9, 0.938),
        (-1.45, 0.956),
        (-1.85, 0.944),
        (-2.15, 0.912),
        (-2.45, 0.862),
    ],
    0.14,
)
# height of the main character crease
Zc = Curve(
    [(2.40, 0.640), (2.0, 0.690), (1.45, 0.745), (0.9, 0.762), (0.0, 0.782), (-0.8, 0.812), (-1.45, 0.846), (-2.0, 0.880), (-2.45, 0.905)],
    0.16,
)
# body side inset below the crease, as a function of z (at the doors)
Low = Curve(
    [
        (0.10, 0.120),
        (0.18, 0.062),
        (0.24, 0.030),
        (0.30, 0.018),
        (0.36, 0.026),
        (0.43, 0.041),
        (0.52, 0.043),
        (0.62, 0.030),
        (0.72, 0.010),
        (0.80, -0.006),
        (0.95, -0.03),
    ],
    0.022,
)
# front profile x(z), rear profile x(z)
Xfz = Curve(
    [
        (0.05, 2.150),
        (0.14, 2.215),
        (0.20, 2.268),
        (0.28, 2.312),
        (0.38, 2.332),
        (0.50, 2.338),
        (0.60, 2.333),
        (0.68, 2.305),
        (0.76, 2.245),
        (0.90, 2.08),
    ],
    0.022,
)
Xrz = Curve(
    [
        (0.05, -2.10),
        (0.16, -2.235),
        (0.24, -2.335),
        (0.34, -2.395),
        (0.48, -2.420),
        (0.62, -2.418),
        (0.74, -2.392),
        (0.86, -2.376),
        (0.96, -2.390),
        (1.04, -2.425),
        (1.10, -2.462),
        (1.20, -2.52),
    ],
    0.020,
)
# roof / windscreen / rear glass line on the centre line
Rc = Curve(
    [
        (1.30, 0.790),
        (1.05, 0.920),
        (0.90, 1.002),
        (0.70, 1.108),
        (0.45, 1.225),
        (0.22, 1.313),
        (0.0, 1.372),
        (-0.22, 1.408),
        (-0.45, 1.424),
        (-0.70, 1.422),
        (-1.00, 1.392),
        (-1.30, 1.334),
        (-1.60, 1.252),
        (-1.90, 1.150),
        (-2.15, 1.055),
        (-2.40, 0.952),
    ],
    0.075,
)
# side glass base half width (at z = 0.93)
Gb = Curve(
    [
        (1.35, 0.735),
        (1.10, 0.785),
        (0.85, 0.822),
        (0.45, 0.848),
        (0.0, 0.856),
        (-0.45, 0.850),
        (-0.9, 0.828),
        (-1.3, 0.790),
        (-1.7, 0.732),
        (-2.1, 0.655),
        (-2.4, 0.590),
    ],
    0.12,
)
Kshoulder = Curve(
    [(2.4, 0.060), (1.9, 0.055), (1.45, 0.050), (0.9, 0.036), (0.0, 0.030), (-0.9, 0.034), (-1.45, 0.046), (-2.0, 0.040), (-2.45, 0.030)],
    0.12,
)
FendA = Curve(
    [
        (2.45, 0.0),
        (2.15, 0.012),
        (1.80, 0.030),
        (1.45, 0.040),
        (1.05, 0.026),
        (0.75, 0.008),
        (0.5, 0.0),
        (-0.9, 0.0),
        (-1.45, 0.006),
        (-2.0, 0.0),
        (-2.4, 0.0),
    ],
    0.10,
)


def side_y(x, z):
    """outer half width of the lower body at (x,z), before corner blending"""
    zc = Zc(x)
    w = Wp(x)
    # below the crease
    zz = z + (0.782 - zc) * sstep(0.35, 0.78, z)  # keep the section tied to the crease height
    door = sstep(1.35, 0.95, x) * sstep(-1.55, -0.95, x)  # section is deepest at the doors
    low = Low(zz) * (0.55 + 0.45 * door)
    lower = -low
    # above the crease: leaning in, slightly convex
    dz = z - zc
    upper = -(0.20 * dz + 0.55 * np.maximum(dz, 0) ** 2)
    lowline = lower - np.maximum(dz, 0) * 0.02
    kc = 0.010 + 0.030 * sstep(1.25, 2.1, x) + 0.012 * sstep(-1.9, -2.4, x)
    s = smin(lowline, upper + 0.004, kc)
    # wheel arch flares
    for xc, amp in ((XF, 0.016), (XR, 0.018)):
        r = np.sqrt((x - xc) ** 2 + (z - WZ) ** 2)
        s = s + amp * np.exp(-(((r - ARCH_R) / 0.085) ** 2)) * sstep(0.20, 0.42, z)
    return w + s


def hood_z(x, y):
    """top surface of the lower body"""
    ay = np.sqrt(y * y + 1e-4)
    z = Hc(x)
    crown = 0.050 * sstep(0.2, 1.2, x) + 0.045 * sstep(-1.3, -2.1, x)
    z = z - crown * (ay / 0.75) ** 2.4
    # raised fender crests over the wheels, with a soft valley inboard
    yf = Wp(x) - 0.150
    z = z + FendA(x) * np.exp(-(((ay - yf) / 0.105) ** 2))
    # twin bonnet lines
    hl = 0.60 - 0.10 * sstep(1.0, 2.25, x)
    t = (ay - (hl - 0.115)) / 0.030
    z = z + 0.0055 * sstep(0.85, 1.2, x) * sstep(2.28, 1.95, x) * 0.5 * (1 - np.tanh(t))
    return z


def front_x(y, z):
    ay = np.abs(y)
    return Xfz(z) - 0.115 * (ay / 0.8) ** 2 - 0.085 * (ay / 0.8) ** 4


def rear_x(y, z):
    ay = np.abs(y)
    return Xrz(z) + 0.075 * (ay / 0.8) ** 2 + 0.075 * (ay / 0.8) ** 4


def F_low(p):
    x, y, z = p[..., 0], np.abs(p[..., 1]), p[..., 2]
    fs = (y - side_y(x, z)) * 0.97
    ft = (z - hood_z(x, y)) * 0.965
    ff = (x - front_x(y, z)) * 0.93
    fr = (rear_x(y, z) - x) * 0.93
    fb = 0.115 - z
    a = smax(fs, ft, Kshoulder(x))
    e = smax(a, ff, 0.062)
    e = smax(e, fr, 0.046)
    return smax(e, fb, 0.03)


def roof_z(x, y):
    ay2 = y * y
    # the screens wrap round in plan
    wrap = 0.26 * sstep(-0.2, 0.7, x) - 0.20 * sstep(-0.7, -1.7, x)
    crown = 0.115 + 0.02 * sstep(0.1, 0.9, x)
    return Rc(x + wrap * ay2) - crown * ay2 - 0.05 * ay2 * ay2


def glass_y(x, z):
    dz = z - 0.93
    return Gb(x) - 0.400 * dz - 0.34 * dz * np.abs(dz)


def F_gh(p):
    x, y, z = p[..., 0], np.abs(p[..., 1]), p[..., 2]
    fs = (y - glass_y(x, z)) * 0.90
    # slope-normalise the roof function
    sl = Rc.d(np.clip(x, Rc.lo, Rc.hi))
    ft = (z - roof_z(x, y)) / np.sqrt(1 + sl * sl)
    g = smax(fs, ft, 0.050)
    g = smax(g, 0.80 - z, 0.02)  # stop at the belt: the cabin only sits on top
    return smax(g, -2.24 - x, 0.02)


def F(p):
    return smin(F_low(p), F_gh(p), 0.016)


def grad(p, f=F, h=2e-4):
    p = np.asarray(p, float)
    g = np.zeros_like(p)
    for i in range(3):
        d = np.zeros(3)
        d[i] = h
        g[..., i] = (f(p + d) - f(p - d)) / (2 * h)
    return g


def normal(p, f=F, h=2e-4):
    g = grad(p, f, h)
    return g / np.maximum(np.linalg.norm(g, axis=-1, keepdims=True), 1e-12)


def project_ray(o, d, f=F, t0=0.0, t1=2.0, n=60, off=0.0):
    """first crossing of f = off along o + t d, coming from outside (vectorised)"""
    o = np.asarray(o, float)
    d = np.asarray(d, float)
    if d.ndim == 1:
        d = np.broadcast_to(d, o.shape)
    ts = np.linspace(t0, t1, n)
    m = len(o)
    lo = np.full(m, np.nan)
    hi = np.full(m, np.nan)
    prev = f(o + d * ts[0]) - off
    done = prev <= 0
    lo[done] = hi[done] = ts[0]
    for i in range(1, n):
        act = ~done
        if not act.any():
            break
        idx = np.nonzero(act)[0]
        cur = f(o[idx] + d[idx] * ts[i]) - off
        hit = cur <= 0
        h = idx[hit]
        lo[h] = ts[i - 1]
        hi[h] = ts[i]
        done[h] = True
    ok = done & ~np.isnan(lo)
    a, b = lo.copy(), hi.copy()
    idx = np.nonzero(ok)[0]
    for _ in range(34):
        mid = 0.5 * (a[idx] + b[idx])
        v = f(o[idx] + d[idx] * mid[:, None]) - off
        neg = v <= 0
        b[idx[neg]] = mid[neg]
        a[idx[~neg]] = mid[~neg]
    t = 0.5 * (a + b)
    return o + d * t[:, None], ok


def snap(p, f=F, off=0.0, it=6):
    """Newton-project points on to f = off"""
    p = np.array(p, float)
    for _ in range(it):
        g = grad(p, f)
        v = f(p) - off
        p -= g * (v / np.maximum((g * g).sum(-1), 1e-9))[..., None]
    return p
