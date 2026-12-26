"""The climate unit behind the dashboard, and every pipe and hose of the heat pump.

A Model 3 with a heat pump has no refrigerant condenser in the nose. The refrigerant gives its heat to the cabin air (cabin condenser)
or to coolant (liquid-cooled condenser), and takes it up from the cabin air (evaporator) or from coolant (chiller). The radiator is the
only part that meets the outside air. Which part connects to which follows Tesla's service manual and a published study of this system;
where each pipe runs is my own routing, so the page marks it as a typical design.

PATHS is also used by the page: it draws the moving refrigerant and coolant along the same lines."""

import numpy as np
from geom import *
from tree import Node
from shapely.geometry import Polygon, Point, box as sbox

AN = np.radians(-38)


def pk(p):
    """from the upright drawing of the radiator pack to its place in the nose, leaning back"""
    c, s = np.cos(AN), np.sin(AN)
    x, y, z = p[0] - 2.050, p[1], (p[2] - 0.220) * 0.95
    return (c * x + s * z + 2.098, y, -s * x + c * z + 0.198)


# ---------------------------------------------------------------- where everything sits (metres)
MAN = dict(x=1.565, y0=-0.145, y1=0.180, z=0.550)  # coolant block above z, refrigerant block below
ACC = (1.437, -0.195, 0.548, 0.722, 0.031)
LCC = (1.418, -0.0975, 0.570)
PUMPS = dict(drive=(1.582, -0.030, 0.452), battery=(1.581, 0.100, 0.448))
EVAP = dict(c=(0.930, 0.0, 0.620), w=0.250, h=0.190, t=0.042)
COND = dict(c=(0.872, 0.0, 0.625), w=0.250, h=0.180, t=0.026)
FAN = (0.862, -0.275, 0.708)
XB = 1.593  # hoses plug into the coolant block from below along this line
TOP = 0.655  # height at which the lines cross the front motor and pass the firewall
CY = dict(hot=-0.133, back=-0.109, feed=-0.085, cold=-0.061)

# name: (corner points, outside radius, bend radius, material)
A, H = "mach_al", "hose"
PATHS = {
    # refrigerant
    "discharge": ([(1.483, -0.172, 0.560), (1.460, -0.172, 0.560), (1.460, -0.172, 0.518), (1.460, -0.122, 0.518), (1.503, -0.122, 0.518)], 0.0070, 0.014, A),
    "suction_a": ([(1.503, -0.092, 0.514), (1.388, -0.096, 0.514), (1.378, -0.195, 0.535), (1.378, -0.195, 0.744), (1.424, -0.195, 0.744), (1.424, -0.195, 0.720)], 0.0090, 0.020, A),
    "suction_b": ([(1.450, -0.195, 0.720), (1.450, -0.195, 0.744), (1.450, -0.316, 0.744), (1.450, -0.316, 0.560), (1.479, -0.316, 0.560)], 0.0090, 0.020, A),
    "hot": ([(1.545, CY["hot"], 0.606), (1.545, CY["hot"], TOP), (1.060, CY["hot"], TOP), (0.985, -0.150, TOP), (0.872, -0.150, TOP), (0.872, -0.150, 0.698), (0.872, -0.128, 0.698)], 0.0080, 0.020, A),
    "back": ([(0.872, -0.128, 0.552), (0.872, -0.158, 0.552), (0.985, -0.158, 0.552), (1.012, CY["back"], TOP), (1.525, CY["back"], TOP), (1.525, CY["back"], 0.606)], 0.0055, 0.018, A),
    "feed": ([(1.545, CY["feed"], 0.606), (1.545, CY["feed"], TOP), (1.020, CY["feed"], TOP), (0.978, CY["feed"], 0.560)], 0.0055, 0.018, A),
    "cold": ([(0.930, -0.128, 0.704), (0.930, -0.146, 0.704), (0.985, -0.110, 0.704), (1.020, CY["cold"], TOP), (1.525, CY["cold"], TOP), (1.525, CY["cold"], 0.606)], 0.0098, 0.020, A),
    # coolant
    "rad_out": ([pk((1.925, -0.318, 0.290)), (1.800, -0.335, 0.262), (1.742, -0.235, 0.375), (1.690, -0.030, 0.452), (1.635, -0.030, 0.452)], 0.0140, 0.030, H),
    "drive_up": ([(XB, -0.006, 0.504), (XB, -0.006, 0.552)], 0.0135, 0.020, H),
    "rad_in": ([(XB, 0.155, 0.552), (XB, 0.155, 0.480), (1.703, 0.241, 0.400), (1.805, 0.335, 0.387), (1.823, 0.336, 0.383), pk((1.925, 0.318, 0.470))], 0.0140, 0.030, H),
    "bat_in": ([(XB, 0.032, 0.552), (XB, 0.035, 0.416), (1.772, 0.032, 0.392), (1.726, 0.133, 0.330), (1.706, 0.201, 0.242), (1.661, 0.211, 0.178), (1.578, 0.183, 0.171), (1.323, -0.099, 0.172), (1.237, -0.148, 0.179), (1.062, -0.150, 0.180)], 0.0125, 0.024, H),
    "bat_out": ([(1.062, -0.090, 0.180), (1.229, -0.089, 0.176), (1.320, -0.035, 0.170), (1.577, 0.247, 0.169), (1.672, 0.272, 0.183), (1.716, 0.263, 0.256), (1.720, 0.197, 0.367), (1.676, 0.122, 0.432), (1.634, 0.100, 0.448)], 0.0125, 0.024, H),
    "bat_up": ([(XB, 0.124, 0.500), (XB, 0.124, 0.552)], 0.0125, 0.020, H),
    "unit_a": ([(1.588, 0.178, 0.574), (1.602, 0.297, 0.539), (1.619, 0.334, 0.493), (1.705, 0.343, 0.339), (1.736, 0.334, 0.239), (1.680, 0.340, 0.187), (1.557, 0.318, 0.166), (1.321, 0.025, 0.169), (1.259, -0.040, 0.175), (1.077, -0.040, 0.185), (1.079, -0.044, 0.252), (1.066, -0.032, 0.337), (1.066, -0.018, 0.350)], 0.0110, 0.022, H),
    "unit_b": ([(1.066, 0.038, 0.350), (1.074, 0.055, 0.326), (1.049, 0.076, 0.258), (1.047, 0.247, 0.216), (0.998, 0.606, 0.193), (0.938, 0.684, 0.191), (-0.947, 0.701, 0.197), (-1.029, 0.630, 0.204), (-1.039, 0.204, 0.235), (-1.051, 0.073, 0.279), (-1.061, 0.046, 0.315), (-1.066, 0.018, 0.330)], 0.0095, 0.028, H),
    "unit_c": ([(-1.066, -0.038, 0.330), (-1.066, -0.063, 0.297), (-1.058, -0.036, 0.246), (-1.052, 0.124, 0.198), (-1.029, 0.625, 0.171), (-0.953, 0.715, 0.170), (0.935, 0.711, 0.176), (1.006, 0.631, 0.161), (1.034, 0.200, 0.160), (1.100, 0.140, 0.1545), (1.240, 0.112, 0.1545), (1.330, 0.150, 0.160), (1.519, 0.362, 0.162), (1.597, 0.392, 0.222), (1.626, 0.395, 0.265), (1.593, 0.304, 0.385), (1.559, 0.232, 0.496), (1.550, 0.214, 0.540), (1.534, 0.178, 0.574)], 0.0110, 0.024, H),
}  # fmt: skip


def line(*names, k=14):
    o = M()
    for n in names:
        p, r, b, m = PATHS[n]
        o = o + pipe(p, r, k, m, b)
    return o


def plates(n, w, h, step, r=0.0135):
    o = M()
    for i in range(n):
        o = o + extrude(rrect(w, h, r, 4), step * 0.72, 0.0010, "mach_al", i * step, nb=1)
    return o + extrude(rrect(w + 0.004, h + 0.004, r, 4), 0.004, 0.001, "mach_al", n * step, nb=1)


def core(c, w, h, t, rows, fins, header="mach_al"):
    """flat tubes between two headers, with folded fins between them; air passes along x"""
    x, y, z = c
    o = M()
    for i in range(rows):
        o = o + rbox(t, w, h / rows * 0.26, h / rows * 0.10, "mach_al", (x, y, z - h / 2 + (i + 0.5) * h / rows), nb=1, n=1)
    for k in range(fins):
        o = o + rbox(t * 0.86, 0.0009, h, 0.0002, "alu_sheet", (x, y - w / 2 + (k + 0.5) * w / fins, z), nb=1, n=1)
    for s in (1, -1):
        o = o + cyl(t * 0.34, h + 0.010, 20, 0.003, header, "z", (x, y + s * (w / 2 + t * 0.16), z))
    return o


def unit():
    """climate unit: fan, filter, evaporator, cabin condenser and three flaps inside a split case"""
    ex, ey, ez = EVAP["c"]
    s = union(
        [
            sd_box((0.862, 0, 0.618), (0.104, 0.176, 0.128), 0.022),
            sd_box((0.800, 0, 0.505), (0.060, 0.150, 0.050), 0.018),
            sd_cyl((FAN[0], FAN[1], 0.662), (FAN[0], FAN[1], 0.752), 0.092, 0.010),
            sd_box((0.905, -0.200, 0.706), (0.052, 0.060, 0.044), 0.014),
            sd_box((0.818, 0, 0.752), (0.044, 0.290, 0.024), 0.014),
        ],
        0.020,
    )
    # a wall 4.5 mm thick, open where air comes in from the cowl and where it leaves: to the vents, the windscreen and the feet
    inside = SDF(lambda p: s.f(p) + 0.0045, s.lo, s.hi)
    case = s.cut(inside, 0.0006).cut(sd_cyl((FAN[0], FAN[1], 0.735), (FAN[0], FAN[1], 0.780), 0.060, 0.004), 0.001)
    for k in (1, -1):
        case = case.cut(sd_box((0.768, k * 0.215, 0.752), (0.020, 0.048, 0.013), 0.005), 0.001).cut(
            sd_box((0.800, k * 0.080, 0.455), (0.034, 0.040, 0.020), 0.006), 0.001
        )
    case = case.cut(sd_box((0.838, 0, 0.778), (0.016, 0.125, 0.016), 0.005), 0.001)
    half = lambda x0, x1: case.inter(sd_box(((x0 + x1) / 2, -0.03, 0.62), ((x1 - x0) / 2, 0.45, 0.30), 0.0005), 0.0005).mesh(
        0.0026, "plastic_grey", target=11000
    )

    # fan: a cage of short curved blades, turning about an upright axis
    fx, fy, fz = FAN
    wheel = lathe(
        [
            (-0.034, 0.018),
            (-0.034, 0.030),
            (-0.026, 0.062),
            (-0.026, 0.0690),
            (-0.0235, 0.0690),
            (-0.0235, 0.060),
            (-0.030, 0.030),
            (-0.030, 0.018),
            (-0.034, 0.018),
        ],
        48,
        "plastic_black",
        "z",
        34,
    )
    wheel = wheel + lathe([(0.0315, 0.0605), (0.0315, 0.0690), (0.0345, 0.0690), (0.0345, 0.0605), (0.0315, 0.0605)], 48, "plastic_black", "z", 34)
    for i in range(43):
        a = np.linspace(0, 0.9, 5)
        r = np.linspace(0.0600, 0.0686, 5)
        p = np.c_[r * np.cos(a * 0.16 + i * 2 * np.pi / 43), r * np.sin(a * 0.16 + i * 2 * np.pi / 43)]
        from shapely.geometry import LineString

        wheel = wheel + extrude(LineString(p).buffer(0.0006), 0.0585, 0.0002, "plastic_black", -0.0260, nb=1)
    mot = lathe(
        [(-0.052, 0), (-0.052, 0.026), (-0.048, 0.029), (-0.016, 0.029), (-0.012, 0.026), (-0.012, 0.0040), (0.004, 0.0036), (0.004, 0)],
        32,
        "steel_dark",
        "z",
        34,
    )
    mot = mot + cyl(0.0190, 0.006, 24, 0.001, "plastic_black", "z", (0, 0, -0.010))
    # filter: pleated paper in a frame, above the fan
    zig = []
    for i in range(33):
        zig.append((-0.062 + i * 0.124 / 32, 0.0 if i % 2 else 0.018))
    w = Polygon([*zig, *[(u, v + 0.0014) for u, v in zig[::-1]]])
    fil = extrude(w, 0.118, 0.0002, "insulation", -0.059, nb=1).xf(np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float), (fx, fy, 0.7600))
    for u in (1, -1):
        fil = (
            fil
            + rbox(0.128, 0.003, 0.022, 0.0008, "plastic_black", (fx, fy + u * 0.0600, 0.769), nb=1)
            + rbox(0.003, 0.122, 0.022, 0.0008, "plastic_black", (fx + u * 0.0635, fy, 0.769), nb=1)
        )
    evap = core(EVAP["c"], EVAP["w"], EVAP["h"], EVAP["t"], 17, 52)
    cond = core(COND["c"], COND["w"], COND["h"], COND["t"], 20, 56)
    valve = rbox(0.030, 0.030, 0.042, 0.004, "mach_al", (0.972, CY["feed"] - 0.012, 0.548), nb=1) + lathe(
        [(0, 0.0125), (0.003, 0.0150), (0.026, 0.0150), (0.030, 0.0120), (0.030, 0)],
        28,
        "plastic_black",
        "z",
        34,
        c=(0.972, CY["feed"] - 0.012, 0.569),
    )
    valve = valve + pipe([(0.960, -0.100, 0.538), (0.930, -0.128, 0.538)], 0.0055, 12, "mach_al", 0.006)

    def flap(c, w, l, tilt):
        return (rbox(l, w, 0.0030, 0.0008, "plastic_black", (0, 0, 0), nb=1) + cyl(0.0034, w + 0.016, 14, 0.0004, "steel", "y")).rot("y", tilt).at(c)

    block = rbox(0.026, 0.120, 0.050, 0.008, "hose", (1.090, -0.097, TOP), nb=2)
    N = lambda i, l, m, o, info, h=0: Node(i, l, m, off=o, info=info, hid=h)
    return Node(
        "hvac", "Climate unit", info="hvac", off=(0.86, 0, 0.06), hid=1, view=[52, 20, 44, 18],
        ch=[
            N("hv_front", "Case, front half", half(0.862, 1.05), (0.34, 0, 0), "hv_case"),
            N("hv_rear", "Case, rear half", half(0.65, 0.8615), (-0.24, 0, 0), "hv_case"),
            N("hv_filter", "Cabin filter", fil, (0.0, -0.10, 0.30), "hv_filter", 1),
            N("hv_wheel", "Fan wheel", wheel.at(FAN), (0.0, -0.10, 0.16), "hv_wheel", 1),
            N("hv_motor", "Fan motor", mot.at(FAN), (0.0, -0.10, -0.12), "hv_motor", 1),
            N("hv_evap", "Evaporator", evap, (0.20, 0.05, 0.02), "hv_evap", 1),
            N("hv_valve", "Expansion valve", valve, (0.27, -0.10, -0.08), "hv_valve", 1),
            N("hv_cond", "Cabin condenser", cond, (0.05, 0.05, 0.0), "hv_cond", 1),
            N("hv_f_top", "Windshield flap", flap((0.838, 0, 0.744), 0.240, 0.040, 0), (-0.10, 0.05, 0.16), "hv_flap", 1),
            N("hv_f_mid", "Vent flap", flap((0.794, 0, 0.720), 0.320, 0.046, 70), (-0.13, 0.05, 0.06), "hv_flap", 1),
            N("hv_f_low", "Floor flap", flap((0.800, 0, 0.520), 0.250, 0.062, 0), (-0.12, 0.05, -0.12), "hv_flap", 1),
            N("hv_block", "Firewall seal", block, (0.42, -0.02, 0.10), "hv_block"),
        ],
    )  # fmt: skip


def exchangers():
    """liquid-cooled condenser and accumulator, both beside the manifold"""
    x, y, z = LCC
    R = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)
    lcc = (
        plates(19, 0.108, 0.064, 0.0042)
        + cyl(0.0095, 0.020, 20, 0.001, "mach_al", "z", (0.036, 0.014, 0.090), rin=0.0070)
        + cyl(0.0095, 0.020, 20, 0.001, "mach_al", "z", (-0.036, -0.014, 0.090), rin=0.0070)
    ).xf(R, (x, y, z))
    ax, ay, z0, z1, r = ACC
    acc = lathe(
        [
            (z0, 0),
            (z0, r * 0.70),
            (z0 + 0.006, r * 0.94),
            (z0 + 0.014, r),
            (z1 - 0.020, r),
            (z1 - 0.012, r * 0.94),
            (z1 - 0.006, r * 0.72),
            (z1 - 0.006, 0),
        ],
        40,
        "mach_al",
        "z",
        34,
        c=(ax, ay, 0),
    )
    acc = (
        acc
        + rbox(0.050, 0.030, 0.012, 0.003, "mach_al", (ax, ay, z1 - 0.004), nb=1)
        + lathe([(z0 + 0.060, r), (z0 + 0.060, r + 0.0016), (z0 + 0.078, r + 0.0016), (z0 + 0.078, r)], 40, "steel_dark", "z", 34, c=(ax, ay, 0))
    )
    return lcc, acc


def pump(tag, place, name):
    """one coolant pump, lying along x under the manifold"""
    import deep_cool as DC

    one = {"Pump housings": "Pump housing", "Impellers": "Impeller", "Rotor magnets and shafts": "Rotor magnet and shaft", "O-rings": "O-ring", "Separating cans": "Separating can", "Stators": "Stator", "Motor boards": "Motor board", "Motor caps": "Motor cap"}  # fmt: skip
    x, y, z = place
    ch = DC.coolant_pump(x, (y,), z, lambda m: m, None)
    for c in ch:
        c.id, c.label = c.id.replace("cp_", tag + "_"), one[c.label]
    return Node("th_" + tag, name, info="coolant_pump", ch=ch, view=[60, 16, 52, 18])


def axles():
    """what turns about an axle that is not parallel to the wheels': (parts, a point on it, its direction, which motor)"""
    f0, f1 = np.array(pk((1.971, 0, 0.388))), np.array(pk((2.071, 0, 0.388)))
    r = lambda v: np.round(np.asarray(v, float), 5).tolist()
    out = [(["th_fan"], r(f0), r(nrm(f1 - f0)), "fan"), (["hv_wheel"], r(FAN), [0, 0, 1], "blower")]
    return out + [([t + "_imp", t + "_rot"], r(PUMPS[k]), [1, 0, 0], k) for t, k in (("cp", "drive"), ("cq", "battery"))]


def flows():
    """centre lines for the page, with rounded corners"""
    return {n: dict(p=np.round(fillet_path(p, b, 5), 5).tolist(), r=r) for n, (p, r, b, m) in PATHS.items()}
