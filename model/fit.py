"""The mechanical parts, moved and resized to sit inside the Blender model's body (axles at x = +-1.4375, hub height .345)."""

import sys, pickle
import numpy as np
from geom import *
from tree import Node, refine
import body as BD, chassis as CH, systems as SY
import deep_wheel as DW, deep_drive as DD, deep_sus as DS, deep_cool as DC, deep_up as UP
from shapely.geometry import Polygon, Point, box as sbox
from first import OLD

AX, HZ = 1.4375, 0.345
sm = lambda a, b, x: (lambda t: t * t * (3 - 2 * t))(np.clip((x - a) / (b - a), 0, 1))


def morph(n, f):
    """run f over every distinct mesh below n (repeat positions too)"""
    done = {}
    for q, _ in n.walk():
        if q.mesh is not None and len(q.mesh.V):
            k = id(q.mesh)
            if k not in done:
                m = q.mesh.copy()
                m.V = f(m.V)
                done[k] = (m, q.mesh)
            q.mesh = done[k][0]
        if q.rep is not None:
            q.rep = [tuple(v) for v in f(np.array(q.rep, float))]
    return n


def shift(n, x=0, y=0, z=0):
    return morph(n, lambda V: V + [x, y, z])


# ------------------------------------------------------------------ wheels and brakes
def tyre20():
    """my tyre, reshaped to the size of the file's tyre: 691 mm tall, 246 mm wide, on a 20 inch rim"""
    m = CH.TYRE().copy()
    r = np.hypot(m.V[:, 0], m.V[:, 2])
    k = (0.2672 + (r - 0.2402) * (0.3453 - 0.2672) / (0.3420 - 0.2402)) / r
    m.V[:, 0] *= k
    m.V[:, 2] *= k
    m.V[:, 1] *= 0.123 / 0.1236
    return m


TURNS = []  # parts that turn when "Spin it" is on: (id, x, z, speed[, orbit x, orbit z, orbit speed])


def corner(front):
    d = 0.0325 if front else 0.0415
    x = AX if front else -AX
    yc = 0.798 if front else 0.807
    tag = 'fl' if front else 'rl'
    k_ = tag[0]
    P = (x, 0.800 + d, HZ)
    rim, bolts = BD.rim(front)
    hat = UP.FACE[k_] - P[1]
    disc = (UP.disc(0.1600, 0.0980, 0.025, -0.052, hat) if front else UP.disc(0.1675, 0.1060, 0.020, -0.052, hat)).rot('y', -18)
    sh = (-0.0175, 0, 0) if front else (-0.0100, 0, 0)
    a = 180.0 if front else UP.REAR_A
    ca, sa = np.cos(np.radians(a)), np.sin(np.radians(a))
    pl = lambda m: m.rot('y', -a).at(P)
    tn = lambda o: np.array([o[0] * ca - o[2] * sa, o[1], o[0] * sa + o[2] * ca])
    G = DW.group
    bp = (x, UP.HUBY[k_], HZ)
    if front:
        cal = G('caliper_' + tag, 'Brake caliper', 'caliper', DW.caliper_front(0.025, -0.052, sh), pl, tn)
    else:
        epb = DW.parking_drive(tag, pl, 0.020, -0.052, sh)
        cal = G('caliper_' + tag, 'Brake caliper', 'caliper_r', DW.caliper_rear(0.020, -0.052, sh, epb), pl, tn)
        [setattr(q, 'off', tuple(float(v) for v in tn(np.array(q.off)))) for q in epb.ch]
    cal.off = (0, 0.16, 0.30)
    cal.view = None if front else [112, 20, 112, 20]
    ch = [
        G('tyre_' + tag, 'Tire', 'tyre', DW.tire(tyre20()), lambda m: m.at((x, yc, HZ)), view=[36, 12, 34, 14]),
        Node('rim_' + tag, 'Wheel rim', rim.move(x, 0, HZ), off=(0, 0.56, 0), info='rim'),
        Node('lugs_' + tag, 'Wheel nuts', bolts.move(x, 0, HZ), off=(0, 1.26, 0), info='lugs'),
        cal,
        G('pads_' + tag, 'Brake pads', 'pads', DW.pads(0.025 if front else 0.020, 27 if front else 22, -0.052, sh), pl, tn),
        Node('disc_' + tag, 'Brake disc', disc.at(P), off=(0, 0.20, 0), info='disc' if front else 'disc_r'),
        Node('hub_' + tag, 'Hub', UP.hub().rot('y', -18).at(bp), off=(0, 0, 0), info='hub'),
        G('bearing_' + tag, 'Wheel bearing', 'bearing', DW.wheel_bearing(), lambda m: m.at(bp)),
    ]
    ch[0].off = (0, 0.98, 0)
    ch[4].off = (0, 0.16, 0.16)
    ch[7].off = (0, -0.18, 0)
    for r in (tag, tag[0] + 'r'):
        for k in ('tyre_', 'rim_', 'lugs_', 'disc_', 'hub_', 'bearing_inn_', 'bearing_enc_'):
            TURNS.append([k + r, x, HZ, 1])
        for k in ('bearing_b1_', 'bearing_b2_', 'bearing_c1_', 'bearing_c2_'):
            TURNS.append([k + r, x, HZ, 0.5 * (1 - 0.0056 / 0.0386)])
        if not front:
            q2 = lambda c: (P[0] + c[0] * ca - c[1] * sa, P[2] + c[0] * sa + c[1] * ca)
            for k, c, w, o, wo in epb.turns:
                TURNS.append(
                    [k + r, *q2(c), w * 2] + ([*q2(o), wo * 2] if o is not None else [0, 0, 0]) + ['epb_' + r]
                )  # only when the parking brake itself is open
    return Node(
        'wheel_' + tag,
        ('Front' if front else 'Rear') + ' left wheel and brake',
        view=[30, 15, 34, 15],
        info='wheel_f' if front else 'wheel_r',
        ch=ch,
    )


def suspension(front):
    if front:
        n = CH.front_susp()
        n.info = 'front_susp'
        g = {c.id: c for c in n.ch}
        put = lambda c, ch: (setattr(c, 'mesh', None), setattr(c, 'ch', ch))
        put(g['fs_upper_l'], UP.upper_arm())
        put(g['fs_coil_l'], UP.coil_over())
        put(g['fs_lat_l'], UP.lateral_link())
        put(g['fs_ten_l'], UP.tension_link())
        put(g['fs_tie_l'], DS.tie_rod(UP.F['RA'], UP.F['TB']))
        g['fs_knuckle_l'].mesh = UP.front_upright()
        return n
    n = CH.rear_susp()
    n.info = 'rear_susp'
    d = 0.0415
    f = lambda V: np.c_[V[:, 0] + 0.0125, V[:, 1] + d * sm(0.50, 0.655, np.abs(V[:, 1])), V[:, 2] + 0.003]
    for c in n.ch:  # links keep their shape and follow the wheel outward
        if c.id == 'rs_damper_l':
            c.mesh = None
            c.ch = DS.damper('rs_dmp', (-1.500, 0.640, 0.262), (-1.505, 0.570, 0.790), False)
            shift(c, 0.0125, d * 0.5, 0.003)
        elif c.id == 'rs_spring_l':
            shift(c, 0.0125, 0, 0.003)
        elif c.id == 'rs_knuckle_l':
            c.mesh = UP.rear_upright()
        else:
            DS.split_link(c, 'Arm', 'spring_arm' if c.id == 'rs_sl_l' else 'link_arm')
            morph(c, f)
            if c.id == 'rs_toe_l':
                shift(c, -0.010)  # clear of the coil spring
            if c.id == 'rs_sl_l':  # the pan narrows to fit between the plates at both ends

                def fit_(V):
                    w = 0.42 * (1 - sm(0.330, 0.385, V[:, 1])) + 0.24 * sm(0.655, 0.705, V[:, 1])
                    cx = np.where(V[:, 1] < 0.5, UP.R['SLI'][0], UP.R['SLO'][0])
                    return np.c_[cx + (V[:, 0] - cx) * (1 - w), V[:, 1:]]

                a_ = next(q for q in c.ch if q.id == 'rs_sl_arm_l')
                morph(a_, fit_)
    n.add(Node('rs_kb_l', 'Link bolts', UP.knuckle_bolts(), off=(0.22, 0.22, 0), info='link_bolts'))
    return n


def half_shaft(front):
    x = AX if front else -AX
    return DD.half_shaft('f' if front else 'r', (x, 0.235, 0.348 if front else 0.318), (x, UP.JOINT['f' if front else 'r'], HZ))


# ------------------------------------------------------------------ cooling
PK_A, PK_O = -38, np.array([2.050, 0, 0.220])
PK_T = np.array([0.048, 0, -0.022])


def pack(m):
    m = m.copy()
    m.V[:, 2] = 0.220 + (m.V[:, 2] - 0.220) * 0.95
    return m.rot('y', PK_A, PK_O).move(*PK_T)


def pk(p):
    a = np.radians(PK_A)
    c, s = np.cos(a), np.sin(a)
    R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    p = np.array(p, float)
    p[2] = 0.220 + (p[2] - 0.220) * 0.95
    return tuple(R @ (p - PK_O) + PK_O + PK_T)


def thermal():
    r, c = SY.radiator()
    fs, fb = SY.fan()
    comp, man, ch, pm, bt, pipes = SY.heat_pump()
    D = (-0.235, 0, 0.030)
    mv = lambda m: m.move(*D)
    u = np.array([np.cos(np.radians(-PK_A)), 0, np.sin(np.radians(-PK_A))])
    H = 'hose'
    q = lambda x, y, z: (x + D[0], y, z + D[2])
    by = 0.178
    h = M()
    h = h + pipe(
        [
            pk((1.965, 0.318, 0.470)),
            pk((1.925, 0.318, 0.470)),
            (1.830, 0.372, 0.400),
            (1.640, 0.372, 0.430),
            (1.600, 0.335, 0.490),
            q(1.856, 0.335, 0.500),
        ],
        0.0150,
        14,
        H,
        0.030,
    )
    h = h + pipe(
        [
            pk((1.965, -0.318, 0.290)),
            pk((1.925, -0.318, 0.290)),
            (1.800, -0.330, 0.260),
            (1.735, -0.200, 0.390),
            (1.660, 0.060, 0.405),
            (1.600, 0.060, 0.425),
            (1.600, 0.060, 0.535),
        ],
        0.0145,
        14,
        H,
        0.022,
    )
    h = h + pipe(
        [
            (1.600, 0.010, 0.535),
            (1.600, 0.010, 0.430),
            (1.665, 0.030, 0.395),
            (1.735, 0.200, 0.380),
            (1.745, 0.290, 0.250),
            (1.695, 0.296, 0.164),
            (1.560, 0.280, 0.160),
            (1.330, -0.050, 0.165),
            (1.240, -0.090, by),
            (1.052, -0.090, by),
        ],
        0.0130,
        14,
        H,
        0.022,
    )
    h = h + pipe(
        [
            (1.600, -0.040, 0.535),
            (1.600, -0.040, 0.430),
            (1.660, -0.020, 0.365),
            (1.715, 0.140, 0.350),
            (1.725, 0.232, 0.240),
            (1.680, 0.236, 0.164),
            (1.560, 0.220, 0.160),
            (1.330, -0.110, 0.165),
            (1.240, -0.150, by),
            (1.052, -0.150, by),
        ],
        0.0130,
        14,
        H,
        0.022,
    )
    N = lambda *a, **k: Node(*a, **k)
    o = lambda s, dz=0: tuple(u * s + [0, 0, dz])
    comp_ = DW.group('th_comp', 'Compressor', 'compressor', DC.compressor((1.800, -0.250, 0.520), mv), view=[58, 18, 52, 20])
    comp_.off = (-0.10, -0.20, 0.16)
    man_ = DW.group('th_man', 'Supermanifold', 'manifold', DC.octovalve((1.800, 0.060, 0.520), mv))
    man_.off = (-0.12, 0, 0.28)
    pump_ = N(
        'th_pump',
        'Coolant pumps',
        info='coolant_pump',
        off=(-0.10, 0.24, 0.06),
        ch=DC.coolant_pump(1.800, (0.240, 0.335), 0.500, mv, [(0.0, 0.0, 0.0), (0.0, 0.095, 0.0)]),
        view=[60, 16, 52, 18],
    )
    cc = (1.800 + D[0], 0.520 + D[2])
    TURNS.extend([['th_comp_sh', *cc, 1], ['th_comp_ob', cc[0] - DC.ORB, cc[1], 0, *cc, 1]])
    pipes = pipe(
        [(1.720, -0.316, 0.530), (1.675, -0.316, 0.530), (1.675, 0.02, 0.530), (1.672, 0.02, 0.57)], 0.0085, 12, 'mach_al', 0.025
    ) + pipe([(1.720, -0.172, 0.530), (1.700, -0.172, 0.530), (1.700, -0.03, 0.55), (1.752, -0.03, 0.55)], 0.0070, 12, 'mach_al', 0.020)
    # cabin air intake, from the Blender file
    Q = BD.R['Front trunk and thermal system  /  Plenum']
    ple = BD.solid(BD.take(Q, np.ones(len(Q['T']), bool)), 0.002)
    return N(
        'thermal',
        'Cooling and heat pump',
        info='thermal',
        ch=[
            N('th_cond', 'Condenser', pack(c), off=o(0.42), info='condenser'),
            N('th_rad', 'Radiator', pack(r), off=o(0.20), info='radiator'),
            N('th_shroud', 'Fan shroud', pack(fs), off=(0, 0, 0), info='fan_shroud'),
            N('th_fan', 'Fan', pack(fb), off=o(0.11), info='fan'),
            comp_,
            man_,
            N('th_chill', 'Chiller', mv(ch), off=(-0.36, 0, 0.16), info='chiller'),
            pump_,
            N('th_bot', 'Coolant bottle', mv(bt), off=(-0.10, 0.22, 0.36), info='coolant_bottle'),
            N('th_pipe', 'Refrigerant pipes', mv(pipes), off=(-0.34, -0.18, 0.04), info='refrigerant'),
            N('th_hose', 'Coolant hoses', h, off=(-0.10, 0, -0.16), info='hoses'),
            N('th_ple', 'Cabin air intake', ple, off=(-0.20, 0, 0.52), info='air_intake'),
        ],
    )


# ------------------------------------------------------------------ high voltage
PORT = np.array([-1.972, 0.742, 0.862])


def cables():
    o = M()
    C_ = 'hv_orange'
    r = 0.0078
    z1, z2 = 0.259, 0.2545
    for d in (-0.016, 0.016):
        o = o + pipe(
            [
                (-1.070, -0.120 + d, z1),
                (-1.105, -0.120 + d, z1 + 0.006),
                (-1.105, -0.235, 0.400),
                (-1.150 + d, -0.300, 0.430),
                (-1.2008 + d, -0.288, 0.4644),
                (-1.2008 + d, -0.236, 0.4644),
            ],
            r,
            12,
            C_,
            0.040,
        )
        o = o + pipe(
            [
                (-0.632, -0.300 + d, z1),
                (-0.580, -0.300 + d, z1),
                (-0.400, -0.030 + d, z2),
                (0.960, -0.030 + d, z2),
                (1.040, 0.060 + d, 0.290),
                (1.075, 0.240, 0.370),
                (1.150 - d, 0.310, 0.460),
                (1.2008 - d, 0.290, 0.4944),
                (1.2008 - d, 0.236, 0.4944),
            ],
            r,
            12,
            C_,
            0.050,
        )
        o = o + pipe(
            [
                (PORT[0] + 0.02 + d, PORT[1] - 0.125, PORT[2] - 0.012),
                (PORT[0] + 0.07 + d, PORT[1] - 0.155, PORT[2] - 0.02),
                (-1.720, 0.530 + d, 0.815),
                (-1.290, 0.530 + d, 0.790),
                (-1.150, 0.535 + d, 0.640),
                (-1.080, 0.440 + d, 0.420),
                (-1.095, 0.100 + d, 0.290),
                (-1.070, 0.100 + d, z1),
            ],
            r,
            12,
            C_,
            0.060,
        )
    for x in (-0.30, 0.10, 0.50):
        o = o + rbox(0.014, 0.058, 0.020, 0.004, 'plastic_black', (x, -0.030, z2), nb=1)
    return o


def port_socket():
    return SY.charge_port().move(1.735, -0.905, -0.905).rot('z', 14).move(*PORT)


# ------------------------------------------------------------------ structure under the skin
def structure():
    fr = OLD['biw_front_l'].mesh.move(-0.0125, 0, 0)
    fr.V[:, 2] = np.where(fr.V[:, 2] > 0.73, 0.73 + (fr.V[:, 2] - 0.73) * 0.5, fr.V[:, 2])
    fr.V[:, 1] -= 0.045 * sm(1.74, 1.86, fr.V[:, 0]) * sm(0.52, 0.58, fr.V[:, 2])
    rc = OLD['biw_rear'].mesh.copy()
    V = rc.V
    w = (1 - sm(0.45, 0.56, np.abs(V[:, 1]))) * sm(0.44, 0.50, V[:, 2])
    V[:, 2] = V[:, 2] * (1 - w) + (0.5030 + (V[:, 2] - 0.50) * 0.098) * w
    V[:, 0] += 0.0125
    V[:, 2] -= 0.010 * sm(-1.20, -1.10, V[:, 0])
    fl = OLD['biw_floor'].mesh.copy()
    V = fl.V
    t = sm(-0.55, -0.66, V[:, 0]) if False else 1 - sm(-0.66, -0.55, V[:, 0])
    V[:, 2] = (0.2385 + (V[:, 2] - 0.29) * 0.40) * (1 - t) + (V[:, 2] - 0.010) * t
    fi = OLD['biw_fire'].mesh.copy()
    V = fi.V
    V[:, 0] += 0.036 - 0.075 * (1 - sm(0.150, 0.178, np.abs(V[:, 1]))) * (1 - sm(0.47, 0.55, V[:, 2]))
    w = sm(0.745, 0.775, V[:, 2])
    V[:, 0] = V[:, 0] * (1 - w) + (1.047 - (1.111 - V[:, 0]) * 0.33) * w
    V[:, 1] = np.sign(V[:, 1]) * np.where(np.abs(V[:, 1]) > 0.60, 0.60 + (np.abs(V[:, 1]) - 0.60) * 0.25, np.abs(V[:, 1]))
    V[:, 2] -= 0.055 * sm(0.76, 0.82, V[:, 2])
    bf = OLD['biw_beam_f'].mesh.move(-0.010, 0, 0)
    br = OLD['biw_beam_r'].mesh.move(0.018, 0, -0.02)
    sh = OLD['biw_shelf'].mesh.copy()
    V = sh.V
    V[:, 2] = 0.59 + (V[:, 2] - 0.59) * 1.16
    V[:, 0] -= 0.045 + 0.080 * sm(0.62, 0.80, V[:, 2])
    k = sm(0.955, 0.978, V[:, 2])
    V[:, 0] = V[:, 0] * (1 - k) + (-1.345 + (V[:, 0] + 1.345) * 0.52) * k
    V[:, 2] += k * (0.040 + np.clip(-1.36 - V[:, 0], 0, 1) * 0.085)
    fl_l = Node('biw_front_l', 'Left front rail and shock tower', fr, off=(0.62, 0.26, 0), info='front_casting')
    fl_r = fl_l.mirrored('_l', '_r', lambda s: s.replace('Left', 'Right'))
    return Node(
        'biw',
        'Underbody structure',
        info='biw',
        ch=[
            fl_l,
            fl_r,
            Node('biw_rear', 'Rear underbody', rc, off=(-0.62, 0, 0), info='rear_casting'),
            Node('biw_floor', 'Floor panel', fl, off=(0, 0, -0.12), info='floor_pan'),
            Node('biw_fire', 'Firewall', fi, off=(0.26, 0, 0.10), info='firewall'),
            Node('biw_beam_f', 'Front crash beam', bf, off=(1.02, 0, 0), info='crash_beam'),
            Node('biw_beam_r', 'Rear crash beam', br, off=(-1.02, 0, 0), info='crash_beam'),
            Node('biw_shelf', 'Rear bulkhead and shelf', sh, off=(-0.10, 0, 0.40), info='rear_bulkhead'),
        ],
    )


def trays():
    a = refine(
        extrude(
            Polygon([(1.070, 0.56), (1.800, 0.60), (1.800, -0.60), (1.070, -0.56)]).buffer(-0.03).buffer(0.03),
            0.0040,
            0.0015,
            'plastic_black',
            0.1360,
            nb=1,
        ),
        0.13,
    )
    b = refine(
        extrude(
            Polygon([(-1.070, 0.54), (-1.690, 0.56), (-1.690, -0.56), (-1.070, -0.54)]).buffer(-0.03).buffer(0.03),
            0.0040,
            0.0015,
            'plastic_black',
            0.1420,
            nb=1,
        ),
        0.13,
    )
    for x in np.arange(1.18, 1.76, 0.12):
        a = a + rbox(0.010, 0.80, 0.006, 0.002, 'plastic_black', (x, 0, 0.1345), nb=1)
    for x in np.arange(-1.18, -1.64, -0.12):
        b = b + rbox(0.010, 0.84, 0.006, 0.002, 'plastic_black', (x, 0, 0.1405), nb=1)
    return a, b


def boot_bin():
    o = SY.tub(-2.150, -1.785, 0.330, 0.505, 0.285, 0.03, 0.05)
    return o + refine(extrude(Polygon(rrect(0.27, 0.54, 0.04, 5, -1.965, 0)), 0.006, 0.002, 'carpet', 0.286, nb=1), 0.12)


def liners():
    f, r = OLD['lin_fl'].mesh.move(-0.0125, 0, 0.003), OLD['lin_rl'].mesh.move(0.0125, 0, 0.003)
    for m in (f, r):
        V = m.V
        m.V[:, 1] = np.where(
            V[:, 1] > 0.65, 0.65 + (V[:, 1] - 0.65) * (0.872 - 0.65) / max(V[:, 1].max() - 0.65, 0.01), V[:, 1]
        )  # stops behind the arch lip
    d = f.V - [1.4225, 0.6500, 0.7280]
    r_ = np.linalg.norm(d, axis=1, keepdims=True)
    f.V += np.where(r_ < 0.055, d / r_ * (0.040 - r_ * 0.040 / 0.055), 0)  # a pocket for the upper ball joint
    return f, r


def subframe(front):
    """my subframes with the cross tube beside the motor moved out of its way"""
    if front:
        m = UP.subframe_front(((1.180, -0.090, 0.182), (1.180, -0.150, 0.182))).move(-0.0125, 0, 0)
        V = m.V
        k = (V[:, 0] < 1.235) * (1 - sm(0.27, 0.345, np.abs(V[:, 1]))) * (1 - sm(1.205, 1.235, V[:, 0]))
        V[:, 0] -= 0.024 * k
        V[:, 2] -= 0.004 * k
    else:
        m = UP.subframe_rear().move(0.0125, 0, 0)
        V = m.V
        k = (1 - sm(0.225, 0.325, np.abs(V[:, 1]))) * (V[:, 0] > -1.26)
        V[:, 0] += 0.0440 * k
        V[:, 2] -= 0.0980 * k
    return m


def raised(n, dz):
    """a whole unit lifted by dz without copying its shapes"""
    for q, _ in n.walk():
        if q.mesh is not None:
            q.rep = [(0.0, 0.0, dz)] if q.rep is None else [(a, b, c + dz) for a, b, c in q.rep]
    return n
