"""The whole car as one tree of parts: the Blender model's body with the mechanical parts inside it. Run this to rebuild web/."""

import time, sys

t0 = time.time()
from fit import *
from tree import export
from paths import CACHE, pack
import battery as BT, driveunit as DU, deep_up as UPR, steer_shaft as SS

E_ = BD.exterior()
K = BD.cabin()
two = BD.two
A = lambda n, o, w, o2=None, w2=(0, 1): (
    setattr(n, 'off', tuple(map(float, o))),
    setattr(n, 'win', w),
    setattr(n, 'off2', o2 and tuple(map(float, o2))),
    setattr(n, 'win2', w2),
    n,
)[-1]
UP = (0.34, 0.74)
LO = (0.52, 0.90)
root = Node('car', 'Model 3', info='car')
# ---- skin
root.add(A(E_['hood'], (0.30, 0, 0.85), (0, 0.30), (0.15, 0, 1.10), UP), A(E_['trunk'], (-0.35, 0, 0.75), (0.02, 0.32), (-0.10, 0, 1.10), UP))
for k_, dx_ in (('dfl_spk', 0.12), ('dfl_beam', 0.03)):
    OLD[k_].mesh = OLD[k_].mesh.move(dx_, 0, 0)
dn = {'beam': ('Side-impact beam', (0, 0.20, 0)), 'reg': ('Window lift', (0, -0.10, 0)), 'spk': ('Speaker', (0, -0.20, 0))}
E_['door_f'].add(*[Node('df_%s_l' % k, l, OLD['dfl_' + k].mesh, off=o, info=OLD['dfl_' + k].info, hid=1) for k, (l, o) in dn.items()])
E_['door_f'].view = [20, 30, 20, 26]
E_['door_r'].view = [20, 30, 20, 26]
root.add(
    *two(A(E_['door_f'], (0, 1.15, 0), (0.03, 0.34), (0, 0.15, 1.10), UP)), *two(A(E_['door_r'], (0, 1.15, 0), (0.06, 0.37), (-0.10, 0.15, 1.10), UP))
)
root.add(A(E_['bump_f'], (0.80, 0, 0), (0.02, 0.32), (0.10, 0, 0.95), UP), A(E_['bump_r'], (-0.80, 0, 0), (0.02, 0.32), (-0.10, 0, 0.95), UP))
root.add(
    *two(A(E_['head'], (0.52, 0.10, 0), (0.10, 0.40), (0.10, 0, 1.10), UP)),
    *two(A(E_['tail'], (-0.60, 0.06, 0.02), (0.08, 0.38), (-0.14, 0, 1.10), UP)),
)
root.add(
    *two(A(E_['fender'], (0.12, 0.72, 0), (0.14, 0.42), (0.12, 0.05, 1.16), UP)),
    *two(A(E_['side'], (-0.15, 0.62, 0.02), (0.16, 0.44), (0, 0, 1.22), UP)),
)
root.add(
    A(E_['ws'], (0.22, 0, 1.00), (0.10, 0.42), (0.10, 0, 1.75), (0.36, 0.92)),
    A(E_['roof'], (0, 0, 1.20), (0.10, 0.42), (0, 0, 1.85), (0.36, 0.92)),
    A(E_['rg'], (-0.22, 0, 1.00), (0.10, 0.42), (-0.10, 0, 1.75), (0.36, 0.92)),
    A(E_['ring'], (0, 0, 0.84), (0.12, 0.44), (0, 0, 1.48), (0.36, 0.90)),
    A(E_['wipers'], (0.38, 0, 0.60), (0.08, 0.40), (0.10, 0, 1.45), (0.36, 0.85)),
)
lf, lr = liners()
root.add(
    *two(A(Node('lin_f_l', 'Front left arch liner', lf, info='arch_liner'), (0.10, 0.30, 0), (0.30, 0.55), (0.05, 0.10, 0.86), UP)),
    *two(A(Node('lin_r_l', 'Rear left arch liner', lr, info='arch_liner'), (-0.10, 0.30, 0), (0.30, 0.55), (-0.05, 0.10, 0.86), UP)),
)
# ---- structure, cabin, luggage
biw = structure()
biw.hid = 1
root.add(A(biw, (0, 0, 1.10), UP))
K['head'].mesh = K['head'].mesh + E_['clip']
ch = K['chair']
next(q for q in ch.ch if q.id == 'st_base_l').mesh += E_['seat_btn']
cr = lambda n, o, **k: (setattr(n, 'off', o), [setattr(n, a, b) for a, b in k.items()], n)[-1]
for k, l, o in (('frame', 'Seat frame and motors', (0, 0, -0.16)), ('bfr', 'Backrest frame', (-0.30, 0, 0.16))):
    ch.add(
        Node(
            'st_%s_l' % k,
            l,
            OLD['seat_l_' + k].mesh.move(-0.03, 0, -0.02 if k == 'frame' else 0),
            off=o,
            info=OLD['seat_l_' + k].info,
            hid=1,
        )
    )
st = K['steer']
air = OLD['st_air'].mesh
ca = air.V.mean(0)
st.add(Node('sw_air', 'Driver airbag', air.move(*(np.array([0.415, 0.375, 0.858]) - ca)), off=(-0.10, 0, 0.02), info='airbag', hid=1))
st.add(*SS.parts())
ccb = OLD['ccb'].mesh.move(-0.140, 0, 0.062)
cab = Node(
    'cabin',
    'Cabin',
    info='cabin',
    ch=[
        *two(cr(ch, (0, 0.34, 0.10))),
        cr(K['rear'], (-0.50, 0, 0.10)),
        cr(K['dash'], (0.34, 0, 0.30)),
        cr(K['disp'], (0.10, 0, 0.56)),
        cr(st, (0.10, 0, 0.30)),
        CL.unit(),
        Node('ccb', 'Cross-car beam', ccb, off=(0.56, 0, 0.02), info='cross_beam', hid=1),
        cr(K['cons'], (0.06, 0, 0.10)),
        cr(K['pedals'] if 'pedals' in K else K['pedal'], (0.42, 0.10, -0.18)),
        cr(K['floor'], (0, 0, -0.34)),
        cr(K['head'], (0, 0, 0.58)),
        *two(Node('belt_l', 'Left seat belt', K['belts'] + E_['belt_up'], off=(-0.10, 0.56, 0.20), info='belts')),
        Node('camera', 'Cameras and mirror', K['mir'] + E_['mirror_in'], off=(0.10, 0, 0.78), info='cameras'),
    ],
)
root.add(A(cab, (0, 0, 1.10), UP, (0, 0, 1.08), (0.58, 1.0)))
root.add(A(Node('frunk', 'Front trunk', BD.frunk(), info='frunk', hid=1), (0, 0, 1.10), UP, (0.34, 0, 0.66), (0.48, 0.90)))
root.add(
    A(
        Node(
            'boot',
            'Trunk lining',
            info='boot',
            hid=1,
            ch=[
                Node(
                    'boot_line',
                    'Trunk lining and floor',
                    BD.solid(E_['liner'], 0.003, 'felt') + BD.solid(K['shelf'], 0.003, 'felt'),
                    off=(0, 0, 0.30),
                    info='boot_floor',
                ),
                Node('boot_tub', 'Under-floor bin', boot_bin(), info='boot_tub'),
            ],
        ),
        (0, 0, 1.10),
        UP,
        (-0.34, 0, 0.62),
        (0.48, 0.90),
    )
)
cp_ = OLD['comp']
cp_.hid = 1
shift(cp_, 0.005, -0.075, 0.165)  # just clear of the firewall
root.add(A(cp_, (0, 0, 1.10), UP, (0.32, -0.62, 0.78), (0.50, 0.92)))
lv = OLD['lv']
lv.hid = 1
shift(lv, 0.035)
root.add(A(lv, (0, 0, 1.10), UP, (0.40, -0.42, 0.55), (0.48, 0.90)))
# ---- platform
batt = BT.battery()
batt.hid = 1
root.add(A(batt, (0, 0, 0.03), LO))
dur = DU.drive_unit('dur', (-AX, 0.318), 1, 'Rear drive unit')
dur.hid = 1
root.add(A(dur, (-0.34, 0, 0.46), LO))
duf = DU.drive_unit('duf', (-AX, 0.318), 1, 'Front drive unit', stack=0.090, pm=False, ym=-0.053)
duf.turned()
raised(duf, 0.030)
next(q for q, _ in duf.walk() if q.id == 'duf_filt').rep = [(0.0, 0.062, 0.030)]
duf.view = [180 + duf.view[0], duf.view[1], 180 + duf.view[2], duf.view[3]]
duf.hid = 1
root.add(A(duf, (0.34, 0, 0.46), LO))
root.add(A(thermal(), (0.92, 0, 0.10), (0.46, 0.88)))
root.add(
    A(Node('hv', 'High-voltage cables', cables(), info='hv_cables', hid=1), (0, 0, 0.62), (0.56, 0.94)),
    A(Node('cpipe', 'Coolant pipes to the motors', CL.line('unit_a', 'unit_b', 'unit_c'), info='coolant_pipes', hid=1), (0, 0, 0.50), (0.56, 0.94)),
    A(
        Node(
            'port',
            'Charge port',
            info='charge_port',
            view=[130, 14, 128, 14],
            ch=[
                Node('cp_flap', 'Charge door', E_['corner'], off=(-0.03, 0.16, 0.06), info='charge_flap'),
                Node('cp_sock', 'Charging socket', port_socket(), info='charge_socket', hid=1),
            ],
        ),
        (-0.10, 0.48, 0),
        (0.10, 0.40),
        (-0.30, 0.35, 0.52),
        UP,
    ),
)
root.add(
    A(
        Node('corner_r', 'Right taillight corner', E_['corner'], info='tail_corner', flip=1),
        (-0.10, -0.48, 0),
        (0.10, 0.40),
        (-0.30, -0.35, 0.52),
        UP,
    )
)
for front in (True, False):
    k = 1 if front else -1
    f = 'f' if front else 'r'
    nm = 'Front' if front else 'Rear'
    x = AX * k
    w = corner(front)
    root.add(
        *[
            A(q, (0, s * 0.62, 0), (0.44, 0.78), (k * 0.34, s * 0.26, 0), LO)
            for q, s in zip((w, w.mirrored('l', 'l', lambda s: s.replace('left', 'right'))), (1, -1))
        ][:1]
    )
    wr = w.mirrored('_' + f + 'l', '_' + f + 'r', lambda s: s.replace('left', 'right'))
    root.add(wr)
    s = suspension(front)
    root.add(*two(A(s, (k * 0.34, 0.34, 0), (0.50, 0.88))))
    root.add(
        *two(
            A(
                Node('shaft_%s_l' % f, nm + ' left half shaft', ch=half_shaft(front), info='half_shaft', view=[56, 20, 16, 16]),
                (k * 0.34, 0.20, 0.22),
                LO,
            )
        )
    )
    if front:
        sf = Node(
            'sub_f',
            'Front subframe',
            info='subframe',
            ch=[
                Node('sf_cradle', 'Subframe cradle', subframe(True), info='subframe'),
                Node(
                    'sf_bar',
                    'Front anti-roll bar',
                    (
                        UPR.anti_roll(1.700, 0.560, 0.300, 0.030, 0.160, 0.388).both()
                        + UPR.droplink((1.540, 0.5410, 0.272), (1.5300, 0.5960, 0.335), (0, 1, 0), (-1, 0, 0)).both()
                    ).move(-0.0125, 0, 0),
                    off=(0.22, 0, 0.16),
                    info='anti_roll',
                ),
                Node('sf_bolts', 'Link bolts', UPR.link_bolts(True), off=(-0.10, 0, 0.16), info='link_bolts'),
            ],
        )
        root.add(A(sf, (0.34, 0, -0.02), LO), A(DS.rack(), (0.62, 0, 0.16), LO))
    else:
        sr = Node(
            'sub_r',
            'Rear subframe',
            info='subframe',
            ch=[
                Node('sr_cradle', 'Subframe cradle', subframe(False), info='subframe'),
                Node(
                    'sr_bar',
                    'Rear anti-roll bar',
                    (
                        UPR.anti_roll(-1.800, 0.600, 0.360, 0.020, -0.200, 0.348, 0.010).both()
                        + UPR.droplink((-1.600, 0.5810, 0.340), (-1.5840, 0.6200, 0.2420), (0, 1, 0), (0, 0, -1)).both()
                    ).move(0.0125, 0, 0),
                    off=(-0.22, 0, 0.16),
                    info='anti_roll',
                ),
                Node('sr_bolts', 'Link bolts', UPR.link_bolts(False), off=(0.20, 0, 0.16), info='link_bolts'),
            ],
        )
        root.add(A(sr, (-0.34, 0, -0.02), LO))
ua, ub = trays()
root.add(
    A(Node('tray_f', 'Front undertray', ua, info='undertray'), (0.72, 0, -0.115), (0.50, 0.88)),
    A(Node('tray_r', 'Rear undertray', ub, info='undertray'), (-0.72, 0, -0.125), (0.50, 0.88)),
)
g = dur.geo
r2 = -DU.Z1 / DU.Z2
r3 = r2 * -DU.Z3 / DU.Z4
SP = []
for t, s in (('dur', 1), ('duf', -1)):
    for k, c_, r_ in (('_rot', g['M'], 1), ('_idl', g['I'], r2), ('_dif', g['O'], r3)):
        SP.append([t + k, float(c_[0]) * s, float(c_[1]) + (0.030 if s < 0 else 0), r_ * s])
    sub = lambda n, c_, r_: SP.append([t + n, float(c_[0]) * s, float(c_[1]) + (0.030 if s < 0 else 0), r_ * s])
    for a_, c_, r_, k_ in (('_br', g['M'], 1, g['kb']), ('_ib', g['I'], r2, g['ki']), ('_db', g['O'], r3, g['kd'])):
        sub(a_ + 'o', c_, 0)
        sub(a_ + 'b', c_, r_ * k_)
        sub(a_ + 'c', c_, r_ * k_)
    sub('_op_rot', g['pump'], 1.5)
    sub('_op_gi', g['pump'], 1.5)
    sub('_op_go', (g['pump'][0] - g['ecc'], g['pump'][1]), 1.5 * 6 / 7)
SP += [list(a) for a in TURNS]
SP = [
    [v if isinstance(v, str) else round(float(v), 9 if i in (3, 6) else 5) for i, v in enumerate(a)] for a in SP
]  # speeds in full: a small error would add up turn by turn
for c in root.ch:  # nothing of these can be seen from outside while the car is closed
    if c.id in ('thermal', 'rack', 'sub_f', 'sub_r') or c.id[:5] in ('fsus_', 'rsus_', 'shaft'):
        c.hid = 1
META = dict(spin=SP, axles=CL.axles(), ratio=round(DU.Z2 / DU.Z1 * DU.Z4 / DU.Z3, 9), diff=[round(float(g['y2']) - 0.010, 5), DU.ZS / DU.ZP])
if __name__ == '__main__':
    print('built', round(time.time() - t0, 1), 's')
    pickle.dump(root, open(CACHE / 'root.pkl', 'wb'))
    pickle.dump(META, open(CACHE / 'meta.pkl', 'wb'))
    export(root, str(CACHE / 'car'), meta=META)
    pack()
    import linkage, heat_cycle  # both read sizes from the parts above

    linkage.main()
    heat_cycle.main()
