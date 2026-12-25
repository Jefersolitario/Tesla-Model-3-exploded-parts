"""The body, cabin and rims of the Blender model, sorted into parts. Shapes come straight from the file; panels only gain a back face and an edge
(1 to 2 mm, on the inside) so that they can be looked at from behind."""

from scene import *
from geom import flat_mesh, MATS
from tree import Node, simp, weld as vweld
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

BACK = {
    'paint': 'paint_in',
    'gloss_black': 'plastic_black',
    'mirror': 'plastic_black',
    'leather': 'plastic_grey',
    'leather_dark': 'plastic_black',
    'carpet': 'felt',
    'rim_cut': 'rim_dark',
}
GLS = {MID[k] for k in ('glass_clear', 'glass_smoke', 'glass_dark', 'lens', 'red_lens')}


def solid(m, t=0.0014, back=None, crease=38):
    if len(m.T) == 0:
        return m
    V, inv = pweld(m.V)
    T = inv[m.T]
    ok = (T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])
    T = T[ok]
    mt = m.m[m.T[:, 0]][ok]
    e = np.vstack([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]])
    s = np.sort(e, 1)
    u, iv, ct = np.unique(s, axis=0, return_inverse=True, return_counts=True)
    rim = ct[iv.ravel()] == 1
    lab = connected_components(coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(len(V),) * 2), directed=False)[1]
    n_r = np.bincount(lab[e[rim][:, 0]], minlength=lab.max() + 1)
    n_t = np.bincount(lab[T[:, 0]], minlength=lab.max() + 1)
    opened = n_r > np.maximum(2, n_t * 0.004)
    k = opened[lab[T[:, 0]]]
    if not k.any():
        return m
    fn = np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]])
    un = nrm(fn)
    A = np.zeros_like(V)
    for c in range(3):
        np.add.at(A, T[:, c], fn)
    A = nrm(A)
    lo = np.ones(len(V))
    for c in range(3):
        np.minimum.at(lo, T[:, c], (A[T[:, c]] * un).sum(1))
    th = t / np.clip(lo, 0.45, 1)
    use = np.unique(T[k])
    room = np.full(len(V), 9.0)
    room[use] = Around.room(V[use], -A[use])
    for _ in range(2):  # neighbours count too, so a flat back cannot cut through a curved panel
        r2 = room.copy()
        np.minimum.at(r2, e[:, 0], room[e[:, 1]])
        np.minimum.at(r2, e[:, 1], room[e[:, 0]])
        room = r2
    th = np.minimum(th, np.maximum(room * 0.42 - 0.00025, 0.00003))
    near = (th[use] < t * 0.6).mean()
    Vi = V - A * th[:, None]
    out = m
    for q in np.unique(mt[k]):
        a = k & (mt == q)
        nm = back or BACK.get(MATS[q], MATS[q])
        b = flat_mesh(Vi, T[a][:, ::-1], nm, crease)
        out = out + (b if q in GLS else simp(vweld(b), 0.0004 if near < 0.02 else 0.0001))
        r = rim & np.tile(a, 3)
        E = e[r]
        if len(E):
            out = out + flat_mesh(
                np.vstack([V, Vi]),
                np.vstack([np.c_[E[:, 0], E[:, 0] + len(V), E[:, 1]], np.c_[E[:, 1], E[:, 0] + len(V), E[:, 1] + len(V)]]),
                MATS[q],
                50,
            )
    return out


def box_sel(q, c, name):
    """components of an object with their bounds and main material"""
    P = q['V'][q['T']]
    n = c.max() + 1
    lo = np.full((n, 3), 9.0)
    hi = np.full((n, 3), -9.0)
    for k in range(3):
        np.minimum.at(lo, c, P[:, k])
        np.maximum.at(hi, c, P[:, k])
    m = np.zeros((n, len(q['mats'])), int)
    np.add.at(m, (c, q['M']), 1)
    return lo, hi, np.array([q['mats'][i] for i in m.argmax(1)]), np.bincount(c, minlength=n)


def mats(q, *names):
    return np.isin(np.array(q['mats'])[q['M']], names)


# ------------------------------------------------------------------ shell
def shell():
    t = tab(B + 'Shell')
    q, g = t['q'], t['g']
    lo, hi, ce, mat = t['lo'], t['hi'], t['cen'], t['mat']
    main = t['pc'] == t['ccount'].argmax()
    x0, x1, z0, z1 = lo[:, 0], hi[:, 0], lo[:, 2], hi[:, 2]
    ay = np.abs(ce[:, 1])
    G = np.full(len(ce), 'side', object)
    red = mat == 'Ultra Red'
    blk = np.isin(mat, ['Rubber', 'Charcoal'])

    def S(k, n):
        G[k] = n

    fr = ce[:, 0] < -0.90
    rr = ce[:, 0] > 1.45
    S(fr & (x1 < -0.88) & (z1 < 0.93) & (z0 > 0.22), 'fender')
    S((x1 < -1.55) & (z1 < 0.725), 'bump_f')
    S(rr & (x0 > 1.5) & (z1 < 0.80), 'bump_r')
    S(rr & (z0 > 0.60) & (ay < 0.45) & (x0 > 1.5), 'trunk')
    # loose pieces inside the shell
    L = ~main
    S(L & blk & (x0 > -1.92) & (x1 < -1.07) & (ay > 0.5), 'drop')
    S(L & blk & (x0 > 0.97) & (x1 < 1.82) & (ay > 0.5) & (mat == 'Rubber'), 'drop')  # rough arch liners, replaced
    S(L & (mat == 'Rubber') & (x0 > -1.92) & (x1 < -1.05) & (ay <= 0.5), 'drop')
    S(L & (mat == 'Rubber') & (x0 > 0.97) & (x1 < 1.73) & (z1 < 0.27), 'drop')
    S(L & (mat == 'Rubber') & (x0 > -1.10) & (x1 < 1.0) & (z1 < 0.30), 'sillrail')
    S(L & (mat == 'Charcoal') & (x0 > 1.05) & (z0 > 0.36), 'liner')
    S(L & (mat == 'Charcoal') & (x0 > 1.75) & (z0 > 0.60) & (ay < 0.1), 'trunk_in')
    S(L & (mat == 'Bright chrome') & (z1 < 0.24), 'drop')
    S(L & blk & (x0 > 2.2) & (z0 > 0.6), 'badge')
    S(L & (mat == 'Rubber') & (x0 > -2.12) & (x1 < -2.04) & (z0 > 0.4), 'drop')
    S((mat == 'Rubber') & (x0 > -2.40) & (x0 < -2.20) & (x1 > -1.70) & (z1 < 0.32), 'drop')  # flat panel where the radiator goes
    S(L & red & (x0 > -1.02) & (x1 < 0.30) & (z1 < 0.82), 'hinge')
    S(L & red & (x0 > 1.6) & (z0 > 0.96), 'thinge')
    # small loose pieces go with the thing they belong to (bounds of the whole piece, in my axes)
    c = comps(q)
    P = q['V'][q['T']]
    n = c.max() + 1
    cl = np.full((n, 3), 9.0)
    ch = np.full((n, 3), -9.0)
    for k in range(3):
        np.minimum.at(cl, c, P[:, k])
        np.maximum.at(ch, c, P[:, k])
    X0, X1 = -ch[:, 0] - DX, -cl[:, 0] - DX
    Y = np.minimum(np.abs(cl[:, 1]), np.abs(ch[:, 1]))
    Z0, Z1 = cl[:, 2], ch[:, 2]
    big = (ch - cl).max(1)
    pc = t['pc']
    cnt = t['ccount']

    def C(k, name):
        G[k[pc] & L] = name

    C((X0 > -0.43) & (X1 < -0.30) & (Z0 > 1.05) & (big < 0.12), 'belt_up')
    C((Z0 > 1.22) & (big < 0.12) & (X0 > -1.0) & (X1 < 0.5), 'clip')
    C((X0 > 0.05) & (X1 < 0.24) & (Z1 < 0.45) & (Y > 0.60) & (big < 0.08), 'seat_btn')
    C((X0 > -1.78) & (X1 < -1.60) & (Z0 > 1.0) & (big < 0.16), 'thinge')
    C(cnt <= 2, 'drop')
    C((X0 > 2.08) & (X1 < 2.18) & (Z0 > 0.55) & (Z1 < 0.66), 'hood_latch')
    C((X1 < -1.75) & (Z0 > 0.55) & (big > 0.8), 'trunk_seal')
    return q, g, G, t


def arch_edge(st):
    """the front arch lip in the file has lost a row of triangles near its top, which leaves a notched edge; this puts the row back"""
    q, g, G, t = st
    c = comps(q)
    main = np.nonzero(c == np.bincount(c).argmax())[0]
    V, inv = pweld(q['V'])
    T = inv[q['T'][main]]
    cx, cz = -1.483, 0.345
    out = {'fender': [], 'bump_f': []}
    e = np.vstack([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]])
    s = np.sort(e, 1)
    u, iv, ct = np.unique(s, axis=0, return_inverse=True, return_counts=True)
    E = e[ct[iv.ravel()] == 1]
    pol = lambda P: (np.degrees(np.arctan2(P[..., 2] - cz, P[..., 0] - cx)), np.hypot(P[..., 0] - cx, P[..., 2] - cz))
    nv = np.zeros_like(V)
    np.add.at(nv, inv[q['T'][main]].ravel(), q['N'][main].reshape(-1, 3))
    nv = nrm(nv)
    for sd in (-1, 1):
        th, r = pol(V[E])
        m = V[E].mean(1)
        k = (m[:, 1] * sd > 0.85) & (r.max(1) < 0.372) & (th.min(1) > 20) & (th.max(1) < 152)
        L = E[k]
        tl, rl = pol(V[L])
        a = np.concatenate([tl[:, 0], tl[:, 1]])
        b = np.concatenate([rl[:, 0], rl[:, 1]])
        low = (a < 46) | (a > 134)
        for pa, pr in ((50, 0.3530), (111, 0.3530), (118, 0.3555)):
            low |= (np.abs(a - pa) < 1.2) & (b < pr)
        fit = np.polynomial.Polynomial.fit(a[low], b[low], 6)
        for (i, j), (ta, tb), (ra, rb) in zip(L, tl, rl):
            if not (38 < min(ta, tb) and max(ta, tb) < 136) or abs(ta - tb) < 0.15:
                continue
            da, db = ra - fit(ta), rb - fit(tb)
            if max(da, db) < 0.0004:
                continue
            fa, fb = V[i].copy(), V[j].copy()
            for f, tt, d in ((fa, ta, da), (fb, tb, db)):
                f[[0, 2]] -= np.array([np.cos(np.radians(tt)), np.sin(np.radians(tt))]) * max(d, 0)
            P = np.array([[V[i], V[j], fb], [V[i], fb, fa]])
            N = np.array([[nv[i], nv[j], nv[j]], [nv[i], nv[j], nv[i]]])
            fn = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
            w = np.linalg.norm(fn, axis=1) > 1e-9
            sw = (fn * N.sum(1)).sum(1) < 0
            P[sw] = P[sw][:, ::-1]
            N[sw] = N[sw][:, ::-1]
            out['fender' if (ta + tb) / 2 < 111.3 else 'bump_f'].append((P[w], N[w]))
    r = {}
    for k, v in out.items():
        r[k] = (np.concatenate([a for a, _ in v]), np.concatenate([b for _, b in v]))
    return r


def shell_mesh(st, name, side=0, mp=None):
    q, g, G, t = st
    s = (G == name)[g]
    if side:
        s &= q['V'][q['T']].mean(1)[:, 1] * side < 0  # side 1 = left
    m = take(q, s, mp)
    fix = arch_edge(st).get(name)
    if fix is not None:
        P, N = fix
        ok = P[:, :, 1].mean(1) * side <= 0 if side else np.ones(len(P), bool)
        P, N = P[ok], N[ok]
        m = m + M(
            P.reshape(-1, 3) * [-1, -1, 1] - [DX, 0, 0], N.reshape(-1, 3) * [-1, -1, 1], np.arange(len(P) * 3).reshape(-1, 3), 'paint'
        )
    return m


# ------------------------------------------------------------------ groups
def two(n):
    """left part and its mirror image on the right"""
    return n, n.mirrored('_l', '_r', lambda s: s.replace('left', 'right').replace('Left', 'Right'))


def exterior():
    st = shell()
    q, g, G, t = st
    o = {}
    q = R[B + 'Hood']
    red = mats(q, 'Ultra Red')
    ch = mats(q, 'Charcoal')
    bz = mats(q, 'Bright chrome')
    o['hood'] = Node(
        'hood',
        'Hood',
        info='hood',
        ch=[
            Node('hood_skin', 'Hood skin', solid(take(q, red | bz)), off=(0, 0, 0.22), info='hood_skin'),
            Node('hood_inner', 'Hood inner frame', solid(take(q, ch, {'Charcoal': 'paint_in'}), 0.0014, 'paint_in'), info='hood_inner'),
            Node(
                'hood_latch',
                'Hood latch',
                solid(shell_mesh(st, 'hood_latch', 0, {'Charcoal': 'steel_dark', 'Rubber': 'steel_dark'}), 0.002),
                off=(0, 0, -0.16),
                info='hood_latch',
            ),
        ],
    )
    ti = shell_mesh(st, 'trunk_in')
    th = shell_mesh(st, 'thinge')
    o['trunk'] = Node(
        'trunk',
        'Trunk lid',
        info='trunk',
        ch=[
            Node(
                'trunk_skin',
                'Trunk lid skin',
                solid(shell_mesh(st, 'trunk')) + shell_mesh(st, 'badge'),
                off=(-0.26, 0, 0.12),
                info='trunk_skin',
            ),
            Node('trunk_hinge', 'Hinges and latch', solid(th) + solid(ti, 0.002, 'steel_dark'), off=(0.10, 0, 0.12), info='trunk_hinge'),
        ],
        view=[146, 24, 146, 22],
    )
    # front bumper: skin, lower grille with slats, splitter
    bf = shell_mesh(st, 'bump_f')
    iR = bf.m[bf.T[:, 0]] == MID['paint']
    P = bf.V[bf.T].mean(1)
    low = ~iR & (P[:, 2] < 0.175)
    sub = lambda m, s: (lambda r: (setattr(r, 'm', m.m), r)[1])(M(m.V, m.N, m.T[s], 0))
    o['bump_f'] = Node(
        'bump_f',
        'Front bumper',
        info='bumper_f',
        ch=[
            Node('bf_skin', 'Front bumper skin', solid(sub(bf, iR), 0.0022), off=(0.34, 0, 0.02), info='bumper_skin'),
            Node('bf_shut', 'Lower intake', solid(sub(bf, ~iR & ~low), 0.002), off=(0.08, 0, 0), info='intake'),
            Node('bf_split', 'Front splitter', solid(sub(bf, low), 0.002), off=(0.24, 0, -0.12), info='splitter'),
        ],
    )
    br = shell_mesh(st, 'bump_r')
    iR = br.m[br.T[:, 0]] == MID['paint']
    P = br.V[br.T].mean(1)
    q = R[B + 'Tail']
    c = comps(q)
    lo, hi, mm, nt = box_sel(q, c, '')
    refl = [i for i in range(len(nt)) if hi[i, 2] < 0.45]
    inner = ~iR & (P[:, 2] > 0.36) & (P[:, 0] > -2.22)  # luggage floor and rear wall belong to the lining
    o['liner_extra'] = sub(br, inner)
    o['bump_r'] = Node(
        'bump_r',
        'Rear bumper',
        info='bumper_r',
        view=[150, 16, 142, 16],
        ch=[
            Node('br_skin', 'Rear bumper skin', solid(sub(br, iR), 0.0022), off=(-0.34, 0, 0.02), info='bumper_skin'),
            Node(
                'br_diff',
                'Diffuser',
                solid(sub(br, ~iR & ~inner), 0.002) + take(q, np.isin(c, refl), {'Tail light': 'red_lens'}),
                off=(-0.20, 0, -0.12),
                info='diffuser',
            ),
        ],
    )
    # fenders with the side camera housing
    fe = shell_mesh(st, 'fender', 1)
    q2 = R[B + 'Mirrors']
    c2 = comps(q2)
    l2, h2, m2, n2 = box_sel(q2, c2, '')
    cam = take(q2, np.isin(c2, [i for i in range(len(n2)) if h2[i, 0] < -1.0]))
    o['fender'] = Node('fend_l', 'Left front fender', solid(fe) + cam, info='fender')
    # body side
    sd = shell_mesh(st, 'side', 1)
    hg = shell_mesh(st, 'hinge', 1)
    q = R[B + 'Left']
    c = comps(q)
    lo, hi, mm, nt = box_sel(q, c, '')
    seal = [i for i in range(len(nt)) if hi[i, 0] - lo[i, 0] > 1.6]
    o['side'] = Node(
        'side_l',
        'Left body side',
        info='side_frame',
        ch=[
            Node('sd_skin_l', 'Left body side panel', solid(sd, 0.0018), info='side_panel'),
            Node('sd_hinge_l', 'Door hinges and strikers', hg, off=(0, 0.16, 0), info='door_hinge'),
            Node('sd_seal_l', 'Door seals', solid(take(q, np.isin(c, seal), {'Charcoal': 'rubber'})), off=(0, 0.30, 0), info='door_seal'),
        ],
    )

    # doors
    def door(front):
        cx = (lo[:, 0] + hi[:, 0]) / 2
        mine = np.array([i for i in range(len(nt)) if i not in seal and (cx[i] < 0.20) == front and lo[i, 0] > -1.10])
        tr = np.isin(c, mine)
        P = -q['V'][q['T']].mean(1)[:, 1]
        glass = mats(q, 'Smoked glass')
        red = mats(q, 'Ultra Red')
        small = nt[c] < 170
        han = small & mats(q, 'Piano black') & (P > 0.84)
        card = ~glass & ~red & ~han
        lat = card & small & (P > 0.765) & (cx[c] > (0.05 if front else 0.9))
        f = 'f' if front else 'r'
        N_ = 'front' if front else 'rear'
        ii = lambda s: 'd%s_%s_l' % (f, s)
        n = Node(
            'd%s_l' % f,
            'Left %s door' % N_,
            info='door',
            view=[60, 16, 40, 16],
            ch=[
                Node(ii('skin'), 'Door skin and frame', solid(take(q, tr & red), 0.0014), off=(0, 0.34, 0), info='door_skin'),
                Node(ii('handle'), 'Door handle', take(q, tr & han), off=(0, 0.56, 0), info='door_handle'),
                Node(ii('glass'), 'Side window', solid(take(q, tr & glass), 0.0038), off=(0, 0.16, 0.34), info='side_glass'),
                Node(
                    ii('latch'),
                    'Door latch',
                    take(q, tr & lat, {'Charcoal': 'steel'}),
                    off=(-0.16 if front else -0.16, 0.16, 0),
                    info='latch',
                ),
                Node(ii('card'), 'Door trim and armrest', solid(take(q, tr & card & ~lat), 0.002), off=(0, -0.30, 0), info='door_trim'),
            ],
        )
        if front:
            cap = mats(q2, 'Ultra Red')
            body = np.isin(c2, [i for i in range(len(n2)) if n2[i] > 400]) & ~cap
            gl = np.isin(c2, [i for i in range(len(n2)) if n2[i] < 100 and lo2[i, 0] > -0.9])
            n.add(
                Node(
                    'mir_l',
                    'Left mirror',
                    info='mirror',
                    off=(0.12, 0.30, 0.10),
                    view=[50, 12, 50, 12],
                    ch=[
                        Node('mir_cap_l', 'Mirror cap', solid(take(q2, cap)), off=(0.12, 0.06, 0.03), info='mirror_cap'),
                        Node('mir_body_l', 'Mirror housing and arm', solid(take(q2, body)), info='mirror_body'),
                        Node('mir_gls_l', 'Mirror glass', solid(take(q2, gl), 0.002), off=(-0.12, 0, 0), info='mirror_glass'),
                    ],
                )
            )
        return n

    lo2 = l2
    o['door_f'] = door(True)
    o['door_r'] = door(False)
    # glass
    q = R[B + 'Canopy']
    c = comps(q)
    lo, hi, mm, nt = box_sel(q, c, '')
    cx = (lo[:, 0] + hi[:, 0]) / 2
    pick = lambda f: np.isin(c, [i for i in range(len(nt)) if f(i)])
    wip = pick(lambda i: mm[i] == 'Piano black' and hi[i, 0] < -1.0)
    q3 = R[B + 'Left']
    c3 = comps(q3)
    l3, h3, m3, n3 = box_sel(q3, c3, '')
    w3 = np.isin(c3, [i for i in range(len(n3)) if l3[i, 0] < -1.10])
    ring = pick(lambda i: mm[i] == 'Piano black' and hi[i, 0] > -1.0)
    P = q['V'][q['T']].mean(1)
    o['ws'] = Node('ws', 'Windshield', solid(take(q, pick(lambda i: mm[i] == 'Smoked glass' and cx[i] < 0)), 0.0048), info='windscreen')
    o['roof'] = Node('roofg', 'Glass roof', solid(take(q, pick(lambda i: mm[i] == 'Solar glass')), 0.0048), info='glass_roof')
    o['rg'] = Node(
        'rearg',
        'Rear window',
        solid(take(q, pick(lambda i: mm[i] == 'Smoked glass' and cx[i] > 0), {'Smoked glass': 'glass_dark'}), 0.0045)
        + take(q, pick(lambda i: mm[i] == 'Bright chrome' and cx[i] > 1)),
        info='rear_window',
    )
    o['ring'] = Node('ring', 'Window seals and trim', solid(take(q, ring), 0.003), info='window_trim')
    o['mirror_in'] = take(q, pick(lambda i: mm[i] == 'Bright chrome' and cx[i] < 0))
    o['wipers'] = Node(
        'wipers',
        'Windshield wipers',
        take(q, wip, {'Piano black': 'plastic_black'}) + take(q3, w3, {'Piano black': 'plastic_black'}),
        info='wipers',
    )
    # headlights
    q = R[B + 'Lamps']
    c = comps(q)
    lo, hi, mm, nt = box_sel(q, c, '')
    L = q['V'][q['T']].mean(1)[:, 1] < 0
    nn = nt[c]
    led = mats(q, 'LED array')
    chm = mats(q, 'Bright chrome')
    len_ = mats(q, 'Optical lens')
    drl = led & (np.isin(nn, (128, 51)) | (nn > 400))
    prj = (led | chm) & ~drl
    o['head'] = Node(
        'head_l',
        'Left headlight',
        info='headlamp',
        ch=[
            Node('hl_lens_l', 'Clear outer lens', solid(take(q, L & len_), 0.0026), off=(0.26, 0.06, 0.02), info='lamp_lens'),
            Node('hl_drl_l', 'Daytime running light', solid(take(q, L & drl), 0.002), off=(0.15, 0.04, 0.01), info='drl'),
            Node('hl_mod_l', 'LED projector modules', solid(take(q, L & prj), 0.0015), off=(0.07, 0.02, 0), info='projector'),
            Node('hl_house_l', 'Lamp housing', solid(take(q, L & mats(q, 'Piano black')), 0.002), info='lamp_house'),
        ],
    )
    # taillights
    q = R[B + 'Tail']
    c = comps(q)
    lo, hi, mm, nt = box_sel(q, c, '')
    L = (hi[:, 1] < 0)[c] & (lo[:, 2] > 0.5)[c]
    len_ = mats(q, 'Optical lens')
    lit = mats(q, 'Tail light')
    cor = np.isin(c, [i for i in range(len(nt)) if hi[i, 1] < -0.70 and nt[i] in (204, 300)])
    o['tail'] = Node(
        'tail_l',
        'Left taillight',
        info='tail',
        view=[160, 14, 156, 14],
        ch=[
            Node('tl_led_l', 'Light guide', solid(take(q, L & lit & ~cor), 0.002), off=(-0.16, 0.02, 0.02), info='tail_led'),
            Node('tl_house_l', 'Taillight housing', solid(take(q, L & ~lit & ~len_ & ~cor), 0.002), info='tail_house'),
        ],
    )
    o['corner'] = solid(take(q, L & cor), 0.002)
    o['belt_up'] = solid(shell_mesh(st, 'belt_up', 1), 0.002)
    o['clip'] = solid(shell_mesh(st, 'clip'), 0.0015)
    o['seat_btn'] = solid(shell_mesh(st, 'seat_btn', 1), 0.001)
    o['liner'] = shell_mesh(st, 'liner') + o['liner_extra']
    o['sillrail'] = shell_mesh(st, 'sillrail')
    return o


def cabin():
    o = {}
    MP = {'Soft touch': 'leather_dark'}
    CP = {'Soft touch': 'carpet', 'Charcoal': 'carpet', 'Graphite': 'carpet'}
    t = tab(C + 'Lining', 34)
    qL, g = t['q'], t['g']
    lo, hi, ce = t['lo'], t['hi'], t['cen']
    G = np.full(len(ce), 'head', object)
    ay = np.maximum(np.abs(lo[:, 1]), np.abs(hi[:, 1]))
    G[(hi[:, 0] < -0.50) & (lo[:, 2] > 0.55) & (hi[:, 2] < 0.95)] = 'dash'
    G[(hi[:, 0] < -1.05) & (ay > 0.5) & (hi[:, 2] < 0.95)] = 'dash'
    G[(ay < 0.20) & (hi[:, 2] < 0.72)] = 'cons'
    G[(hi[:, 2] < 0.67) & (ay > 0.20)] = 'floor'
    G[(hi[:, 0] < -0.86) & (hi[:, 2] < 0.66)] = 'pedal'
    G[(lo[:, 0] > 0.70) & (lo[:, 0] > 1.2) & (hi[:, 2] < 1.16)] = 'shelf'
    G[(ay < 0.12) & (lo[:, 2] > 1.15) & (hi[:, 0] < -0.30)] = 'mir'
    big = np.argmax(t['A'])
    G[big] = 'floor'
    tk = lambda n, mp: take(qL, (G == n)[g], mp)
    S = lambda name: R[C + name]

    def seat(name, side):
        q = S(name)
        c = comps(q)
        lo, hi, mm, nt = box_sel(q, c, '')
        por = mm == 'Porcelain upholstery'
        cz = (lo[:, 2] + hi[:, 2]) / 2
        cx = (lo[:, 0] + hi[:, 0]) / 2
        wide = (hi[:, 0] - lo[:, 0]) > 1.0
        belt = (mm == 'Soft touch') & (hi[:, 2] > 0.85) & (hi[:, 0] - lo[:, 0] < 0.3) & ~wide
        k = lambda f: np.isin(c, [i for i in range(len(nt)) if f(i)])
        return dict(
            q=q,
            cush=k(lambda i: por[i] and hi[i, 2] < 0.60),
            back=k(lambda i: por[i] and 0.60 < hi[i, 2] < 1.10),
            head=k(lambda i: por[i] and hi[i, 2] >= 1.10),
            wide=k(lambda i: wide[i]),
            belt=k(lambda i: belt[i]),
            rest=k(lambda i: not por[i] and not wide[i] and not belt[i]),
        )

    s = seat('Front', 1)
    q1 = s['q']
    ST = {'Soft touch': 'plastic_black', 'Ultra Red': 'led_red'}
    chair = Node(
        'seat_l',
        'Left front seat',
        info='front_seat',
        view=[40, 14, 36, 14],
        ch=[
            Node('st_cush_l', 'Seat cushion', solid(take(q1, s['cush']), 0.004), off=(0.16, 0, 0.18), info='cushion'),
            Node('st_back_l', 'Backrest', solid(take(q1, s['back']), 0.004), off=(-0.06, 0, 0.16), info='backrest'),
            Node('st_head_l', 'Headrest', solid(take(q1, s['head']), 0.003), off=(-0.06, 0, 0.42), info='headrest'),
            Node('st_base_l', 'Seat base and controls', solid(take(q1, s['rest'], ST), 0.003), info='seat_frame'),
        ],
    )
    o['chair'] = chair
    o['belts'] = solid(take(q1, s['belt'], {'Soft touch': 'plastic_black'}), 0.0015)
    o['wide'] = take(q1, s['wide'], CP)
    r = seat('Rear', 0)
    qr = r['q']
    o['rear'] = Node(
        'bench',
        'Rear seats',
        info='rear_seats',
        view=[30, 18, 30, 18],
        ch=[
            Node('rs_cush', 'Bench cushion', solid(take(qr, r['cush']), 0.004), off=(0.20, 0, 0.10), info='cushion'),
            Node('rs_back', 'Backrest', solid(take(qr, r['back']), 0.004), off=(0, 0, 0.16), info='backrest'),
            Node('rs_head', 'Headrests', solid(take(qr, r['head']), 0.003), off=(0, 0, 0.40), info='headrest'),
            Node(
                'rs_belt',
                'Belts and buckles',
                solid(take(qr, r['rest'] | r['belt'] | r['wide'], ST), 0.002),
                off=(-0.18, 0, 0),
                info='buckles',
            ),
        ],
    )
    q = S('Steering')
    c = comps(q)
    lo, hi, mm, nt = box_sel(q, c, '')
    w = nt[c]
    rimw = w > 2000
    col = (lo[:, 0] < -0.70)[c]
    o['steer'] = Node(
        'steer',
        'Steering wheel',
        info='steering',
        view=[150, 22, 150, 18],
        ch=[
            Node(
                'sw_wheel', 'Steering wheel', solid(take(q, rimw, {'Charcoal': 'leather_dark'}), 0.003), off=(-0.18, 0, 0.06), info='sw_rim'
            ),
            Node('sw_keys', 'Thumb controls', solid(take(q, ~rimw & ~col), 0.001), off=(-0.34, 0, 0.12), info='sw_spokes'),
            Node('sw_col', 'Steering column', solid(take(q, col, {'Charcoal': 'steel_dark'}), 0.002), info='column'),
        ],
    )
    q = S('Display')
    o['disp'] = Node('disp', 'Center display', solid(take(q, np.ones(len(q['T']), bool)), 0.002), info='display')
    q = S('Console')
    o['cons'] = Node(
        'cons',
        'Center console',
        solid(tk('cons', MP), 0.003) + solid(take(q, np.ones(len(q['T']), bool), {'Piano black': 'gloss_black'}), 0.002),
        info='console',
    )
    o['dash'] = Node('dash', 'Dashboard', solid(tk('dash', MP), 0.003), info='dashboard')
    o['floor'] = Node('carpet', 'Floor carpet', solid(tk('floor', CP) + o['wide'], 0.006, 'felt'), info='carpet')
    o['head'] = Node('trim', 'Roof lining and pillar covers', solid(tk('head', CP), 0.003, 'felt'), info='pillar_trim')
    o['shelf'] = tk('shelf', CP)
    o['pedal'] = Node('pedals', 'Pedals', solid(tk('pedal', {'Charcoal': 'steel_dark', 'Soft touch': 'steel_dark'}), 0.003), info='pedals')
    o['mir'] = tk('mir', MP)
    return o


def frunk():
    q = R['Front trunk and thermal system  /  Tub']
    return solid(take(q, np.ones(len(q['T']), bool), {'Charcoal': 'carpet'}), 0.003, 'plastic_black')


def rim(front):
    """rim centred on its wheel, for the left side"""
    k = 'fl' if front else 'rl'
    q = R[W[k] + 'Rim']
    r = take(q, np.ones(len(q['T']), bool), {'Graphite': 'rim_dark', 'Black oxide': 'rim_dark', 'Piano black': 'gloss_black'})
    ax = np.array([(1.483 if front else -1.392) - DX, 0, 0.345])
    P = r.V - ax
    far = np.hypot(P[:, 0], P[:, 2]) > 0.30
    keep = ~far[r.T].any(1)
    r = (
        M(r.V - [ax[0], 0, ax[2]], r.N, r.T[keep], 0)
        if False
        else (lambda z: (setattr(z, 'm', r.m), z)[1])(M(r.V - [ax[0], 0, ax[2]], r.N, r.T[keep], 0))
    )
    q = R[W[k] + 'Bolts']
    b = take(q, np.ones(len(q['T']), bool))
    b.V = b.V - [ax[0], 0, ax[2]]
    return solid(r, 0.0025, 'rim_dark'), b
