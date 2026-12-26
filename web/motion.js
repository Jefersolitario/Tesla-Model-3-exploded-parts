// How the parts move. Every body gets a pose (a turn and a shift) from a few numbers: how far each wheel, motor and pump has turned,
// where the steering rack is, how high each wheel stands. Joints, arms and shafts follow from the geometry, so nothing is keyframed.
// The uprights come from web/motion.json, where model/linkage.py solved the suspension for every rack travel and wheel height.
//
// A pose is [qx, qy, qz, qw, tx, ty, tz]: point p goes to q(p) + t. Metres; x forward, y left, z up.

const sin = Math.sin, cos = Math.cos, TAU = 2 * Math.PI;
export const I = [0, 0, 0, 1, 0, 0, 0];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2], sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]], add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]], len = (a) => Math.hypot(a[0], a[1], a[2]), mul = (a, k) => [a[0] * k, a[1] * k, a[2] * k], unit = (a) => mul(a, 1 / len(a));
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const turnV = (q, v) => { const c = cross(q, v), u = [c[0] + q[3] * v[0], c[1] + q[3] * v[1], c[2] + q[3] * v[2]], w = cross(q, u); return [v[0] + 2 * w[0], v[1] + 2 * w[1], v[2] + 2 * w[2]]; };
const qmul = (a, b) => [a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0], a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]];
const about = (q, from, to) => { const r = turnV(q, from); return [q[0], q[1], q[2], q[3], to[0] - r[0], to[1] - r[1], to[2] - r[2]]; };       // turn q that carries point `from` to `to`
const axisQ = (u, a) => { const s = sin(a / 2); return [u[0] * s, u[1] * s, u[2] * s, cos(a / 2)]; };
const vecQ = (r) => { const a = len(r); return a < 1e-9 ? [r[0] / 2, r[1] / 2, r[2] / 2, 1] : axisQ(mul(r, 1 / a), a); };
const swing = (a, b) => { const c = cross(a, b), w = 1 + dot(a, b), n = Math.hypot(...c, w); return [c[0] / n, c[1] / n, c[2] / n, w / n]; };       // the shortest turn from one direction to another
export const spin = (u, a, c) => about(axisQ(u, a), c, c);                       // turn by a round an axis through c
export const at = (T, p) => add(turnV(T, p), [T[4], T[5], T[6]]);
export const then = (A, B) => { const q = qmul(A, B), t = at(A, [B[4], B[5], B[6]]); return [q[0], q[1], q[2], q[3], t[0], t[1], t[2]]; };       // first B, then A
const rod = (a0, b0, a1, b1) => about(swing(unit(sub(b0, a0)), unit(sub(b1, a1))), a0, a1);                                                   // a link that joins two points
const half = (a, b) => { const s = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0 ? -1 : 1, q = [0, 1, 2, 3].map(k => a[k] + s * b[k]), n = Math.hypot(...q); return q.map(x => x / n); };
const flip = (T) => [-T[0], T[1], -T[2], T[3], T[4], -T[5], T[6]];                // the same motion on the other side of the car
const Y = [0, 1, 0];

export class Motion {
  constructor(assembly, table, spins, axles = [], diff = [0, 0]) {
    this.a = assembly; this.t = table; this.diff = diff; const v = (o) => o; this.F = v(table.F); this.R = v(table.R);
    this.n = assembly.e.leaves.length; this.pose = Array(this.n).fill(I); this.bend = new Map(); this.rules = []; this.free = [];
    const own = Array(this.n).fill(false), id = (s) => assembly.id(s), leaves = (names) => names.flatMap(s => { const i = id(s); return i < 0 ? [] : assembly.under[i]; });
    this.bodies = {};
    const body = (key, ...names) => { const L = leaves(names).filter(k => !own[k]); L.forEach(k => { own[k] = true; }); this.bodies[key] = (this.bodies[key] || []).concat(L); };
    for (const s of ['l', 'r']) {
      const f = 'f' + s, r = 'r' + s;
      for (const w of [f, r]) {
        body('ballsin_' + w, 'bearing_b1_' + w, 'bearing_b2_' + w, 'bearing_c1_' + w, 'bearing_c2_' + w); body('wheel_' + w, 'tyre_' + w, 'rim_' + w, 'lugs_' + w, 'disc_' + w, 'hub_' + w, 'bearing_inn_' + w, 'bearing_enc_' + w);
        body('up_' + w, 'caliper_' + w, 'pads_' + w, 'bearing_' + w);
        const x = w[0]; body('cup_' + w, `sh_${x}_cup_${s}`, `sh_${x}_clip_${s}`); body('shaft_' + w, `sh_${x}_spi_${s}`, `sh_${x}_rol_${s}`, `sh_${x}_bar_${s}`, `sh_${x}_inn_${s}`); body('cage_' + w, `sh_${x}_cage_${s}`, `sh_${x}_ball_${s}`); body('wheel_' + w, `sh_${x}_out_${s}`, `sh_${x}_nut_${s}`);
        body('bootin_' + w, `sh_${x}_bi_${s}`); body('bootout_' + w, `sh_${x}_bo_${s}`); body('clamps_' + w, `sh_${x}_ci_${s}`);
      }
      body('up_' + f, 'fs_knuckle_' + s, 'fs_tie_ball_' + s, 'fs_tie_top_' + s); body('arm_' + f, 'fs_upper_' + s); body('lat_' + f, s === 'l' ? 'fs_lat_l' : 'fs_rat_r'); body('ten_' + f, 'fs_ten_' + s); body('tie_' + f, 'fs_tie_' + s);
      body('spring_' + f, 'fs_spring_' + s); body('dtop_' + f, 'fs_dmp_mt_' + s, 'fs_dmp_bump_' + s, 'fs_dmp_rod_' + s, 'fs_dmp_pis_' + s); body('dlow_' + f, 'fs_coil_' + s);
      body('up_' + r, 'rs_knuckle_' + s, 'rs_kb_' + s); body('uf_' + r, 'rs_uf_' + s); body('ur_' + r, 'rs_ur_' + s); body('lf_' + r, s === 'l' ? 'rs_lf_l' : 'rs_rf_r'); body('toe_' + r, 'rs_toe_' + s); body('sl_' + r, 'rs_sl_' + s); body('spring_' + r, 'rs_spring_' + s);
      body('dtop_' + r, 'rs_dmp_mt_' + s, 'rs_dmp_bump_' + s, 'rs_dmp_rod_' + s, 'rs_dmp_pis_' + s, 'rs_dmp_dust_' + s); body('dlow_' + r, 'rs_damper_' + s);
    }
    for (const [u, x, far] of [['dur', 'r', 'r'], ['duf', 'f', 'l']]) { for (const s of ['l', 'r']) body('side_' + x + s, `${u}_sg${s}`, ...(s === far ? [u + '_far'] : [])); body('spider1_' + x, u + '_sp1'); body('spider2_' + x, u + '_sp2'); }
    body('bar', 'rk_bar'); body('pin', 'rk_pin'); body('nut', 'rk_nut'); body('balls', 'rk_bal'); body('small', 'rk_sm'); body('bootl', 'rk_bl'); body('bootr', 'rk_br'); body('column', 'sw_wheel', 'sw_keys', 'sw_air', 'sw_in'); for (const k of ['x1', 'mid', 'x2', 'cy', 'x3', 'out']) body(k, 'sw_' + k);
    // everything else that turns about a shaft of its own: motors, gears, pumps (the list comes from the model)
    this.spins = spins.map(([s, x, z, r, ox, oz, or, only]) => ({ L: leaves([s]).filter(k => only || !own[k]), x, z, r, ox, oz, or, only, on: s.startsWith('dur') ? 'rear' : s.startsWith('duf') ? 'front' : s.startsWith('th_') ? 'comp' : 'epb' })).filter(q => q.L.length);
    this.spins.forEach(q => q.L.forEach(k => { own[k] = true; }));
    this.axles = axles.map(([names, c, u, on]) => ({ L: leaves(names), c, u, on })); this.axles.forEach(q => q.L.forEach(k => { own[k] = true; }));
    for (const f of ['top', 'mid', 'low']) body('flap_' + f, 'hv_f_' + f);
    this.moves = own;
    this.s = { rack: 0, h: { fl: 0, fr: 0, rl: 0, rr: 0 }, turn: { fl: 0, fr: 0, rl: 0, rr: 0 }, rear: 0, front: 0, comp: 0, epb: 0, fan: 0, blower: 0, drive: 0, battery: 0, vents: 0, floor: 0 };
    this.solve();
  }
  /* the upright at a rack travel and wheel height: straight lines between the solved positions */
  upright(axle, rack, h) {
    const t = this.t, pick = (list, x) => { const n = list.length, u = Math.min(n - 1.000001, Math.max(0, (x - list[0]) / (list[n - 1] - list[0]) * (n - 1))), i = Math.floor(u); return [i, u - i]; };
    const [j, v] = pick(t.heights, h), mix = (a, b, k) => a.map((x, q) => x + (b[q] - x) * k); let q;
    if (axle === 'f') { const [i, u] = pick(t.racks, rack); q = mix(mix(t.front[i][j], t.front[i][j + 1], v), mix(t.front[i + 1][j], t.front[i + 1][j + 1], v), u); } else q = mix(t.rear[j], t.rear[j + 1], v);
    const c = t.hub[axle === 'f' ? 0 : 1]; return about(vecQ(q), c, [c[0] + q[3], c[1] + q[4], c[2] + q[5]]);
  }
  put(key, T, side) { const P = side === 'r' ? flip(T) : T; for (const k of this.bodies[key]) this.pose[k] = P; }
  /* a part held at both ends: near plane n.p = d it follows A, one length further B */
  span(key, A, B, n, d, side) { const m = side === 'r' ? [n[0], -n[1], n[2]] : n, P = side === 'r' ? flip(A) : A, Q = side === 'r' ? flip(B) : B; for (const k of this.bodies[key]) { this.pose[k] = P; this.bend.set(k, [Q, m, d]); } }
  solve() {
    const { F, R, s, t } = this, AX = t.hub[0][0];
    for (const side of ['l', 'r']) {
      const sg = side === 'l' ? 1 : -1;
      { // ---- front: worked out as a left wheel, then mirrored
        const w = 'f' + side, y = sg * s.rack, up = this.upright('f', y, s.h[w]), c = [AX, 0, t.hub[0][2]], hub = then(up, spin(Y, s.turn[w], c)), ra = add(F.RA, [0, y, 0]);
        this.put('up_' + w, up, side); this.put('wheel_' + w, hub, side); this.put('ballsin_' + w, then(up, spin(Y, s.turn[w] * .42746, c)), side);
        const u1 = at(up, F.UBJ), a = Math.atan2(u1[2] - F.P1[2], u1[1] - F.P1[1]) - Math.atan2(F.UBJ[2] - F.P1[2], F.UBJ[1] - F.P1[1]); this.put('arm_' + w, spin([1, 0, 0], a, F.P1), side);
        const lat = rod(F.LI, F.LO, F.LI, at(up, F.LO)), tie = rod(F.RA, F.TB, ra, at(up, F.TB)); this.put('lat_' + w, lat, side); this.put('ten_' + w, rod(F.TI, F.TO, F.TI, at(up, F.TO)), side); this.put('tie_' + w, tie, side);
        this.damper(w, F.FL, F.TM, at(lat, F.FL), .335, .175, side); this.shaft(w, 0, .348, up, hub, side);
        this.span(side === 'l' ? 'bootl' : 'bootr', I, tie, [0, 1 / .072, 0], .334 / .072, side);
      }
      { // ---- rear
        const w = 'r' + side, up = this.upright('r', 0, s.h[w]), c = [-AX, 0, t.hub[1][2]], hub = then(up, spin(Y, s.turn[w], c)); this.put('up_' + w, up, side); this.put('wheel_' + w, hub, side); this.put('ballsin_' + w, then(up, spin(Y, s.turn[w] * .42746, c)), side);
        for (const [k, i, o] of [['uf', 'UFI', 'UFO'], ['ur', 'URI', 'URO'], ['lf', 'LFI', 'LFO'], ['toe', 'TOI', 'TOO'], ['sl', 'SLI', 'SLO']]) this.put(k + '_' + w, rod(R[i], R[o], R[i], at(up, R[o])), side);
        const sl = rod(R.SLI, R.SLO, R.SLI, at(up, R.SLO)); this.damper(w, R.DL, R.DT, at(up, R.DL), .215, .25, side, sl); this.shaft(w, 1, .318, up, hub, side);
      }
    }
    // ---- differentials: each side gear turns with its wheel, the case at their mean, and the spider gears make up the difference by rolling on their pin
    for (const [x, X, z] of [['f', AX, .348], ['r', -AX, .318]]) {
      const [y, teeth] = this.diff, c = [X, 0, z], C = [X, x === 'f' ? -y : y, z], l = s.turn[x + 'l'], r = s.turn[x + 'r'], T = spin(Y, (l + r) / 2, c), roll = (l - r) / 2 * teeth;
      this.put(`side_${x}l`, spin(Y, l, c)); this.put(`side_${x}r`, spin(Y, r, c)); this.put('spider1_' + x, then(T, spin([0, 0, 1], -roll, C))); this.put('spider2_' + x, then(T, spin([0, 0, 1], roll, C)));
    }
    // ---- steering: rack, pinion, ball nut, belt wheel, steering wheel
    const r = s.rack, X = F.RA[0], Z = F.RA[2], nut = TAU * r / .007, step = TAU / 16, m = ((nut / 2) % step + step) % step, S = t.shaft; this.wheel = TAU * r / t.pin;
    this.put('bar', [0, 0, 0, 1, 0, r, 0]); this.put('pin', spin(S.pd, this.wheel, S.p0)); this.put('nut', spin(Y, nut, [X, 0, Z])); this.put('small', spin(Y, nut * 64 / 26, [1.6315, 0, .3035]));
    { const T = spin(Y, nut - m, [X, 0, Z]); T[5] += .007 * m / TAU; this.put('balls', T); }      // each ball rolls at half the nut's speed; one ball spacing later the picture is the same
    this.column(S);
    // ---- fan, blower and coolant pumps, and the flaps that send the cabin air to the vents or to the floor
    for (const q of this.axles) { const T = spin(q.u, s[q.on], q.c); for (const k of q.L) this.pose[k] = T; }
    this.put('flap_mid', spin(Y, -s.vents * 1.15, [.794, 0, .720])); this.put('flap_low', spin(Y, s.floor * 1.25, [.800, 0, .520]));
    // ---- everything on shafts of its own
    for (const q of this.spins) {
      if (q.only && !this.opened?.has(q.only)) continue;      // the parking brake's gears only turn when they are on stage; otherwise they ride along with the caliper
      const a = s[q.on], T = spin(Y, a * q.r, [q.x, 0, q.z]); if (q.or) { const g = a * q.or, dx = q.x - q.ox, dz = q.z - q.oz; T[4] += cos(g) * dx + sin(g) * dz - dx; T[6] += cos(g) * dz - sin(g) * dx - dz; }
      for (const k of q.L) this.pose[k] = T;
    }
  }
  /* down the steering shaft: each joint's cross stays square to both of its forks, and that alone decides how far the next shaft turns */
  column(S) {
    const angle = (ax, ref, now) => Math.atan2(dot(now, cross(ax, ref)), dot(now, ref)), next = (ax, arm) => unit(cross(ax, arm)), frame = (a, b) => { const c = cross(a, b); return [a, b, c]; };
    const turned = (A, B) => { const m = [0, 1, 2].map(i => [0, 1, 2].map(j => B[0][i] * A[0][j] + B[1][i] * A[1][j] + B[2][i] * A[2][j])), w = Math.sqrt(Math.max(0, 1 + m[0][0] + m[1][1] + m[2][2])) / 2; if (w > .05) return [(m[2][1] - m[1][2]) / 4 / w, (m[0][2] - m[2][0]) / 4 / w, (m[1][0] - m[0][1]) / 4 / w, w];
      const i = m[0][0] > m[1][1] && m[0][0] > m[2][2] ? 0 : m[1][1] > m[2][2] ? 1 : 2, j = (i + 1) % 3, k = (i + 2) % 3, r = Math.sqrt(Math.max(0, 1 + m[i][i] - m[j][j] - m[k][k])), q = [0, 0, 0, (m[k][j] - m[j][k]) / 2 / r]; q[i] = r / 2; q[j] = (m[j][i] + m[i][j]) / 2 / r; q[k] = (m[k][i] + m[i][k]) / 2 / r; return q; };       // the turn from one set of three axes to another
    const u = turnV(axisQ(S.dc, -this.wheel), S.u), v = next(S.b, u), a = angle(S.b, S.v, v), w = turnV(axisQ(S.b, a), S.w), c = next(S.m, w), b = angle(S.m, S.c, c), r = next(S.q, c), d = angle(S.q, S.r, r);
    this.put('column', spin(S.dc, -this.wheel, S.col)); this.put('mid', spin(S.b, a, S.j1)); this.put('cy', spin(S.m, b, S.j2)); this.put('out', spin(S.q, d, S.j3)); this.uneven = ((-d - this.wheel) % TAU + 3 * Math.PI) % TAU - Math.PI;
    this.put('x1', about(turned(frame(S.u, S.v), frame(u, v)), S.j1, S.j1)); this.put('x2', about(turned(frame(S.w, S.c), frame(w, c)), S.j2, S.j2)); this.put('x3', about(turned(frame(S.c, S.r), frame(c, r)), S.j3, S.j3));
  }
  /* lower end moves with the arm, upper end tilts in its rubber mount, the spring stretches in between */
  damper(w, lo, hi, now, from, over, side, seat) {
    const q = swing(unit(sub(lo, hi)), unit(sub(now, hi))), L = about(q, lo, now), U = about(q, hi, hi), u = unit(sub(hi, lo)); (this.springs ||= {})[w] = len(sub(hi, now)) - len(sub(hi, lo)); this.put('dlow_' + w, L, side); this.put('dtop_' + w, U, side);
    if (seat) this.span('spring_' + w, seat, I, [0, 0, 1 / over], from / over, side); else this.span('spring_' + w, L, U, mul(u, 1 / .255), (dot(u, lo) + .215) / .255, side);
  }
  /* half shaft: the outer joint turns with the wheel, the inner one with the gearbox, and the shaft reaches from one to the other */
  shaft(w, axle, z, up, hub, side) {
    const x = axle ? -this.t.hub[0][0] : this.t.hub[0][0], i0 = [x, .268, z], o0 = [x, this.t.joint[axle] - .0465, this.t.hub[axle][2]], L = len(sub(o0, i0)), o1 = at(up, o0), i1 = [x, o1[1] - Math.sqrt(Math.max(0, L * L - (o1[0] - x) ** 2 - (o1[2] - z) ** 2)), z];
    const a = this.s.turn[w], cup = spin(Y, a, [x, 0, z]), d0 = unit(sub(o0, i0)), d1 = unit(sub(o1, i1)), q = qmul(swing(Y, d1), qmul(axisQ(Y, a), swing(d0, Y))), S = about(q, i0, i1);
    this.put('cup_' + w, cup, side); this.put('shaft_' + w, S, side); this.put('cage_' + w, about(half(S, hub), o0, o1), side);       // the balls stay in the plane halfway between the two shafts
    this.span('bootin_' + w, cup, S, [0, 1 / .068, 0], .300 / .068, side); this.span('bootout_' + w, S, hub, [0, 1 / .070, 0], (o0[1] - .104) / .070, side); this.span('clamps_' + w, S, hub, [0, 1 / .01, 0], (o0[1] - .06) / .01, side);
    (this.joints ||= {})[w] = [Math.acos(Math.min(1, dot(d1, turnV(up, Y)))), Math.acos(Math.min(1, dot(d1, Y))), i1[1] - i0[1]];       // both joint angles, and how far the inner one has slid
  }
}
