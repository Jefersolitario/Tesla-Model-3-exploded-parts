// Are the numbers and the pictures in Play true to each other? Runs the page's own code and checks it against first principles.
import { open } from './browser.mjs';

const { page, errors, close } = await open({ setup: 'window.HOLD = 1; window.SM = 256;' });
let bad = 0;
const ok = (what, value, limit, unit = '') => {
  const good = Math.abs(value) <= limit;
  if (!good) bad++;
  console.log(good ? 'ok  ' : 'FAIL', `${what}: ${value.toPrecision(3)}${unit} (limit ${limit}${unit})`);
};
const ready = (id, view) =>
  page.evaluate(async ([id, view]) => {
    const v = window.viewer, p = v.play;
    v.e.frame = () => {};
    if (p.on) p.stop();
    v.go(v.id(id));
    p.start(null, view);
    for (let i = 0; i < 200 && (p.loading || !(p.V.job ? p.hp : p.V.disc ? p.field : p.V.fdisc ? p.ff : p.drive.f)); i++) await new Promise((r) => setTimeout(r, 50));
    v.snap();
    for (let i = 0; i < 10; i++) v.run(0.02, 0.02);
  }, [id, view]);

// ---- links keep their length, whatever the rack and the wheels do
await ready('fsus_l');
const links = await page.evaluate(() => {
  const m = window.viewer.play.motion, len = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
  const go = (T, p) => { const [x, y, z, w] = T, c = [y * p[2] - z * p[1] + w * p[0], z * p[0] - x * p[2] + w * p[1], x * p[1] - y * p[0] + w * p[2]]; return [p[0] + 2 * (y * c[2] - z * c[1]) + T[4], p[1] + 2 * (z * c[0] - x * c[2]) + T[5], p[2] + 2 * (x * c[1] - y * c[0]) + T[6]]; };
  let worst = 0;
  for (let r = -1; r <= 1; r += 0.04) for (let h = -1; h <= 1; h += 0.1) {
    const s = r * m.t.travel, f = m.upright('f', s, h * 0.06), b = m.upright('r', 0, h * 0.06), F = m.F, R = m.R;
    for (const [i, o] of [['P1', 'UBJ'], ['P2', 'UBJ'], ['LI', 'LO'], ['TI', 'TO'], ['RA', 'TB']]) { const a = i === 'RA' ? [F.RA[0], F.RA[1] + s, F.RA[2]] : F[i]; worst = Math.max(worst, Math.abs(len(a, go(f, F[o])) - len(F[i], F[o]))); }
    for (const [i, o] of [['UFI', 'UFO'], ['URI', 'URO'], ['LFI', 'LFO'], ['TOI', 'TOO'], ['SLI', 'SLO']]) worst = Math.max(worst, Math.abs(len(R[i], go(b, R[o])) - len(R[i], R[o])));
  }
  return worst * 1000;
});
ok('longest error of any suspension or steering link', links, 0.3, ' mm');

// ---- steering
await ready('rack');
const steer = await page.evaluate(() => {
  const p = window.viewer.play, m = p.motion, D = p.drive, out = {};
  m.s.rack = m.t.travel; D.v = 0; D.path(); out.circle = 2 * Math.hypot(1 / D.kappa + 0.798 + 0.12, 2.875);
  let uneven = 0; for (let i = -60; i <= 60; i++) { m.s.rack = (i / 60) * m.t.travel; m.solve(); uneven = Math.max(uneven, Math.abs(m.uneven)); } out.uneven = (uneven * 180) / Math.PI; m.s.rack = 0; m.solve(); return out;
});
ok('turning circle against Tesla’s 11.7 m', steer.circle - 11.7, 0.1, ' m');
ok('unevenness left over by the three joints of the steering shaft', steer.uneven, 1.5, '°');

// ---- the differential: where two teeth touch, both gears must move alike, and the ring gear turns at the mean of the two wheels
await ready('dur_dif', 'bend');
const diff = await page.evaluate(() => {
  const { play: p, id, a } = window.viewer, m = p.motion, s = m.s, [y, teeth] = m.diff, X = -m.t.hub[0][0], C = [X, y, 0.318], n = [0, Math.sin(Math.atan(1 / teeth)), Math.cos(Math.atan(1 / teeth))];
  const turn = (q, v, k = 1) => { const x = q[0] * k, y = q[1] * k, z = q[2] * k, w = q[3], c = [y * v[2] - z * v[1] + w * v[0], z * v[0] - x * v[2] + w * v[1], x * v[1] - y * v[0] + w * v[2]]; return [v[0] + 2 * (y * c[2] - z * c[1]), v[1] + 2 * (z * c[0] - x * c[2]), v[2] + 2 * (x * c[1] - y * c[0])]; };
  const go = (T, q) => turn(T, q).map((v, k) => v + T[4 + k]), back = (T, q) => turn(T, q.map((v, k) => v - T[4 + k]), -1), pose = (name) => m.pose[a.leafOf.get(id(name))].slice();
  const at = (l, r) => { s.turn.rl = l; s.turn.rr = r; s.rear = ((l + r) / 2) * p.drive.ratio; m.solve(); return ['dur_sgl', 'dur_sgr', 'dur_sp1', 'dur_sp2', 'dur_ring'].map(pose); };
  let slide = 0, ring = 0;
  for (let i = 0; i < 40; i++) {
    const l = i * 0.7, r = i * 0.31, d = 1e-4, A = at(l, r), B = at(l + d, r - 0.4 * d);
    for (const [g, sp, dir] of [[0, 2, [0, n[1], n[2]]], [1, 2, [0, -n[1], n[2]]], [0, 3, [0, n[1], -n[2]]], [1, 3, [0, -n[1], -n[2]]]]) {
      const x = go(A[4], C.map((c, k) => c + dir[k] * 0.027)), u = go(B[g], back(A[g], x)), v = go(B[sp], back(A[sp], x)); slide = Math.max(slide, Math.hypot(u[0] - v[0], u[1] - v[1], u[2] - v[2]) / (0.027 * d));
    }
    const q = A[4]; ring = Math.max(ring, Math.abs(Math.sin(Math.atan2(q[1], q[3]) - (l + r) / 4)));
  }
  s.turn.rl = s.turn.rr = s.rear = 0; m.solve(); return { slide, ring };
});
ok('differential: teeth sliding instead of rolling, as a share of their speed', diff.slide * 100, 0.5, ' %');
ok('differential: ring gear against the mean of both wheels', (diff.ring * 360) / Math.PI, 0.05, '°');

// ---- driving: gears, and energy over a whole demo lap
await ready('car', 'inside');
const lap = await page.evaluate(() => {
  const p = window.viewer.play, D = p.drive, s = p.motion.s, C = { m: 1903 * 1.04 };
  D.v = D.a = 0; D.t = 1.5; const r0 = s.rear, w0 = (s.turn.rl + s.turn.rr) / 2; let work = 0, lost = 0, top = 0, gap = 0;
  for (let i = 0; i < 55 * 100; i++) { const v0 = D.v; D.step(0.01, 10); const o = D.out, F = ((o.rear + o.front) * D.ratio / 0.334) * (o.rear + o.front > 0 ? 0.975 : 1 / 0.975), v = (v0 + D.v) / 2; if (!o.brake && D.a) { work += F * v * 0.01; lost += D.resist(v) * v * 0.01; gap += (C.m / 2) * (D.v ** 2 - v0 ** 2); } top = Math.max(top, D.v * 3.6); }
  return { ratio: (s.rear - r0) / ((s.turn.rl + s.turn.rr) / 2 - w0), work, lost, gap, top };
});
ok('motor turns per wheel turn, against 9.04', lap.ratio - 9.04, 0.01);
ok(`energy balance of one lap (${Math.round(lap.top)} km/h at most)`, ((lap.work - lap.lost - lap.gap) / lap.lost) * 100, 6, ' %');

// ---- the rear motor: torque and voltage worked out from the pictures themselves (flux caught by the windings, and the field along them)
await ready('dur', 'b');
const field = await page.evaluate(() => {
  const f = window.viewer.play.field, { nr, nt, r, length, d0 } = f.m, out = [];
  for (const [T, rpm] of [[200, 6000], [340, 3000], [60, 9000], [-150, 5000], [100, 14000], [0, 6000]]) {
    const p = f.point(T, rpm), w = (rpm * 2 * Math.PI) / 60; let ld = 0, lq = 0, vd = 0, vq = 0; const N = 18;
    for (let k = 0; k < N; k++) for (const B of [f.inner, f.outer]) {      // half of the rotor sits in the inner blocks, half in the outer ones
      const th = 0.3 + (k * 20 * Math.PI) / 180 / N; f.solve(th, p.d, p.q, w, B);
      // the field along the bars of each phase, times their length, is the voltage it induces
      const E = [0, 0, 0], A = [0, 0, 0], px = B.stator.px, slot = f.m.slot;
      for (let j = 0; j < 54; j++) { const belt = Math.floor((j % 9) / 3), ph = [0, 2, 1][belt], sg = [1, -1, 1][belt] * (Math.floor(j / 9) % 2 ? -1 : 1);
        for (const R of slot.bars) { const x = ((j * 20) / 3 - B.turn * 20 - f.m.a0) / 60, q = Math.floor(x), c = Math.round((x - q) * (nt - 1)), i = Math.round(((R - r.rm) / (r.rso - r.rm)) * (nr - 1)); const u = (sg * (q % 2 ? -1 : 1)) / 18 / 4; E[ph] += u * px[(i * nt + c) * 4 + 3]; A[ph] += u * px[(i * nt + c) * 4]; } }
      const bars = (length * 6 * 3 * 4) / f.m.paths / 2, v = E.map((e) => -e * bars), l = A.map((a) => a * bars), e = 3 * th + d0; let D = 0, Q = 0; for (let n = 0; n < 3; n++) { const co = (2 / 3) * Math.cos(e - (n * 2 * Math.PI) / 3), si = (2 / 3) * Math.sin(e - (n * 2 * Math.PI) / 3); D += v[n] * co; Q -= v[n] * si; ld += (l[n] * co) / N; lq -= (l[n] * si) / N; } vd += D / N; vq += Q / N;
    }
    out.push({ T: p.torque, flat: p.flat, rpm, tq: 1.5 * 3 * (ld * p.q - lq * p.d), volt: Math.hypot(vd + f.m.rp * p.d, vq + f.m.rp * p.q), table: p.volt, sum: f.i[0] + f.i[1] + f.i[2] });
  }
  return out;
});
for (const q of field) {
  ok(`rear, ${Math.round(q.T)} Nm at ${q.rpm} rpm: torque of the picture against the flat calculation`, q.tq - q.flat, 6, ' Nm');
  ok(`${' '.repeat(4)}voltage of the picture against the number shown, which includes the ends`, ((q.volt - q.table) / Math.max(20, q.table)) * 100, 6, ' %');
}
ok('sum of the three phase currents', field[0].sum, 0.01, ' A');

// ---- both motors in space: past the ends no flux may appear or vanish, and lines that leave the steel must come back to it
const inSpace = (loads) => page.evaluate(async (loads) => {
  const p = window.viewer.play; p.view = 's'; p.apply(); await p.deep();
  const S = p.space, E = S.e, nf = E.angles, nz = E.z.length, nr = E.r.length, b = (z, r, k, c) => S.B[((z * nr + r) * (nf + 1) + k) * 3 + c], out = [];
  for (const [d, q] of loads) {
    S.blend(d, q); let net = 0, all = 0; const add = (x) => { net += x; all += Math.abs(x); }, dp = Math.PI / E.pairs / nf;
    for (let r = 0; r < nr - 1; r++) for (let k = 0; k < nf; k++) { const R = (E.r[r] + E.r[r + 1]) / 2, a = R * (E.r[r + 1] - E.r[r]) * dp, m = (z) => (b(z, r, k, 2) + b(z, r + 1, k, 2) + b(z, r, k + 1, 2) + b(z, r + 1, k + 1, 2)) / 4; add(-m(1) * a); add(m(nz - 1) * a); }
    for (let z = 1; z < nz - 1; z++) { const h = E.z[z + 1] - E.z[z]; for (let k = 0; k < nf; k++) for (const [r, s] of [[0, -1], [nr - 1, 1]]) add((s * (b(z, r, k, 0) + b(z + 1, r, k, 0) + b(z, r, k + 1, 0) + b(z + 1, r, k + 1, 0)) / 4) * E.r[r] * dp * h); for (let r = 0; r < nr - 1; r++) for (const [k, s] of [[0, -1], [nf, 1]]) add((s * (b(z, r, k, 1) + b(z + 1, r, k, 1) + b(z, r + 1, k, 1) + b(z + 1, r + 1, k, 1)) / 4) * (E.r[r + 1] - E.r[r]) * h); }
    S.trace(); let home = 0; const P = S.px.length / S.lines / 4; for (let l = 0; l < S.lines; l++) if (S.px[((l + 1) * P - 1) * 4 + 2] <= 0.0004) home++; out.push([d, q, net / all, home / S.lines]);
  }
  S.now = [NaN, NaN]; return out;
}, loads);
for (const [name, loads] of [['rear', [[0, 0], [-200, 250], [-480, -600]]], ['front', [[12, 0], [48, 220], [84, -400], [144, 620]]]]) {
  if (name === 'front') await ready('duf', 'b');
  for (const [d, q, net, home] of await inSpace(loads)) { ok(`${name}, past the ends, currents ${d} / ${q} A: flux that appears from nowhere`, net * 100, 8, ' %'); ok(`${' '.repeat(4)}lines that do not come back to the steel`, (1 - home) * 100, 25, ' %'); }
}

// ---- the front motor: torque from the picture, and the current that the slipping field drives through its bars
await ready('duf', 'b');
const cage = await page.evaluate(() => {
  const f = window.viewer.play.ff, M = f.m, { nr, r, length } = M, out = [];
  for (const [T, rpm] of [[100, 6000], [200, 3000], [-120, 4000], [40, 10000]]) {
    const p = f.point(T, rpm), S = f.parts.stator, R = f.parts.rotor, N = 24; let ld = 0, lq = 0, flux = 0, across = 0;
    for (let k = 0; k < N; k++) {
      const a = 0.2 + (k * Math.PI) / 3 / N, th = 0.618 * k; f.solve(p.d, p.q, a, th, p.bar);
      const l = [0, 0, 0], at = (P, rad, x, r0, r1, span, flip) => { const s = x / span, q = Math.floor(s), i = Math.round(((rad - r0) / (r1 - r0)) * (nr - 1)), c = (s - q) * (P.nt - 1), j = Math.min(P.nt - 2, Math.floor(c)), u = c - j; return (flip && q % 2 ? -1 : 1) * (P.px[(i * P.nt + j) * 4] * (1 - u) + P.px[(i * P.nt + j + 1) * 4] * u); };
      for (const n of [0, 1]) { const w = M.wire[n], mid = (Math.min(...w.map((x) => x[0])) + Math.max(...w.map((x) => x[0]))) / 2; for (let j = 0; j < M.slots; j++) { const [ph, sg] = M.phase[n][j]; l[ph] += ((sg * M.wires) / 2 / M.paths) * length * at(S, mid, ((j * 6 - M.sa) * Math.PI) / 180, r.rm, r.rso, Math.PI / 2, true); } }
      const e = a - M.axis; for (let n = 0; n < 3; n++) { ld += ((2 / 3) * l[n] * Math.cos(e - (n * 2 * Math.PI) / 3)) / N; lq -= ((2 / 3) * l[n] * Math.sin(e - (n * 2 * Math.PI) / 3)) / N; }
      for (let j = 0; j < M.bars; j++) { const x = (j * 2 * Math.PI) / M.bars, A = at(R, 0.0605, x + Math.PI / M.bars, r.rri, r.rm, Math.PI, false), g = 2 * (x + th) - a; flux += ((2 / M.bars) * A * Math.sin(g)) / N; across += ((2 / M.bars) * A * Math.cos(g)) / N; }
    }
    out.push({ T, rpm, got: p.torque, tq: 1.5 * 2 * (ld * p.q - lq * p.d), bar: p.bar, driven: (p.slip * flux * length) / M.rb, across: across / flux });
  }
  return out;
});
for (const q of cage) {
  ok(`front, ${Math.round(q.got)} Nm at ${q.rpm} rpm: torque of the flat picture against the number shown, which includes the ends`, q.tq - q.got, 6, ' Nm');
  ok(`${' '.repeat(4)}bar current that the slip of the drawn field would drive, against the one shown`, (q.driven / q.bar - 1) * 100, 5, ' %');
}

// ---- the cage: what the bars push into the end ring must flow around in it
const rings = await page.evaluate(() => {
  const M = window.viewer.play.infoF, R = window.viewer.play.rotor, { r, z, j, gap } = M.cage, dr = r[1] - r[0], n = z.length, edge = [gap]; for (let i = 0; i < n; i++) edge.push(2 * z[i] - edge[i]);      // the heights are the middles of layers
  let around = 0, enter = 0; j.forEach((row, i) => row.forEach((q, k) => { around += q[0] * 1e6 * dr * (edge[i + 1] - edge[i]); }));
  // along the shaft, close to the steel: a quarter of the wave holds the current of the bars of half a pole
  for (let k = 0; k < r.length; k++) enter += (j[0][k][2] + (j[0][k][2] - j[1][k][2]) * (z[0] - gap) / (z[1] - z[0])) * 1e6 * r[k] * dr / 2;
  return { around, enter, many: R.many };
});
ok('end ring: current around it against the sum of the bars', (rings.around / rings.many - 1) * 100, 2, ' %');
ok('end ring: current that comes in from the bars against what flows around', (rings.enter / rings.around - 1) * 100, 4, ' %');

// ---- the heat pump: heat out = heat in + work
await ready('thermal', 'heat');
const heat = await page.evaluate(() => {
  const h = window.viewer.play.hp; let worst = 0, cop = [];
  for (const [job, a, b] of [['heat', -20, 15], ['cabin', 20, 45], ['battery', 20, 45]]) for (let t = a; t <= b; t += 2.5) { for (const n of [900, 2500, 5000, 8000]) { const s = h.at(job, t, n); worst = Math.max(worst, Math.abs(s.qh - s.qc - s.w * h.d.motor) / s.qh); } const s = h.at(job, t, h.thermostat(job, t)); if (job === 'heat') cop.push(s.cop); }
  return { worst: worst * 100, falls: cop.every((c, i) => !i || c > cop[i - 1] - 0.3) };
});
ok('heat pump, worst energy balance anywhere on the sliders', heat.worst, 1.5, ' %');
ok('colder outside never makes it more efficient', heat.falls ? 0 : 1, 0);

console.log(bad || errors.length ? `${bad} failed, ${errors.length} page errors` : 'all good');
errors.forEach((e) => console.log('page error:', e));
await close();
process.exit(bad || errors.length ? 1 : 0);
