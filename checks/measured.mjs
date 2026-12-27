// How close are the simulations to the real car? Runs the page's own code against published measurements.
//     node measured.mjs
// The motor's voltage and torque are compared in measured.py, because they need the field solver.
import fs from 'node:fs';
import { Drive, MotorMap, CAR } from '../web/drive.js';

const J = (f) => JSON.parse(fs.readFileSync(new URL(f, import.meta.url)));
const cycles = J('cycles.json'), heat = J('../web/heat.json'), D = Object.create(Drive.prototype);
D.ratio = J('../web/car.json').ratio; D.f = new MotorMap(J('../web/motor.json')); D.g = new MotorMap(J('../web/front.json')); D.kappa = 0;

const rows = [], line = (what, ours, real, unit, source) => { rows.push([what, ours, real, unit, source]); console.log(`${what.padEnd(46)} ${String(ours).padStart(7)}  ${String(real).padStart(9)} ${unit.padEnd(10)} ${typeof real === 'number' ? ((ours / real - 1) * 100).toFixed(1).padStart(6) + ' %' : ''}`); };

/* battery power (W) at speed v (m/s) and acceleration a */
function battery(v, a, car) {
  let [r, f] = D.share(v, a, car); if (v < 2 && r + f < 0) { r *= v / 2; f *= v / 2; }      // the brakes take over just before standstill
  const w = v / car.R * D.ratio; return (v > .02 ? D.draw(D.f, r, w).power : 0) + (Math.abs(f) > .5 ? D.draw(D.g, f, w).power : 0) + car.extra;
}
/* Wh per km over a driving cycle, one speed (km/h) per second */
function cycle(V, car) { let E = 0, s = 0; for (let i = 1; i < V.length; i++) { const v = (V[i] + V[i - 1]) / 7.2; E += battery(v, (V[i] - V[i - 1]) / 3.6, car); s += v; } return E / 3.6 / s; }

console.log('                                               here       real');
// ---- a rear-wheel-drive Model 3 from 2020 on a dynamometer: 1845 kg with driver, 15 C, climate off (Technical University of Munich, WEVJ 15, 268)
const tum = { ...CAR, mass: 1845, drag: .23 * 2.22, air: 1.225, front: null, rear: [420, 211e3] };
for (const [kmh, real] of [[30, 84], [50, 92], [80, 120], [100, 144], [120, 175], [150, 227]]) line(`steady ${kmh} km/h, 2020 rear-wheel drive`, Math.round(battery(kmh / 3.6, 0, tum) / kmh), real, 'Wh/km');
// ---- an all-wheel-drive Long Range from 2022: 1928 kg, 25 C (WEVJ 17, 168)
const lab = { ...CAR, mass: 1928, drag: .23 * 2.22, air: 1.184 };
for (const [name, real, title] of [['udds', 109, 'city cycle'], ['hwfet', 116, 'highway cycle'], ['us06', 152, 'fast cycle']]) line(`${title} (${name.toUpperCase()}), 2022 all-wheel drive`, Math.round(cycle(cycles[name], lab)), real, 'Wh/km');
// ---- full throttle, the car on this page, with the same quarter of a second to build up torque
{ let v = 0, t = 0, a = 0; while (v < 100 / 3.6) { a += (D.most(v) - a) * (1 - Math.exp(-.001 * 4)); v += a * .001; t += .001; } line('0 to 100 km/h, 2024 all-wheel drive', +t.toFixed(1), 4.4, 's'); }
// ---- motor and inverter together: torque (Nm), speed (rpm), measured efficiency (read from the map in WEVJ 15, 268)
const map = [[60, 11500, .97], [40, 13500, .97], [50, 5500, .96], [130, 6000, .96], [90, 5750, .96], [40, 4000, .95], [170, 4700, .95], [60, 3200, .94], [90, 2500, .93], [90, 2100, .92], [85, 1600, .90], [95, 1250, .88], [90, 900, .85], [110, 600, .80]];
let sum = 0; for (const [T, n, real] of map) { const p = D.draw(D.f, T, n * Math.PI / 30), e = p.mech / p.power; sum += (e - real) ** 2; if ([5500, 13500, 1250].includes(n)) line(`rear motor and inverter, ${T} Nm at ${n} rpm`, +(e * 100).toFixed(1), real * 100, '%'); }
console.log(`   all ${map.length} points of that map: off by ${(Math.sqrt(sum / map.length) * 100).toFixed(1)} percentage points (rms)`);
// ---- the heat pump once the car is warm, cabin at 22 C (WEVJ 17, 168: read from its figures; the performance is the authors' estimate)
for (const [out, real, cop] of [[-10, '1.4-1.6', '0.8-1.9'], [-7, '1.0-1.1', '1.1-2.1'], [0, '0.6-0.75', '1.5-3.3']]) {
  const H = heat.jobs.heat, K = heat.keys, i = H.out.findLastIndex((x) => x <= out), u = (out - H.out[i]) / (H.out[i + 1] - H.out[i]) || 0, at = (k, n) => { const r = (t) => { const j = Math.max(0, heat.rpm.findLastIndex((x) => x <= n)), v = Math.min(1, (n - heat.rpm[j]) / (heat.rpm[j + 1] - heat.rpm[j])), q = K.indexOf(k); return H.rows[t][j][q] * (1 - v) + H.rows[t][j + 1][q] * v; }; return r(i) * (1 - u) + (u ? r(i + 1) * u : 0); }, n = H.auto[i] * (1 - u) + (u ? H.auto[i + 1] * u : 0);
  line(`heating at ${out} C outside, electricity`, +(at('w', n) / 1e3).toFixed(2), real, 'kW'); line(`heating at ${out} C outside, heat per electricity`, +(at('qh', n) / at('w', n)).toFixed(1), cop, '');
}
// ---- steering: the linkage at full lock
{ const T = J('../web/motion.json'), turns = 2 * T.travel / T.pin; line('steering wheel, turns from lock to lock', +turns.toFixed(2), 2.14, ''); }
const off = rows.filter((r) => typeof r[2] === 'number').map((r) => Math.abs(r[1] / r[2] - 1)), worst = Math.max(...off); console.log(`largest difference from a measured value: ${(worst * 100).toFixed(1)} %`); process.exitCode = worst > .15 ? 1 : 0;
