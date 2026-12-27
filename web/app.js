// Page logic: loading, camera, taps, levels, labels. Rendering lives in engine.js, the part tree in assembly.js.
import * as THREE from 'three';
import { Engine, gunzip } from './engine.js';
import { Assembly } from './assembly.js';
import { INFO, JUMP, TYPICAL } from './parts.js';
import { DOES } from './what.js';
import { Play } from './play.js';

const $ = (i) => document.getElementById(i), rad = Math.PI / 180, clamp = (x, a, b) => Math.min(b, Math.max(a, x));
const canvas = $('view'), calm = matchMedia('(prefers-reduced-motion:reduce)').matches, touch = matchMedia('(pointer:coarse)').matches;
const BYTES = 9921188;                              // size of the geometry file, for the progress bar
const fail = (t) => { $('msg').textContent = t; $('bar').parentNode.hidden = true; };

const NEW = new URL(import.meta.url).search;       // the ?v= of this file: the data is asked for with the same number
async function get(url, onBytes) {
  const r = await fetch(url + NEW); if (!r.ok) throw new Error(url + ' ' + r.status);
  if (!r.body || !onBytes) return new Uint8Array(await r.arrayBuffer());
  const rd = r.body.getReader(), parts = []; let n = 0;
  for (;;) { const { done, value } = await rd.read(); if (done) break; parts.push(value); n += value.length; onBytes(n); }
  const out = new Uint8Array(n); let o = 0; for (const p of parts) { out.set(p, o); o += p.length; } return out;
}
/* geometry ships as gzip, either raw or as base64 text */
function unpack(u8) {
  if (u8[0] === 0x1f && u8[1] === 0x8b) return u8;
  const s = new TextDecoder().decode(u8).trim(), b = atob(s), o = new Uint8Array(b.length); for (let i = 0; i < b.length; i++) o[i] = b.charCodeAt(i); return o;
}

(async () => {
  if (!canvas.getContext || !document.createElement('canvas').getContext('webgl2')) return fail('This page needs WebGL 2, which this browser does not offer. Try a current version of Safari, Chrome, Edge or Firefox.');
  let man, raw, table;
  try {
    const [m, b, t] = await Promise.all([get('car.json'), get(window.CAR_BIN || 'car.bin.txt', (n) => { $('bar').style.width = clamp(n / (window.CAR_BYTES || BYTES) * 92, 0, 92) + '%'; }), get('motion.json')]);
    man = JSON.parse(new TextDecoder().decode(m)); table = JSON.parse(new TextDecoder().decode(t)); raw = await gunzip(unpack(b).buffer);
  } catch (e) { console.error(e); return fail('The parts did not load. Check the connection and reload the page.'); }
  $('msg').textContent = 'Setting up the studio'; $('bar').style.width = '96%'; await new Promise(r => setTimeout(r, 30));
  let e; try { e = new Engine(canvas, { mobile: touch, keep: !!window.KEEP, shadow: window.SM, lost: () => location.reload() }); e.load(man, raw); } catch (x) { console.error(x); return fail('The 3D view could not start on this device.'); }
  start(e, man, table);
})();

function start(e, man, table) {
  const a = new Assembly(e), N = a.n, id = (s) => a.id(s);
  $('count').textContent = `${e.leaves.length} parts to tap, in ${N.filter((n, i) => a.isGroup(i) && i).length} groups. `;
  const textOf = (T, i) => T[N[i].d] || T[N[id(N[i].id.replace('__R', ''))]?.d] || T[N[N[i].p]?.d] || '', title = (i) => i ? N[i].n : 'Model 3';
  const write = (el, T, i) => { el.textContent = textOf(T, i); if (TYPICAL.has(N[i].d)) { const g = document.createElement('span'); g.className = 'tag'; g.textContent = 'Typical design'; el.append(' ', g); } };
  let focus = 0, sel = -1;
  const open = new Float32Array(N.length), show = new Float32Array(N.length).fill(1), hi = new Float32Array(N.length); let openRate = 4;

  /* ------------------------------------------------ camera: orbit around a framed box */
  const cam = e.cam, C = { az: 58, el: 7, d: 9, x: 0, y: 0, z: .6 }, T = { az: 36, el: 9, d: 9, x: 0, y: 0, z: .6 };
  let zoom = 1, pan = [0, 0, 0], rate = 2.4, W = 1, H = 1, safe = { x0: 0, x1: 0, y0: 0, y1: 0, cx: 0, cy: 0, hx: 1, hy: 1 };
  const frameOf = (b, az, el) => {          // distance and centre that fit a box into the free part of the screen
    const ca = Math.cos(az * rad), sa = Math.sin(az * rad), ce = Math.cos(el * rad), se = Math.sin(el * rad);
    const f = [ca * ce, sa * ce, se], r = [-sa, ca, 0], u = [-ca * se, -sa * se, ce], ty = Math.tan(cam.fov * rad / 2) * safe.hy, tx = Math.tan(cam.fov * rad / 2) * W / H * safe.hx;
    let c = [(b[0] + b[3]) / 2, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2], d = 1;
    for (let k = 0; k < 5; k++) {
      const q = []; d = 0;
      for (let i = 0; i < 8; i++) { const p = [(i & 1 ? b[3] : b[0]) - c[0], (i & 2 ? b[4] : b[1]) - c[1], (i & 4 ? b[5] : b[2]) - c[2]]; const X = p[0] * r[0] + p[1] * r[1], Y = p[0] * u[0] + p[1] * u[1] + p[2] * u[2], Z = p[0] * f[0] + p[1] * f[1] + p[2] * f[2]; q.push([X, Y, Z]); d = Math.max(d, Math.abs(X) / tx + Z, Math.abs(Y) / ty + Z); }
      let x0 = 9, x1 = -9, y0 = 9, y1 = -9; for (const [X, Y, Z] of q) { const w = d - Z; x0 = Math.min(x0, X / w); x1 = Math.max(x1, X / w); y0 = Math.min(y0, Y / w); y1 = Math.max(y1, Y / w); }
      const mx = (x0 + x1) / 2 * d, my = (y0 + y1) / 2 * d; for (let j = 0; j < 3; j++) c[j] += r[j] * mx + u[j] * my;
      if (Math.abs(mx) + Math.abs(my) < .002 * d) break;
    }
    return { d, c };
  };
  const goalOpen = new Float32Array(N.length);
  const liftFor = (i) => { if (!i) return 0; const o = goalOpen.slice(); o[i] = 1; const keep = a.up[i]; a.up[i] = 0; const b = a.box(i, o); a.up[i] = keep; return Math.max(0, .07 - b[2] - raise(N[i].p)); };
  const lift = {}, raise = (i) => { let l = 0; for (; i > 0; i = N[i].p) l += (lift[i] || 0) * goalOpen[i]; return l; };      // how far a group and everything it sits in are held above the floor
  const boxGoal = (i) => { const b = a.box(i, goalOpen), l = raise(i); b[2] += l; b[5] += l; return b; };
  function reframe() { const b = play.V ? play.frameBox() : boxGoal(focus), m = i0(focus) ? .93 + .05 * goalOpen[0] : 1.0, f = frameOf(b, T.az, T.el); T.d = f.d * m * (play.V?.close || 1); T.x = f.c[0]; T.y = f.c[1]; T.z = f.c[2]; }
  const i0 = (i) => i === 0;
  /* a group can name its best angle; otherwise try a few and keep the one that shows it largest */
  function bestView(i) {
    const v = N[i].v; if (v) return W < H || v.length < 4 ? { az: v[0], el: v[1] } : { az: v[2], el: v[3] };
    const o = goalOpen.slice(); o[i] = 1; const b = a.box(i, o), c = a.box(i), cx = (c[0] + c[3]) / 2, cy = (c[1] + c[4]) / 2, sx = cx < -1.7 ? -1 : 1, sy = cy < -.25 ? -1 : 1;
    let best = null;
    for (const p of [22, 30, 38, 46, 54, 62]) for (const el of [12, 19, 26]) { const az = (sx > 0 ? p : 180 - p) * sy, f = frameOf(b, az, el), s = f.d * (1 + Math.abs(p - 40) * .0022 + Math.abs(el - 18) * .004); if (!best || s < best.s) best = { s, az, el }; }
    return best;
  }
  const near360 = (x, ref) => { while (x - ref > 180) x -= 360; while (x - ref < -180) x += 360; return x; };

  /* ------------------------------------------------ two small pop-ups: light, about */
  let shown = false;
  const pops = [['rig', 'light'], ['about', 'info']], popUp = () => pops.map(([p]) => $(p)).find(p => !p.hidden);
  const pop = (id) => { hush(); for (const [p, b] of pops) { const on = p === id; $(p).hidden = !on; $(b).setAttribute('aria-expanded', on); } if (shown) labels(); };
  for (const [p, b] of pops) $(b).onclick = () => pop($(p).hidden ? p : null);

  /* ------------------------------------------------ what a part does: a note at the little "i" on its label or beside its name */
  const tip = $('tip'), what = $('what'); let told = -1, asker = null, quiet = false;
  function hush(back) {
    if (!asker) return; const by = asker, i = told; asker = null; told = -1; tip.hidden = true; by.setAttribute('aria-expanded', false);
    if (by !== what && i !== sel) by.parentNode.classList.remove('on'); if (back) by.focus({ preventScroll: true });
  }
  function note(i, by) {
    if (asker === by) return hush(); hush();
    if (popUp()) { pop(null); if (by !== what) by = pool.find(q => !q.hidden && +q.dataset.i === i)?.lastChild; if (!by) return; }      // closing a panel moves the labels
    asker = by; told = i; $('tipn').textContent = title(i); write($('tipt'), DOES, i); by.setAttribute('aria-expanded', true); if (by !== what) by.parentNode.classList.add('on');
    tip.className = ''; tip.hidden = false; const r = by.getBoundingClientRect(), w = tip.offsetWidth, h = tip.offsetHeight, mid = (r.left + r.right) / 2, up = r.top - 14 - h, down = r.bottom + 14;
    let x = clamp(mid - w / 2, 12, W - w - 12), y; const at = by.parentNode.at, bar = document.querySelector('header').getBoundingClientRect().bottom, pr = $('panel').getBoundingClientRect();
    const cost = (y) => y < 8 || y + h > H - 8 ? 99 : (at && at[0] > x - 20 && at[0] < x + w + 20 && at[1] > y - 20 && at[1] < y + h + 20 ? 3 : 0) + (y < bar - 10) + (y + h > pr.top && x < pr.right);      // best is where it hides neither the part nor the buttons
    if (Math.min(cost(up), cost(down)) < 99) { const above = cost(up) <= cost(down); y = above ? up : down; tip.className = above ? 'above' : 'below'; }
    else { x = r.right + 14 + w <= W - 12 ? r.right + 14 : Math.max(12, r.left - 14 - w); y = Math.max(8, Math.min((r.top + r.bottom - h) / 2, H - h - 8)); }
    tip.style.left = x + 'px'; tip.style.top = y + 'px'; tip.style.setProperty('--at', clamp(mid - x, 22, w - 22) + 'px'); tip.focus({ preventScroll: true });
  }
  what.onclick = () => note(sel >= 0 ? sel : focus, what); $('tipx').onclick = () => hush(true);
  addEventListener('pointerdown', (p) => { quiet = !!asker && p.target === canvas; if (asker && !tip.contains(p.target) && !asker.contains(p.target)) hush(); }, true);

  /* ------------------------------------------------ levels */
  function go(i, how = {}) {
    if (popUp()) pop(null); const playing = play.on; if (playing) play.stop(true);
    focus = i; sel = -1; zoom = 1; pan = [0, 0, 0];
    const keep = new Set(a.path(i));
    N.forEach((n, j) => { show[j] = 1; if (n.p >= 0 && keep.has(n.p) && !keep.has(j) && n.p !== i) show[j] = 0; if (a.isGroup(j) && j !== 0 && !keep.has(j)) goalOpen[j] = 0; });
    if (i) { goalOpen[i] = 1; lift[i] = liftFor(i); const v = bestView(i); T.az = near360(v.az, C.az); T.el = v.el; }
    else if (!how.first) { T.az = near360(goalOpen[0] > .3 ? 38 : 36, C.az); T.el = goalOpen[0] > .3 ? 15 : 9; }
    openRate = 3.4; rate = calm ? 60 : 2.6; if (playing && play.kindOf(i)) return play.start(); reframe(); ui();      // while it runs, the next part runs too
  }
  function choose(i) { if (a.isGroup(i)) go(i); else { sel = sel === i ? -1 : i; ui(); } }
  const childAt = (leafNode) => { const p = a.path(leafNode), k = p.indexOf(focus); return k >= 0 && p.length > k + 1 ? p[k + 1] : -1; };

  const inSight = (k, g) => { for (let i = e.leaves[k].node; i >= 0 && i !== g; i = N[i].p) if (N[i].x && N[i].p !== g) return false; return true; };      // not tucked away inside a closed group

  /* ------------------------------------------------ page text */
  function ui() {
    hush(); const i = sel >= 0 ? sel : focus, t = $('trail'), live = play.on && play.V; $('name').textContent = title(i); if (live && sel < 0) play.say(); else write($('text'), INFO, i);
    document.body.classList.toggle('live', !!live);
    $('back').hidden = !focus; $('play').hidden = !play.kindOf(focus);
    t.replaceChildren(); const h = document.createElement('h1'); h.textContent = 'Model 3, taken apart'; 
    if (!focus) t.append(h);
    else { const up = a.path(focus).slice(0, -1), far = up.length > 2; (far ? [0, -1, up[up.length - 1]] : up).forEach((k, q) => { if (q) { const s = document.createElement('span'); s.textContent = '/'; s.setAttribute('aria-hidden', 'true'); t.append(s); } const x = document.createElement(k < 0 ? 'span' : 'button'); x.textContent = k < 0 ? '…' : k ? N[k].n : 'Whole car'; if (k >= 0) x.onclick = () => go(k); t.append(x); }); }
    slider(); chips();
  }
  function slider() { const v = Math.round(goalOpen[focus] * 1000); $('apart').value = v; $('apart').style.setProperty('--p', v / 10 + '%'); }
  let chipKey = '';
  function chips() {
    const L = focus ? a.kids[focus].map(k => [k, N[k].n]) : JUMP.map(([s, n]) => [id(s), n]), key = L.map(x => x[0]).join(), box = $('chips');
    if (key !== chipKey) { chipKey = key; box.replaceChildren(...L.map(([k, n]) => { const b = document.createElement('button'); b.textContent = n; b.dataset.k = k; b.onclick = () => choose(k); return b; })); box.scrollLeft = 0; }
    for (const b of box.children) { const on = +b.dataset.k === sel; b.setAttribute('aria-pressed', on); if (on) { const r = b.offsetLeft - box.offsetLeft; if (r < box.scrollLeft || r + b.offsetWidth > box.scrollLeft + box.clientWidth) box.scrollTo({ left: r - 40, behavior: calm ? 'auto' : 'smooth' }); } }
  }
  $('apart').addEventListener('input', (v) => { goalOpen[focus] = v.target.value / 1000; openRate = 11; v.target.style.setProperty('--p', v.target.value / 10 + '%'); if (!focus && zoom === 1) { const t = goalOpen[0]; T.el = Math.max(T.el, 9 + 6 * t); } rate = 6; reframe(); });
  $('back').onclick = () => go(N[focus].p);
  /* ------------------------------------------------ play: the parts come together and run */
  const play = new Play({ e, a, man, table, id, show, goalOpen, get, unpack, gunzip, $, focus: () => focus, inSight, wide: () => W >= H,
    aim: (az, el) => { T.az = near360(az, C.az); T.el = el; zoom = 1; pan = [0, 0, 0]; openRate = 4.2; rate = calm ? 60 : 2.6; },
    safe: () => safe, arrived: () => ['car', 'dur', 'dur_sta', 'dur_rot', 'dur_dif', 'duf', 'duf_dif', 'thermal', 'cabin', 'hvac', 'th_comp', 'th_man', 'th_oct'].every(s => open[id(s)] < .004),
    dim: (on) => { if (on ? !nightly && !e.dark : nightly) { nightly = on; studio(on); } },
    page: () => { sel = -1; ui(); layout(); }, back: () => { sel = -1; const keep = new Set(a.path(focus)); N.forEach((n, j) => { show[j] = n.p >= 0 && keep.has(n.p) && !keep.has(j) && n.p !== focus ? 0 : 1; }); if (focus) { const v = bestView(focus); T.az = near360(v.az, C.az); T.el = v.el; } else { T.az = near360(goalOpen[0] > .3 ? 38 : 36, C.az); T.el = goalOpen[0] > .3 ? 15 : 9; } openRate = 3.4; rate = calm ? 60 : 2.6; ui(); layout(); } });
  addEventListener('keydown', (k) => {
    if (k.key === 'Escape') { if (asker) hush(true); else if (popUp()) pop(null); else if (sel >= 0) { sel = -1; ui(); } else if (focus) go(N[focus].p); }
    if (document.activeElement !== canvas) return; if (k.key === ' ' && !$('play').hidden) { $('play').click(); k.preventDefault(); } const s = { ArrowLeft: [-8, 0], ArrowRight: [8, 0], ArrowUp: [0, 5], ArrowDown: [0, -5] }[k.key];
    if (s) { T.az += s[0]; T.el = clamp(T.el + s[1], 2, 86); rate = 7; reframe(); k.preventDefault(); } if (k.key === '+' || k.key === '=') zoom = clamp(zoom * .88, .16, 2.6); if (k.key === '-') zoom = clamp(zoom / .88, .16, 2.6);
  });

  /* ------------------------------------------------ light */
  let relit = false; const press = (x, y, on) => { $(x).setAttribute('aria-pressed', on); $(y).setAttribute('aria-pressed', !on); };
  $('turn').addEventListener('input', (v) => { e.rigA = v.target.value * rad; v.target.style.setProperty('--p', (+v.target.value + 180) / 3.6 + '%'); relit = true; });
  let nightly = false; const studio = (night) => { e.studio(night); press('night', 'day', night); relit = true; };      // nightly: a view of Play has turned the lights down
  $('day').onclick = () => { nightly = false; studio(false); }; $('night').onclick = () => { nightly = false; studio(true); };
  let lampGoal = .07; const lamps = (on) => { lampGoal = on ? 1 : .07; press('lon', 'loff', on); }; $('lon').onclick = () => lamps(true); $('loff').onclick = () => lamps(false);
  const dark = () => { const t = document.documentElement.dataset.theme; return t ? t === 'dark' : matchMedia('(prefers-color-scheme:dark)').matches; };
  let themed = null; const followTheme = () => { const d = dark(); if (d !== themed) { themed = d; studio(d); } };
  new MutationObserver(followTheme).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] }); matchMedia('(prefers-color-scheme:dark)').addEventListener('change', followTheme);

  /* ------------------------------------------------ pointer: one finger turns, two zoom and slide, a tap picks */
  const P = new Map(); let moved = 0, downT = 0, pinch = null, vel = [0, 0];
  canvas.addEventListener('pointerdown', (p) => { canvas.setPointerCapture(p.pointerId); P.set(p.pointerId, [p.clientX, p.clientY]); if (P.size === 1) { moved = 0; downT = performance.now(); } vel = [0, 0]; pinch = null; if (popUp()) pop(null); });
  canvas.addEventListener('pointermove', (p) => {
    const q = P.get(p.pointerId); if (!q) return; const dx = p.clientX - q[0], dy = p.clientY - q[1]; q[0] = p.clientX; q[1] = p.clientY;
    if (P.size === 1) { moved += Math.abs(dx) + Math.abs(dy); if (moved < 7) return; if (p.shiftKey || p.buttons === 2 || p.buttons === 4) slide(dx, dy); else { const k = 200 / Math.min(W, H * 1.2); T.az -= dx * k; T.el = clamp(T.el + dy * k * .8, 2, 86); vel = [-dx * k, dy * k * .8]; rate = 14; reframe(); } }
    else if (P.size === 2) { moved = 99; const [u, v] = [...P.values()], d = Math.hypot(u[0] - v[0], u[1] - v[1]), m = [(u[0] + v[0]) / 2, (u[1] + v[1]) / 2]; if (pinch) { zoom = clamp(zoom * pinch.d / d, .16, 2.6); slide(m[0] - pinch.m[0], m[1] - pinch.m[1]); } pinch = { d, m }; rate = 14; }
  });
  function slide(dx, dy) { const k = 2 * Math.tan(cam.fov * rad / 2) * C.d / H, ca = Math.cos(C.az * rad), sa = Math.sin(C.az * rad), se = Math.sin(C.el * rad), ce = Math.cos(C.el * rad); const x = -dx * k, y = dy * k; pan[0] += -sa * x - ca * se * y; pan[1] += ca * x - sa * se * y; pan[2] += ce * y; rate = 14; }
  const up = (p) => { if (!P.delete(p.pointerId)) return; pinch = null; if (P.size === 0) { if (moved < 7 && performance.now() - downT < 600 && p.type === 'pointerup') { if (!quiet) tap(p.clientX, p.clientY); } else if (Math.abs(vel[0]) + Math.abs(vel[1]) > .4 && !calm) { T.az += vel[0] * 5; T.el = clamp(T.el + vel[1] * 4, 2, 86); rate = 5; reframe(); } } };
  canvas.addEventListener('pointerup', up); canvas.addEventListener('pointercancel', up); canvas.addEventListener('contextmenu', (p) => p.preventDefault());
  canvas.addEventListener('wheel', (w) => { w.preventDefault(); zoom = clamp(zoom * Math.exp(clamp(w.deltaY, -120, 120) * .0016), .16, 2.6); rate = 9; }, { passive: false });
  if (!touch) canvas.addEventListener('pointermove', (p) => { if (P.size) return; clearTimeout(up.t); up.t = setTimeout(() => { const h = pick(p.clientX, p.clientY); canvas.style.cursor = h >= 0 ? 'pointer' : 'grab'; }, 60); });

  /* ray against the triangles of every part that is on screen */
  const ro = new THREE.Vector3(), rd = new THREE.Vector3(), inv = new THREE.Matrix4();
  function pick(px, py) {
    inv.multiplyMatrices(cam.projectionMatrix, cam.matrixWorldInverse).invert(); rd.set(px / W * 2 - 1, 1 - py / H * 2, .9).applyMatrix4(inv); ro.setFromMatrixPosition(cam.matrixWorld); rd.sub(ro).normalize();
    let best = 1e9, hit = -1; const A = e.AP;
    e.leaves.forEach((L, k) => {
      if (!e.vis[k] || a.eff[L.node] < .5) return; const i = L.node, T = a.motion.pose[k], b = L.box, back = (x, y, z) => { const q = T, cx = -q[1] * z + q[2] * y + q[3] * x, cy = -q[2] * x + q[0] * z + q[3] * y, cz = -q[0] * y + q[1] * x + q[3] * z; return [x + 2 * (-q[1] * cz + q[2] * cy), y + 2 * (-q[2] * cx + q[0] * cz), z + 2 * (-q[0] * cy + q[1] * cx)]; };      // into the part's own frame, in case it has turned
      const [ox, oy, oz] = back(ro.x - a.off[i * 3] - T[4], ro.y - a.off[i * 3 + 1] - T[5], ro.z - a.off[i * 3 + 2] - T[6]), [dx, dy, dz] = back(rd.x, rd.y, rd.z);
      let t0 = 0, t1 = best; for (const [o, d, lo, hi2] of [[ox, dx, b.min.x, b.max.x], [oy, dy, b.min.y, b.max.y], [oz, dz, b.min.z, b.max.z]]) { let u = (lo - o) / d, v = (hi2 - o) / d; if (u > v) [u, v] = [v, u]; t0 = Math.max(t0, u); t1 = Math.min(t1, v); } if (!(t0 <= t1)) return;
      for (let c = 0; c < 2; c++) { const X = e.IX[c], s = L.r[c][0], n = s + L.r[c][1]; for (let q = s; q < n; q += 3) {
        const i0 = X[q] * 3, i1 = X[q + 1] * 3, i2 = X[q + 2] * 3, ax = A[i0], ay = A[i0 + 1], az = A[i0 + 2], e1x = A[i1] - ax, e1y = A[i1 + 1] - ay, e1z = A[i1 + 2] - az, e2x = A[i2] - ax, e2y = A[i2 + 1] - ay, e2z = A[i2 + 2] - az;
        const hx = dy * e2z - dz * e2y, hy = dz * e2x - dx * e2z, hz = dx * e2y - dy * e2x, det = e1x * hx + e1y * hy + e1z * hz; if (det > -1e-14 && det < 1e-14) continue; const f = 1 / det, sx = ox - ax, sy = oy - ay, sz = oz - az, u = f * (sx * hx + sy * hy + sz * hz); if (u < 0 || u > 1) continue;
        const qx = sy * e1z - sz * e1y, qy = sz * e1x - sx * e1z, qz = sx * e1y - sy * e1x, v = f * (dx * qx + dy * qy + dz * qz); if (v < 0 || u + v > 1) continue; const t = f * (e2x * qx + e2y * qy + e2z * qz); if (t > 1e-4 && t < best) { best = t; hit = i; } } }
    });
    return hit;
  }
  function tap(x, y) {
    let h = pick(x, y); if (h < 0 && touch) for (const [u, v] of [[0, -12], [12, 0], [0, 12], [-12, 0]]) { h = pick(x + u, y + v); if (h >= 0) break; }
    const c = h >= 0 ? childAt(h) : -1; if (c >= 0) choose(c); else if (sel >= 0) { sel = -1; ui(); }
  }

  /* ------------------------------------------------ labels */
  const anchors = N.map(() => null), pool = [], ctx = document.createElement('canvas').getContext('2d'), widths = new Map(), proj = new THREE.Vector3();
  function anchor(i) {                      // a point on the surface near the middle of the part
    if (anchors[i]) return anchors[i]; const b = a.box(i, new Float32Array(N.length)), c = [(b[0] + b[3]) / 2, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2]; let best = 1e9, r = c, n = i;
    for (const k of a.under[i]) { const L = e.leaves[k]; if (N[L.node].x === 2) continue; const st = Math.max(1, ((L.v[1] - L.v[0]) / 300) | 0); for (let v = L.v[0]; v < L.v[1]; v += st) { const d = (e.AP[v * 3] - c[0]) ** 2 + (e.AP[v * 3 + 1] - c[1]) ** 2 + (e.AP[v * 3 + 2] - c[2]) ** 2 * .5; if (d < best) { best = d; r = [e.AP[v * 3], e.AP[v * 3 + 1], e.AP[v * 3 + 2]]; n = L.node; } } }
    return anchors[i] = { p: r, n };
  }
  const width = (s) => { if (!widths.has(s)) { ctx.font = '500 14px Barlow,system-ui,sans-serif'; widths.set(s, Math.ceil(ctx.measureText(s).width) + 41); }      // the name, and room for the i
    return widths.get(s); };
  const MAIN = ['roofg', 'hood', 'df_l', 'bump_f', 'batt', 'dur', 'duf', 'biw', 'cabin', 'wheel_fl', 'fsus_l', 'thermal', 'trunk', 'fend_l', 'bump_r', 'side_l', 'ws', 'frunk', 'rack', 'sub_f', 'head_l', 'comp', 'hv', 'wheel_rl', 'rsus_l', 'boot', 'rearg', 'shaft_f_l', 'port'].map(id);
  const seg = (x0, y0, x1, y1, r) => {        // does a line cross a rectangle
    let a0 = 0, a1 = 1; const d = [x1 - x0, y1 - y0], o = [x0, y0]; for (let k = 0; k < 2; k++) { const lo = r[k] - 3, hi2 = r[k + 2] + 3; if (Math.abs(d[k]) < 1e-6) { if (o[k] < lo || o[k] > hi2) return false; } else { let u = (lo - o[k]) / d[k], v = (hi2 - o[k]) / d[k]; if (u > v) [u, v] = [v, u]; a0 = Math.max(a0, u); a1 = Math.min(a1, v); if (a0 > a1) return false; } } return true;
  };
  const label = (box) => {                    // a name that opens the part, and an i that says what it does
    const el = document.createElement('div'), name = document.createElement('button'), i = document.createElement('button'); name.tabIndex = i.tabIndex = -1; i.className = 'i'; i.append(what.firstElementChild.cloneNode(true));
    name.onclick = () => choose(+el.dataset.i); i.onclick = () => note(+el.dataset.i, i); el.append(name, i); box.append(el); return el;
  };
  /* callouts: every label goes to the free space around the model when there is any, with a line to its part */
  function labels(on = true) {
    const box = $('tags'), wires = $('wires'); if (!on) { if (asker && asker !== what) hush(); if (shown) { shown = false; box.style.opacity = 0; box.style.visibility = 'hidden'; } return; }
    const pr = $('panel').getBoundingClientRect(); Object.assign(safe, { px0: pr.left, py0: pr.top, px1: pr.right, py1: pr.bottom }); if (pr.width >= W * .7) safe.y1 = pr.top - 8;      // a longer text makes the panel taller
    const list = []; if (open[focus] > .35) for (const i of (focus ? a.kids[focus] : MAIN)) if (a.eff[i] > .6) list.push(i);
    if (sel >= 0) { const q = list.indexOf(sel); if (q >= 0) list.splice(q, 1); list.unshift(sel); }
    const vm = cam.matrixWorldInverse, pm = cam.projectionMatrix, at = []; let bx = [1e9, 1e9, -1e9, -1e9];
    for (const k of a.under[focus]) { const L = e.leaves[k], n = L.node; if (a.eff[n] < .5) continue; const b = L.box; for (let c = 0; c < 8; c++) { proj.set((c & 1 ? b.max.x : b.min.x) + a.off[n * 3], (c & 2 ? b.max.y : b.min.y) + a.off[n * 3 + 1], (c & 4 ? b.max.z : b.min.z) + a.off[n * 3 + 2]).applyMatrix4(vm); if (proj.z > -.02) continue; proj.applyMatrix4(pm); const x = (proj.x + 1) / 2 * W, y = (1 - proj.y) / 2 * H; bx = [Math.min(bx[0], x), Math.min(bx[1], y), Math.max(bx[2], x), Math.max(bx[3], y)]; } }
    // each label points at the middle of what can be seen of its part; hidden parts get none
    const Q = 3, iw = Math.ceil(W / Q), ih = Math.ceil(H / Q), map = list.length ? e.seen(iw, ih) : [], own = new Int16Array(e.leaves.length).fill(-1), S = list.map(() => ({ n: 0, x: 0, y: 0, d: 1e9, px: 0, py: 0 }));
    list.forEach((i, k) => { for (const l of a.under[i]) own[l] = k; });
    const eachPixel = (f) => { if (map.length) for (let r = 0, o = 0; r < ih; r++) { const y = H - (r + .5) * Q; for (let c = 0; c < iw; c++, o++) { const l = map[o]; if (l < 0) continue; const k = own[l]; if (k < 0) continue; const x = (c + .5) * Q; if (x < 4 || x > W - 4 || y < safe.y0 - 6 || y > safe.y1 + 30 || (x > safe.px0 && x < safe.px1 && y > safe.py0)) continue; f(k, x, y, o); } } };
    eachPixel((k, x, y) => { const s = S[k]; s.n++; s.x += x; s.y += y; });
    eachPixel((k, x, y, o) => { const s = S[k], edge = own[map[o - 1]] !== k || own[map[o + 1]] !== k || own[map[o - iw]] !== k || own[map[o + iw]] !== k, d = (x - s.x / s.n) ** 2 + (y - s.y / s.n) ** 2 + (edge ? 90 : 0); if (d < s.d) { s.d = d; s.px = x; s.py = y; } });
    list.forEach((i, k) => { if (S[k].n >= (focus ? 10 : 40)) at.push({ i, x: S[k].px, y: S[k].py, w: width(N[i].n) }); });
    if (sel >= 0 && !at.some(q => q.i === sel)) for (const i of [sel]) { const an = anchor(i), n = an.n; proj.set(an.p[0] + a.off[n * 3], an.p[1] + a.off[n * 3 + 1], an.p[2] + a.off[n * 3 + 2]).applyMatrix4(vm); if (proj.z > -.03) continue; proj.applyMatrix4(pm); const x = (proj.x + 1) / 2 * W, y = (1 - proj.y) / 2 * H; if (x < 4 || x > W - 4 || y < safe.y0 - 6 || y > safe.y1 + 30) continue; at.push({ i, x, y, w: width(N[i].n) }); }
    const h = 28, rg = popUp()?.getBoundingClientRect(), rects = [[safe.px0, safe.py0, safe.px1, safe.py1]].concat(rg ? [[rg.left, rg.top, rg.right, rg.bottom]] : []), lines = [], max = W < 700 ? 9 : 22, out = [], Y0 = safe.y0, Y1 = safe.y1;
    const cover = (r) => Math.max(0, Math.min(r[2], bx[2]) - Math.max(r[0], bx[0])) * Math.max(0, Math.min(r[3], bx[3]) - Math.max(r[1], bx[1])) / ((r[2] - r[0]) * h);
    for (const q of at) {
      if (out.length >= max) break; let best = null; const { x, y, w } = q;
      const tryAt = (X, Y) => {
        X = clamp(X, safe.x0, safe.x1 - w); if (Y < Y0 || Y + h > Y1) return; const r = [X, Y, X + w, Y + h]; if (x > r[0] - 6 && x < r[2] + 6 && y > r[1] - 9 && y < r[3] + 9) return;
        for (const u of rects) if (r[0] < u[2] + 6 && r[2] > u[0] - 6 && r[1] < u[3] + 5 && r[3] > u[1] - 5) return;
        const ex = clamp(x, r[0] + 10, r[2] - 10), side = y >= r[1] && y <= r[3], ax = side ? (x < r[0] ? r[0] : r[2]) : ex, ay = side ? clamp(y, r[1] + 6, r[3] - 6) : (y < r[1] ? r[1] : r[3]);
        for (const u of rects) if (seg(x, y, ax, ay, u)) return; for (const l of lines) if (seg(l[0], l[1], l[2], l[3], r)) return;
        let dots = 0; for (const o of at) if (o !== q && o.x > r[0] - 2 && o.x < r[2] + 2 && o.y > r[1] - 2 && o.y < r[3] + 2) dots++;
        const len = Math.hypot(ax - x, ay - y), s = len + cover(r) * 130 + dots * 60; if (!best || s < best.s) best = { s, r, l: [x, y, ax, ay] };
      };
      for (const dx of [0, -.5, .5, -.95, .95]) {
        const X = x - w / 2 + dx * w; for (let k = 0; k < 4; k++) { tryAt(X, bx[1] - 14 - h - k * 36); tryAt(X, bx[3] + 14 + k * 36); }
        for (const dy of [-44, -64, -88, -116, 18, 40, 66, 94]) tryAt(X, y + dy);
      }
      for (const dy of [0, -34, 34, -68, 68, -102, 102]) { tryAt(bx[0] - 18 - w, y - h / 2 + dy); tryAt(bx[2] + 18, y - h / 2 + dy); tryAt(safe.x0, y - h / 2 + dy); tryAt(safe.x1 - w, y - h / 2 + dy); }
      if (!best || (best.s > 250 && q.i !== sel)) continue; rects.push(best.r); lines.push(best.l); out.push({ q, r: best.r, l: best.l });
    }
    let d = ''; out.forEach(({ q, r, l }, k) => {
      const el = pool[k] || (pool[k] = label(box)); if (el.dataset.i !== String(q.i)) { el.dataset.i = q.i; el.firstChild.textContent = N[q.i].n; el.lastChild.setAttribute('aria-label', 'What it does: ' + N[q.i].n); }
      el.className = q.i === sel || q.i === told ? 'on' : ''; el.at = l; el.style.transform = `translate(${r[0].toFixed(1)}px,${r[1].toFixed(1)}px)`; el.style.width = q.w + 'px'; el.hidden = false;
      d += `M${l[0].toFixed(1)} ${l[1].toFixed(1)}L${l[2].toFixed(1)} ${l[3].toFixed(1)}M${(l[0] - 2.6).toFixed(1)} ${l[1].toFixed(1)}a2.6 2.6 0 1 0 5.2 0a2.6 2.6 0 1 0 -5.2 0`;
    });
    for (let k = out.length; k < pool.length; k++) pool[k].hidden = true; wires.firstElementChild.setAttribute('d', d); wires.lastElementChild.setAttribute('d', d); if (!shown) { shown = true; box.style.opacity = 1; box.style.visibility = 'visible'; }
  }

  /* ------------------------------------------------ sizes */
  let scale = touch ? 1.25 : 1; const dpr = () => window.devicePixelRatio || 1;
  function layout() {
    hush(); W = innerWidth; H = innerHeight; const p = $('panel').getBoundingClientRect(), top = Math.min(96, document.querySelector('header').getBoundingClientRect().bottom), side = p.width < W * .7, low = W > H && H <= 520, k = $('key').classList.contains('top') && !low ? 0 : $('key').offsetHeight;
    const tall = low && k && play.V?.cut, x0 = side ? p.right + 12 + (tall ? $('key').offsetWidth + 14 : 0) : 12, x1 = W - 12, y0 = top, y1 = side ? H - (low && k && !tall ? k + 20 : 18) : p.top - (k ? k + 16 : 8); safe = { x0, x1, y0: top, y1, cx: (x0 + x1) / W - 1, cy: 1 - (y0 + y1) / H, hx: (x1 - x0) / W, hy: Math.max(.2, (y1 - y0) / H), px0: p.left, py0: p.top, px1: p.right, py1: p.bottom };
    const asp = (x1 - x0) / (y1 - y0); a.k = asp < 1 ? [.62, .66, 1.22] : [1, 1, 1];
    cam.fov = W < H ? 32 : 28; cam.aspect = W / H; cam.updateProjectionMatrix(); cam.projectionMatrix.elements[8] = -safe.cx; cam.projectionMatrix.elements[9] = -safe.cy;
    e.resize(W, H, Math.min(dpr(), scale), Math.min(dpr(), touch ? 2 : 1.6)); reframe(); geo = 3;
  }
  let rs; addEventListener('resize', () => { clearTimeout(rs); rs = setTimeout(layout, 120); });

  /* ------------------------------------------------ main loop */
  let geo = 3, last = 0, still = 0, slow = 0, frames = 0, smp = touch ? 1 : 2; const STILL = touch ? 170 : 240;
  const step = (cur, goal, r, dt) => { let ch = false; const k = 1 - Math.exp(-dt * r); for (let i = 0; i < cur.length; i++) { const d = goal[i] - cur[i]; if (d === 0) continue; cur[i] = Math.abs(d) < .0012 ? goal[i] : cur[i] + d * k; ch = true; } return ch; };
  const hiGoal = new Float32Array(N.length);
  function tick(t) {
    requestAnimationFrame(tick); const real = Math.min(.2, (t - last) / 1000 || .016), dt = Math.min(.05, real); last = t; run(dt, real);
  }
  function run(dt, real) {
    const R = calm ? 200 : 1; let g = step(open, goalOpen, openRate * R, dt); g = step(a.fade, show, 9 * R, dt) || g; hiGoal.fill(0); if (sel >= 0) hiGoal[sel] = 1; const h = step(hi, hiGoal, 10 * R, dt);
    if (play.on || !play.settled) { play.step(dt); g = true; }
    if (Math.abs(lampGoal - e.lamp) > .004) { e.lamp += (lampGoal - e.lamp) * (1 - Math.exp(-dt * 8)); geo = Math.max(geo, 1); }
    if (g || h || geo > 0) {
      a.open.set(open); a.hi.set(hi); for (const k in lift) a.up[k] = lift[k] * open[k];
      a.force = play.force || new Set(a.path(focus)); a.cut = play.cutLeaves; a.update(); e.setVisible(k => a.leafVisible(k)); const b = a.visBox(); if (b[0] < 1e8) { e.box.min.set(b[0], b[1], b[2]); e.box.max.set(b[3], b[4], b[5]); }
    }
    const k = 1 - Math.exp(-dt * rate * R), d0 = C.d; let cm = 0; const gd = T.d * zoom;
    for (const [q, v] of [['az', T.az], ['el', T.el], ['x', T.x + pan[0]], ['y', T.y + pan[1]], ['z', T.z + pan[2]], ['d', gd]]) { const d = v - C[q]; cm = Math.max(cm, Math.abs(d) / (q === 'az' || q === 'el' ? 40 : Math.max(.2, d0))); C[q] += d * k; }
    const moving = cm > 2e-4; if (moving || geo > 0) {
      const ce = Math.cos(C.el * rad); let z = C.z + C.d * Math.sin(C.el * rad); z = Math.max(z, .06); cam.position.set(C.x + C.d * ce * Math.cos(C.az * rad), C.y + C.d * ce * Math.sin(C.az * rad), z); cam.near = Math.max(.012, C.d * .04); cam.far = C.d + 60;
      const m8 = cam.projectionMatrix.elements; const f = cam.far, n = cam.near; m8[10] = -(f + n) / (f - n); m8[14] = -2 * f * n / (f - n); cam.lookAt(C.x, C.y, C.z); cam.updateMatrixWorld(); cam.matrixWorldInverse.copy(cam.matrixWorld).invert();
    }
    if (relit) { relit = false; e.relight(); geo = Math.max(geo, 2); }
    if (g || geo > 0) { e.frame(smp, true); e.count = Math.min(e.count, 14); still = 0; geo--; labels(false); }
    else if (moving || h) { e.frame(e.count < 150 ? (touch ? 1 : 2) : 0, false); still = 0; labels(false); }
    else { still++; if (still === 5) labels(); if (still < 4) e.frame(1, false); else if (e.stillN < STILL) e.still(); }
    // keep it fluid: drop or raise the moving resolution to match the device
    if (moving || g) { frames++; slow += real; if (frames === 24) { const ms = slow / frames * 1000; frames = 0; slow = 0; e.lean = ms > 34; smp = ms > 30 ? 1 : ms < 18 ? 3 : 2; const s = ms > 42 ? scale * .82 : ms < 19 ? scale * 1.12 : scale, n = clamp(s, .6, Math.min(dpr(), touch ? 1.6 : 1.6)); if (Math.abs(n - scale) > .04) { scale = n; e.liveScale(Math.min(dpr(), scale)); } } } else if (still > 2) { frames = 0; slow = 0; }
  }

  /* ------------------------------------------------ go */
  go(0, { first: true }); layout(); followTheme(); Object.assign(C, { d: T.d * 1.04, x: T.x, y: T.y, z: T.z }); rate = calm ? 60 : 1.5;
  for (let i = 0; i < 3; i++) run(.016, .016); e.presample(touch ? 16 : 24);
  $('bar').style.width = '100%'; $('load').classList.add('gone'); setTimeout(() => $('load').remove(), 800);
  window.viewer = { play, note, e, a, go, choose, id, run, C, T, goalOpen, open, state: () => ({ focus, sel }), setSel: (i) => { sel = i; ui(); }, layout, labels, pick, tap, snap: () => { open.set(goalOpen); a.fade.set(show); Object.assign(C, { az: T.az, el: T.el, d: T.d * zoom, x: T.x + pan[0], y: T.y + pan[1], z: T.z + pan[2] }); geo = 2; } };
  if (!window.HOLD) requestAnimationFrame(tick);
  // when a newer version of the page replaces this one, stay on the same part
  const hot = window.claude?.hot; hot?.snapshot?.(() => ({ part: N[focus].id, apart: goalOpen[0], az: T.az, el: T.el }));
  hot?.ready?.((s) => { const i = s?.part ? id(s.part) : -1; if (i < 0) return; goalOpen[0] = +s.apart || 0; go(i); T.az = +s.az || T.az; T.el = +s.el || T.el; reframe(); });
}
