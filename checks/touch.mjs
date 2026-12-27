// Uses the page the way a finger does, with its real draw loop running.
import { open } from './browser.mjs';

const { page, context, errors, close } = await open({ setup: 'window.SM = 512;' });
// without a graphics card every frame is slow, so draw a smaller picture; nothing else changes
await page.evaluate(() => window.viewer.e.resize(390, 760, 0.25, 0.25));

let passed = 0, failed = 0;
const ok = (what, good, seen) => {
  good ? passed++ : failed++;
  console.log(good ? 'ok  ' : 'FAIL', what, good || seen === undefined ? '' : JSON.stringify(seen));
};
const wait = (ms) => page.waitForTimeout(ms);
const state = () =>
  page.evaluate(() => {
    const v = window.viewer, s = v.state(), n = v.a.n, $ = (id) => document.getElementById(id);
    const labels = [...document.querySelectorAll('#tags div')].filter((b) => !b.hidden).length;
    return { focus: n[s.focus].id, picked: s.sel >= 0 ? n[s.sel].id : null, open: +v.goalOpen[s.focus].toFixed(2), back: !$('back').hidden, play: !$('play').hidden, on: v.play.on, labels };
  });
const rest = () => page.waitForFunction(() => window.viewer.e.stillN > 3 && Math.abs(window.viewer.C.d - window.viewer.T.d) < 0.02, null, { timeout: 90000, polling: 200 });
const goTo = async (id) => (await page.evaluate((id) => window.viewer.go(window.viewer.id(id)), id), await rest());
const shortcut = async (text) => (await page.locator('#chips button', { hasText: text }).first().tap(), await wait(300));

// a point on the screen where a finger would hit this part and nothing in front of it
const spotOf = (id) =>
  page.evaluate((id) => {
    const v = window.viewer, a = v.a, cam = v.e.cam, part = v.id(id), found = [];
    for (const leaf of a.under[part].map((k) => v.e.leaves[k])) {
      for (let t = 0; t < 900 && found.length < 7; t++) {
        const k = leaf.v[0] + Math.floor(((leaf.v[1] - leaf.v[0]) * t) / 900), at = [0, 1, 2].map((c) => v.e.AP[k * 3 + c] + a.off[leaf.node * 3 + c]);
        const q = cam.position.clone().set(...at).applyMatrix4(cam.matrixWorldInverse).applyMatrix4(cam.projectionMatrix);
        const x = ((q.x + 1) / 2) * innerWidth, y = ((1 - q.y) / 2) * innerHeight;
        if (x < 6 || x > innerWidth - 6 || y < 80 || y > innerHeight - 250 || document.elementFromPoint(x, y)?.id !== 'view') continue;
        const hit = v.pick(x, y);
        if (hit >= 0 && a.path(hit).includes(part)) found.push([x, y]);
      }
    }
    return found[Math.floor(found.length / 2)] || null;
  }, id);
const tapOn = async (id) => {
  const spot = await spotOf(id);
  if (!spot) return ok(`${id} can be reached by a finger`, false);
  await page.touchscreen.tap(...spot);
  await wait(300);
};

// ---- the closed car
await rest();
let s = await state();
ok('starts with the car closed', s.focus === 'car' && s.open === 0, s);
await tapOn('df_l');
s = await state();
ok('a tap on the front door opens it', s.focus === 'df_l' && s.open === 1 && s.back, s);
await rest();
await page.tap('#back');
await wait(200);
s = await state();
ok('back returns to the whole car', s.focus === 'car' && !s.back, s);
await rest();

// ---- the slider
const bar = await page.locator('#apart').boundingBox();
await page.mouse.move(bar.x + 14, bar.y + 22);
await page.mouse.down();
for (let i = 1; i <= 6; i++) await page.mouse.move(bar.x + 14 + ((bar.width - 28) * i) / 6, bar.y + 22), await wait(60);
await page.mouse.up();
s = await state();
ok('the slider pulls the car apart', s.open > 0.97, s);
await rest();
s = await state();
ok('labels appear once the parts rest', s.labels >= 3, s);

// ---- the little i: what a part does
const note = () =>
  page.evaluate(() => {
    const t = document.getElementById('tip'), r = t.getBoundingClientRect();
    return t.hidden ? null : { name: t.querySelector('b').textContent, text: t.querySelector('p').textContent, fits: r.left >= 0 && r.top >= 0 && r.right <= innerWidth && r.bottom <= innerHeight };
  });
const label = page.locator('#tags div:not([hidden])').first(), labelName = await label.locator('button').first().textContent();
await label.locator('.i').tap();
await wait(250);
let n = await note();
s = await state();
ok(`the i on a label says what the part does (${labelName})`, n?.name === labelName && n.text.length > 25 && n.fits && s.focus === 'car', [n, s]);
await page.touchscreen.tap(...(await spotOf('batt')));
await wait(300);
s = await state();
ok('a tap beside the note closes it and opens nothing', !(await note()) && s.focus === 'car' && s.picked === null, s);
await page.tap('#what');
await wait(250);
n = await note();
ok('so does the i beside the name in the panel', n?.name === 'Model 3' && n.fits, n);
await page.keyboard.press('Escape');
ok('Escape closes it', !(await note()));

// ---- down into the rear motor
await tapOn('dur');
s = await state();
ok('a tap on the rear drive unit opens it', s.focus === 'dur' && s.open === 1, s);
await rest();
const inside = await page.evaluate(() => {
  const v = window.viewer, a = v.a, kids = a.kids[v.state().focus];
  return { group: a.n[kids.find((k) => a.isGroup(k))].id };
});
await tapOn(inside.group);
s = await state();
ok(`a tap opens the next level (${inside.group})`, s.focus === inside.group, s);
await rest();
const single = await page.evaluate(() => {
  const v = window.viewer, a = v.a;
  return a.n[a.kids[v.state().focus].find((k) => !a.isGroup(k))].id;
});
await tapOn(single);
s = await state();
ok(`a tap picks a single part (${single})`, s.picked !== null, s);
await page.tap('#back');
await wait(300);
s = await state();
ok('back on the drive unit, Play is offered', s.focus === 'dur' && s.play && !s.on, s);
await rest();

// ---- play: the motor's field
const run = () =>
  page.evaluate(() => {
    const v = window.viewer, p = v.play, m = p.motion.s;
    const reads = [...document.querySelectorAll('#reads div')].map((d) => d.textContent), key = document.getElementById('key');
    return { on: p.on, view: p.view, rotor: m.rear, rack: m.rack, wheel: m.turn.fl, speed: p.drive.v * 3.6, disc: !!p.disc?.visible, amps: p.field?.i.map(Math.round), legend: key.classList.contains('bar') && !key.hidden, reads, open: v.goalOpen[v.state().focus], text: document.getElementById('text').textContent };
  });
await page.tap('#play');
await page.waitForFunction(() => window.viewer.play.disc?.visible, null, { timeout: 120000, polling: 200 });
let r0 = await run();
await wait(3000);
let r1 = await run();
ok('Play puts the motor together, cuts it open and shows the magnetic field', r1.on && r1.view === 'b' && r1.disc && r1.legend && r1.open === 0, r1);
ok('the rotor turns and the three phase currents follow it', r1.rotor > r0.rotor && r1.amps.join() !== r0.amps.join() && Math.abs(r1.amps.reduce((a, b) => a + b)) < 3, [r0, r1]);
await page.locator('#knobs input').nth(1).fill('-340');
await wait(1500);
r1 = await run();
ok('negative torque makes it a generator', r1.reads[0].includes('−'), r1.reads);
// the same field in space: the near half gone, its lines left, in a dark studio
await page.locator('#knobs input').nth(1).fill('200');
await page.locator('#views button', { hasText: 'In 3D' }).tap();
await page.waitForFunction(() => { const S = window.viewer.play.space; return S && S.meshes.every((m) => m.visible) && S.fade.value > 0.9; }, null, { timeout: 180000, polling: 200 });
const deep = () => page.evaluate(() => { const v = window.viewer, p = v.play, S = p.space; let far = 0; for (let i = 2; i < S.px.length; i += 4) far = Math.max(far, S.px[i]); return { dark: !!v.e.dark, disc: p.disc.visible, turn: S.th.value[0], reach: far, lines: S.lines, reads: [...document.querySelectorAll('#reads div')].map((d) => d.textContent), caps: !!v.e.caps }; });
const near = await deep();
await wait(1500);
const later = await deep();
ok('In 3D shows the lines past the ends, turning with the rotor, in a dark studio', later.dark && !later.disc && later.caps && later.turn !== near.turn && later.reach > 0.008 && later.reach < 0.06 && /0\.\d+/.test(later.reads[3]), later);
await page.locator('#views button', { hasText: 'Electric field' }).tap();
await wait(1500);
r1 = await run();
ok('the other views get the light back', await page.evaluate(() => !window.viewer.e.dark && !window.viewer.e.caps && !window.viewer.play.space.meshes[0].visible));
ok('the electric field has its own colors', r1.view === 'e' && r1.disc && r1.legend, r1);
await page.locator('#views button', { hasText: 'Gears' }).tap();
await wait(2000);
r1 = await run();
ok('the gears run without the cut', r1.view === 'gears' && !r1.disc && !r1.legend, r1);
await page.tap('#play');
await wait(600);
s = await state();
ok('Stop leaves the drive unit as it was: apart', !s.on && s.focus === 'dur' && s.open === 1, s);
await page.click('#trail button');
await wait(200);
s = await state();
ok('the path at the top leads back to the whole car', s.focus === 'car', s);
await rest();

// ---- play: the front motor
await goTo('duf');
await page.tap('#play');
await page.waitForFunction(() => window.viewer.play.fdisc?.visible, null, { timeout: 180000, polling: 200 });
const cage = () => page.evaluate(() => { const p = window.viewer.play, f = p.ff; return { view: p.view, beta: p.drive.beta, rotor: p.motion.s.front, sum: f.i.reduce((a, b) => a + b), mode: f.k.uMode.value, reads: [...document.querySelectorAll('#reads div')].map((d) => d.textContent) }; });
const c0 = await cage();
await wait(2500);
const c1 = await cage();
ok('the front motor turns, and its field slips ahead of the rotor', c1.view === 'b' && c1.rotor < c0.rotor && c1.beta > c0.beta && c1.beta - c0.beta < 1 && /Slip.*\d/.test(c1.reads[2]), [c0, c1]);
await page.locator('#views button', { hasText: 'Currents' }).tap();
await wait(1500);
const c2 = await cage();
ok('Currents shows what flows through the bars', c2.mode === 1 && /In one bar\d+/.test(c2.reads[1].replace(/\s/g, ' ')), c2);
await page.locator('#views button', { hasText: 'In 3D' }).tap();
await page.waitForFunction(() => { const S = window.viewer.play.space; return S && S.meshes.every((m) => m.visible) && S.fade.value > 0.9; }, null, { timeout: 180000, polling: 200 });
const c3 = await deep();
await wait(1500);
const c4 = await deep();
ok('the front motor has its own field in space, dark studio included', c4.dark && c4.caps && c4.turn !== c3.turn && c4.reach > 0.008 && c4.reach < 0.06 && /0\.\d+/.test(c4.reads[3]) && c4.lines !== later.lines && (await page.evaluate(() => !window.viewer.play.fdisc.visible && !window.viewer.play.spaces.motor.meshes[0].visible)), c4);
await page.locator('#views button', { hasText: 'Rotor cage' }).tap();
await page.waitForFunction(() => { const R = window.viewer.play.rotor; return R.meshes.every((m) => m.visible) && R.fade.value > 0.9; }, null, { timeout: 60000, polling: 200 });
const rotor = () => page.evaluate(() => { const v = window.viewer, p = v.play, R = p.rotor, n = [...document.querySelectorAll('#reads dd')].map((d) => +d.firstChild.textContent.replace(/[^\d.]/g, '')); let shown = 0; for (let i = 2; i < R.run.length; i += 6) shown += R.run[i] > 0.5; return { dark: !!v.e.dark, space: p.space.meshes[0].visible, bar: n[0], ring: n[1], heat: n[3], shown: shown / (R.run.length / 6), first: [...R.pos.slice(0, 3)], legend: document.getElementById('key').innerText }; });
const k0 = await rotor();
await page.locator('#knobs input').nth(1).fill('200');
await wait(1500);
const k1 = await rotor();
ok('Rotor cage: the ring carries 5.9 times the current of a bar, and more torque takes more of both', k1.dark && !k1.space && Math.abs(k1.ring / k1.bar - 5.9) < 0.05 && k1.bar > 1.5 * k0.bar && k1.heat > 2 * k0.heat && k1.shown > 0.5 && k1.first.join() !== k0.first.join() && k1.legend.includes('A/mm²'), [k0, k1]);
await page.locator('#knobs input').nth(1).fill('100');
await page.locator('#views button', { hasText: 'Magnetic field' }).tap();
await wait(1500);
ok('back on the flat picture the light is back too', await page.evaluate(() => { const v = window.viewer, p = v.play; return !v.e.dark && p.fdisc.visible && !p.rotor.meshes[0].visible && !p.space.meshes[0].visible; }));
await page.tap('#play');
await wait(800);

// ---- play: the differential

await goTo('dur_dif');
await page.tap('#play');
await wait(1500);
const sides = () =>
  page.evaluate(() => {
    const p = window.viewer.play, n = [...document.querySelectorAll('#reads dd')].map((d) => +d.firstChild.textContent.replace(/[^\d.]/g, ''));
    return { view: p.view, left: n[0], right: n[1], ring: n[2], spiders: n[3], legend: document.getElementById('key').innerText, pins: [...document.querySelectorAll('#pins span')].filter((b) => !b.hidden).map((b) => b.textContent) };
  });
await page.locator('#knobs input').nth(0).fill('385');
await page.waitForFunction(() => window.viewer.play.drive.wheelAt < -6, null, { timeout: 60000, polling: 200 });
await wait(1500);
let d0 = await sides();
ok('steering right: the left side gear turns faster, the ring gear at the mean, and the spider gears roll', d0.view === 'bend' && d0.left > d0.ring + 5 && d0.ring > d0.right + 5 && Math.abs(d0.left + d0.right - 2 * d0.ring) <= 2 && d0.spiders > 5 && d0.pins.includes('Ring gear') && d0.legend.includes('faster'), d0);
await page.locator('#views button', { hasText: 'One wheel slips' }).tap();
await wait(3000);
d0 = await sides();
ok('one wheel on ice: it turns twice as fast as the ring gear, the other stands still', d0.view === 'slip' && d0.right === 0 && Math.abs(d0.left - 2 * d0.ring) <= 2 && d0.ring > 100, d0);
await page.tap('#play');
await wait(600);
await goTo('car');
await rest();

// ---- play: the whole car drives
await page.tap('#play');
await page.waitForFunction(() => window.viewer.play.drive.v > 1, null, { timeout: 120000, polling: 200 });
r1 = await run();
ok('the car speeds up and its wheels turn', r1.on && r1.speed > 1 && r1.wheel > 0 && r1.open === 0, r1);
await page.locator('#knobs input').nth(0).fill('30');
await page.locator('#knobs input').nth(1).fill('-300');
await wait(6000);
r1 = await run();
ok('the sliders take over: steering left moves the rack left', !(await page.evaluate(() => window.viewer.play.auto)) && r1.rack > 0.01, r1);
await page.tap('#play');
await page.waitForFunction(() => window.viewer.play.settled, null, { timeout: 60000, polling: 200 });
ok('Stop brings the wheels straight again', Math.abs((await run()).rack) < 1e-6);
s = await state();
ok('and the car is closed or apart as before', s.focus === 'car' && s.open > 0.97, s);

// ---- light and about panels
await page.tap('#light');
await wait(150);
ok('the light panel opens', await page.locator('#rig').isVisible());
const rig = () => page.evaluate(() => window.viewer.e.rigA);
const lights = await rig();
await page.locator('#turn').fill('70');
ok('the lights move', (await rig()) !== lights);
await page.tap('#night');
await wait(100);
ok('dark studio', await page.evaluate(() => window.viewer.e.U.uFloorC.value.x < 0.2));
await page.tap('#lon');
await wait(3500);
ok('headlights on', await page.evaluate(() => window.viewer.e.lamp > 0.5));
await page.tap('#day');
await page.tap('#info');
await wait(150);
ok('the about panel replaces the light panel', (await page.locator('#about').isVisible()) && !(await page.locator('#rig').isVisible()));
ok('it fits the screen', await page.evaluate(() => {
  const r = document.getElementById('about').getBoundingClientRect();
  return r.left >= 0 && r.right <= innerWidth && r.bottom <= innerHeight;
}));
ok('its links open outside the page', await page.evaluate(() => [...document.querySelectorAll('#about a')].every((a) => a.target === '_blank' && a.href.startsWith('https://'))));
await page.keyboard.press('Escape');

// ---- one finger turns, two fingers zoom
const cdp = await context.newCDPSession(page);
const fingers = (type, points = []) => cdp.send('Input.dispatchTouchEvent', { type, touchPoints: points.map(([x, y], id) => ({ x, y, id })) });
const angle = () => page.evaluate(() => window.viewer.T.az);
const distance = () => page.evaluate(() => window.viewer.C.d);
const az = await angle();
await fingers('touchStart', [[200, 260]]);
for (let i = 1; i < 7; i++) await fingers('touchMove', [[200 - i * 14, 260 + i * 3]]), await wait(30);
await fingers('touchEnd');
await wait(200);
ok('one finger turns the car', Math.abs((await angle()) - az) > 10);
const far = await distance();
await fingers('touchStart', [[165, 260], [225, 260]]);
for (let i = 1; i < 7; i++) await fingers('touchMove', [[165 - i * 10, 260], [225 + i * 10, 260]]), await wait(30);
await fingers('touchEnd');
await wait(6000);
ok('two fingers zoom in', (await distance()) < far * 0.8);
await page.locator('#chips button').nth(1).tap();
await wait(300);
s = await state();
ok('a shortcut jumps to a part', s.focus !== 'car', s);

// ---- the deepest groups: wheel, caliper, parking brake drive
await goTo('wheel_rl');
s = await state();
ok('the rear wheel opens and can play', s.focus === 'wheel_rl' && s.play, s);
await tapOn('caliper_rl');
s = await state();
ok('its caliper opens; nothing in it turns, so no Play', s.focus === 'caliper_rl' && !s.play, s);
await rest();
await tapOn('epb_rl');
s = await state();
ok('the parking brake drive opens and can play', s.focus === 'epb_rl' && s.play, s);
await rest();
const gears = () =>
  page.evaluate(() => {
    const e = window.viewer.e, n = window.viewer.a.n;
    const at = (id) => ((k) => [e.pd[k * 4], e.pd[k * 4 + 2], e.pd[(e.np + k) * 4 + 1]])(e.leaves.findIndex((leaf) => n[leaf.node].id === id));
    return { sun: at('epb_sun_rl'), planet: at('epb_pl1_rl'), ring: at('epb_rin_rl') };
  });
const g0 = await gears();
await page.tap('#play');
await wait(3000);
const g1 = await gears();
ok('the sun gear turns, a planet is carried round, the ring stands still', g0.sun[2] !== g1.sun[2] && g0.planet[0] !== g1.planet[0] && g0.ring.join() === g1.ring.join(), [g0, g1]);
await page.tap('#play');
await shortcut('Ring gear');
s = await state();
ok('a part drawn from the usual design is marked "Typical design"', s.picked === 'epb_rin_rl' && (await page.locator('#text .tag').count()) === 1, s);
await page.tap('#back');
await wait(200);
ok('back goes up one level', (await state()).focus === 'caliper_rl');
await page.tap('#back');
await wait(200);
ok('and one more', (await state()).focus === 'wheel_rl');

// ---- cooling and suspension
await goTo('thermal');
s = await state();
ok('the heat pump opens and can play', s.focus === 'thermal' && s.play, s);
await page.tap('#play');
await page.waitForFunction(() => window.viewer.play.tubes?.visible, null, { timeout: 120000, polling: 200 });
const pump = () =>
  page.evaluate(() => {
    const p = window.viewer.play, S = p.hp.state, el = (i) => document.getElementById(i);
    return { view: p.view, auto: p.auto, rpm: Math.round(p.rpm), cop: S.cop, cold: S.te, hot: S.tc, moved: [...p.hp.off].filter(Boolean).length, reads: el('reads').innerText, pins: [...document.querySelectorAll('#pins span')].filter((b) => !b.hidden).map((b) => b.textContent), chart: !el('plot').hidden && el('plot').querySelector('.loop').getAttribute('d').length > 20 };
  });
await wait(2500);
const h0 = await pump();
ok('refrigerant flows, and the chart and names are there', h0.view === 'heat' && h0.moved > 10 && h0.chart && h0.pins.includes('Compressor') && h0.reads.includes('kW'), h0);
await page.locator('#knobs input').nth(0).fill('-20');
await page.waitForFunction((r) => window.viewer.play.rpm > r + 300, h0.rpm, { timeout: 60000, polling: 200 });
const h1 = await pump();
ok('colder outside: the compressor works harder for less', h1.auto && h1.cop < h0.cop && h1.cold < h0.cold, [h0, h1]);
await page.locator('#knobs input').nth(1).fill('8600');
await wait(1500);
ok('moving the compressor slider ends Auto', !(await pump()).auto);
await page.locator('#views button', { hasText: 'Cool cabin' }).tap();
await wait(2500);
const h2 = await pump();
ok('cooling uses the evaporator', h2.view === 'cabin' && h2.pins.includes('Evaporator') && h2.cold < 23, h2);
await page.tap('#play');
await wait(800);
s = await state();
ok('Stop opens it again', !s.on && s.open === 1, s);
await goTo('thermal');
await shortcut('Supermanifold');
await rest();
await shortcut('Octovalve');
await rest();
s = await state();
ok('supermanifold, then Octovalve, by shortcut', s.focus === 'th_oct' && s.labels >= 5, s);
await shortcut('Valve rotor');
ok('and a single part in it', (await state()).picked === 'oc_rot');
await goTo('fsus_l');
await tapOn('fs_coil_l');
await rest();
await tapOn('fs_damper_l');
s = await state();
ok('suspension, coil-over, damper, by finger', s.focus === 'fs_damper_l', s);
const wide = await page.evaluate(() => {
  const v = window.viewer, bad = [];
  v.a.n.forEach((n, i) => {
    if (!v.a.isGroup(i)) return;
    v.go(i);
    if (document.documentElement.scrollWidth > innerWidth || document.getElementById('trail').getBoundingClientRect().bottom > 100) bad.push(n.id);
  });
  return bad;
});
ok('no group makes the page wider or the path taller', wide.length === 0, wide);

console.log(`${passed} passed, ${failed} failed, ${errors.length} page errors`);
errors.forEach((e) => console.log('page error:', e));
await close();
process.exit(failed || errors.length ? 1 : 0);
