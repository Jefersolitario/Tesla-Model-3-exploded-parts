// Play: puts the parts back together, turns the covers to glass and runs the car. One simulation (drive.js) drives every view.
import { Motion, at } from './motion.js';
import { Drive, MotorMap, CAR } from './drive.js';
import { MotorField } from './motor.js';
import { Space } from './field3d.js';
import { FrontField } from './front.js';
import { Cage, DENSE } from './cage.js';
import { RAMP } from './paint.js';
import { HeatPump, HEAT } from './heat.js';

const TAU = 2 * Math.PI, clamp = (x, a, b) => Math.min(b, Math.max(a, x)), both = (...s) => s.flatMap(x => [x + 'l', x + 'r']);
const SHELL = ['hood_skin', 'trunk_skin', 'bf_skin', 'br_skin', 'ws', 'roofg', 'rearg', ...both('df_skin_', 'dr_skin_', 'df_glass_', 'dr_glass_', 'fend_', 'sd_skin_', 'head_', 'tail_', 'mir_')];
const RUNNING = ['batt', 'dur', 'duf', 'rack', 'sub_f', 'sub_r', 'thermal', 'hv', 'cpipe', 'steer', ...both('wheel_f', 'wheel_r', 'fsus_', 'rsus_', 'shaft_f_', 'shaft_r_')];
const n0 = (x) => Math.round(x).toLocaleString('en-US').replace('-', '−'), n1 = (x) => (Math.abs(x) < .05 ? 0 : x).toFixed(1).replace('-', '−'), deg = (x) => n0(x * 360 / TAU) + '°';

/* what each view shows: solid parts, glass parts, camera (portrait, landscape), slow motion, sliders, figures, and one line on how to read it */
const drive = { knobs: ['speed', 'steer'], auto: 'Demo drive', slow: 10 };
const bench = { knobs: ['rpm', 'torque'] };
const pump = { auto: 'Auto', slow: 25, solid: ['th_comp', 'th_man', 'th_lcc', 'th_chill', 'th_cp', 'th_cq', 'th_dis', 'th_suc', 'th_cab', 'th_hrad', 'th_hbat', 'th_rad', 'th_fan', 'hvac'], open: ['th_comp', 'th_man', 'hvac'], glass: ['th_comp_hou', 'th_comp_cov', 'th_comp_ic', 'th_comp_ib', 'th_comp_sta', 'th_man_up', 'th_man_lo', 'th_acc', 'th_bot', 'th_shroud', 'hv_front', 'hv_rear', 'oc_cov'],
  frame: ['th_rad', 'th_comp', 'hv_front', 'hv_rear'], cam: [27, 46, 46, 34], key: 't', plot: 1 };
const KINDS = {
  car: { views: {
    inside: { ...drive, shell: 1.5, name: 'See inside', solid: RUNNING, glass: SHELL, cam: [50, 24, 40, 20], floor: 1, reads: ['power', 'rear', 'front', 'frpm'], text: 'Weight, air and rolling drag set the speed. Red lines are the paths of the four wheels.' },
    body: { ...drive, name: 'With body', all: 1, cam: [48, 11, 38, 9], floor: 1, reads: ['power', 'rear', 'front', 'g'], text: 'Slowing down turns the motors into generators, and the battery power goes negative.' },
  } },
  motor: { field: 1, views: {
    b: { ...bench, name: 'Magnetic field', solid: ['dur_sta', 'dur_rot'], cut: 1, disc: 1, slow: 250, cam: [-76, 9, -72, 10], reads: ['kw', 'amp', 'tooth', 'eff'], key: 'b', text: 'Lines show flux. Orange steel is nearly saturated. Current flows away at crosses, toward you at dots.' },
    s: { ...bench, name: 'In 3D', solid: ['dur_core', 'dur_lin', 'dur_wind', 'dur_rcore', 'dur_mag', 'dur_shaft'], open: ['dur_sta', 'dur_rot'], frame: ['dur_core', 'dur_wind'], cut: 1, space: 1, slow: 250, cam: [-52, 26, -46, 22], reads: ['kw', 'amp', 'tooth', 'near'], key: 's', text: 'The near half is gone, but its field is still there. Along the steel the lines lie flat. At both ends they swirl out through the air.' },
    e: { ...bench, name: 'Electric field', solid: ['dur_sta', 'dur_rot'], cut: 1, disc: 2, slow: 250, cam: [-76, 9, -72, 10], reads: ['kw', 'amp', 'volt', 'eff'], key: 'e', text: 'Moving flux creates an electric field along the copper: orange away from you, blue toward you.' },
    gears: { ...bench, name: 'Gears', solid: ['dur_rot', 'dur_idl', 'dur_dif', 'dur_pump'], open: ['dur_rot', 'dur_idl', 'dur_dif'], glass: ['dur_hou', 'dur_cov', 'dur_end', 'dur_sta'], slow: 100, cam: [60, 30, 34, 20], reads: ['kw', 'ratio', 'wrpm', 'wnm'], text: 'Two pairs of gears trade speed for torque: 9.04 turns of the motor for one of the wheels.' },
  } },
  fmotor: { field: 1, views: {
    b: { ...bench, knobs: ['rpm', 'pull'], name: 'Magnetic field', solid: ['duf_sta', 'duf_rot'], cut: 1, fdisc: 1, slow: 250, cam: [104, 9, 108, 10], reads: ['kw', 'famp', 'slip', 'eff'], key: 'b', text: 'No magnets here. The field turns a little faster than the rotor, slips past its bars and drags it along.' },
    s: { ...bench, knobs: ['rpm', 'pull'], name: 'In 3D', solid: ['duf_core', 'duf_lin', 'duf_wind', 'duf_rcore', 'duf_cage', 'duf_shaft'], open: ['duf_sta', 'duf_rot'], frame: ['duf_core', 'duf_wind'], cut: 1, space: 1, slow: 250, close: .82, cam: [24, 28, 22, 24], reads: ['kw', 'famp', 'slip', 'near'], key: 's', text: 'The near half is gone, but its field is still there. Past both ends, lines curl around the copper and around the aluminum ring of the rotor.' },
    i: { ...bench, knobs: ['rpm', 'pull'], name: 'Currents', solid: ['duf_sta', 'duf_rot'], cut: 1, fdisc: 2, slow: 250, cam: [104, 9, 108, 10], reads: ['kw', 'bar', 'slip', 'cage'], key: 'i', text: 'The passing field drives a current through every bar, against the current in the copper outside it. The field pulls on that current.' },
    c: { ...bench, knobs: ['rpm', 'pull'], name: 'Rotor cage', solid: ['duf_cage', 'duf_shaft'], open: ['duf_rot'], frame: ['duf_cage'], cage: 1, slow: 800, cam: [140, 24, 136, 20], reads: ['bar', 'loop', 'slip', 'cage'], key: 'j', text: 'The bars under one pole feed the ring, and those under the next pole take the current back. The two rings make 42% of the rotor’s heat.' },
    gears: { ...drive, slow: 100, name: 'Gears', solid: ['duf_rot', 'duf_idl', 'duf_dif', 'duf_pump'], open: ['duf_rot', 'duf_idl', 'duf_dif'], glass: ['duf_hou', 'duf_cov', 'duf_end', 'duf_sta'], cam: [240, 30, 214, 20], reads: ['front', 'frpm', 'wrpm', 'power'], text: 'It turns whenever the car moves, but only pulls when the rear motor alone is not enough.' },
  } },
  diff: { views: {
    bend: { knobs: ['steer'], auto: 'Sweep', slow: 6, roll: 18, name: 'In a bend', ends: ['20% slower', '20% faster', .2], text: 'The outer wheel turns faster. The small spider gears roll and let it.' },
    slip: { knobs: ['rpm'], slip: 1, slow: 60, name: 'One wheel slips', ends: ['stands still', 'twice as fast', 1], text: 'Left wheel on ice: it spins. Both sides get equal torque, so the car stays put.' },
  } },
  steer: { views: {
    all: { knobs: ['steer'], auto: 'Sweep', slow: 10, still: 1, name: 'Steering', solid: ['steer', 'rack', ...both('fs_tie_', 'fs_knuckle_', 'hub_f', 'disc_f')], glass: ['sw_col', 'sw_seal', ...both('tyre_f', 'rim_f')], frame: ['steer', 'rack', ...both('fs_tie_')], cam: [16, 36, 24, 30], reads: ['rackmm', 'left', 'right', 'circle'], text: 'The wheel turns the pinion, the bar slides, and the tie rods turn both front wheels.' },
    rack: { knobs: ['steer'], auto: 'Sweep', slow: 10, still: 1, name: 'Rack', solid: ['rack', 'sw_out', 'sw_x3', 'sw_cy', 'sw_x2', ...both('fs_tie_in_', 'fs_tie_rod_')], open: ['rack'], glass: ['rk_hou', 'rk_mot', 'rk_bl', 'rk_br', 'rk_ecu'], frame: ['rk_hou'], cam: [158, 34, 150, 30], reads: ['rackmm', 'pinion', 'nut', 'assist'], text: 'You turn the pinion at one end. The motor turns the ball nut at the other, and each turn moves the bar 7 mm.' },
  } },
  corner: { views: { run: { knobs: ['height', 'steer'], auto: 'Bumps', slow: 10, still: 1, name: 'Suspension', cam: [40, 14, 36, 14], reads: ['camber', 'toe', 'spring', 'bend'], text: 'Five links leave the wheel one way to move, up and down, and their lengths decide how it tilts.' } } },
  shaft: { views: { run: { knobs: ['steer', 'height'], auto: 'Sweep', slow: 40, roll: 30, name: 'Joints', cam: [70, 22, 60, 20], reads: ['bend', 'inner', 'plunge', 'wrpm'], text: 'The balls stay in the plane halfway between the two shafts, so the wheel turns evenly at any angle.' } } },
  wheel: { views: { run: { knobs: ['speed', 'steer'], auto: 'Demo drive', slow: 10, name: 'Wheel', cam: [34, 12, 32, 12], reads: ['wrpm', 'wnm', 'steerw', 'power'], text: 'Tire, rim, hub and disc turn together. The caliper stands still.' } } },
  heat: { views: {
    heat: { ...pump, glass: [...pump.glass, 'hv_evap'], job: 'heat', knobs: ['outh', 'crpm'], free: ['outh'], name: 'Heat cabin', reads: ['tocabin', 'fromout', 'electric', 'cop'], pins: [['th_comp', 'Compressor'], ['hv_cond', 'Cabin condenser'], ['th_chill', 'Chiller'], ['th_rad', 'Radiator']], text: 'Refrigerant boils cold in the chiller and takes in heat. Compressed, it gives that heat to the cabin.' },
    cabin: { ...pump, glass: [...pump.glass, 'hv_cond'], job: 'cabin', knobs: ['outc', 'crpm'], free: ['outc'], name: 'Cool cabin', reads: ['fromcabin', 'toout', 'electric', 'cop'], pins: [['th_comp', 'Compressor'], ['hv_evap', 'Evaporator'], ['th_lcc', 'Liquid-cooled condenser'], ['th_rad', 'Radiator']], text: 'Refrigerant boils in the evaporator and takes heat out of the cabin air. Coolant takes it outside.' },
    battery: { ...pump, glass: [...pump.glass, 'hv_cond', 'hv_evap'], job: 'battery', knobs: ['outb', 'crpm'], free: ['outb'], name: 'Battery', reads: ['frombatt', 'toout', 'electric', 'charge'], pins: [['th_comp', 'Compressor'], ['th_chill', 'Chiller'], ['th_lcc', 'Liquid-cooled condenser'], ['th_rad', 'Radiator']], text: 'Fast charging heats the battery. The chiller takes that heat from its coolant and sends it outside.' },
  } },
  comp: { views: { run: { job: 'cabin', at: 35, knobs: ['crpm'], slow: 60, name: 'Compressor', solid: ['th_comp'], open: ['th_comp'], glass: ['th_comp_hou', 'th_comp_cov', 'th_comp_ic', 'th_comp_ib', 'th_comp_sta', 'th_comp_fx'], cam: [58, 18, 52, 20], reads: ['flow', 'plo', 'phi', 'electric'], text: 'One scroll circles inside the other without turning. The pockets between them shrink toward the middle and squeeze the gas.' } } },
  spin: { keep: 1 },
};
const MOTOR = [-1.25482, -.075, .296], FRONT = [1.25482, .053, .326], HOME = { motor: MOTOR, fmotor: FRONT }, TILT = Math.PI / 6;      // the middle of each motor; a lengthwise cut faces up and forward by 30 degrees
const SLOW = [.015, .108, .745], SAME = [.73, .77, .79], FAST = [.888, .12, .009], PACE = 'linear-gradient(90deg,#215ce0,#dee3e6 50%,#f26117)';
const GEARS = { cam: [-36, 26, -40, 24], reads: ['sidel', 'sider', 'ring', 'spiders'], key: 'd', pins: [['_sgl', 'Left side gear'], ['_sgr', 'Right side gear'], ['_sp1', 'Spider gear'], ['_ring', 'Ring gear', 1]] };
const KNOBS = {
  speed: { name: 'Speed', min: 0, max: 200, step: 1, unit: ' km/h' }, steer: { name: 'Steering', min: -385, max: 385, step: 1, unit: '°', mid: 1 }, rpm: { name: 'Speed', min: 0, max: 18000, step: 100, unit: ' rpm' },
  outh: { name: 'Outside', min: -20, max: 15, step: 1, unit: ' °C' }, outc: { name: 'Outside', min: 20, max: 45, step: 1, unit: ' °C' }, outb: { name: 'Outside', min: 20, max: 45, step: 1, unit: ' °C' }, crpm: { name: 'Compressor', min: 800, max: 8600, step: 100, unit: ' rpm' },
  torque: { name: 'Torque', min: -340, max: 340, step: 5, unit: ' Nm', mid: 1 }, pull: { name: 'Torque', min: -220, max: 220, step: 5, unit: ' Nm', mid: 1 }, height: { name: 'Height', min: -60, max: 60, step: 1, unit: ' mm', mid: 1 },
};

export class Play {
  /* h: what the page lends us (engine, assembly, helpers) */
  constructor(h) {
    Object.assign(this, h); const { a, e, man, table } = h; this.on = false; this.kind = null; this.view = null; this.mix = 0; this.glass = []; this.settled = true;
    this.motion = new Motion(a, table, man.spin, man.axles, man.diff); this.drive = new Drive(this.motion, man.ratio); this.last = {}; this.slow = 10; this.phase = 0; this.shell = 1; this.zero = new Float32Array(a.n.length);
    a.motion = this.motion; const $ = this.$; this.box = $('live'); this.btn = $('play'); this.btn.onclick = () => this.on ? this.stop() : this.start();
    this.set = { speed: 0, steer: 0, rpm: 6000, torque: 200, pull: 100, height: 0, outh: -10, outc: 35, outb: 30, crpm: 3000 }; this.rpm = 1500; this.spaces = {};
  }
  kindOf(i) {
    if (!i) return 'car'; const p = this.a.path(i).map(k => this.a.n[k].id), has = (...s) => s.some(x => p.includes(x));
    if (p[p.length - 1] === 'dur' || has('dur_sta') || p[p.length - 1] === 'dur_rot') return 'motor'; if (p[p.length - 1] === 'duf' || has('duf_sta') || p[p.length - 1] === 'duf_rot') return 'fmotor'; if (/^du[rf]_dif$/.test(p[p.length - 1])) return 'diff'; if (['thermal', 'th_man', 'hvac'].includes(p[p.length - 1])) return 'heat'; if (p[p.length - 1] === 'th_comp') return 'comp'; if (['rack', 'steer'].includes(p[p.length - 1])) return 'steer';
    const top = p[1], last = p[p.length - 1]; if (/^[fr]sus_[lr]$/.test(top) && p.length === 2) return 'corner'; if (/^shaft_/.test(top)) return 'shaft'; if (/^wheel_/.test(top) && p.length === 2) return 'wheel';
    const mine = new Set(this.a.under[i].filter(k => this.inSight(k, i))); return /^bearing_/.test(last) || this.motion.spins.some(q => (!q.only || p.includes(q.only)) && q.L.some(k => mine.has(k))) || this.motion.axles.some(q => q.L.some(k => mine.has(k))) ? 'spin' : null;
  }
  /* views whose parts depend on which corner of the car is open */
  spec(i) {
    const K = KINDS[this.kind]; if (K.keep) return null; const V = K.views[this.view]; if (V.solid || V.all) return V;
    if (this.kind === 'diff') { const u = this.a.n[i].id.slice(0, 3), x = u[2], half = (c) => x === 'f' ? [c[0] + 180, c[1], c[2] + 180, c[3]] : c; return { ...GEARS, ...V, x, solid: ['_sgl', '_sgr', '_sp1', '_sp2', '_xpin', '_far'].map(k => u + k).concat(both(`sh_${x}_cup_`)), glass: [u + '_case', u + '_ring'], frame: [u + '_case'], shell: 2.2, cam: half(GEARS.cam), pins: GEARS.pins.map(([k, ...q]) => [u + k, ...q]) }; }
    const top = this.a.n[this.a.path(i)[1]].id, s = top[top.length - 1], x = /^(fsus|shaft_f|wheel_f)/.test(top) ? 'f' : 'r', w = x + s, m = (c) => s === 'l' ? c : [-c[0], c[1], -c[2], c[3]], front = x === 'f', r = V.reads;
    if (this.kind === 'corner') return { ...V, w, knobs: front ? V.knobs : ['height'], solid: [`${x}sus_${s}`, `disc_${w}`, `hub_${w}`, `caliper_${w}`, `pads_${w}`, `shaft_${x}_${s}`, `bearing_${w}`], glass: [`tyre_${w}`, `rim_${w}`], cam: m(front ? V.cam : [140, 16, 146, 16]), text: V.text };
    if (this.kind === 'shaft') return { ...V, w, knobs: front ? V.knobs : ['height'], solid: [`shaft_${x}_${s}`], open: [`shaft_${x}_${s}`], glass: ['cup', 'bi', 'bo', 'out'].map(k => `sh_${x}_${k}_${s}`), cam: m(front ? V.cam : [110, 22, 120, 20]) };
    return { ...V, w, knobs: front ? V.knobs : ['speed'], solid: [`wheel_${w}`], glass: [], cam: m(front ? V.cam : [146, 12, 148, 12]), reads: front ? r : ['wrpm', 'wnm', 'rear', 'power'] };
  }

  start(kind, view) {
    const i = this.focus(); this.kind = kind || this.kindOf(i); if (!this.kind) return; const K = KINDS[this.kind]; this.on = true; this.settled = false; this.motion.opened = new Set(this.a.path(i).map(k => this.a.n[k].id));
    this.view = K.views ? (view && K.views[view] ? view : this.last[this.kind] || Object.keys(K.views)[0]) : null; this.btn.lastElementChild.textContent = 'Stop'; this.btn.classList.add('on');
    if (K.keep) { this.V = null; this.slow = 60; this.refresh(); return; }
    if (!this.kept) { this.kept = this.goalOpen.slice(); this.drive.t = 1.5; } this.goalOpen.fill(0); this.apply(); if (this.V.job) this.warm(); else this.load(K.field); if (this.V.space) this.deep();
  }
  /* put this view on stage */
  apply() {
    const i = this.focus(), V = this.V = this.spec(i), { a, id } = this, n = a.n.length, show = new Float32Array(n), force = new Set(); this.last[this.kind] = this.view;
    const down = (k) => { show[k] = 1; a.kids[k].forEach(down); };
    if (V.all) down(0); else { show[0] = 1; for (const s of V.solid) { const k = id(s); if (k < 0) continue; down(k); for (const p of a.path(k)) { show[p] = 1; force.add(p); } } for (const s of V.open || []) a.kids[id(s)].forEach(function go(k) { force.add(k); a.kids[k].forEach(go); }); }
    const glass = new Set((V.glass || []).flatMap(s => id(s) < 0 ? [] : a.under[id(s)])); for (const k of glass) show[this.e.leaves[k].node] = 0;
    this.show.set(show); this.force = force; this.glass = [...glass].filter(k => this.a.n[this.e.leaves[k].node].x !== 1 || (V.open || []).some(s => a.under[id(s)].includes(k))); if (this.glass.length) this.e.setGhost(this.glass);
    const whole = V.space ? ['dur_shaft', 'duf_shaft'] : [], C = HOME[this.kind], cut = V.cut ? V.solid.filter(s => !whole.includes(s)).flatMap(s => a.under[id(s)]) : []; this.cutLeaves = new Set(cut); this.e.U.uCutY.value = V.disc ? MOTOR[1] : -99; this.e.setCaps(V.space ? cut : []);
    if (V.space) { const n = [Math.cos(TILT), 0, Math.sin(TILT)]; this.e.U.uCutN.value.set(...n, C[0] * n[0] + C[2] * n[2]); } else if (V.fdisc) this.e.U.uCutN.value.set(0, 1, 0, FRONT[1]); else this.e.U.uCutN.value.set(0, 0, 0, 1);
    this.dim(!!(V.space || V.cage));
    this.bench = !!V.knobs?.includes('rpm'); this.auto = !!V.auto && !this.bench; this.drive.auto = this.auto && !V.still && !V.roll; if (V.slip) this.drive.want = { v: 0, wheel: 0 }; if (V.still || V.roll) this.drive.want = { v: (V.roll || 0) / 3.6, wheel: this.drive.want.wheel };
    const cam = this.wide() ? V.cam.slice(2) : V.cam.slice(0, 2); this.aim(cam[0], cam[1]); this.controls(); this.refresh();
  }
  frameBox() { const { a, id } = this, V = this.V; if (!V || V.all) return a.box(0, this.zero); let b = null; const names = V.floor ? null : V.frame || [...V.solid, ...(this.kind === 'corner' ? V.glass : [])]; if (!names) return a.box(0, this.zero);
    for (const s of names) { const k = id(s); if (k < 0) continue; const c = a.box(k, this.zero); b = b ? [0, 1, 2].map(j => Math.min(b[j], c[j])).concat([3, 4, 5].map(j => Math.max(b[j], c[j]))) : c; } return b; }

  stop(quiet) {
    if (!this.on) return; this.on = false; this.V = null; this.dim(false); this.force = null; this.cutLeaves = null; this.e.setCaps([]); this.btn.lastElementChild.textContent = 'Play'; this.btn.classList.remove('on'); this.box.hidden = true; this.$('key').hidden = this.$('plot').hidden = this.$('pins').hidden = true; if (this.disc) this.disc.visible = false; if (this.fdisc) this.fdisc.visible = false; for (const q of [...Object.values(this.spaces), this.rotor]) q?.meshes.forEach(m => { m.visible = false; }); if (this.tubes) this.tubes.visible = false; this.a.tints = null;
    if (this.kept) { this.goalOpen.set(this.kept); this.kept = null; } if (!quiet) this.back();
  }
  /* the working points of both motors for every view, and the field patterns for the pictures */
  async load(field) {
    const front = this.kind === 'fmotor'; if (field && (front ? this.ff : this.field)) return this.join(); if (this.loading) return; this.loading = true; const text = (b) => JSON.parse(new TextDecoder().decode(b));
    try {
      if (!this.info) { const [r, f] = await Promise.all([this.get('motor.json'), this.get('front.json')]); this.info = text(r); this.infoF = text(f); this.drive.f = new MotorMap(this.info); this.drive.g = new MotorMap(this.infoF); }
      if (field) { const raw = await this.gunzip(this.unpack(await this.get(front ? 'front.bin.txt' : 'motor.bin.txt')).buffer); if (front) this.ff = new FrontField(this.infoF, raw); else this.field = new MotorField(this.info, raw); this.join(); }
    } catch (x) { console.error(x); if (field) { this.fault = 'The field data did not load. Check the connection and press Play again.'; this.refresh(); } } this.loading = false;
    if (this.on && KINDS[this.kind].field && !(this.kind === 'fmotor' ? this.ff : this.field) && !this.fault) this.load(true);
  }
  /* the refrigerant tables, on the first look at the heat pump */
  async warm() {
    if (this.hp || this.loading) return; this.loading = true;
    try { this.hp = new HeatPump(JSON.parse(new TextDecoder().decode(await this.get('heat.json')))); this.tubes = this.hp.mesh(this.e); this.e.extra.push(this.tubes); this.fault = null; } catch (x) { console.error(x); this.fault = 'The heat pump data did not load. Check the connection and press Play again.'; }
    this.loading = false; this.refresh();
  }
  /* the field past the ends of the steel, the first time the 3D view is opened */
  async deep() {
    const kind = this.kind, front = kind === 'fmotor', from = front ? this.ff : this.field; if (this.space || this.diving || !from) return; this.diving = true;
    try { const S = new Space(from, await this.gunzip(this.unpack(await this.get(front ? 'front3d.bin.txt' : 'ends.bin.txt')).buffer)); this.e.extra.push(...S.mesh(this.e, ...HOME[kind], TILT)); this.spaces[kind] = S; this.fault = null; } catch (x) { console.error(x); this.fault = 'The 3D field did not load. Check the connection and press Play again.'; }
    this.diving = false; this.refresh(); if (this.on && this.V?.space && !this.space && !this.fault) this.deep();
  }
  get space() { return this.spaces[this.kind]; }
  join() {
    if (this.field && !this.disc) { this.disc = this.field.mesh(this.e, MOTOR[0], MOTOR[1] - .0001, MOTOR[2]); this.e.extra.push(this.disc); }
    if (this.ff && !this.fdisc) { this.fdisc = this.ff.mesh(this.e, FRONT[0], FRONT[1] + .0001, FRONT[2]); this.rotor = new Cage(this.infoF); this.e.extra.push(this.fdisc, ...this.rotor.mesh(this.e, ...FRONT, this.a.under[this.id('duf_cage')])); }
    this.fault = null; if (this.V?.space) this.deep(); this.refresh();
  }

  /* one frame */
  step(dt) {
    const m = this.motion, s = m.s, D = this.drive, V = this.V, soft = 1 - Math.exp(-dt * 6);
    this.mix += ((this.on && this.glass.length && V?.glass?.length ? 1 : 0) - this.mix) * soft; if (this.mix < .004 && !this.on) { this.mix = 0; if (this.glass.length) { this.glass = []; this.e.setGhost([]); } } this.shell += ((V?.shell || 1) - this.shell) * soft; this.e.U.uGhost.value = this.mix * this.shell;
    D.slip += ((this.on && V?.slip ? 1 : 0) - D.slip) * soft; if (Math.abs(D.slip - Math.round(D.slip)) < .002) D.slip = Math.round(D.slip);
    const grid = this.e.U.uGrid; grid.value += ((V?.floor ? 1 : 0) - grid.value) * soft; if (grid.value < .003) grid.value = 0;
    if (!this.on) {                       // roll to a stop, straighten the wheels
      D.want = { v: 0, wheel: 0 }; D.auto = false; D.bench = null; D.v *= Math.exp(-dt * 8); D.a = 0; D.wheelAt *= Math.exp(-dt * 9); if (Math.abs(D.wheelAt) < 2e-4) D.wheelAt = 0; for (const k in s.h) { s.h[k] *= Math.exp(-dt * 9); if (Math.abs(s.h[k]) < 2e-6) s.h[k] = 0; }
      s.rack = D.wheelAt * m.t.pin / TAU; D.path(); D.roll(dt / this.slow); m.solve(); const quiet = !D.wheelAt && !Object.values(s.h).some(Boolean) && !this.mix && !grid.value; if (quiet && D.v < .3) { D.v = 0; this.settled = true; } return;
    }
    if (!V) { const w = 5.5 * dt; for (const k of ['epb', 'comp', 'rear', 'fan', 'blower', 'drive', 'battery']) s[k] += w; s.front -= w; for (const k in s.turn) s.turn[k] += w; m.solve(); return; }
    this.slow *= Math.exp(Math.log(V.slow / this.slow) * soft); this.phase += dt; if (this.tubes && !(V.job && V.pins)) this.tubes.visible = false; if (!V.pins) this.a.tints = null; if (V.job) return this.pumping(dt, soft);
    D.bench = this.bench ? { rpm: this.set.rpm, torque: this.kind === 'fmotor' ? this.set.pull : this.set.torque, front: this.kind === 'fmotor' } : null;
    if (V.still || V.roll) { D.want.v = (V.roll || 0) / 3.6; if (this.auto && V.knobs.includes('steer')) D.want.wheel = Math.sin(this.phase * .75) * (V.knobs.includes('height') ? .75 : 1) * D.full; }
    const h = this.auto && V.knobs.includes('height') ? Math.sin(this.phase * 1.9) * .042 : V.knobs.includes('height') ? this.set.height / 1000 : 0; for (const k in s.h) s.h[k] += ((k === V.w ? h : 0) - s.h[k]) * (1 - Math.exp(-dt * 12));
    D.step(dt, this.slow); m.solve(); if (V.floor) D.ground(this.e.U); if (V.pins) { this.compare(); this.pin(); }
    if (V.disc && this.field) { const p = D.out.point; this.field.solve(s.rear, p.d, p.q, D.out.w); const n = id0(this, 'dur_sta'); this.field.show([this.a.off[n * 3], this.a.off[n * 3 + 1], this.a.off[n * 3 + 2]]); this.field.k.uMode.value = V.disc - 1; const top = [10, 20, 50, 100, 200].find(x => x >= D.out.w * .078) || 200; this.field.k.uEm.value = top; if (top !== this.top) { this.top = top; this.key(); } }
    if (this.disc) this.disc.visible = !!V.disc && this.arrived();
    const on = this.arrived(), P = D.out.pointF, th = s.front, field = 2 * th - D.beta, off = (name) => { const n = this.id(name) * 3; return this.a.off.slice(n, n + 3); }, show = (q, yes) => { q.fade.value += ((yes ? 1 : 0) - q.fade.value) * soft; q.meshes.forEach(m => { m.visible = yes; }); };
    if (this.fdisc) { this.fdisc.visible = !!V.fdisc && on; if (V.fdisc && P) { this.ff.solve(P.d, -P.q, field, th, -P.bar); this.ff.show(off('duf_sta')); this.ff.k.uMode.value = V.fdisc - 1; } }
    if (this.rotor) { const yes = !!V.cage && on && !!P; show(this.rotor, yes); if (yes) this.rotor.show(field, th, -P.bar, this.phase, off('duf_rot')); }
    for (const k in this.spaces) { const S = this.spaces[k], front = k === 'fmotor', p = front ? P : D.out.point, yes = !!V.space && k === this.kind && on && !!p; show(S, yes); if (yes) S.show(front ? this.ff.slices(p.d, -p.q, field, th, -p.bar) : this.field.slices(s.rear, p.d, p.q, D.out.w), off(front ? 'duf_sta' : 'dur_sta'), this.e); }
    if ((this.clock = (this.clock || 0) - dt) <= 0) { this.clock = .12; this.figures(); }
  }

  /* the heat pump: one steady state after another, and the turning of compressor, fans and pumps */
  pumping(dt, soft) {
    const V = this.V, H = this.hp, s = this.motion.s, w = dt / this.slow * TAU / 60; for (const [k, to] of [['vents', V.job === 'cabin' && V.pins ? 1 : 0], ['floor', V.job === 'heat' ? 1 : 0]]) s[k] += (to - s[k]) * soft; if (!H) return this.motion.solve();
    const out = V.at ?? this.set[V.knobs[0]], aim = this.auto ? H.thermostat(V.job, out) : this.set.crpm; this.rpm += (aim - this.rpm) * (1 - Math.exp(-dt * 2.5)); const S = H.at(V.job, out, this.rpm);
    s.comp += S.n * w; s.fan += 1900 * w; s.blower += 2600 * w; s.drive += 4200 * w; if (V.job === 'battery') s.battery += 4800 * w; this.motion.solve();
    if (V.pins) { H.flow(dt / this.slow, soft); this.tubes.visible = this.arrived(); const n = this.id('thermal') * 3, o = this.a.off; H.tubes.material.uniforms.uAt.value.set(o[n], o[n + 1], o[n + 2]); this.a.tints = new Map(H.tints(this.id).flatMap(([i, c]) => i < 0 ? [] : this.a.under[i].map(k => [k, c]))); this.pin(); }
    if ((this.clock = (this.clock || 0) - dt) <= 0) { this.clock = .12; this.figures(); if (V.plot) H.chart(this.$('plot').firstElementChild); }
  }
  /* the differential: what turns with a wheel takes a color for how much slower or faster than the ring gear it goes */
  compare() {
    const V = this.V, D = this.drive, l = D.pace(V.x + 'l'), r = D.pace(V.x + 'r'), m = (l + r) / 2, u = 'du' + V.x, T = this.a.tints = new Map(); for (const [s, p, far] of [['l', l, V.x === 'f'], ['r', r, V.x === 'r']]) {
      const t = clamp((p / m - 1) / V.ends[2], -1, 1), to = t < 0 ? SLOW : FAST, k = Math.abs(t) ** .8, c = [...SAME.map((q, i) => q + (to[i] - q) * k), .62]; for (const n of [`${u}_sg${s}`, `sh_${V.x}_cup_${s}`, far ? u + '_far' : '']) if (n) T.set(this.a.leafOf.get(this.id(n)), c); }
  }
  /* names beside the parts that matter in this view */
  pin() {
    const box = this.$('pins'), P = this.V.pins, m = this.e.U.uVP.value, W = innerWidth, H = innerHeight, S = this.safe(), wires = box.firstElementChild; box.hidden = !this.arrived(); if (box.hidden) return;
    while (box.children.length < P.length + 1) box.append(document.createElement('span')); [...box.children].forEach((c, i) => { if (i) c.hidden = i > P.length; }); this.mid ||= {};
    const q = P.map(([s, t, top], i) => { const k = this.id(s), b = this.mid[s] ||= this.a.box(k, this.zero), L = this.a.leafOf.get(k), c = [(b[0] + b[3]) / 2, (b[1] + b[4]) / 2, top ? b[5] - .008 : (b[2] + b[5]) / 2], x = top || L === undefined ? c : at(this.motion.pose[L], c), e = m.elements, w = e[3] * x[0] + e[7] * x[1] + e[11] * x[2] + e[15], u = ((e[0] * x[0] + e[4] * x[1] + e[8] * x[2] + e[12]) / w + 1) / 2 * W, v = (1 - (e[1] * x[0] + e[5] * x[1] + e[9] * x[2] + e[13]) / w) / 2 * H, el = box.children[i + 1]; if (el.textContent !== t) { el.textContent = t; el.w = 0; } el.w ||= el.offsetWidth; return { el, u, v, w: el.w }; });
    const cx = q.reduce((a, p) => a + p.u, 0) / q.length, cy = q.reduce((a, p) => a + p.v, 0) / q.length; for (const p of q) { const dx = p.u - cx, dy = p.v - cy, l = Math.hypot(dx, dy) || 1; p.x = clamp(p.u + dx / l * 58 - p.w / 2, S.x0, S.x1 - p.w); p.y = clamp(p.v + dy / l * 58 - 13, S.y0, S.y1 - 26); }
    q.sort((a, b) => a.y - b.y); for (let t = 0; t < 4; t++) for (let i = 0; i < q.length; i++) for (let j = i + 1; j < q.length; j++) { const a = q[i], b = q[j]; if (a.x < b.x + b.w + 6 && b.x < a.x + a.w + 6 && b.y - a.y < 30) { const d = (30 - (b.y - a.y)) / 2; a.y = Math.max(S.y0, a.y - d); b.y = Math.min(S.y1 - 26, b.y + d); } }
    if (!this.walls || (this.wallAge = (this.wallAge || 0) + 1) > 30) { this.wallAge = 0; this.walls = ['key', 'plot'].map(k => this.$(k)).filter(k => !k.hidden).map(k => k.getBoundingClientRect()); }      // keep clear of the legend and the chart
    for (const p of q) for (const o of this.walls) if (p.x < o.right + 6 && p.x + p.w > o.left - 6 && p.y < o.bottom + 6 && p.y + 26 > o.top - 6) { const ways = [[o.right + 8, p.y], [o.left - 8 - p.w, p.y], [p.x, o.bottom + 8], [p.x, o.top - 34]].filter(([x, y]) => x >= S.x0 && x + p.w <= S.x1 && y >= S.y0 && y + 26 <= S.y1); ways.sort((a, b) => Math.abs(a[0] - p.x) + Math.abs(a[1] - p.y) - Math.abs(b[0] - p.x) - Math.abs(b[1] - p.y)); if (ways[0]) [p.x, p.y] = ways[0]; }
    let d = ''; for (const p of q) { p.el.style.transform = `translate(${p.x.toFixed(1)}px,${p.y.toFixed(1)}px)`; const x = clamp(p.u, p.x + 8, p.x + p.w - 8), y = p.v < p.y ? p.y : p.v > p.y + 26 ? p.y + 26 : p.v; d += `M${p.u.toFixed(1)} ${p.v.toFixed(1)}L${x.toFixed(1)} ${y.toFixed(1)}M${(p.u - 3).toFixed(1)} ${p.v.toFixed(1)}a3 3 0 1 0 6 0a3 3 0 1 0 -6 0`; } for (const w of wires.children) w.setAttribute('d', d);
  }

  /* ---- panel */
  refresh() { const V = this.V; this.box.hidden = !this.on || !V; if (V) { this.key(); this.figures(); } this.page(); }
  say() { this.$('text').textContent = this.fault || ((KINDS[this.kind].field && !(this.kind === 'fmotor' ? this.ff : this.field)) || (this.V.space && !this.space) ? 'Loading the solved field…' : this.V.job && !this.hp ? 'Loading the refrigerant data…' : this.V.text); }
  key() { const V = this.V, k = this.$('key'), show = this.on && V?.key && (V.key === 'd' || (V.key === 't' ? this.hp : this.kind === 'fmotor' ? this.ff : this.field)), pins = this.on && V?.pins && (this.hp || !V.job); this.$('plot').hidden = !(this.on && V?.plot && this.hp); if (!pins) this.$('pins').hidden = true; this.$('slow').textContent = V && !V.still ? `${Math.round(V.slow)} times slower than real` : ''; k.hidden = !V; k.classList.toggle('bar', !!show); k.classList.toggle('top', V?.key === 't'); if (!show) return; k.style.setProperty('--ramp', V.key === 'd' ? PACE : V.key === 't' ? HEAT : RAMP[V.key]); const [l, r, t] = V.key === 'd' ? [V.ends[0], V.ends[1], 'Compared with the ring gear'] : V.key === 't' ? ['−30 °C', '85 °C', 'Temperature'] : V.key === 'b' ? ['0', '2.2 tesla', 'Magnetic flux density'] : V.key === 's' ? ['0.01', '2 tesla', 'Magnetic flux density, log scale'] : V.key === 'i' ? ['toward you', 'away from you', 'Current'] : V.key === 'j' ? ['0', DENSE + ' A/mm²', 'Current density in the metal'] : ['−' + (this.top || 50), '+' + (this.top || 50) + ' V/m', 'Electric field along the shaft']; k.children[1].textContent = t; k.children[3].children[0].textContent = l; k.children[3].children[1].textContent = r; }
  controls() {
    const V = this.V, K = KINDS[this.kind], kn = this.$('knobs'), vw = this.$('views'); this.inputs = {};
    kn.replaceChildren(...V.knobs.map(k => { const q = KNOBS[k], l = document.createElement('label'), t = document.createElement('span'), i = document.createElement('input'), o = document.createElement('output'); t.textContent = q.name; Object.assign(i, { type: 'range', min: q.min, max: q.max, step: q.step }); if (q.mid) i.className = 'mid';
      i.oninput = () => { this.set[k] = +i.value; if (this.auto && !V.free?.includes(k)) this.manual(k); this.push(k); this.paint(k); }; l.append(t, i, o); this.inputs[k] = [i, o]; return l; }));
    const names = Object.entries(K.views).map(([k, v]) => [v.name, k]); vw.replaceChildren(...(names.length > 1 ? names : []).map(([n, k]) => { const b = document.createElement('button'); b.textContent = n; b.setAttribute('aria-pressed', k === this.view); b.onclick = () => { if (this.view !== k) { this.view = k; this.apply(); if (this.V.space) this.deep(); } }; return b; }));
    if (V.auto) { const b = this.demo = document.createElement('button'); b.textContent = V.auto; b.className = 'auto'; b.setAttribute('aria-pressed', this.auto); b.onclick = () => { if (this.auto) this.manual(); else { this.auto = true; this.drive.auto = !V.still && !V.roll; this.phase = 0; b.setAttribute('aria-pressed', true); } }; vw.append(b); }
    vw.hidden = !vw.children.length; V.knobs.forEach(k => { if (this.bench) this.push(k); this.paint(k); });
  }
  /* the hand takes over from the demo: the slider that was moved goes where it was put, every other one keeps the value it has right now */
  manual(moved) { const D = this.drive; this.auto = false; D.auto = false; this.demo?.setAttribute('aria-pressed', false); for (const k of this.V.knobs) if (k !== moved && !this.inputs[k][0].matches(':active')) this.set[k] = this.now(k); for (const k of this.V.knobs) this.push(k); }
  now(k) { const D = this.drive; return k === 'speed' ? D.v * 3.6 : k === 'steer' ? -D.wheelAt * 360 / TAU : k === 'height' ? (this.motion.s.h[this.V.w] || 0) * 1000 : k === 'crpm' ? this.rpm : this.set[k]; }
  push(k) { const D = this.drive, x = this.set[k]; if (k === 'speed') D.want.v = x / 3.6; if (k === 'steer') D.want.wheel = -x / 360 * TAU; }
  paint(k) { const [i, o] = this.inputs[k], q = KNOBS[k], x = this.auto ? this.now(k) : this.set[k], p = (x - q.min) / (q.max - q.min) * 100; if (!i.matches(':active')) i.value = x; i.style.setProperty('--p', p + '%'); o.textContent = (k === 'steer' ? (Math.abs(x) < .5 ? '0' : n0(Math.abs(x))) : n0(x)) + (k === 'steer' ? '° ' + (x < -.5 ? 'left' : x > .5 ? 'right' : '') : q.unit); }
  figures() {
    const V = this.V; if (!V || this.box.hidden) return; const o = this.drive.out, D = this.drive, s = this.motion.s, w = V.w || 'rl', q = (axle) => this.motion.upright(axle, w[1] === 'l' ? s.rack : -s.rack, s.h[w] || 0), S = this.hp?.state; if (V.job ? !S : !o.point || (this.kind === 'fmotor' && this.bench && !o.pointF)) return;
    const turn = (s) => D.v / CAR.R * 60 / TAU * D.pace(V.x + s), pace = (s) => n0(Math.abs(turn(s)));
    const tilt = () => { const u = q(w[0]), y = [2 * (u[0] * u[1] - u[3] * u[2]), 1 - 2 * (u[0] ** 2 + u[2] ** 2), 2 * (u[1] * u[2] + u[3] * u[0])]; return { steer: Math.atan2(-y[0], y[1]) / TAU * 360, camber: Math.asin(y[2]) / TAU * 360 }; };
    const R = {
      tocabin: () => ['Into cabin', n1(S.qh / 1e3), 'kW'], fromcabin: () => ['Out of cabin', n1(S.qc / 1e3), 'kW'], fromout: () => ['Taken in', n1(S.qc / 1e3), 'kW'], toout: () => ['To outside', n1(S.qh / 1e3), 'kW'], frombatt: () => ['From battery', n1(S.qc / 1e3), 'kW'], electric: () => ['Electricity', n1(S.w / 1e3), 'kW'], cop: () => ['COP', n1(S.cop), ''], charge: () => ['Charging', n0(355 * Math.sqrt(S.qc / this.hp.d.pack) / 1e3), 'kW'],
      flow: () => ['Flow', n0(S.m), 'g/s'], plo: () => ['In', n1(S.lo), 'bar'], phi: () => ['Out', n1(S.hi), 'bar'],
      kmh: () => ['Speed', n0(D.v * 3.6), 'km/h'], power: () => ['Battery', n0(o.battery / 1e3), 'kW'], rear: () => ['Rear motor', n0(o.rear), 'Nm'], front: () => ['Front motor', n0(o.front), 'Nm'], wheel: () => ['Steering', deg(Math.abs(D.wheelAt)), ''], g: () => ['Sideways', n1(Math.abs(o.g) || 0).replace('0.0', '0'), 'g'],
      rpm: () => ['Speed', n0(o.rpm), 'rpm'], nm: () => ['Torque', n0(o.rear), 'Nm'], kw: () => ['Power', n0(o.mech / 1e3), 'kW'], eff: () => ['Efficiency', o.eff ? n0(o.eff * 100) : '–', '%'], volt: () => ['Voltage', n0(o.point.volt / Math.SQRT2), 'V'], amp: () => ['Current', n0(o.point.amps / Math.SQRT2), 'A'],
      famp: () => ['Current', n0(o.pointF.amps / Math.SQRT2), 'A'], slip: () => ['Slip', o.w ? n1(o.pointF.slip / (2 * o.w + o.pointF.slip) * 100) : '–', '%'], bar: () => ['In one bar', n0(Math.abs(o.pointF.bar) / Math.SQRT2), 'A'], loop: () => ['In the ring', n0(Math.abs(o.pointF.bar) / Math.SQRT2 * (this.rotor?.many || 0)), 'A'], cage: () => ['Rotor heat', n1(o.pointF.cage / 1e3), 'kW'],
      near: () => ['At the ends', this.space ? this.space.near().toFixed(2) : '–', 'T'],
      tooth: () => ['In the teeth', n1(o.point.tooth), 'T'], ratio: () => ['Gear ratio', '9.04', ''], circle: () => { const k = Math.abs(D.kappa), c = 2 * Math.hypot(1 / k + .798 + .12, CAR.base); return ['Circle', c < 100 ? n1(c) : '–', c < 100 ? 'm' : '']; },
      wrpm: () => ['Wheel', n0(D.v / CAR.R * 60 / TAU), 'rpm'], wnm: () => ['At wheels', n0(o.wheelTorque), 'Nm'], frpm: () => ['Motors', n0(o.rpm), 'rpm'], sidel: () => ['Left', pace('l'), 'rpm'], sider: () => ['Right', pace('r'), 'rpm'], ring: () => ['Ring gear', n0((turn('l') + turn('r')) / 2), 'rpm'], spiders: () => ['Spiders', n0(Math.abs(turn('l') - turn('r')) / 2 * this.motion.diff[1]), 'rpm'], rackmm: () => ['Rack', n0(Math.abs(s.rack) * 1000), 'mm'], pinion: () => ['Pinion', deg(Math.abs(D.wheelAt)), ''], nut: () => ['Ball nut', n1(Math.abs(s.rack) / .007), 'turns'], assist: () => ['Motor', n1(Math.abs(s.rack) / .007 * 64 / 26), 'turns'], left: () => ['Left wheel', deg(Math.abs(D.steer[0])), ''], right: () => ['Right wheel', deg(Math.abs(D.steer[1])), ''], steerw: () => ['Steered', deg(Math.abs(w === 'fr' ? D.steer[1] : D.steer[0])), ''],
      height: () => ['Height', n0(s.h[w] * 1000), 'mm'], camber: () => ['Tilt', n1(tilt().camber) + '°', ''], toe: () => ['Steer', n1(Math.abs(tilt().steer)) + '°', ''], spring: () => ['Spring', n0(this.motion.springs[w] * 1000), 'mm'], bend: () => ['Outer joint', deg(this.motion.joints[w][0]), ''], inner: () => ['Inner joint', deg(this.motion.joints[w][1]), ''], plunge: () => ['Slides', n1(this.motion.joints[w][2] * 1000), 'mm'],
    };
    const el = this.$('reads'); V.reads.forEach((k, i) => { const [t, v, u] = R[k](), d = el.children[i]; if (d.dataset.k !== k) { d.dataset.k = k; d.children[0].textContent = t; } d.children[1].firstChild.textContent = v; d.children[1].lastChild.textContent = u ? (u === '%' || u === '°' ? u : ' ' + u) : ''; });
    if (this.bench) for (const [k, x] of [['torque', o.rear], ['pull', o.front]]) if (this.inputs[k]) this.inputs[k][1].textContent = n0(x) + ' Nm';      // what the motor can give at this speed if (this.auto) V.knobs.forEach(k => this.paint(k));
  }
}
const id0 = (p, s) => p.id(s);
