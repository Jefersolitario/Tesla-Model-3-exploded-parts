// The part tree: which part belongs to what, how far each level is pulled apart,
// and where everything sits right now.
const ONE = [1, 1, 1], ZERO = [0, 0, 0], REST = [0, 0, 0, 1, 0, 0, 0];
const ease = (t) => t <= 0 ? 0 : t >= 1 ? 1 : t * t * t * (t * (6 * t - 15) + 10);

export class Assembly {
  constructor(engine) {
    this.e = engine; this.n = engine.nodes; this.kids = this.n.map(() => []);
    this.n.forEach((n, i) => { n.i = i; n.o = n.o || [0, 0, 0]; n.w = n.w || [0, 1]; if (n.p >= 0) this.kids[n.p].push(i); });
    this.k = [1, 1, 1];                                      // stretch of the top level, set to suit the screen shape
    this.up = new Float32Array(this.n.length);               // extra height so an opened group clears the floor
    this.leafOf = new Map(); engine.leaves.forEach((L, k) => this.leafOf.set(L.node, k));
    this.open = new Float32Array(this.n.length);            // 0 closed .. 1 fully apart, per group
    this.fade = new Float32Array(this.n.length).fill(1);    // visibility of a branch
    this.hi = new Float32Array(this.n.length);
    this.off = new Float32Array(this.n.length * 3); this.lift = new Float32Array(3);
    this.under = this.n.map((_, i) => { const r = []; const go = (k) => { if (this.leafOf.has(k)) r.push(this.leafOf.get(k)); this.kids[k].forEach(go); }; go(i); return r; });
    this.motion = null; this.cut = null;                    // poses of the moving parts (motion.js), and parts to cut open
  }
  path(i) { const r = []; while (i >= 0) { r.unshift(i); i = this.n[i].p; } return r; }
  isGroup(i) { return this.kids[i].length > 0; }
  /* how far part i has moved out of its parent, given how open the parent is */
  step(i, op) {
    const n = this.n[i], t = ease((op - n.w[0]) / (n.w[1] - n.w[0])), k = n.p === 0 ? this.k : ONE; let x = n.o[0] * t, y = n.o[1] * t, z = n.o[2] * t;
    if (n.o2) { const u = ease((op - n.w2[0]) / (n.w2[1] - n.w2[0])); x += n.o2[0] * u; y += n.o2[1] * u; z += n.o2[2] * u; }
    return [x * k[0], y * k[1], z * k[2]];
  }
  /* offsets accumulate down the tree */
  update() {
    const { n, off, open, e } = this;
    for (let i = 0; i < n.length; i++) {
      const p = n[i].p; let x = 0, y = 0, z = 0;
      if (p >= 0) { const d = this.step(i, open[p]); x = off[p * 3] + d[0]; y = off[p * 3 + 1] + d[1]; z = off[p * 3 + 2] + d[2]; }
      z += this.up[i];
      off[i * 3] = x; off[i * 3 + 1] = y; off[i * 3 + 2] = z;
    }
    const eff = this.eff || (this.eff = new Float32Array(n.length)), eh = this.eh || (this.eh = new Float32Array(n.length));
    for (let i = 0; i < n.length; i++) { const p = n[i].p, h = this.force?.has(i) ? 0 : n[i].x, op = p >= 0 ? open[p] : 1;   // x: hidden while its group is closed
      eff[i] = this.fade[i] * (p >= 0 ? eff[p] : 1) * (h ? (h === 1 ? (op > .004 ? 1 : 0) : Math.min(1, Math.max(0, (op - .15) * 3))) : 1); eh[i] = Math.max(this.hi[i], p >= 0 ? eh[p] : 0); }
    const mo = this.motion;
    e.leaves.forEach((L, k) => {
      const i = L.node, T = mo ? mo.pose[k] : REST, B = mo && mo.bend.get(k); let x = off[i * 3], y = off[i * 3 + 1], z = off[i * 3 + 2];
      if (B) e.bend(k, B[0], [B[0][4] + x, B[0][5] + y, B[0][6] + z], B[1], B[2]);      // held at both ends
      e.setPart(k, x + T[4], y + T[5], z + T[6], eff[i], eh[i] + (B ? 2 : 0) + (this.cut?.has(k) ? 4 : 0) + (this.tints?.has(k) ? 8 : 0), T, ZERO); if (this.tints?.has(k)) e.tint(k, this.tints.get(k));
    });
    e.commit();
  }
  leafVisible(k) { return this.eff[this.e.leaves[k].node] > .002; }
  /* world box of a branch, now (or at a given openness) */
  box(i, target) {
    const b = [1e9, 1e9, 1e9, -1e9, -1e9, -1e9], n = this.n, opn = target || this.open;
    const offOf = (k) => { let x = 0, y = 0, z = 0; while (k >= 0 && n[k].p >= 0) { const d = this.step(k, opn[n[k].p]); x += d[0]; y += d[1]; z += d[2]; k = n[k].p; } return [x, y, z]; };
    for (const l of this.under[i]) { const L = this.e.leaves[l], o = offOf(L.node), q = L.box; b[0] = Math.min(b[0], q.min.x + o[0]); b[1] = Math.min(b[1], q.min.y + o[1]); b[2] = Math.min(b[2], q.min.z + o[2]); b[3] = Math.max(b[3], q.max.x + o[0]); b[4] = Math.max(b[4], q.max.y + o[1]); b[5] = Math.max(b[5], q.max.z + o[2]); }
    return b;
  }
  /* box of everything visible, for the shadow camera */
  visBox() { let b = [1e9, 1e9, 1e9, -1e9, -1e9, -1e9]; this.e.leaves.forEach((L, k) => { if (!this.leafVisible(k)) return; const i = L.node, x = this.off[i * 3], y = this.off[i * 3 + 1], z = this.off[i * 3 + 2], q = L.box; b[0] = Math.min(b[0], q.min.x + x); b[1] = Math.min(b[1], q.min.y + y); b[2] = Math.min(b[2], q.min.z + z); b[3] = Math.max(b[3], q.max.x + x); b[4] = Math.max(b[4], q.max.y + y); b[5] = Math.max(b[5], q.max.z + z); }); return b; }
  id(s) { return this.n.findIndex(n => n.id === s); }
}
