// A motor's field in space. The near half of the motor is taken away and only its field is left standing.
//
// Along the steel the lines lie flat, slice behind slice: those are the solutions of motor.js and front.js. Past the ends of the steel they
// are not flat any more. There model/field3d.py (rear motor) and model/front_3d.py (front motor) have solved the equations in three
// dimensions. For somebody who turns with the field it stands still as long as the load stays the same. So the page follows its lines
// through space once for every change of load and then only turns them.
import * as THREE from 'three';
import { RAD, clamp, between, corners } from './paint.js';

const POINTS = 40, STEP = .0011, MOST = 260;      // points kept of each line, how far apart they are followed (m), and for how many steps at most

export class Space {
  /* raw: waves around the shaft for every pair of currents that was solved, on a grid of heights over the steel and radii */
  constructor(field, raw) {
    const E = this.e = field.m.ends, n = E.id.length * E.iq.length * E.z.length * E.r.length * E.waves.length * 6; this.f = field; this.raw = new Int16Array(raw.buffer, raw.byteOffset, n);
    this.nf = E.angles; this.B = new Float32Array(E.z.length * E.r.length * (this.nf + 1) * 3); this.now = [NaN, NaN]; this.c = field.cut(); this.pole = 180 / E.pairs;
    this.lines = this.c.feet.length * this.c.turns.length; this.px = new Float32Array(POINTS * this.lines * 4); this.tex = new THREE.DataTexture(this.px, POINTS, this.lines, THREE.RGBAFormat, THREE.FloatType);
    this.turn = E.waves.map(h => Array.from({ length: this.nf + 1 }, (_, k) => { const a = h * (k / this.nf - .5) * Math.PI; return [Math.cos(a), Math.sin(a)]; }));
  }
  /* B past the end of the steel for currents d and q, on the grid; the picture repeats after one pole with the other sign */
  blend(d, q) {
    const E = this.e, nz = E.z.length, nr = E.r.length, nw = E.waves.length, nf = this.nf, back = q < 0, B = this.B; B.fill(0);      // braking is the mirror image of driving
    const [i, u] = between(E.id, d), [j, v] = between(E.iq, Math.abs(q)), sum = new Float64Array(6), four = corners(E.id.length, E.iq.length, i, j, u, v);
    for (let z = 0; z < nz; z++) for (let r = 0; r < nr; r++) for (let h = 0; h < nw; h++) {
      sum.fill(0); for (const [a, b, w] of four) { const o = ((((a * E.iq.length + b) * nz + z) * nr + r) * nw + h) * 6, s = w * E.scale[z] / 32767; for (let k = 0; k < 6; k++) sum[k] += s * this.raw[o + k]; }
      if (back) { sum[1] *= -1; sum[2] *= -1; sum[5] *= -1; }      // outwards and along the shaft even in the angle, around the shaft odd
      const o = (z * nr + r) * (nf + 1) * 3, T = this.turn[h]; for (let k = 0; k <= nf; k++) { const [c, s] = T[k], p = o + k * 3; B[p] += sum[0] * c - sum[1] * s; B[p + 1] += sum[2] * c - sum[3] * s; B[p + 2] += sum[4] * c - sum[5] * s; }
    }
  }
  /* B (x, y, along the shaft) at a point that turns with the field, z counted from the end of the steel */
  at(x, y, z, out) {
    const E = this.e, nr = E.r.length, nf = this.nf, R = Math.hypot(x, y), B = this.B; let ph = Math.atan2(y, x) / RAD / this.pole + .5, k = Math.floor(ph); const sg = k & 1 ? -1 : 1;
    const g = (ph - k) * nf, c = Math.min(nf - 1, Math.floor(g)), w = g - c; let a = 0; while (a < E.z.length - 2 && z > E.z[a + 1]) a++; let b = 0; while (b < nr - 2 && R > E.r[b + 1]) b++;
    const p = clamp((z - E.z[a]) / (E.z[a + 1] - E.z[a]), 0, 1), q = clamp((R - E.r[b]) / (E.r[b + 1] - E.r[b]), 0, 1), row = (nf + 1) * 3, o = (a * nr + b) * row + c * 3, up = nr * row; let br = 0, bt = 0, bz = 0;
    for (let e = 0; e < 8; e++) { const m = (e & 1 ? w : 1 - w) * (e & 2 ? q : 1 - q) * (e & 4 ? p : 1 - p), i = o + (e & 1 ? 3 : 0) + (e & 2 ? row : 0) + (e & 4 ? up : 0); br += m * B[i]; bt += m * B[i + 1]; bz += m * B[i + 2]; }
    const cs = x / R, sn = y / R; out[0] = sg * (br * cs - bt * sn); out[1] = sg * (br * sn + bt * cs); out[2] = sg * bz; return Math.hypot(br, bt, bz);
  }
  /* follow the lines that leave the steel until they come back to it */
  trace() {
    const px = this.px, b = [0, 0, 0], path = new Float32Array((MOST + 1) * 5), far = this.e.r[this.e.r.length - 1], high = this.e.z[this.e.z.length - 1]; let L = 0;
    for (const R of this.c.feet) for (const t of this.c.turns) {
      let x = R * Math.cos(t * RAD), y = R * Math.sin(t * RAD), z = .0003, m = this.at(x, y, z, b), n = 0, len = 0; const way = b[2] >= 0 ? 1 : -1;
      const keep = () => { path[n * 5] = x; path[n * 5 + 1] = y; path[n * 5 + 2] = z; path[n * 5 + 3] = m; path[n * 5 + 4] = len; n++; }; keep();
      while (n <= MOST) { let s = way * STEP / 2 / Math.max(m, 1e-9); this.at(x + b[0] * s, y + b[1] * s, z + b[2] * s, b); s = way * STEP / Math.max(Math.hypot(...b), 1e-9); x += b[0] * s; y += b[1] * s; z += b[2] * s; len += STEP; m = this.at(x, y, z, b); keep(); if (z <= 0 || z > high || Math.hypot(x, y) > far || Math.hypot(x, y) < this.e.r[0]) break; }
      let j = 0; for (let i = 0; i < POINTS; i++) { const s = i / (POINTS - 1) * len; while (j < n - 2 && path[j * 5 + 9] < s) j++; const u = clamp((s - path[j * 5 + 4]) / Math.max(path[j * 5 + 9] - path[j * 5 + 4], 1e-9), 0, 1), o = (L * POINTS + i) * 4; for (let k = 0; k < 4; k++) px[o + k] = path[j * 5 + k] * (1 - u) + path[j * 5 + 5 + k] * u; } L++;
    }
    this.tex.needsUpdate = true;
  }

  /* the slices and the lines past the ends, around the point (x, y, z) in the middle of the motor */
  mesh(engine, x, y, z, tilt) {
    const F = this.f, { r, length } = F.m, U = engine.U, { slices: cuts, steps, way, kinds: [[S0, R0], [S1, R1]] } = this.c, n = cuts.length; this.home = [x, y, z]; this.L = length; const at = this.at0 = { value: new THREE.Vector3(x, y, z) }, order = this.order = { value: cuts.map((_, k) => k) }; this.th = { value: [0, 0, 0, 0] }; this.end = { value: 0 };
    const add = { transparent: true, depthWrite: false, side: THREE.DoubleSide, blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor };
    // half discs, seen through: only their lines are drawn
    const R = r.rso, g = new THREE.InstancedBufferGeometry(); g.instanceCount = n; g.setAttribute('position', new THREE.BufferAttribute(new Float32Array([-R, 0, 0, R, 0, 0, R, R, 0, -R, R, 0]), 3)); g.setIndex([0, 1, 2, 0, 2, 3]);
    const slices = new THREE.Mesh(g, new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, ...add, uniforms: { uVP: U.uVP, uAt: at, uOrder: order, uTh: this.th, uSize: this.size = { value: 1 }, uShow: this.fade = { value: 0 }, uS0: { value: S0 }, uR0: { value: R0 }, uS1: { value: S1 }, uR1: { value: R1 }, ...F.shapes() },
      vertexShader: `precision highp float;precision highp int;in vec3 position;uniform mat4 uVP;uniform vec3 uAt;uniform int uOrder[${n}];out vec2 vQ;flat out int vK;flat out float vEnd;
const float Y[${n}]=float[](${cuts.map(q => (q[0] * length).toFixed(5)).join()});const int K[${n}]=int[](${cuts.map(q => q[1]).join()});
void main(){int i=uOrder[gl_InstanceID];vec2 t=vec2(${(-Math.sin(tilt)).toFixed(6)},${Math.cos(tilt).toFixed(6)}),n=vec2(${Math.cos(tilt).toFixed(6)},${Math.sin(tilt).toFixed(6)});vec2 q=t*position.x+n*position.y;vQ=vec2(q.x*${way.toFixed(1)},-q.y);vK=K[i];vEnd=abs(Y[i])>${(length * .49).toFixed(5)}?1.:0.;gl_Position=uVP*vec4(uAt+vec3(q.x,Y[i],q.y),1.);}`,
      fragmentShader: `${F.glsl()}
in vec2 vQ;flat in int vK;flat in float vEnd;out vec4 oC;uniform sampler2D uS0,uR0,uS1,uR1;uniform float uTh[4],uShow,uSize;
void main(){
  float r=length(vQ);if(r>RSO||r<RRI)discard;float ph=atan(vQ.y,vQ.x),s,k;vec4 F=vK==0?fieldAt(uS0,uR0,r,ph,uTh[0],uTh[1],s,k):fieldAt(uS1,uR1,r,ph,uTh[2],uTh[3],s,k);
  float step_=uSize<.62?${steps[0].toFixed(5)}:${steps[1].toFixed(5)},B=length(F.yz),a=F.x/step_,w=length(vec2(dFdx(a),dFdy(a))),d=abs(a-floor(a)-.5)/max(w,1e-5);
  float l=clamp(.62+.75*uSize-d,0.,1.)*smoothstep(.02,.12,B)*smoothstep(.62,.25,w);
  // a faint trace of the steel that was taken away, on the two end faces only
  float px=length(fwidth(vQ))*.7071,g=clamp(1.2-outlines(r,ph,s,k)/px,0.,1.)*vEnd*.16;
  vec3 c=lin(glow(B))*(1.15+.75*smoothstep(.2,1.6,B));float al=l*.92;
  oC=vec4(mix(vec3(.55,.6,.68)*g,c*al,al),max(al,g))*uShow;
}` }));
    // the lines past the ends: flat ribbons that always face you, one set for one pole, repeated for every pole and both ends
    const N = this.lines, poles = 2 * this.e.pairs, rib = new THREE.InstancedBufferGeometry(), pos = [], ix = []; for (let i = 0; i < POINTS; i++) { pos.push(i, -1, 0, i, 1, 0); if (i) { const o = i * 2; ix.push(o - 2, o - 1, o, o - 1, o + 1, o); } }
    rib.setAttribute('position', new THREE.BufferAttribute(new Float32Array(pos), 3)); rib.setIndex(ix); rib.instanceCount = N * poles * 2;
    const ends = new THREE.Mesh(rib, new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, ...add, uniforms: { uVP: U.uVP, uAt: at, uL: { value: this.tex }, uEnd: this.end, uSize: this.size, uShow: this.fade, uPx: this.pixel = { value: new THREE.Vector2(1, 1) } },
      vertexShader: `precision highp float;precision highp int;precision highp sampler2D;in vec3 position;uniform mat4 uVP;uniform vec3 uAt;uniform sampler2D uL;uniform float uEnd,uSize;uniform vec2 uPx;out float vS,vB,vA;
vec4 spot(int i,int line,int copy){vec4 p=texelFetch(uL,ivec2(clamp(i,0,${POINTS - 1}),line),0);float a=uEnd+float(copy%${poles})*${(this.pole * RAD).toFixed(8)},c=cos(a),s=sin(a);vec2 q=vec2(p.x*c-p.y*s,p.x*s+p.y*c);return uVP*vec4(uAt+vec3(q.x*${way.toFixed(1)},(copy<${poles}?1.:-1.)*(${(length / 2).toFixed(5)}+max(p.z,0.)),-q.y),1.);}
void main(){int line=gl_InstanceID%${N},copy=gl_InstanceID/${N},i=int(position.x+.5);vec4 p=spot(i,line,copy),a=spot(i-1,line,copy),b=spot(i+1,line,copy);
  vec2 d=(b.xy/b.w-a.xy/a.w)*uPx;float len=length(d);d=len>1e-5?d/len:vec2(1.,0.);vB=texelFetch(uL,ivec2(i,line),0).w;vS=position.y;vA=smoothstep(.0012,.012,vB);
  if(uSize<.62&&line%2==1)vA=0.;      // a small picture gets half the lines
  float w=vA>0.?.35+1.15*uSize:0.;p.xy+=vec2(-d.y,d.x)*position.y*w/uPx*p.w;gl_Position=p;}`,
      fragmentShader: `precision highp float;precision highp int;precision highp sampler2D;
vec3 lin(vec3 c){return mix(c/12.92,pow((c+.055)/1.055,vec3(2.4)),step(.04045,c));}
GLOW
in float vS,vB,vA;out vec4 oC;uniform float uShow;void main(){float a=smoothstep(1.,.35,abs(vS))*vA*.95*uShow;oC=vec4(lin(glow(vB))*(1.25+.8*smoothstep(.05,.8,vB))*a,a);}`.replace('GLOW', F.glsl().match(/vec3 glow[\s\S]*?\n {2}return[^\n]*\n/)[0]) }));
    for (const m of [slices, ends]) { m.frustumCulled = false; m.matrixAutoUpdate = false; m.visible = false; } return this.meshes = [slices, ends];
  }
  /* one picture. now: what the motor's own `slices` gave back; off: where the opened parts have moved the motor */
  show(now, off, engine) {
    if (!(Math.abs(now.d - this.now[0]) + Math.abs(now.q - this.now[1]) < 1)) { this.now = [now.d, now.q]; this.blend(now.d, now.q); this.trace(); }
    this.th.value = now.angles; this.end.value = now.end; const at = this.at0.value; at.set(this.home[0] + off[0], this.home[1] + off[1], this.home[2] + off[2]);
    const eye = engine.U.uEye.value, far = this.c.slices.map((s, k) => [Math.abs(eye.y - at.y - s[0] * this.L), k]).sort((a, b) => b[0] - a[0]); this.order.value = far.map(s => s[1]); const T = engine.live, cam = engine.cam; this.pixel.value.set(T.width / 2, T.height / 2);
    this.size.value = clamp(this.L * T.height / (2 * Math.tan(cam.fov * RAD / 2) * eye.distanceTo(at)) / 330, .3, 1.6);      // how large the motor is on the screen: small pictures get thinner and fewer lines
  }
  /* flux density a little way out from the end of the steel: the highest around the gap, 5 mm away (T) */
  near() { const out = [0, 0, 0]; let m = 0; for (let t = 0; t < 20; t++) for (const R of this.c.gap) { const a = (t / 20 - .5) * this.pole * RAD; m = Math.max(m, this.at(R * Math.cos(a), R * Math.sin(a), .005, out)); } return m; }
}
