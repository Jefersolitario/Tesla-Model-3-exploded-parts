// The currents in the front motor's rotor. All bars under one pole push their current into the ring at the end, and it comes back through the
// bars under the next pole. So a ring carries the sum of many bars. model/cage.py solved how the current spreads in the metal.
//
// Here the metal takes its color from how dense the current is, and arrows run along its loops, each loop for the same share of the current.
// They are drawn on the surface so that you can see them. The current itself fills the metal.
import * as THREE from 'three';
import { f, clamp, COLORS } from './paint.js';

const LOOPS = 5, SIDE = 3, ARC = 27, ROUND = .0018, LIFT = .0004, WIDE = .0011, GAPS = .0125;      // loops per pole, points along a bar and through a ring, edge of the ring, how far the arrows float over the metal, half their width, and one every so many metres
export const DENSE = 25;      // A/mm2 at the end of the scale
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };

export class Cage {
  constructor(info) {
    const c = this.c = info.cage, n = info.bars; this.w = 2 * Math.PI / n; this.many = 1 / (2 * Math.sin(this.w)); this.half = info.length / 2 + c.gap;      // many: a ring carries this many times the current of one bar
    const P = this.points = 2 * (SIDE + ARC), N = this.lines = 4 * LOOPS; this.at = new THREE.Vector3(); this.home = [0, 0, 0];
    this.pos = new Float32Array(N * (P + 1) * 2 * 3); this.run = new Float32Array(N * (P + 1) * 2 * 3); this.p = new Float64Array((P + 1) * 3); this.n = new Float64Array(P * 3);
  }
  /* a point on the surface of the cage: the angle, and how far along the skin from the first edge of the ring (negative: on the bars) */
  spot(th, s, o) {
    const [long, r0, r1] = this.c.ring, a = long - ROUND, b = a + ROUND * Math.PI / 2; let r = r1, y = s, nr = 1, ny = 0;
    if (s > b) { r = r1 - ROUND - (s - b); y = long; nr = 0; ny = 1; } else if (s > a) { const q = (s - a) / ROUND; nr = Math.cos(q); ny = Math.sin(q); r = r1 - ROUND + ROUND * nr; y = a + ROUND * ny; }
    const x = -Math.cos(th), z = -Math.sin(th); r += LIFT * nr; y += LIFT * ny; return [x * r, y, z * r, x * nr, ny, z * nr];      // this motor sits in the car turned round
  }
  /* the loops for the field at the electrical angle `field` and the rotor at th: every line stays inside a bar and hops to the next one as the field slips past */
  loops(field, th, size) {
    const { w, half, lines, points: P, pos, run, p, n } = this, [long, r0, r1] = this.c.ring, deep = long + (r1 - r0) * .72, show = smooth(20, 160, Math.abs(size)); let v = 0;
    for (let m = 0, line = 0; m < 4; m++) for (let l = 0; l < LOOPS; l++, line++) {
      const level = (l + .5) / LOOPS, near = Math.asin(level), base = field + Math.PI * m, way = (m % 2 ? -1 : 1) * (size < 0 ? -1 : 1); let alpha = show;
      const foot = (phi) => { const k = Math.round(((base + phi) / 2 - th) / w), q = 2 * (th + k * w) - base, lo = Math.sin(q - w), hi = Math.sin(q + w), u = clamp((level - lo) / (hi - lo), 0, 1); alpha *= smooth(0, .14, u) * smooth(0, .14, 1 - u); return th + k * w + (u - .5) * .022; };
      const a = foot(near), b = foot(Math.PI - near); let i = 0; const put = (ang, s, end) => { const q = this.spot(ang, s); for (let c = 0; c < 3; c++) { p[i * 3 + c] = c === 1 ? end * (half + q[1]) : q[c]; n[i * 3 + c] = c === 1 ? end * q[4] : q[3 + c]; } i++; };
      const ring = (end) => { for (let j = 0; j < ARC; j++) { const t = j / (ARC - 1), u = end < 0 ? t : 1 - t, phi = near + (Math.PI - 2 * near) * (.5 - .5 * Math.cos(Math.PI * u)), s = deep * Math.max(0, 1 - level / Math.sin(phi)); const keep = (d) => 1 - smooth(0, .3, d); put((base + phi) / 2 + (a - (base + near) / 2) * keep(u) + (b - (base + Math.PI - near) / 2) * keep(1 - u), s, end); } };
      // up one bar, round the ring at that end, down a bar of the next pole and round the other ring. Away from you is -y here
      for (let j = 0; j < SIDE; j++) put(a, -(2 * half) * (1 - (j + .5) / SIDE), -1); ring(-1); for (let j = 0; j < SIDE; j++) put(b, -(2 * half) * (j + .5) / SIDE, -1); ring(1);
      let long_ = 0; const len = [0]; for (let j = 1; j <= P; j++) { const x = j % P, d = Math.hypot(p[x * 3] - p[j * 3 - 3], p[x * 3 + 1] - p[j * 3 - 2], p[x * 3 + 2] - p[j * 3 - 1]); long_ += d; len.push(long_); }
      const count = this.count ||= []; count[l] ||= Math.max(4, Math.round(long_ / GAPS));
      for (let j = 0; j <= P; j++) {
        const x = j % P, A = (x + P - 1) % P, B = (x + 1) % P, t = [0, 1, 2].map(c => p[B * 3 + c] - p[A * 3 + c]), N = [n[x * 3], n[x * 3 + 1], n[x * 3 + 2]], s = [N[1] * t[2] - N[2] * t[1], N[2] * t[0] - N[0] * t[2], N[0] * t[1] - N[1] * t[0]], d = WIDE / (Math.hypot(...s) || 1);
        for (const e of [-1, 1]) { for (let c = 0; c < 3; c++) pos[v * 3 + c] = p[x * 3 + c] + e * s[c] * d; run[v * 3] = way * len[j] / long_ * count[l]; run[v * 3 + 1] = e; run[v * 3 + 2] = alpha; v++; }
      }
    }
  }

  mesh(engine, x, y, z, leaves) {
    this.home = [x, y, z]; const { r, z: up, j, area, gap, ring } = this.c, nr = r.length, nz = up.length, px = new Float32Array(nr * nz * 4); j.forEach((row, a) => row.forEach((q, b) => q.forEach((v, c) => { px[(a * nr + b) * 4 + c] = v; })));
    const J = new THREE.DataTexture(px, nr, nz, THREE.RGBAFormat, THREE.FloatType); J.needsUpdate = true; const U = engine.U, at = { value: this.at }; this.fade = { value: 0 }; this.th = { value: 0 }; this.wave = { value: new THREE.Vector2() }; this.time = { value: 0 };
    // the metal, painted over with the density of the current
    const skin = engine.skin(leaves, { uAt: at, uShow: this.fade, uTh: this.th, uWave: this.wave, uJ: { value: J } }, `${COLORS}
in vec3 vP,vN;uniform vec3 uAt,uEye;uniform float uTh,uShow;uniform vec2 uWave;uniform sampler2D uJ;out vec4 oC;
vec3 hot(float t){const vec3 a=vec3(.105,.095,.14),b=vec3(.36,.11,.30),c=vec3(.73,.17,.20),d=vec3(.96,.48,.12),e=vec3(1.,.86,.50);t=clamp(t,0.,1.);return t<.25?mix(a,b,t*4.):t<.5?mix(b,c,t*4.-1.):t<.75?mix(c,d,t*4.-2.):mix(d,e,t*4.-3.);}
vec3 J(int i,int k){return texelFetch(uJ,ivec2(clamp(i,0,${nr - 1}),clamp(k,0,${nz - 1})),0).xyz;}
void main(){
  vec3 q=vP-uAt;float e=abs(q.y)-${f(this.half)},r=length(q.xz),ph=atan(-q.z,-q.x),I;
  if(e<.0001){float w=${f(this.w)},j=floor((ph-uTh)/w+.5);I=abs(cos(2.*(j*w+uTh)-uWave.y))/${f(area)};}      // a bar carries one current all the way
  else{float a=clamp((r-${f(ring[1])})/${f(ring[2] - ring[1])},0.,1.)*${nr}.-.5,b=0.;int k=0;for(int i=0;i<${nz - 1};i++)if(e>float[](${up.map(v => f(v - gap)).join()})[i])k=i;
    float z0=float[](${up.map(v => f(v - gap)).join()})[k],z1=float[](${up.map(v => f(v - gap)).join()})[k+1];b=clamp((e-z0)/(z1-z0),0.,1.);int i=int(floor(a));a=clamp(a-float(i),0.,1.);
    vec3 c=mix(mix(J(i,k),J(i+1,k),a),mix(J(i,k+1),J(i+1,k+1),a),b);float p=2.*ph-uWave.y;I=length(vec3(c.x*sin(p),c.yz*cos(p)));}
  vec3 N=normalize(vN),V=normalize(uEye-vP);float l=.34+.66*pow(clamp(dot(N,normalize(V+vec3(0.,0.,.7))),0.,1.),.8);
  oC=vec4(shown(lin(hot(I*abs(uWave.x)/${DENSE.toFixed(1)})))*l,1.)*uShow;
}`);
    // the arrows
    const g = new THREE.BufferGeometry(), N = this.lines, S = (this.points + 1) * 2, ix = []; for (let l = 0; l < N; l++) for (let i = 0; i < this.points; i++) { const o = l * S + i * 2; ix.push(o, o + 1, o + 2, o + 1, o + 3, o + 2); }
    this.aP = new THREE.BufferAttribute(this.pos, 3).setUsage(THREE.DynamicDrawUsage); this.aR = new THREE.BufferAttribute(this.run, 3).setUsage(THREE.DynamicDrawUsage); g.setAttribute('position', this.aP); g.setAttribute('aRun', this.aR); g.setIndex(ix);
    const arrows = new THREE.Mesh(g, new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, transparent: true, depthWrite: false, side: THREE.DoubleSide, blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor, uniforms: { uVP: U.uVP, uAt: at, uShow: this.fade, uTime: this.time },
      vertexShader: 'precision highp float;in vec3 position,aRun;uniform mat4 uVP;uniform vec3 uAt;out vec3 vR;void main(){vR=aRun;gl_Position=uVP*vec4(position+uAt,1.);}',
      fragmentShader: `precision highp float;in vec3 vR;out vec4 oC;uniform float uShow,uTime;void main(){
  float v=abs(vR.y),x=vR.x-uTime+v*.24,u=fract(x),w=clamp(fwidth(vR.x)*1.2,.01,.25);float a=smoothstep(0.,.62,u)*smoothstep(.64+w,.64,u);      // each one fades in from its tail, and its tip runs ahead of its sides
  a=(.12+.88*a*a)*smoothstep(1.,.78,v)*vR.z*uShow;oC=vec4(vec3(1.55,1.5,1.42)*a,a);}` }));
    for (const m of [skin, arrows]) { m.frustumCulled = false; m.matrixAutoUpdate = false; m.visible = false; } return this.meshes = [skin, arrows];
  }
  /* one picture: field angle (electrical), rotor angle, size of the wave of bar currents (A), seconds since the start, and where the opened parts have moved the rotor */
  show(field, th, size, time, off) {
    this.loops(field, th, size); this.aP.needsUpdate = this.aR.needsUpdate = true; this.th.value = th % (2 * Math.PI); this.wave.value.set(size, field % (2 * Math.PI)); this.time.value = time * 2 % 1; this.at.set(this.home[0] + off[0], this.home[1] + off[1], this.home[2] + off[2]);
  }
}
