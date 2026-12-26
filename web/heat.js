// The heat pump at work. model/heat_cycle.py worked out the refrigerant cycle for every outside temperature and compressor speed;
// here the pipes fill with refrigerant and coolant that move at the speed the mass flow gives, colored by temperature.
import * as THREE from 'three';

const clamp = (x, a, b) => Math.min(b, Math.max(a, x)), mix = (a, b, t) => a + (b - a) * t;
/* temperature colors: blue below room temperature, orange and red above it, nearly white at 20 C */
const STOPS = [[-30, .10, .16, .62], [-10, .13, .36, .88], [8, .42, .68, .97], [20, .87, .89, .90], [34, .99, .72, .30], [55, .95, .38, .09], [85, .74, .06, .10]];
export const HEAT = 'linear-gradient(90deg,#1a299e,#215ce0 17%,#6baef7 33%,#dee3e6 43.5%,#fcb84d 56%,#f26117 74%,#bd0f1a)';
const lin = (c) => c <= .04045 ? c / 12.92 : ((c + .055) / 1.055) ** 2.4;
export function shade(t) { let i = 0; while (i < STOPS.length - 2 && t > STOPS[i + 1][0]) i++; const a = STOPS[i], b = STOPS[i + 1], u = clamp((t - a[0]) / (b[0] - a[0]), 0, 1); return [1, 2, 3].map(k => lin(mix(a[k], b[k], u))); }

/* Every line on the picture: which jobs use it, the way it flows, what is in it, and the temperature at both ends.
   kinds: 0 liquid, 1 gas, 2 both at once, 3 air */
const M = {                              // short runs inside the manifold, the accumulator and the compressor
  to_hot: [[1.503, -.122, .518], [1.530, -.122, .518], [1.545, -.133, .545], [1.545, -.133, .606]], back_chill: [[1.525, -.109, .606], [1.525, -.109, .580], [1.543, -.060, .575], [1.543, .148, .575], [1.530, .105, .558], [1.516, .105, .558]],
  chill_acc: [[1.516, -.005, .582], [1.532, -.030, .570], [1.530, -.092, .520], [1.503, -.092, .514]], to_lcc: [[1.503, -.122, .518], [1.535, -.105, .530], [1.532, -.0615, .584], [1.512, -.0615, .584]],
  lcc_feed: [[1.512, -.1335, .556], [1.532, -.128, .560], [1.545, -.085, .580], [1.545, -.085, .606]], cold_acc: [[1.525, -.061, .606], [1.525, -.070, .560], [1.522, -.092, .520], [1.503, -.092, .514]],
  lcc_chill: [[1.512, -.1335, .556], [1.535, -.110, .565], [1.543, -.030, .575], [1.543, .148, .575], [1.530, .105, .558], [1.516, .105, .558]],
  acc: [[1.424, -.195, .722], [1.424, -.195, .600], [1.437, -.195, .575], [1.450, -.195, .600], [1.450, -.195, .722]],
};
const LINES = {
  // name: { jobs: { job: [way, kind, T start, T end, stream] } }     stream picks the speed: which density, which mass flow
  discharge: { all: [1, 1, 't2', 't2', 'gas2'] }, suction_a: { all: [1, 1, 'te', 'te', 'gas1'] }, suction_b: { all: [1, 1, 't1', 't1', 'gas1'] }, acc: { all: [1, 1, 'te', 't1', 'gas1'] },
  to_hot: { heat: [1, 1, 't2', 't2', 'gas2'] }, hot: { heat: [1, 1, 't2', 't2', 'gas2'] }, back: { heat: [1, 0, 't3', 't3', 'liq'] }, back_chill: { heat: [1, 2, 't3', 'te', 'liq'] }, chill_acc: { heat: [1, 1, 'te', 'te', 'gas1'], battery: [1, 1, 'te', 'te', 'gas1'] },
  to_lcc: { cabin: [1, 1, 't2', 't2', 'gas2'], battery: [1, 1, 't2', 't2', 'gas2'] }, lcc_feed: { cabin: [1, 0, 't3', 't3', 'liq'] }, feed: { cabin: [1, 0, 't3', 't3', 'liq'] }, cold: { cabin: [1, 1, 'te', 't1', 'gas1'] }, cold_acc: { cabin: [1, 1, 't1', 't1', 'gas1'] }, lcc_chill: { battery: [1, 2, 't3', 'te', 'liq'] },
  rad_out: { heat: [1, 0, 'ci', 'ci', 'cool'], cabin: [1, 0, 'hi_', 'hi_', 'cool'], battery: [1, 0, 'hi_', 'hi_', 'cool'] }, drive_up: { heat: [1, 0, 'ci', 'ci', 'cool'], cabin: [1, 0, 'hi_', 'hi_', 'cool'], battery: [1, 0, 'hi_', 'hi_', 'cool'] },
  rad_in: { heat: [1, 0, 'co', 'co', 'cool'], cabin: [1, 0, 'ho', 'ho', 'cool'], battery: [1, 0, 'ho', 'ho', 'cool'] },
  bat_in: { battery: [1, 0, 'co', 'co', 'cool'] }, bat_out: { battery: [1, 0, 'ci', 'ci', 'cool'] }, bat_up: { battery: [1, 0, 'ci', 'ci', 'cool'] },
};

export class HeatPump {
  constructor(data) {
    this.d = data; this.i = Object.fromEntries(data.keys.map((k, i) => [k, i])); this.state = null; const P = data.paths, lines = [];
    const add = (name, p, r, spec, extra = {}) => lines.push({ name, p, r, spec, ...extra });
    for (const [n, spec] of Object.entries(LINES)) add(n, P[n] ? P[n].p : M[n], P[n] ? P[n].r + .0009 : .0062, spec);
    // air through the radiator: straight across it, warmed or cooled on the way
    const [a, b, c, e] = data.place.rad, at = (u, v) => [0, 1, 2].map(k => mix(mix(a[k], b[k], u), mix(c[k], e[k], u), v)), n = [.788, 0, .616];
    for (let i = 0; i < 7; i++) for (let j = 0; j < 3; j++) { const q = at(.10 + i * .133, .16 + j * .34), s = .30 + .05 * ((i * 3 + j * 2) % 4) / 4; add('air_rad', [0, .25, .5, .75, 1].map(t => { const w = mix(s, -.22, t); return [q[0] + n[0] * w, q[1], q[2] + n[2] * w * (w < 0 ? .4 : 1)]; }), .0036, { heat: [1, 3, 'out', 'after', 'air'], cabin: [1, 3, 'out', 'after', 'air'], battery: [1, 3, 'out', 'after', 'air'] }, { turn: .58 }); }
    // air through the climate unit: in at the cowl, through fan, evaporator and cabin condenser, out to the floor or the vents
    for (let i = 0; i < 6; i++) { const y = -.100 + i * .040, z = .575 + (i % 3) * .040, q = i < 3 ? -1 : 1, start = [[1.02, -.235 - i * .012, .815], [.90, -.270 - (i % 3) * .008, .835], [.862 + .018 * (i % 3 - 1), -.275 + .012 * (i % 2), .770], [.865, -.262, .706], [.930, -.215, .690], [.972, -.150 + i * .018, .668], [.966, y, z], [.930, y, z], [.872, y, z]];
      add('air_low', [...start, [.815, y, z - .03], [.802, y * .9 + q * .02, .500], [.800, q * (.066 + (i % 3) * .014), .440], [.735, q * (.10 + (i % 3) * .03), .395], [.600, q * (.14 + (i % 3) * .05), .385]], .0034, { heat: [1, 3, 'air0', 'air1', 'vent'] }, { cross: .872 });
      add('air_up', [...start, [.815, y, z + .03], [.800, y * 1.2 + q * .03, .735], [.780, q * (.190 + (i % 3) * .022), .752], [.700, q * (.205 + (i % 3) * .034), .768], [.560, q * (.215 + (i % 3) * .055), .790]], .0034, { cabin: [1, 3, 'air0', 'air1', 'vent'] }, { cross: .930 }); }
    this.lines = lines; this.off = new Float64Array(lines.length); this.on = new Float64Array(lines.length);
  }

  /* the working point between the calculated ones */
  at(job, out, rpm) {
    const J = this.d.jobs[job], pick = (list, x) => { let i = 0; while (i < list.length - 2 && x > list[i + 1]) i++; return [i, clamp((x - list[i]) / (list[i + 1] - list[i]), 0, 1)]; }, [i, u] = pick(J.out, out), [j, v] = pick(this.d.rpm, rpm), r = J.rows, s = {};
    this.d.keys.forEach((k, q) => { s[k] = mix(mix(r[i][j][q], r[i][j + 1][q], v), mix(r[i + 1][j][q], r[i + 1][j + 1][q], v), u); });
    s.job = job; s.out = out; s.cop = (job === 'heat' ? s.qh : s.qc) / s.w; const rad = job === 'heat' ? -(s.qc - 500) : s.qh + (job === 'cabin' ? 500 : 0); s.after = out + rad / 900; s.air0 = job === 'heat' ? s.hi_ : s.ci; s.air1 = job === 'heat' ? s.ho : s.co; return this.state = s;
  }
  /* compressor speed at which the job is just done: what a thermostat would settle on */
  thermostat(job, out) { const J = this.d.jobs[job]; let i = 0; while (i < J.out.length - 2 && out > J.out[i + 1]) i++; return mix(J.auto[i], J.auto[i + 1], clamp((out - J.out[i]) / (J.out[i + 1] - J.out[i]), 0, 1)); }

  mesh(engine) {
    const K = 8, pos = [], nor = [], par = [], idx = []; let v = 0;
    this.lines.forEach((L, id) => {
      const P = [L.p[0]]; for (let i = 1; i < L.p.length; i++) { const a = L.p[i - 1], b = L.p[i], n = Math.max(1, Math.round(Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) / .016)); for (let k = 1; k <= n; k++) P.push(a.map((x, q) => mix(x, b[q], k / n))); }
      if (L.name.startsWith('air')) for (let t = 0; t < 6; t++) for (let i = 1; i < P.length - 1; i++) P[i] = P[i].map((x, q) => (P[i - 1][q] + 2 * x + P[i + 1][q]) / 4);      // air takes the corners wide
      let s = 0, up = [0, .02, 1]; const at = [];
      P.forEach((p, i) => { const a = P[Math.max(0, i - 1)], b = P[Math.min(P.length - 1, i + 1)]; let t = [b[0] - a[0], b[1] - a[1], b[2] - a[2]]; const l = Math.hypot(...t) || 1; t = t.map(x => x / l); if (i) s += Math.hypot(p[0] - P[i - 1][0], p[1] - P[i - 1][1], p[2] - P[i - 1][2]); at.push(s);
        let u = [up[1] * t[2] - up[2] * t[1], up[2] * t[0] - up[0] * t[2], up[0] * t[1] - up[1] * t[0]], m = Math.hypot(...u); if (m < .05) { up = [1, 0, .02]; u = [up[1] * t[2] - up[2] * t[1], up[2] * t[0] - up[0] * t[2], up[0] * t[1] - up[1] * t[0]]; m = Math.hypot(...u); } u = u.map(x => x / m); const w = [t[1] * u[2] - t[2] * u[1], t[2] * u[0] - t[0] * u[2], t[0] * u[1] - t[1] * u[0]]; up = w;
        for (let k = 0; k < K; k++) { const c = Math.cos(k / K * 6.28319), q = Math.sin(k / K * 6.28319), nn = [0, 1, 2].map(j => u[j] * c + w[j] * q); pos.push(...p.map((x, j) => x + nn[j] * L.r)); nor.push(...nn); par.push(s, id, 0); }
        if (i) for (let k = 0; k < K; k++) { const a0 = v + (i - 1) * K + k, a1 = v + (i - 1) * K + (k + 1) % K; idx.push(a0, a1, a0 + K, a1, a1 + K, a0 + K); } });
      for (let i = 0; i < P.length; i++) for (let k = 0; k < K; k++) par[(v + i * K + k) * 3 + 2] = at[i] / s; L.len = s; if (L.cross) L.turn = at[P.findIndex((p, i) => i > P.length * .3 && p[0] < L.cross && p[1] > -.13)] / s; v += P.length * K;
    });
    const g = new THREE.BufferGeometry(), N = this.lines.length; g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(pos), 3)); g.setAttribute('aN', new THREE.BufferAttribute(new Float32Array(nor), 3)); g.setAttribute('aS', new THREE.BufferAttribute(new Float32Array(par), 3)); g.setIndex(idx);
    this.tab = new Float32Array(N * 4 * 2); this.tex = new THREE.DataTexture(this.tab, N, 2, THREE.RGBAFormat, THREE.FloatType);
    const stops = STOPS.map(s => `vec4(${s.map(x => x.toFixed(4)).join()})`).join(), n = STOPS.length;
    const mat = new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, transparent: true, depthWrite: true, blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor, uniforms: { uVP: engine.U.uVP, uEye: engine.U.uEye, uT: { value: this.tex }, uAt: { value: new THREE.Vector3() } },
      vertexShader: `precision highp float;precision highp sampler2D;in vec3 position,aN,aS;uniform mat4 uVP;uniform sampler2D uT;uniform vec3 uAt;out vec3 vP,vN;out vec2 vS;flat out vec4 vA,vB;
void main(){int i=int(aS.y+.5);vA=texelFetch(uT,ivec2(i,0),0);vB=texelFetch(uT,ivec2(i,1),0);vP=position+uAt;vN=aN;vS=aS.xz;gl_Position=vB.x<.01?vec4(2.,2.,2.,1.):uVP*vec4(vP,1.);}`,
      fragmentShader: `precision highp float;in vec3 vP,vN;in vec2 vS;flat in vec4 vA,vB;uniform vec3 uEye;out vec4 oC;const vec4 ST[${n}]=vec4[${n}](${stops});
vec3 lin(vec3 c){return mix(c/12.92,pow((c+.055)/1.055,vec3(2.4)),step(.04045,c));}
vec3 shown(vec3 d){d=min(d,vec3(.76));float m=min(d.r,min(d.g,d.b));return d+(m<.04?.4*sqrt(m)-m:.04);}
vec3 heat(float t){vec3 c=ST[0].yzw;for(int i=1;i<${n};i++)c=mix(c,ST[i].yzw,clamp((t-ST[i-1].x)/(ST[i].x-ST[i-1].x),0.,1.));return c;}
float hash(float x){return fract(sin(x*12.9898)*43758.5453);}
void main(){                    // vA: start and end temperature, distance flowed, kind    vB: strength, length, where the change happens
  float s=vS.x-vA.z,k=vA.w,nv=clamp(dot(normalize(vN),normalize(uEye-vP)),0.,1.),a=vB.x,t=vB.z>0.?smoothstep(vB.z-.05,vB.z+.05,vS.y):vS.y;
  vec3 c=heat(mix(vA.x,vA.y,t));float px=fwidth(s);
  if(k>2.5){                    // air: streaks that fade in and out
    float q=s/.17,f=fract(q)-.5;float l=smoothstep(.36,.10,abs(f))*step(.25,hash(floor(q)));a*=l*smoothstep(0.,.10,vS.y)*smoothstep(1.,.86,vS.y)*.95;if(a<.02)discard;c=mix(c,vec3(1.),.16);
  }else{
    float q=s/(k<.5?.060:.045),f=abs(fract(q)-.5)*2.,w=clamp(px/(k<.5?.060:.045)*2.,.02,1.),b=smoothstep(.42-w,.42+w,f);   // plugs of liquid far apart, puffs of gas close together
    c=k<.5?mix(c*.80,c,b):k<1.5?mix(c*.52,min(c*1.14,vec3(1.)),b):mix(c*.62,min(c*1.10,vec3(1.)),step(.5,hash(floor(q*2.))));
    c*=.50+.56*nv;c+=.26*pow(nv,14.);
  }
  oC=vec4(shown(lin(clamp(c,0.,1.)))*a,a);}` });
    const m = new THREE.Mesh(g, mat); m.frustumCulled = false; m.matrixAutoUpdate = false; m.visible = false; return this.tubes = m;
  }

  /* move everything by dt seconds of slowed time */
  flow(dt, soft) {
    const s = this.state, m = s.m / 1000, speed = { gas1: (r) => m / s.d1 / (Math.PI * r * r), gas2: (r) => m / s.d2 / (Math.PI * r * r), liq: (r) => m / s.d3 / (Math.PI * r * r), cool: () => .9, air: () => 4, vent: () => 3 };
    this.lines.forEach((L, i) => {
      const q = L.spec[s.job] || L.spec.all, o = i * 4, b = (this.lines.length + i) * 4; this.on[i] += ((q ? 1 : 0) - this.on[i]) * soft; this.tab[b] = this.on[i]; this.tab[b + 1] = L.len; this.tab[b + 2] = L.turn || 0; if (!q) return;
      this.off[i] += speed[q[4]](Math.max(.003, L.r - .0024)) * dt * q[0]; if (Math.abs(this.off[i]) > 1000) this.off[i] = 0; const T = this.tab, e = 1 - Math.pow(1 - soft, .5); T[o] += (s[q[2]] - T[o]) * e; T[o + 1] += (s[q[3]] - T[o + 1]) * e; T[o + 2] = this.off[i]; T[o + 3] = q[1];
    });
    this.tex.needsUpdate = true;
  }
  /* exchangers take the color of the refrigerant inside them: [part, strength] */
  tints(id) {
    const s = this.state, on = { heat: { hv_cond: s.tc, th_chill: s.te, th_rad: (s.ci + s.co) / 2 }, cabin: { hv_evap: s.te, th_lcc: s.tc, th_rad: (s.hi_ + s.ho) / 2 }, battery: { th_chill: s.te, th_lcc: s.tc, th_rad: (s.hi_ + s.ho) / 2 } }[s.job], out = [];
    for (const [k, t] of Object.entries(on)) out.push([id(k), [...shade(t), k === 'th_rad' ? .50 : .72]]); return out;
  }

  /* pressure against heat content: the loop the refrigerant runs through, on its saturation curve */
  chart(svg) {
    const s = this.state, W = 178, H = 118, x = (h) => 8 + (h - 170) / 290 * (W - 16), y = (p) => H - 20 - Math.log(p / 1) / Math.log(38) * (H - 28);
    if (!svg.firstChild) {
      const D = this.d.dome, f = D.filter(q => q[0] >= 1), up = f.map(q => `${x(q[1]).toFixed(1)} ${y(q[0]).toFixed(1)}`), dn = f.map(q => `${x(q[2]).toFixed(1)} ${y(q[0]).toFixed(1)}`).reverse();
      svg.innerHTML = `<path class="dome" d="M${up.join('L')}L${dn.join('L')}"/><path class="loop"/><g></g><text x="8" y="${H - 5}">heat content</text><text x="8" y="15">pressure</text>`;
    }
    const lo = s.lo, hi = s.hi, q = [[s.h1, lo], [s.h2, hi], [s.h3, hi], [s.h3, lo]].map(([h, p]) => [x(h), y(p)]); svg.children[1].setAttribute('d', `M${q.map(p => p.map(v => v.toFixed(1)).join(' ')).join('L')}Z`);
    const c = [s.t1, s.t2, s.t3, s.te], off = [[9, 14], [11, 5], [-12, -4], [-12, 13]]; svg.children[2].innerHTML = q.map((p, i) => `<circle cx="${p[0].toFixed(1)}" cy="${p[1].toFixed(1)}" r="4" fill="rgb(${shade(c[i]).map(v => Math.round(255 * (v <= .0031 ? v * 12.92 : 1.055 * v ** (1 / 2.4) - .055))).join()})"/><text x="${(p[0] + off[i][0]).toFixed(1)}" y="${(p[1] + off[i][1]).toFixed(1)}">${i + 1}</text>`).join('');
  }
}
