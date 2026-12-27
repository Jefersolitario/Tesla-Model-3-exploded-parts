// The rear motor's field. model/motor_field.py solved Maxwell's equations for 91 pairs of currents at 27 rotor positions and split the
// solutions into patterns. Here they are added up again, 60 times a second, for whatever current and rotor angle the motor has now.
//
// A is the vector potential along the shaft (Wb/m). Everything shown comes from it:
//   magnetic field   B = curl A     flux lines are lines of constant A
//   electric field   E = -dA/dt     the field that changing flux puts along the copper bars (Faraday's law)
//
// The rotor is stacked in four blocks, and the two in the middle sit half a slot further round. So there are two pictures at any moment,
// one for the outer blocks and one for the inner ones.
import * as THREE from 'three';
import { RAD, mod, f, V2, between, corners, floats, slopes, COLORS, outline, lookup } from './paint.js';
import { MotorMap } from './drive.js';

export class MotorField extends MotorMap {
  constructor(info, raw) {
    super(info); const { nr, nt, wide, id, iq, pos } = info, N = nr * nt; let o = 0; this.N = N; this.parts = {};
    for (const name of ['stator', 'rotor']) {
      const p = info.parts[name], n = p.modes, U = new Float32Array(n * N), mean = new Float32Array(N);
      const head = new Int16Array(raw.buffer, raw.byteOffset + o, (1 + wide) * N); o += head.byteLength; const tail = new Int8Array(raw.buffer, raw.byteOffset + o, (n - wide) * N); o += tail.byteLength;
      for (let k = 0; k <= wide; k++) for (let r = 0; r < nr; r++) { let a = 0; for (let c = 0; c < nt; c++) { const q = k * N + r * nt + c; a = (a + head[q]) << 16 >> 16; if (k) U[q - N] = a / 32767; else mean[q] = a / 32767 * p.mean; } }
      for (let k = 0; k < n - wide; k++) for (let r = 0; r < nr; r++) { let a = 0; for (let c = 0; c < nt; c++) { const q = k * N + r * nt + c; a = (a + tail[q]) << 24 >> 24; U[wide * N + q] = a / 127; } }
      const C = new Int16Array(raw.buffer, raw.byteOffset + o, id.length * iq.length * (pos + 3) * n); o += C.byteLength;
      this.parts[name] = { n, U, mean, C, scale: p.c.map(x => x / 32767), a: new Float32Array(N), d: new Float32Array(N), c: new Float64Array(n), dc: new Float64Array(n), r0: name === 'stator' ? info.r.rm : info.r.rri, r1: name === 'stator' ? info.r.rso : info.r.rm };
    }
    this.i = [0, 0, 0]; this.inner = this.block(1); this.outer = this.block(-1);
  }
  /* the pictures for one kind of rotor block: 1 for the two in the middle, -1 for the two at the ends */
  block(side) { const { nt, nr } = this.m; return { lead: side * this.m.skew / 2, th: 0, turn: 0, stator: floats(nt, nr), rotor: floats(nt, nr) }; }

  /* the pictures for mean rotor angle th (rad), currents d and q (peak A) and speed w (rad/s) */
  solve(th, d, q, w, B = this.inner) {
    const e = 3 * th + this.m.d0; for (let k = 0; k < 3; k++) this.i[k] = d * Math.cos(e - k * 2 * Math.PI / 3) - q * Math.sin(e - k * 2 * Math.PI / 3);
    // the same currents as this block sees them, from where its own magnets point
    const cs = Math.cos(3 * B.lead), sn = Math.sin(3 * B.lead); [th, d, q] = [th + B.lead, d * cs + q * sn, q * cs - d * sn];
    const { id, iq, pos, nt, nr, r: R } = this.m, third = 20 * RAD, [ia, u] = between(id, d), [ib, v] = between(iq, q), four = corners(id.length, iq.length, ia, ib, u, v);
    B.th = mod(th, 2 * Math.PI); B.turn = Math.floor(B.th / third); const x = (B.th / third - B.turn) * pos, p0 = Math.min(pos - 1, Math.floor(x)), t = x - p0;
    const W = [((-t + 2) * t - 1) * t / 2, ((3 * t - 5) * t * t + 2) / 2, ((-3 * t + 4) * t + 1) * t / 2, (t - 1) * t * t / 2], D = [((-3 * t + 4) * t - 1) / 2, (9 * t - 10) * t / 2, ((-9 * t + 8) * t + 1) / 2, (3 * t - 2) * t / 2];      // a smooth curve through four rotor positions, and its slope
    for (const name in this.parts) {
      const P = this.parts[name], { n, U, C, c, dc, a, d: da, scale } = P; c.fill(0); dc.fill(0);
      for (const [i, j, wt] of four) { const b = (i * iq.length + j) * (pos + 3); for (let g = 0; g < 4; g++) { const o = (b + p0 + g) * n, k1 = wt * W[g], k2 = wt * D[g]; for (let k = 0; k < n; k++) { c[k] += k1 * C[o + k]; dc[k] += k2 * C[o + k]; } } }
      for (let k = 0; k < n; k++) { c[k] *= scale[k]; dc[k] *= scale[k] * pos / third; }
      a.set(P.mean); da.fill(0); const N = this.N;
      for (let k = 0; k < n; k += 4) { const o0 = k * N, o1 = o0 + N, o2 = o1 + N, o3 = o2 + N, c0 = c[k], c1 = c[k + 1], c2 = c[k + 2], c3 = c[k + 3], e0 = dc[k], e1 = dc[k + 1], e2 = dc[k + 2], e3 = dc[k + 3];
        for (let i = 0; i < N; i++) { const g0 = U[o0 + i], g1 = U[o1 + i], g2 = U[o2 + i], g3 = U[o3 + i]; a[i] += c0 * g0 + c1 * g1 + c2 * g2 + c3 * g3; da[i] += e0 * g0 + e1 * g1 + e2 * g2 + e3 * g3; } }
      slopes(B[name].px, a, da, nt, nr, P.r0, P.r1, 60 * RAD, -1, w, name === 'rotor' ? 1 : 0); B[name].tex.needsUpdate = true;
    }
    return B;
  }

  /* what every picture of this cross-section needs to know: outlines of slots and magnets, and the solved field */
  shapes() {
    const { magnet, outer, inner } = this.m, nrm = [magnet[0][0] - magnet[3][0], magnet[0][1] - magnet[3][1]], len = Math.hypot(...nrm);
    return { uMg: { value: magnet.map(V2) }, uOu: { value: outer.map(V2) }, uIn: { value: inner.map(V2) }, uMn: { value: new THREE.Vector2(nrm[0] / len, nrm[1] / len) }, uMc: { value: new THREE.Vector2((magnet[0][0] + magnet[2][0]) / 2, (magnet[0][1] + magnet[2][1]) / 2) } };
  }
  glsl() {
    const { r, slot, outer, inner, a0, nr, nt } = this.m;
    return `precision highp float;precision highp int;precision highp sampler2D;
#define RM ${f(r.rm)}
#define RSO ${f(r.rso)}
#define RSI ${f(r.rsi)}
#define RRO ${f(r.rro)}
#define RRI ${f(r.rri)}
${COLORS}
uniform vec2 uMg[4],uOu[${outer.length}],uIn[${inner.length}],uMn,uMc;
${outline('magnetD', 'uMg', 4)}
${outline('outerP', 'uOu', outer.length)}
${outline('innerP', 'uIn', inner.length)}
float slot(vec2 p){                  // p along and across the middle of a slot
  float y=abs(p.y),a=RSI+${f(slot.tip)};
  float neck=max(max(p.x-a,RSI-.002-p.x),y-${f(slot.open / 2)});
  vec2 e=vec2(${f(slot.r0)}-a,${f((slot.w - slot.open) / 2)});float cone=max(max(a-p.x,p.x-${f(slot.r0)}),dot(vec2(p.x-a,y-${f(slot.open / 2)}),normalize(vec2(-e.y,e.x))));
  float body=max(box(vec2(p.x-${f((slot.r0 + slot.r1) / 2 - .002)},p.y),vec2(${f((slot.r1 - slot.r0) / 2 + .002)},${f(slot.w / 2)}),.0009),${f(slot.r0)}-p.x);
  return min(neck,min(cone,body));}
${lookup('pick', nt, nr, 60 * RAD)}
// the field at radius r and angle ph, for one pair of pictures. k: which pole, counted from the first
vec4 fieldAt(sampler2D S,sampler2D R,float r,float ph,float th,float turn,out float s,out float k){
  if(r>RM){s=(ph-turn*20.*DEG)/(60.*DEG)+${f(-a0 / 60)};k=floor(s);return pick(S,s-k,(r-RM)/(RSO-RM),RM,RSO)*(mod(k,2.)<.5?1.:-1.);}
  s=(ph-th)/(60.*DEG)+.5;k=floor(s);return r>RRI?pick(R,s-k,(r-RRI)/(RM-RRI),RRI,RM)*(mod(k,2.)<.5?1.:-1.):vec4(0.);}
// how far it is to the nearest outline of a slot, a magnet or the steel itself
float outlines(float r,float ph,float s,float k){
  if(r>RM){float j=floor(ph/(DEG*20./3.)+.5),q=ph-j*DEG*20./3.;return min(min(abs(slot(r*vec2(cos(q),sin(q)))),abs(r-RSI)),RSO-r);}
  float q=(s-k-.5)*60.*DEG;return min(abs(magnetD(vec2(r*cos(q),abs(r*sin(q))))),min(RRO-r,r-RRI));}
`;
  }
  /* the view in space (field3d.js): slices along the steel (in lengths of it) and which kind of rotor block each shows, where lines leave the end of the steel, and the pictures */
  cut() { return { slices: [[-.5, 0], [-.32, 0], [-.12, 1], [.12, 1], [.32, 0], [.5, 0]], feet: [.046, .054, .062, .0690, .0742, .0790, .0850, .0920, .0990], turns: [-25, -17.5, -10, -2.5, 5, 12.5, 20, 27.5], gap: [.07, .078, .086], steps: [.0054, .0036], way: 1, kinds: [this.outer, this.inner].map(B => [B.stator.tex, B.rotor.tex]) }; }
  /* both pictures for this moment, the angles that belong to them, and the currents as the outer blocks see them */
  slices(th, d, q, w) { const O = this.solve(th, d, q, w, this.outer), I = this.solve(th, d, q, w, this.inner), c = Math.cos(3 * O.lead), s = Math.sin(3 * O.lead); return { angles: [O.th, O.turn, I.th, I.turn], end: O.th, d: d * c + q * s, q: q * c - d * s }; }

  /* the cut face: a disc across the shaft at height y, looking at it from the car's right side */
  mesh(engine, x, y, z) {
    const { r, slot, hole } = this.m, R = r.rso * 1.001, B = this.inner;
    this.at = new THREE.Vector3(x, y, z); this.home = [x, y, z];
    const k = this.k = { uVP: engine.U.uVP, uAt: { value: this.at }, uS: { value: B.stator.tex }, uR: { value: B.rotor.tex }, uTh: { value: 0 }, uTurn: { value: 0 }, uI: { value: new THREE.Vector3() }, uImax: { value: 900 / this.m.paths }, uMode: { value: 0 }, uEm: { value: 50 }, ...this.shapes() };
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(new Float32Array([-R, 0, -R, R, 0, -R, R, 0, R, -R, 0, R]), 3)); g.setIndex([0, 1, 2, 0, 2, 3]);
    const mat = new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, uniforms: k, side: THREE.DoubleSide,
      vertexShader: 'precision highp float;in vec3 position;uniform mat4 uVP;uniform vec3 uAt;out vec2 vQ;void main(){vQ=vec2(position.x,-position.z);gl_Position=uVP*vec4(position+uAt,1.);}',
      fragmentShader: `${this.glsl()}
in vec2 vQ;out vec4 oC;uniform sampler2D uS,uR;uniform float uTh,uTurn,uMode,uEm,uImax;uniform vec3 uI;
void main(){
  float r=length(vQ),px=length(fwidth(vQ))*.7071;if(r>RSO)discard;float ph=atan(vQ.y,vQ.x),s,k;vec4 F=fieldAt(uS,uR,r,ph,uTh,uTurn,s,k);
  vec3 col;float edge=1e3;bool stator=r>RM;vec2 p;
  float sg=mod(k,2.)<.5?1.:-1.,B=length(F.yz),E=F.w/uEm;
  vec3 field=uMode<.5?ramp(B):twoway(E);vec3 air=uMode<.5?mix(vec3(.05,.055,.07),field,.55):field*.82;
  col=field;float cu=0.,mg=1e3;
  if(stator){
    float j=floor(ph/(DEG*${f(20 / 3)})+.5),a=ph-j*DEG*${f(20 / 3)};p=r*vec2(cos(a),sin(a));j=mod(j,54.);
    float d=slot(p);bool mouth=abs(p.y)<${f(slot.open / 2)};edge=r<RSI?1e3:abs(d);if(!mouth)edge=min(edge,abs(r-RSI));
    if(d<0.||r<RSI){col=air;if(d<-.00022&&r>${f(slot.r0)})col=mix(col,vec3(.80,.77,.68),uMode<.5?.55:.18);         // paper liner
      float belt=floor(mod(j,9.)/3.),I=(belt<.5?uI.x:belt<1.5?-uI.z:uI.y)*(mod(floor(j/9.),2.)<.5?1.:-1.)/uImax/${f(this.m.paths)};
      for(int b=0;b<4;b++){float c=b==0?${f(slot.bars[0])}:b==1?${f(slot.bars[1])}:b==2?${f(slot.bars[2])}:${f(slot.bars[3])};vec2 q=vec2(p.x-c,p.y);float e=box(q,vec2(${f(slot.h / 2)},${f(slot.b / 2)}),.0005);
        if(e<px){float w=clamp(.5-e/px,0.,1.),am=clamp(abs(I),0.,1.);vec3 cc=uMode<.5?mix(vec3(.36,.20,.13),vec3(.93,.55,.33),.25+.75*am):mix(field,vec3(.93,.60,.40),.16);
          // the current: a cross flows away from you, a dot towards you, and size follows amperes
          float m=.00135*sqrt(am);vec2 v=vec2(q.x+q.y,q.x-q.y)*.7071;float mark=I>0.?max(min(abs(v.x),abs(v.y))-.00026,length(q)-m*1.12):length(q)-m*.72;
          cc=mix(cc,vec3(1.),clamp(.5-mark/px,0.,1.)*smoothstep(.02,.10,am));col=mix(col,cc,w);edge=min(edge,abs(e)+(uMode<.5?px:0.));cu=1.;}}}
  }else if(r>RRI){
    float a=(s-k-.5)*60.*DEG;p=r*vec2(cos(a),sin(a));vec2 m=vec2(p.x,abs(p.y));
    if(r>RRO){col=air;edge=r-RRO;}
    else{edge=RRO-r;if(r>.052){mg=magnetD(m);float po=min(outerP(m),innerP(m));edge=min(edge,min(abs(mg),abs(po)));
        if(po<0.&&mg>0.)col=air;
        if(mg<0.){float side=dot(m-uMc,uMn)*sg;vec3 n=vec3(.80,.10,.10),q=vec3(.12,.30,.78);vec3 c=mix(q,n,smoothstep(-px,px,side));col=uMode<.5?mix(c,field,.12):mix(field,c,.22);}}
      float h=length(p-vec2(${f(hole[0])},0.))-${f(hole[1])};edge=min(edge,abs(h));if(h<0.)col=air;}
  }else{col=uMode<.5?vec3(.33,.34,.36)*(.9+.2*r/RRI):vec3(.13,.135,.16);edge=RRI-r;}
  edge=min(edge,RSO-r);
  // flux lines: A is the same all along one. |B| is the slope of A, so this gives every line the same width on the screen
  if(r>RRI+.0004){const float step_=.0024;float a=F.x/step_,d=abs(a-floor(a)-.5)*step_/max(B,.035),w=max(px*.55,.00010);float l=clamp(.5+(w-d)/px,0.,1.)*smoothstep(.02,.10,B);
    float over=mg<0.?.75:1.;float bright=dot(col,vec3(.3,.55,.15));vec3 ink=mix(vec3(1.),vec3(.03,.07,.20),smoothstep(.52,.68,bright));      // white on dark, dark on light
    col=uMode<.5?mix(col,ink,l*.80*over*(1.-.75*cu)):mix(col,vec3(1.),l*.20*(1.-cu));}
  float lw=max(px*.5,.00008);col=mix(col,vec3(.02,.02,.03),clamp(.5+(lw-edge)/px,0.,1.)*.80);
  oC=vec4(shown(lin(clamp(col,0.,1.))),1.);
}` });
    const mesh = new THREE.Mesh(g, mat); mesh.frustumCulled = false; mesh.matrixAutoUpdate = false; mesh.visible = false; return this.disc = mesh;
  }
  show(off) { const k = this.k, B = this.inner; k.uTh.value = B.th; k.uTurn.value = B.turn; k.uI.value.set(...this.i); this.at.set(this.home[0] + off[0], this.home[1] + off[1], this.home[2] + off[2]); }
}
