// The front motor's field: an induction motor. Nobody feeds its rotor. The field turns a little faster than the rotor does, so the flux
// through the cage keeps changing, and that drives a current through the bars. The field then pulls on that current.
//
// model/front_field.py solved it for 55 loads. Every bar sees the same field as its neighbour, only a little later, and so does every
// group of five slots. So the file holds one bar and five slots, as waves in time, and the whole motor is put together from them here.
import * as THREE from 'three';
import { RAD, mod, f, V2, between, corners, floats, slopes, COLORS, outline, lookup } from './paint.js';
import { MotorMap } from './drive.js';

const cx = (w, h) => ({ re: new Float32Array(w * h), im: new Float32Array(w * h) });

export class FrontField extends MotorMap {
  constructor(info, raw) {
    super(info); const { nr, nts, ntr, bars } = info; let o = 0; this.parts = {};
    for (const [name, w, groups, turn] of [['stator', nts, 3, Math.PI / 3], ['rotor', ntr, bars / 2, 4 * Math.PI / bars]]) {
      const waves = info.parts[name].map(({ m, n, wide: fine, c }) => { const U = []; for (let k = 0; k < n; k++) { const z = cx(w, nr), wide = k < fine; for (const p of [z.re, z.im]) for (let r = 0; r < nr; r++) { let a = 0; for (let i = 0; i < w; i++) { if (wide) { a = (a + (raw[o] | raw[o + 1] << 8)) << 16 >> 16; o += 2; } else a = (a + raw[o++]) << 24 >> 24; p[r * w + i] = a / (wide ? 32767 : 127); } } U.push(z); } return { m, n, c, U, now: cx(w, nr) }; });
      const nt = w * groups + 1; this.parts[name] = { w, groups, turn, waves, nt, a: new Float32Array(nt * nr), ...floats(nt, nr) };
    }
    this.last = [NaN, NaN]; this.i = [0, 0, 0]; this.wave = [0, 0];
  }

  /* the pictures for currents d and q (peak A), the field pointing at the electrical angle `field`, and the rotor turned by th (rad) */
  solve(d, q, field, th, size) {
    const { id, iq, nr, r: R, axis } = this.m;
    if (Math.abs(d - this.last[0]) + Math.abs(q - this.last[1]) > .5 || this.last[0] !== this.last[0]) {      // a new load: mix its patterns
      this.last = [d, q]; const [ia, u] = between(id, d), [ib, v] = between(iq, q), four = corners(id.length, iq.length, ia, ib, u, v);
      for (const n in this.parts) for (const W of this.parts[n].waves) { W.now.re.fill(0); W.now.im.fill(0); for (let k = 0; k < W.n; k++) { let s = 0; for (const [i, j, w] of four) s += w * W.c[k][i][j]; const { re, im } = W.U[k]; for (let i = 0; i < re.length; i++) { W.now.re[i] += s * re[i]; W.now.im[i] += s * im[i]; } } }
    }
    for (const n in this.parts) {
      const P = this.parts[n], { w, nt, a, groups } = P, phase = n === 'stator' ? field : field - 2 * th; a.fill(0);
      for (let g = 0; g <= groups; g++) { const cols = g < groups ? w : 1; for (const W of P.waves) { const x = W.m * (phase - g * P.turn), c = Math.cos(x), s = Math.sin(x), { re, im } = W.now; for (let r = 0; r < nr; r++) { const i = r * w, o = r * nt + g * w; for (let k = 0; k < cols; k++) a[o + k] += c * re[i + k] - s * im[i + k]; } } }
      if (n === 'stator') slopes(P.px, a, null, nt, nr, R.rm, R.rso, Math.PI / 2, -1); else slopes(P.px, a, null, nt, nr, R.rri, R.rm, Math.PI, 1); P.tex.needsUpdate = true;
    }
    const e = field - axis; for (let k = 0; k < 3; k++) this.i[k] = d * Math.cos(e - k * 2 * Math.PI / 3) - q * Math.sin(e - k * 2 * Math.PI / 3); this.wave = [size, field]; this.th = th;
  }

  /* what every picture of this cross-section needs to know: outlines of slots, wires and bars, and the solved field */
  shapes() { const { slot, wire, bar } = this.m; return { uSl: { value: slot.map(V2) }, uW0: { value: wire[0].map(V2) }, uW1: { value: wire[1].map(V2) }, uBar: { value: bar.map(V2) } }; }
  glsl() {
    const { r, slot, wire, bar, bars, sa, nr } = this.m;
    return `precision highp float;precision highp int;precision highp sampler2D;
#define RM ${f(r.rm)}
#define RSO ${f(r.rso)}
#define RSI ${f(r.rsi)}
#define RRO ${f(r.rro)}
#define RRI ${f(r.rri)}
#define PI ${Math.PI.toFixed(8)}
#define BARW ${f(2 * Math.PI / bars)}
${COLORS}
uniform vec2 uSl[${slot.length}],uW0[${wire[0].length}],uW1[${wire[1].length}],uBar[${bar.length}];
${outline('slotD', 'uSl', slot.length)}
${outline('wire0', 'uW0', wire[0].length)}
${outline('wire1', 'uW1', wire[1].length)}
${outline('barD', 'uBar', bar.length)}
${lookup('pickS', this.parts.stator.nt, nr, Math.PI / 2)}
${lookup('pickR', this.parts.rotor.nt, nr, Math.PI)}
// the field at radius r and angle ph, with the rotor turned by th
vec4 fieldAt(sampler2D S,sampler2D R,float r,float ph,float th,float turn,out float s,out float k){
  if(r>RM){s=(ph-(${f(sa * RAD)}))/(90.*DEG);k=floor(s);return pickS(S,s-k,(r-RM)/(RSO-RM),RM,RSO)*(mod(k,2.)<.5?1.:-1.);}
  s=(ph-th)/PI+BARW/2./PI;k=floor(s);return r>RRI?pickR(R,s-k,(r-RRI)/(RM-RRI),RRI,RM):vec4(0.);}
// how far it is to the nearest outline of a slot, a bar or the steel itself
float outlines(float r,float ph,float s,float k){
  if(r>RM){float j=floor(ph/(DEG*6.)+.5),q=ph-j*DEG*6.;return min(min(abs(slotD(r*vec2(cos(q),sin(q)))),abs(r-RSI)),RSO-r);}
  float x=(s-k)*PI-BARW/2.,q=x-floor(x/BARW+.5)*BARW;return min(abs(barD(r*vec2(cos(q),sin(q)))),min(RRO-r,r-RRI));}
`;
  }
  /* the view in space (field3d.js): slices along the steel, where lines leave the end of the steel, and the pictures. This motor sits in the car turned round */
  cut() { const P = this.parts, T = [P.stator.tex, P.rotor.tex]; return { slices: [-.5, -.3, -.1, .1, .3, .5].map(y => [y, 0]), feet: [.0385, .0465, .0545, .0620, .0692, .0745, .0815, .0890, .0970, .1050], turns: [-40.5, -31.5, -22.5, -13.5, -4.5, 4.5, 13.5, 22.5, 31.5, 40.5], gap: [.062, .070, .078], steps: [.0081, .0054], way: -1, kinds: [T, T] }; }
  slices(d, q, field, th, size) { this.solve(d, q, field, th, size); const a = mod(th, 2 * Math.PI); return { angles: [a, 0, a, 0], end: mod(field / 2, 2 * Math.PI), d, q }; }

  /* the cut face: a disc across the shaft, looking at it from the car's left side */
  mesh(engine, x, y, z) {
    const { r, slot, wire, bar, slots, phase } = this.m, S = this.parts.stator, Q = this.parts.rotor, R = r.rso * 1.001; this.at = new THREE.Vector3(x, y, z); this.home = [x, y, z];
    const k = this.k = { uVP: engine.U.uVP, uAt: { value: this.at }, uS: { value: S.tex }, uR: { value: Q.tex }, uTh: { value: 0 }, uI: { value: new THREE.Vector3() }, uWave: { value: new THREE.Vector2() }, uMode: { value: 0 }, uPh: { value: phase.map(l => l.map(([p, s]) => (p + 1) * s)).flat() }, ...this.shapes() };
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(new Float32Array([-R, 0, -R, R, 0, -R, R, 0, R, -R, 0, R]), 3)); g.setIndex([0, 1, 2, 0, 2, 3]);
    const mat = new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, uniforms: k, side: THREE.DoubleSide,
      vertexShader: 'precision highp float;in vec3 position;uniform mat4 uVP;uniform vec3 uAt;out vec2 vQ;void main(){vQ=vec2(-position.x,-position.z);gl_Position=uVP*vec4(position+uAt,1.);}',      // this motor sits in the car turned round
      fragmentShader: `${this.glsl()}
in vec2 vQ;out vec4 oC;uniform sampler2D uS,uR;uniform float uTh,uMode;uniform vec3 uI;uniform vec2 uWave;uniform float uPh[${slots * 2}];
// the current: a cross flows away from you, a dot towards you, and size follows amperes
float sign_(vec2 q,float I,float big){float m=big*sqrt(clamp(abs(I),0.,1.));vec2 v=vec2(q.x+q.y,q.x-q.y)*.7071;return I>0.?max(min(abs(v.x),abs(v.y))-big*.19,length(q)-m*1.12):length(q)-m*.72;}
void main(){
  float r=length(vQ),px=length(fwidth(vQ))*.7071;if(r>RSO)discard;float ph=atan(vQ.y,vQ.x),s,k;bool stator=r>RM;vec4 F=fieldAt(uS,uR,r,ph,uTh,0.,s,k);
  float B=length(F.yz);bool cur=uMode>.5;vec3 field=cur?vec3(.115,.12,.145)+.05*smoothstep(0.,1.8,B):ramp(B),air=mix(vec3(.05,.055,.07),field,cur?.3:.55),col=field;float edge=1e3,cu=0.;
  if(stator){
    float j=floor(ph/(DEG*6.)+.5),a=ph-j*DEG*6.;vec2 p=r*vec2(cos(a),sin(a));int n=int(mod(j,${slots}.)+.5);float d=slotD(p);bool mouth=abs(p.y)<.0011;edge=r<RSI?1e3:abs(d);if(!mouth)edge=min(edge,abs(r-RSI));
    if(d<0.||r<RSI){col=air;if(d<-.0002&&r>${f(wire[0][0][0] - .0012)})col=mix(col,vec3(.80,.77,.68),.35);
      for(int l=0;l<2;l++){float e=l==0?wire0(p):wire1(p);if(e<px){float h=uPh[l*${slots}+n],t=abs(h),I=(t<1.5?uI.x:t<2.5?uI.y:uI.z)*sign(h)/${f(700)};float am=clamp(abs(I),0.,1.);
          // a bundle of round wires
          vec2 c=vec2(p.x*1100.+(mod(floor(p.y*1100.*1.1547+99.),2.))*.5,p.y*1100.*1.1547),q=vec2(fract(c.x)-.5,(fract(c.y)-.5)/1.1547);float rd=mix(smoothstep(.50,.36,length(q)),.62,smoothstep(.18,.45,px*1100.));
          vec3 cc=cur?mix(vec3(.10,.09,.09),twoway(I*1.15),.35+.65*rd):mix(vec3(.17,.10,.07),mix(vec3(.44,.25,.16),vec3(.93,.55,.33),.25+.75*am),rd);
          vec2 mid=p-vec2(l==0?${f((wire[0][0][0] + wire[0][1][0]) / 2)}:${f((wire[1][0][0] + wire[1][1][0]) / 2)},0.);float mark=sign_(mid,I,.00125);if(!cur){cc=mix(cc,vec3(.12,.05,.03),clamp(.5-(length(mid)-.0019*sqrt(am))/px,0.,1.)*.75*smoothstep(.02,.1,am));cc=mix(cc,vec3(1.),clamp(.5-mark/px,0.,1.)*smoothstep(.02,.10,am));}
          col=mix(col,cc,clamp(.5-e/px,0.,1.));edge=min(edge,abs(e)+px*.6);cu=1.;}}}
  }else if(r>RRI){
    float w=BARW,j=floor((ph-uTh)/w+.5),a=ph-uTh-j*w;vec2 p=r*vec2(cos(a),sin(a));edge=min(abs(r-RRO),r-RRI);if(r>RRO)col=air;
    else if(r>.049){float d=barD(p);edge=min(edge,abs(d));if(d<px){float I=uWave.x*cos(2.*(j*w+uTh)-uWave.y)/1500.,am=clamp(abs(I),0.,1.);vec3 al=cur?twoway(I*1.25):mix(vec3(.50,.52,.55),vec3(.80,.83,.87),.2+.8*am);
        if(!cur){vec2 mid=p-vec2(.0600,0.);float mark=sign_(mid,I,.00105);al=mix(al,vec3(.10,.10,.13),clamp(.5-mark/px,0.,1.)*smoothstep(.02,.10,am));}
        col=mix(col,al,clamp(.5-d/px,0.,1.));cu=1.;}}
  }else{col=cur?vec3(.13,.135,.16):vec3(.33,.34,.36)*(.9+.2*r/RRI);edge=RRI-r;}
  edge=min(edge,RSO-r);
  // flux lines: A is the same all along one
  if(r>RRI+.0004){const float step_=.0036;float a=F.x/step_,d=abs(a-floor(a)-.5)*step_/max(B,.035),w=max(px*.55,.00010);float l=clamp(.5+(w-d)/px,0.,1.)*smoothstep(.02,.10,B);
    float bright=dot(col,vec3(.3,.55,.15));vec3 ink=mix(vec3(1.),vec3(.03,.07,.20),smoothstep(.52,.68,bright));col=cur?mix(col,vec3(1.),l*.22*(1.-cu)):mix(col,ink,l*.80*(1.-.75*cu));}
  float lw=max(px*.5,.00008);col=mix(col,vec3(.02,.02,.03),clamp(.5+(lw-edge)/px,0.,1.)*.80);
  oC=vec4(shown(lin(clamp(col,0.,1.))),1.);
}` });
    const mesh = new THREE.Mesh(g, mat); mesh.frustumCulled = false; mesh.matrixAutoUpdate = false; mesh.visible = false; return this.disc = mesh;
  }
  show(off) { const k = this.k; k.uTh.value = mod(this.th, 2 * Math.PI); k.uI.value.set(...this.i); k.uWave.value.set(this.wave[0], mod(this.wave[1], 2 * Math.PI)); this.at.set(this.home[0] + off[0], this.home[1] + off[1], this.home[2] + off[2]); }
}
