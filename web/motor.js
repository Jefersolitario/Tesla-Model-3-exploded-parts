// The rear motor's field. model/motor_field.py solved Maxwell's equations for 91 pairs of currents at 27 rotor positions and split the
// solutions into patterns. Here they are added up again, 60 times a second, for whatever current and rotor angle the motor has now.
//
// A is the vector potential along the shaft (Wb/m). Everything shown comes from it:
//   magnetic field   B = curl A     flux lines are lines of constant A
//   electric field   E = -dA/dt     the field that changing flux puts along the copper bars (Faraday's law)
import * as THREE from 'three';

const RAD = Math.PI / 180, mod = (a, n) => ((a % n) + n) % n, clamp = (x, a, b) => Math.min(b, Math.max(a, x));

/* where x sits in a rising or falling list: index of the left neighbour and how far to the next one */
function between(list, x) {
  const up = list[1] > list[0]; let i = 0; while (i < list.length - 2 && (up ? x > list[i + 1] : x < list[i + 1])) i++;
  return [i, clamp((x - list[i]) / (list[i + 1] - list[i]), 0, 1)];
}

/* working points: the currents, voltage and losses for any torque and speed */
export class MotorMap {
  constructor(info) { this.m = info; }
  /* what the motor needs for a torque (Nm) at a speed (rpm): currents along d and q, volts, losses */
  point(torque, rpm) {
    const { torque: T, speed: S, rows } = this.m.op, [i, u] = between(T, torque), [j, v] = between(S, Math.abs(rpm)), out = [];
    for (let k = 0; k < 7; k++) out.push((rows[i][j][k] * (1 - v) + rows[i][j + 1][k] * v) * (1 - u) + (rows[i + 1][j][k] * (1 - v) + rows[i + 1][j + 1][k] * v) * u);
    const [d, q, t, volt, copper, iron, tooth] = out; return { d, q, torque: t, volt, copper, iron, tooth, amps: Math.hypot(d, q) };
  }
}

export class MotorField extends MotorMap {
  constructor(info, raw) {
    super(info); const { nr, nt, wide, id, iq, pos } = info, N = nr * nt; let o = 0; this.N = N; this.parts = {};
    for (const name of ['stator', 'rotor']) {
      const p = info.parts[name], n = p.modes, U = new Float32Array(n * N), mean = new Float32Array(N);
      const head = new Int16Array(raw.buffer, raw.byteOffset + o, (1 + wide) * N); o += head.byteLength; const tail = new Int8Array(raw.buffer, raw.byteOffset + o, (n - wide) * N); o += tail.byteLength;
      for (let k = 0; k <= wide; k++) for (let r = 0; r < nr; r++) { let a = 0; for (let c = 0; c < nt; c++) { const q = k * N + r * nt + c; a = (a + head[q]) << 16 >> 16; if (k) U[q - N] = a / 32767; else mean[q] = a / 32767 * p.mean; } }
      for (let k = 0; k < n - wide; k++) for (let r = 0; r < nr; r++) { let a = 0; for (let c = 0; c < nt; c++) { const q = k * N + r * nt + c; a = (a + tail[q]) << 24 >> 24; U[wide * N + q] = a / 127; } }
      const C = new Int16Array(raw.buffer, raw.byteOffset + o, id.length * iq.length * (pos + 3) * n); o += C.byteLength;
      const px = new Float32Array(N * 4), tex = new THREE.DataTexture(px, nt, nr, THREE.RGBAFormat, THREE.FloatType); tex.needsUpdate = true;
      this.parts[name] = { n, U, mean, C, scale: p.c.map(x => x / 32767), a: new Float32Array(N), d: new Float32Array(N), c: new Float64Array(n), dc: new Float64Array(n), px, tex, r0: name === 'stator' ? info.r.rm : info.r.rri, r1: name === 'stator' ? info.r.rso : info.r.rm };
    }
    this.i = [0, 0, 0]; this.top = { b: 0, e: 0 };
  }

  /* the pictures for rotor angle th (rad), currents d and q (peak A) and speed w (rad/s) */
  solve(th, d, q, w) {
    const { id, iq, pos, nt, nr } = this.m, third = 20 * RAD, [ia, u] = between(id, d), [ib, v] = between(iq, q);
    this.th = mod(th, 2 * Math.PI); this.turn = Math.floor(this.th / third); const x = (this.th / third - this.turn) * pos, p0 = Math.min(pos - 1, Math.floor(x)), t = x - p0;
    const W = [((-t + 2) * t - 1) * t / 2, ((3 * t - 5) * t * t + 2) / 2, ((-3 * t + 4) * t + 1) * t / 2, (t - 1) * t * t / 2], D = [((-3 * t + 4) * t - 1) / 2, (9 * t - 10) * t / 2, ((-9 * t + 8) * t + 1) / 2, (3 * t - 2) * t / 2];      // a smooth curve through four rotor positions, and its slope
    for (const name in this.parts) {
      const P = this.parts[name], { n, U, C, c, dc, a, d: da, scale } = P; c.fill(0); dc.fill(0);
      for (let e = 0; e < 4; e++) { const wt = (e & 1 ? u : 1 - u) * (e & 2 ? v : 1 - v); if (!wt) continue; const b = ((ia + (e & 1)) * iq.length + ib + (e >> 1)) * (pos + 3); for (let g = 0; g < 4; g++) { const o = (b + p0 + g) * n, k1 = wt * W[g], k2 = wt * D[g]; for (let k = 0; k < n; k++) { c[k] += k1 * C[o + k]; dc[k] += k2 * C[o + k]; } } }
      for (let k = 0; k < n; k++) { c[k] *= scale[k]; dc[k] *= scale[k] * pos / third; }
      a.set(P.mean); da.fill(0); const N = this.N;
      for (let k = 0; k < n; k += 4) { const o0 = k * N, o1 = o0 + N, o2 = o1 + N, o3 = o2 + N, c0 = c[k], c1 = c[k + 1], c2 = c[k + 2], c3 = c[k + 3], e0 = dc[k], e1 = dc[k + 1], e2 = dc[k + 2], e3 = dc[k + 3];
        for (let i = 0; i < N; i++) { const g0 = U[o0 + i], g1 = U[o1 + i], g2 = U[o2 + i], g3 = U[o3 + i]; a[i] += c0 * g0 + c1 * g1 + c2 * g2 + c3 * g3; da[i] += e0 * g0 + e1 * g1 + e2 * g2 + e3 * g3; } }
      // slopes give B; the next pole is the same with the other sign, so the last column is minus the first
      const px = P.px, dr = (P.r1 - P.r0) / (nr - 1), hp = 1 / (2 * 60 * RAD / (nt - 1)), rotor = name === 'rotor';
      for (let r = 0; r < nr; r++) { const R = P.r0 + r * dr, up = r < nr - 1 ? nt : 0, dn = r ? nt : 0, hr = 1 / ((up + dn) / nt * dr);
        for (let k = 0; k < nt; k++) { const i = r * nt + k, l = k ? a[i - 1] : -a[r * nt + nt - 2], g = k < nt - 1 ? a[i + 1] : -a[r * nt + 1], dp = (g - l) * hp, o = i * 4; px[o] = a[i]; px[o + 1] = dp / R; px[o + 2] = -(a[i + up] - a[i - dn]) * hr; px[o + 3] = -w * (rotor ? da[i] - dp : da[i]); } }
      P.tex.needsUpdate = true;
    }
    const e = 3 * th + this.m.d0; for (let k = 0; k < 3; k++) this.i[k] = d * Math.cos(e - k * 2 * Math.PI / 3) - q * Math.sin(e - k * 2 * Math.PI / 3);
  }

  /* the cut face: a disc across the shaft at height y, looking at it from the car's right side */
  mesh(engine, x, y, z) {
    const { r, slot, magnet, outer, inner, hole, a0, nr, nt } = this.m, V2 = (p) => new THREE.Vector2(...p), R = r.rso * 1.001;
    this.at = new THREE.Vector3(x, y, z); this.home = [x, y, z];
    const nrm = [magnet[0][0] - magnet[3][0], magnet[0][1] - magnet[3][1]], len = Math.hypot(...nrm), k = this.k = {
      uVP: engine.U.uVP, uAt: { value: this.at }, uS: { value: this.parts.stator.tex }, uR: { value: this.parts.rotor.tex }, uTh: { value: 0 }, uTurn: { value: 0 }, uI: { value: new THREE.Vector3() }, uImax: { value: 900 / this.m.paths }, uMode: { value: 0 }, uEm: { value: 50 }, uAlpha: { value: 1 }, uPick: { value: 0 },
      uMg: { value: magnet.map(V2) }, uOu: { value: outer.map(V2) }, uIn: { value: inner.map(V2) }, uMn: { value: new THREE.Vector2(nrm[0] / len, nrm[1] / len) }, uMc: { value: new THREE.Vector2((magnet[0][0] + magnet[2][0]) / 2, (magnet[0][1] + magnet[2][1]) / 2) },
    };
    const f = (x) => x.toFixed(6), g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(new Float32Array([-R, 0, -R, R, 0, -R, R, 0, R, -R, 0, R]), 3)); g.setIndex([0, 1, 2, 0, 2, 3]);
    const mat = new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, uniforms: k, side: THREE.DoubleSide,
      vertexShader: 'precision highp float;in vec3 position;uniform mat4 uVP;uniform vec3 uAt;out vec2 vQ;void main(){vQ=vec2(position.x,-position.z);gl_Position=uVP*vec4(position+uAt,1.);}',
      fragmentShader: `precision highp float;precision highp int;precision highp sampler2D;
#define RM ${f(r.rm)}
#define RSO ${f(r.rso)}
#define RSI ${f(r.rsi)}
#define RRO ${f(r.rro)}
#define RRI ${f(r.rri)}
#define DEG 0.017453293
in vec2 vQ;out vec4 oC;uniform sampler2D uS,uR;uniform float uTh,uTurn,uMode,uEm,uImax,uAlpha,uPick;uniform vec3 uI;
uniform vec2 uMg[4],uOu[${outer.length}],uIn[${inner.length}],uMn,uMc;
vec3 lin(vec3 c){return mix(c/12.92,pow((c+.055)/1.055,vec3(2.4)),step(.04045,c));}
// the picture is tone mapped afterwards; this undoes that, so the colours match the legend
vec3 shown(vec3 d){d=min(d,vec3(.76));float m=min(d.r,min(d.g,d.b));return d+(m<.04?.4*sqrt(m)-m:.04);}
vec3 ramp(float t){                  // flux density, 0 to 2.2 T: blue getting lighter, and orange to red where the steel begins to saturate, above 1.5 T
  const vec3 c0=vec3(.045,.07,.18),c1=vec3(.075,.20,.50),c2=vec3(.12,.41,.80),c3=vec3(.42,.70,.95),c4=vec3(.93,.93,.90),c5=vec3(.98,.62,.20),c6=vec3(.86,.22,.06),c7=vec3(.58,.04,.05);
  return t<.35?mix(c0,c1,t/.35):t<.75?mix(c1,c2,(t-.35)/.40):t<1.15?mix(c2,c3,(t-.75)/.40):t<1.48?mix(c3,c4,(t-1.15)/.33):t<1.68?mix(c4,c5,(t-1.48)/.20):t<1.95?mix(c5,c6,(t-1.68)/.27):mix(c6,c7,clamp((t-1.95)/.25,0.,1.));}
vec3 twoway(float t){                // electric field: orange away from you, blue towards you, dark where there is none
  const vec3 z=vec3(.085,.09,.115);float a=clamp(abs(t),0.,1.);vec3 h=t>0.?vec3(.95,.45,.08):vec3(.10,.46,.92),l=t>0.?vec3(1.,.83,.52):vec3(.66,.86,1.);
  return a<.62?mix(z,h,a/.62):mix(h,l,(a-.62)/.38);}
float poly(vec2 p,vec2 a,vec2 b,inout float s){vec2 e=b-a,w=p-a,q=w-e*clamp(dot(w,e)/dot(e,e),0.,1.);bvec3 c=bvec3(p.y>=a.y,p.y<b.y,e.x*w.y>e.y*w.x);if(all(c)||all(not(c)))s=-s;return dot(q,q);}
float quad4(vec2 p,vec2 v[4]){float s=1.,d=1e9;for(int i=0,j=3;i<4;j=i,i++)d=min(d,poly(p,v[i],v[j],s));return s*sqrt(d);}
float outerP(vec2 p){float s=1.,d=1e9;for(int i=0,j=${outer.length - 1};i<${outer.length};j=i,i++)d=min(d,poly(p,uOu[i],uOu[j],s));return s*sqrt(d);}
float innerP(vec2 p){float s=1.,d=1e9;for(int i=0,j=${inner.length - 1};i<${inner.length};j=i,i++)d=min(d,poly(p,uIn[i],uIn[j],s));return s*sqrt(d);}
float box(vec2 p,vec2 b,float r){vec2 d=abs(p)-b+r;return length(max(d,0.))+min(max(d.x,d.y),0.)-r;}
float slot(vec2 p){                  // p along and across the middle of a slot
  float y=abs(p.y),a=RSI+${f(slot.tip)};
  float neck=max(max(p.x-a,RSI-.002-p.x),y-${f(slot.open / 2)});
  vec2 e=vec2(${f(slot.r0)}-a,${f((slot.w - slot.open) / 2)});float cone=max(max(a-p.x,p.x-${f(slot.r0)}),dot(vec2(p.x-a,y-${f(slot.open / 2)}),normalize(vec2(-e.y,e.x))));
  float body=max(box(vec2(p.x-${f((slot.r0 + slot.r1) / 2 - .002)},p.y),vec2(${f((slot.r1 - slot.r0) / 2 + .002)},${f(slot.w / 2)}),.0009),${f(slot.r0)}-p.x);
  return min(neck,min(cone,body));}
vec4 pick(sampler2D t,float f,float g,float r0,float r1,float r){   // smooth lookup: the slopes stored beside A bend each patch to fit its neighbours
  vec2 q=vec2(clamp(f,0.,1.)*${f(nt - 1)},clamp(g,0.,1.)*${f(nr - 1)});ivec2 i=ivec2(min(floor(q),vec2(${nt - 2}.,${nr - 2}.)));vec2 u=q-vec2(i),s=u*u*(3.-2.*u);
  float dp=${f(60 * RAD / (nt - 1))},dr=(r1-r0)/${f(nr - 1)};vec4 o=vec4(0.);
  for(int k=0;k<4;k++){ivec2 e=ivec2(k&1,k>>1);vec4 c=texelFetch(t,i+e,0);vec2 d=u-vec2(e);float rr=r0+float(i.y+e.y)*dr,w=(e.x==1?s.x:1.-s.x)*(e.y==1?s.y:1.-s.y),wl=(e.x==1?u.x:1.-u.x)*(e.y==1?u.y:1.-u.y);
    o.x+=w*(c.x+c.y*rr*d.x*dp-c.z*d.y*dr);o.yzw+=wl*c.yzw;}
  return o;}
void main(){
  float r=length(vQ),px=length(fwidth(vQ))*.7071;if(r>RSO)discard;float ph=atan(vQ.y,vQ.x);vec4 F=vec4(0.);
  vec3 col;float edge=1e3,steel=1.;     // distance to the nearest outline
  bool stator=r>RM;float s,k;vec2 p;
  if(stator){s=(ph-uTurn*20.*DEG)/(60.*DEG)+${f(-a0 / 60)};k=floor(s);F=pick(uS,s-k,(r-RM)/(RSO-RM),RM,RSO,r);}
  else{s=(ph-uTh)/(60.*DEG)+.5;k=floor(s);if(r>RRI)F=pick(uR,s-k,(r-RRI)/(RM-RRI),RRI,RM,r);}
  float sg=mod(k,2.)<.5?1.:-1.;F*=sg;float B=length(F.yz),E=F.w/uEm;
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
    else{edge=RRO-r;if(r>.052){mg=quad4(m,uMg);float po=min(outerP(m),innerP(m));edge=min(edge,min(abs(mg),abs(po)));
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
  show(off) { const k = this.k; k.uTh.value = this.th; k.uTurn.value = this.turn; k.uI.value.set(...this.i); this.at.set(this.home[0] + off[0], this.home[1] + off[1], this.home[2] + off[2]); }
}
/* the colours of the two legends, as CSS */
export const RAMP = { b: 'linear-gradient(90deg,#0b122e,#133380 15.9%,#1f69cc 34.1%,#6bb3f2 52.3%,#ededE6 67.3%,#fa9e33 76.4%,#db380f 88.6%,#940a0d)', e: 'linear-gradient(90deg,#a8dbff,#1a75eb 19%,#16171d 50%,#f27314 81%,#ffd485)' };
