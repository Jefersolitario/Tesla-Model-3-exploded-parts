// Shared by the pictures of both motors: colors, outlines, and the smooth lookup in a solved field.
import * as THREE from 'three';
export { between } from './drive.js';

export const RAD = Math.PI / 180, mod = (a, n) => ((a % n) + n) % n, clamp = (x, a, b) => Math.min(b, Math.max(a, x)), f = (x) => x.toFixed(6), V2 = (p) => new THREE.Vector2(...p);

/* the same table seen from a point between four of its entries */
export const corners = (na, nb, a, b, u, v) => [[a, b, (1 - u) * (1 - v)], [a + 1, b, u * (1 - v)], [a, b + 1, (1 - u) * v], [a + 1, b + 1, u * v]].filter(q => q[2] && q[0] < na && q[1] < nb);

export const floats = (w, h) => { const px = new Float32Array(w * h * 4), tex = new THREE.DataTexture(px, w, h, THREE.RGBAFormat, THREE.FloatType); tex.needsUpdate = true; return { px, tex }; };

/* a picture of A becomes one of A, B outwards, B along the angle, and E along the shaft. Rows are radii, columns angles over `span` radians.
   flip = -1: the next sector is the same with the other sign, so the last column is minus the first */
export function slopes(px, a, da, nt, nr, r0, r1, span, flip, w = 0, turns = 0) {
  const dr = (r1 - r0) / (nr - 1), hp = 1 / (2 * span / (nt - 1));
  for (let r = 0; r < nr; r++) { const R = r0 + r * dr, up = r < nr - 1 ? nt : 0, dn = r ? nt : 0, hr = 1 / ((up + dn) / nt * dr);
    for (let k = 0; k < nt; k++) { const i = r * nt + k, l = k ? a[i - 1] : flip * a[r * nt + nt - 2], g = k < nt - 1 ? a[i + 1] : flip * a[r * nt + 1], dp = (g - l) * hp, o = i * 4; px[o] = a[i]; px[o + 1] = dp / R; px[o + 2] = -(a[i + up] - a[i - dn]) * hr; px[o + 3] = da ? -w * (da[i] - turns * dp) : 0; } }
}

export const COLORS = `
#define DEG 0.017453293
vec3 lin(vec3 c){return mix(c/12.92,pow((c+.055)/1.055,vec3(2.4)),step(.04045,c));}
// the picture is tone mapped afterwards; this undoes that, so the colours match the legend
vec3 shown(vec3 d){d=min(d,vec3(.76));float m=min(d.r,min(d.g,d.b));return d+(m<.04?.4*sqrt(m)-m:.04);}
vec3 ramp(float t){                  // flux density, 0 to 2.2 T: blue getting lighter, and orange to red where the steel begins to saturate, above 1.5 T
  const vec3 c0=vec3(.045,.07,.18),c1=vec3(.075,.20,.50),c2=vec3(.12,.41,.80),c3=vec3(.42,.70,.95),c4=vec3(.93,.93,.90),c5=vec3(.98,.62,.20),c6=vec3(.86,.22,.06),c7=vec3(.58,.04,.05);
  return t<.35?mix(c0,c1,t/.35):t<.75?mix(c1,c2,(t-.35)/.40):t<1.15?mix(c2,c3,(t-.75)/.40):t<1.48?mix(c3,c4,(t-1.15)/.33):t<1.68?mix(c4,c5,(t-1.48)/.20):t<1.95?mix(c5,c6,(t-1.68)/.27):mix(c6,c7,clamp((t-1.95)/.25,0.,1.));}
vec3 twoway(float t){                // electric field: orange away from you, blue towards you, dark where there is none
  const vec3 z=vec3(.085,.09,.115);float a=clamp(abs(t),0.,1.);vec3 h=t>0.?vec3(.95,.45,.08):vec3(.10,.46,.92),l=t>0.?vec3(1.,.83,.52):vec3(.66,.86,1.);
  return a<.62?mix(z,h,a/.62):mix(h,l,(a-.62)/.38);}
vec3 glow(float b){                  // lines in space: from 0.01 T, deep blue, to 2 T, red. Every third of the way is about a factor of six
  const vec3 c0=vec3(.10,.13,.95),c1=vec3(.05,.45,1.),c2=vec3(.35,.90,1.),c3=vec3(1.,.80,.36),c4=vec3(1.,.26,.07);float t=clamp(log(max(b,.0001)/.01)/log(200.),0.,1.);
  return t<.30?mix(c0,c1,t/.30):t<.60?mix(c1,c2,(t-.30)/.30):t<.82?mix(c2,c3,(t-.60)/.22):mix(c3,c4,(t-.82)/.18);}
float poly(vec2 p,vec2 a,vec2 b,inout float s){vec2 e=b-a,w=p-a,q=w-e*clamp(dot(w,e)/dot(e,e),0.,1.);bvec3 c=bvec3(p.y>=a.y,p.y<b.y,e.x*w.y>e.y*w.x);if(all(c)||all(not(c)))s=-s;return dot(q,q);}
float box(vec2 p,vec2 b,float r){vec2 d=abs(p)-b+r;return length(max(d,0.))+min(max(d.x,d.y),0.)-r;}
`;
/* distance to a closed outline handed over as a uniform array, negative inside */
export const outline = (name, u, n) => `float ${name}(vec2 p){float s=1.,d=1e9;for(int i=0,j=${n - 1};i<${n};j=i,i++)d=min(d,poly(p,${u}[i],${u}[j],s));return s*sqrt(d);}`;
/* smooth lookup: the slopes stored beside A bend each patch to fit its neighbours. f, g: how far along the columns and the rows, 0 to 1 */
export const lookup = (name, nt, nr, span) => `vec4 ${name}(sampler2D t,float f,float g,float r0,float r1){
  vec2 q=vec2(clamp(f,0.,1.)*${f(nt - 1)},clamp(g,0.,1.)*${f(nr - 1)});ivec2 i=ivec2(min(floor(q),vec2(${nt - 2}.,${nr - 2}.)));vec2 u=q-vec2(i),s=u*u*(3.-2.*u);
  float dp=${f(span / (nt - 1))},dr=(r1-r0)/${f(nr - 1)};vec4 o=vec4(0.);
  for(int k=0;k<4;k++){ivec2 e=ivec2(k&1,k>>1);vec4 c=texelFetch(t,i+e,0);vec2 d=u-vec2(e);float rr=r0+float(i.y+e.y)*dr,w=(e.x==1?s.x:1.-s.x)*(e.y==1?s.y:1.-s.y),wl=(e.x==1?u.x:1.-u.x)*(e.y==1?u.y:1.-u.y);
    o.x+=w*(c.x+c.y*rr*d.x*dp-c.z*d.y*dr);o.yzw+=wl*c.yzw;}
  return o;}
`;
/* the colours of the legends, as CSS */
export const RAMP = { b: 'linear-gradient(90deg,#0b122e,#133380 15.9%,#1f69cc 34.1%,#6bb3f2 52.3%,#ededE6 67.3%,#fa9e33 76.4%,#db380f 88.6%,#940a0d)', e: 'linear-gradient(90deg,#a8dbff,#1a75eb 19%,#16171d 50%,#f27314 81%,#ffd485)', i: 'linear-gradient(90deg,#a8dbff,#1a75eb 19%,#16171d 50%,#f27314 81%,#ffd485)', j: 'linear-gradient(90deg,#1b1824,#5c1c4d 25%,#ba2b33 50%,#f57a1f 75%,#ffdb80)', s: 'linear-gradient(90deg,#1a21f2,#0d73ff 30%,#59e6ff 60%,#ffcc5c 82%,#ff4212)' };
