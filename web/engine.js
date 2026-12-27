// Rendering engine: merged geometry, one PBR shader, a softbox studio and
// progressively refined area-light shadows. Z is up, units are metres.
import * as THREE from 'three';

const VW = 1024;                    // width of the per-vertex light texture
const G = THREE;

/* ------------------------------------------------------------------ materials
   colour (sRGB hex), roughness, metalness, clearcoat, detail layer, detail strength, detail scale (1/m), kind, emission
   layers: 0 none, 1 cast grain, 2 leather, 3 weave, 4 fine plastic grain, 5 brushed, 6 flakes, 7 laminations, 8 carpet */
const MAT = {
  paint:        ['#b4070f', .33, .78, 1, 6, .080, 12.5, 1],
  paint_in:     ['#8e0a10', .42, .30, .6, 0, 0, 1, 0],
  glass_dark:   ['#0a0c0e', .04, 0, 0, 0, 0, 1, 2, 0, .30],
  glass_clear:  ['#0b0f10', .03, 0, 0, 0, 0, 1, 2, 0, .74],
  glass_smoke:  ['#0b0f12', .03, 0, 0, 0, 0, 1, 2, 0, .55],
  lens:         ['#e8eef2', .03, 0, 0, 0, 0, 1, 2, 0, .90],
  red_lens:     ['#c00812', .05, 0, 0, 0, 0, 1, 3, 0, .42],
  gloss_black:  ['#0a0a0b', .10, 0, 1, 0, 0, 1, 0],
  plastic_black:['#1a1b1d', .58, 0, 0, 4, .35, 26, 0],
  rubber:       ['#161617', .82, 0, 0, 4, .30, 18, 0],
  tread:        ['#131314', .92, 0, 0, 4, .40, 18, 0],
  cast_al:      ['#a9adb0', .46, .92, 0, 1, .55, 22, 0],
  mach_al:      ['#d3d6d8', .24, 1, 0, 5, .22, 14, 0],
  steel:        ['#b9bcbf', .28, 1, 0, 5, .18, 14, 0],
  steel_dark:   ['#3b3d40', .42, .9, 0, 0, 0, 1, 0],
  copper:       ['#dd8f66', .25, 1, 0, 0, 0, 1, 0],
  hv_orange:    ['#f0620c', .42, 0, 0, 0, 0, 1, 0],
  alu_sheet:    ['#b4b9bd', .40, .85, 0, 5, .12, 6, 0],
  ecoat:        ['#26292c', .48, .25, .15, 1, .18, 26, 0],
  leather:      ['#d6d0c5', .56, 0, 0, 2, .55, 11, 0],
  leather_dark: ['#232325', .56, 0, 0, 2, .55, 11, 0],
  carpet:       ['#1c1c1e', .98, 0, 0, 8, 1.0, 14, 0],
  suede:        ['#bdb8b0', .95, 0, 0, 3, .35, 20, 0],
  trim_accent:  ['#6b4a30', .42, 0, .35, 5, .35, 5, 0],
  screen:       ['#050607', .08, 0, 1, 0, 0, 1, 4],
  pcb:          ['#0c4a2a', .36, 0, .5, 0, 0, 1, 5],
  chip:         ['#17181a', .46, 0, 0, 0, 0, 1, 0],
  gold:         ['#e2b45a', .26, 1, 0, 0, 0, 1, 0],
  lamination:   ['#8b9094', .36, .95, 0, 7, .9, 1, 0],
  magnet:       ['#54575c', .30, .95, 0, 0, 0, 1, 0],
  cell_can:     ['#c3c7ca', .24, 1, 0, 0, 0, 1, 0],
  cell_wrap:    ['#1f6fb2', .38, 0, .3, 0, 0, 1, 0],
  insulation:   ['#e9e3cf', .62, 0, 0, 4, .3, 26, 0],
  led_white:    ['#f4f7ff', .3, 0, 0, 0, 0, 1, 6, 1],
  led_red:      ['#e3120c', .22, 0, .8, 0, 0, 1, 7, 1],
  amber:        ['#ff8a10', .3, 0, .6, 0, 0, 1, 0],
  mirror:       ['#eef0f2', .03, 1, 0, 0, 0, 1, 0],
  brake_iron:   ['#a7a8aa', .26, 1, 0, 9, .5, 1, 0],
  caliper:      ['#8f9498', .36, .5, .5, 1, .25, 26, 0],
  spring:       ['#2e5f9a', .34, .2, .6, 0, 0, 1, 0],
  foam:         ['#d5d6d6', .95, 0, 0, 8, .5, 10, 0],
  felt:         ['#5c5e60', .96, 0, 0, 8, .6, 10, 0],
  plastic_grey: ['#6d7275', .55, 0, 0, 4, .35, 26, 0],
  plastic_white:['#e6e6e2', .42, 0, .2, 4, .15, 26, 0],
  rim_dark:     ['#3a3c40', .32, .85, .9, 0, 0, 1, 0],
  rim_cut:      ['#d9dbdd', .20, 1, .6, 5, .12, 20, 0],
  brass:        ['#c89a4a', .30, 1, 0, 0, 0, 1, 0],
  hose:         ['#1b1c1e', .60, 0, 0, 4, .4, 22, 0],
  bracket:      ['#8d9296', .45, .85, 0, 1, .25, 26, 0],
  label:        ['#e9e9e4', .5, 0, 0, 0, 0, 1, 0],
  resin:        ['#2b2e33', .40, 0, .3, 0, 0, 1, 0],
  plate:        ['#dfe0e0', .45, 0, .3, 0, 0, 1, 0],
};

/* ------------------------------------------------------------------ studio
   rectangular softboxes: centre, half-axis u, half-axis v, radiance, edge softness */
export const LIGHTS = [
  { c: [0.1, 0, 5.5], u: [3.6, 0, 0], v: [0, 1.25, 0], L: [6.4, 6.4, 6.5], s: .20 },                  // overhead
  { c: [3.6, 4.7, 4.3], u: [-1.75, 1.34, 0], v: [-.60, -.80, 1.15], L: [13.5, 13.1, 12.5], s: .16 },  // key, front left
  { c: [-4.0, 7.2, 3.35], u: [8.6, 0, 0], v: [0, .25, .90], L: [3.9, 3.9, 3.9], s: .38 },             // long card, left
  { c: [-3.0, -7.0, 3.1], u: [8.4, 0, 0], v: [0, -.22, .75], L: [4.6, 4.8, 5.2], s: .38 },            // long card, right
  { c: [-8.2, .3, 3.5], u: [0, 2.8, 0], v: [.25, 0, .70], L: [6.2, 6.4, 6.8], s: .25 },               // back
  { c: [8.6, -1.6, 2.7], u: [0, 2.6, 0], v: [-.2, 0, .55], L: [3.0, 3.0, 3.0], s: .38 },              // front fill
];
const AMB = { hor: .50, zen: .10, floor: .40 };

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sm = (a, b, x) => { const t = Math.min(1, Math.max(0, (x - a) / (b - a))); return t * t * (3 - 2 * t); };

function studioJS(p, d) {
  let r, g, b;
  if (d[2] >= 0) { const k = Math.exp(-d[2] * 3.2); r = g = b = AMB.zen + (AMB.hor - AMB.zen) * k; }
  else r = g = b = 0;
  for (const l of LIGHTS) {
    const n = cross(l.u, l.v), dn = dot(d, n);
    if (Math.abs(dn) < 1e-6) continue;
    const q = [l.c[0] - p[0], l.c[1] - p[1], l.c[2] - p[2]], t = dot(q, n) / dn;
    if (t <= 0) continue;
    const h = [d[0] * t - q[0], d[1] * t - q[1], d[2] * t - q[2]];
    const a = Math.abs(dot(h, l.u) / dot(l.u, l.u)), c = Math.abs(dot(h, l.v) / dot(l.v, l.v));
    const w = sm(1 + l.s * .5, 1 - l.s, a) * sm(1 + l.s * .5, 1 - l.s, c);
    r += l.L[0] * w; g += l.L[1] * w; b += l.L[2] * w;
  }
  return [r, g, b];
}

/* table for importance sampling the upper hemisphere, plus its spherical harmonics */
function buildDome() {
  const NT = 96, NP = 192, cdf = new Float32Array(NT * NP), rad = new Float32Array(NT * NP * 3);
  let sum = 0; const sh = Array.from({ length: 9 }, () => [0, 0, 0]);
  const p = [0, 0, .7], tot = [0, 0, 0];
  for (let i = 0; i < NT; i++) for (let j = 0; j < NP; j++) {
    const z = (i + .5) / NT, r = Math.sqrt(1 - z * z), ph = (j + .5) / NP * 2 * Math.PI;
    const d = [r * Math.cos(ph), r * Math.sin(ph), z], dw = 2 * Math.PI / (NT * NP);
    const c = studioJS(p, d), k = i * NP + j;
    rad.set(c, k * 3);
    const lum = .2126 * c[0] + .7152 * c[1] + .0722 * c[2];
    sum += lum * dw; cdf[k] = sum;
    for (let q = 0; q < 3; q++) tot[q] += c[q] * dw;
    const [x, y, zz] = d;
    const Y = [.282095, .488603 * y, .488603 * zz, .488603 * x, 1.092548 * x * y, 1.092548 * y * zz, .315392 * (3 * zz * zz - 1), 1.092548 * x * zz, .546274 * (x * x - y * y)];
    const A = [Math.PI, 2.094395, 2.094395, 2.094395, .785398, .785398, .785398, .785398, .785398];
    for (let b = 0; b < 9; b++) for (let q = 0; q < 3; q++) sh[b][q] += c[q] * Y[b] * A[b] * dw;
  }
  return {
    phi: sum, sh,
    sample(u, v, w) {
      let lo = 0, hi = cdf.length - 1; const t = u * sum;
      while (lo < hi) { const m = (lo + hi) >> 1; if (cdf[m] < t) lo = m + 1; else hi = m; }
      const i = (lo / NP) | 0, j = lo % NP, z = (i + v) / NT, r = Math.sqrt(Math.max(0, 1 - z * z)), ph = (j + w) / NP * 2 * Math.PI;
      const c = [rad[lo * 3], rad[lo * 3 + 1], rad[lo * 3 + 2]], lum = .2126 * c[0] + .7152 * c[1] + .0722 * c[2];
      return { d: [r * Math.cos(ph), r * Math.sin(ph), z], c: c.map(x => x / lum * sum) };
    },
  };
}

/* ------------------------------------------------------------------ shader pieces */
const COMMON = /* glsl */`
precision highp float; precision highp int; precision highp sampler2D; precision mediump sampler2DArray; precision highp sampler2DShadow;
#define PI 3.14159265
`;
const XFORM = /* glsl */`
uniform highp sampler2D uPart;
vec3 oct(vec2 e){vec3 v=vec3(e,1.-abs(e.x)-abs(e.y));if(v.z<0.)v.xy=(1.-abs(v.yx))*vec2(v.x>=0.?1.:-1.,v.y>=0.?1.:-1.);return normalize(v);}
vec3 qrot(vec4 q,vec3 v){return v+2.*cross(q.xyz,cross(q.xyz,v)+q.w*v);}
struct Xf{vec3 p;vec3 n;float fade;float hi;float cut;vec4 tint;};
Xf part(vec3 pos,vec2 en,float pid){
  int i=int(pid+.5);
  vec4 a=texelFetch(uPart,ivec2(i,0),0),q=texelFetch(uPart,ivec2(i,1),0),b=texelFetch(uPart,ivec2(i,2),0);
  Xf r;r.p=qrot(q,pos-b.xyz)+b.xyz+a.xyz;r.n=qrot(q,oct(en));r.fade=a.w;r.hi=b.w;r.cut=0.;r.tint=vec4(0.);
  if(r.hi>7.){r.hi-=8.;r.tint=texelFetch(uPart,ivec2(i,6),0);}
  if(r.hi>3.){r.hi-=4.;r.cut=1.;}
  if(r.hi>1.5){                    // held at both ends: one end follows one body, the other end another
    r.hi-=2.;vec4 c=texelFetch(uPart,ivec2(i,3),0),d=texelFetch(uPart,ivec2(i,4),0),n=texelFetch(uPart,ivec2(i,5),0);
    float w=clamp(dot(pos,n.xyz)-n.w,0.,1.);r.p=mix(r.p,qrot(d,pos)+c.xyz,w);r.n=normalize(mix(r.n,qrot(d,oct(en)),w));
  }
  return r;
}
`;
const STUDIO = /* glsl */`
#define NL ${LIGHTS.length}
uniform vec3 uLc[NL],uLu[NL],uLv[NL],uLe[NL];uniform float uLs[NL];
uniform vec2 uRig;               // cos, sin of the light rig rotation
uniform sampler2D uFloorL;       // floor light map
uniform vec4 uFloorR;            // its rectangle: x0,y0,1/w,1/h
uniform vec3 uFloorC;
vec3 rig(vec3 d){return vec3(uRig.x*d.x+uRig.y*d.y,-uRig.y*d.x+uRig.x*d.y,d.z);}
vec3 floorRad(vec2 q,float lod){
  vec2 uv=(q-uFloorR.xy)*uFloorR.zw;vec2 e=smoothstep(vec2(0.),vec2(.12),uv)*smoothstep(vec2(1.),vec2(.88),uv);
  vec3 s=textureLod(uFloorL,clamp(uv,0.,1.),lod).rgb;
  float r=length(q);float pool=mix(1.,.60,smoothstep(2.5,12.,r));
  return uFloorC*mix(vec3(1.),s,e.x*e.y)*pool;
}
// radiance arriving along d at world point p; r = roughness (blurs edges of the boxes)
vec3 studio(vec3 pw,vec3 dw,float r){
  vec3 p=rig(pw),d=rig(dw),c;
  float up=smoothstep(-.02-r*.5,.02+r*.5,d.z);
  float k=exp(-max(d.z,0.)*3.2);
  c=vec3(${AMB.zen.toFixed(3)}+${(AMB.hor - AMB.zen).toFixed(3)}*k)*up;
  if(up<1.){float t=pw.z/max(-dw.z,.012);vec2 q=pw.xy+dw.xy*min(t,30.);c+=(1.-up)*floorRad(q,clamp(log2(1.+t*(1.+r*60.)*1.2),0.,6.));}
  for(int i=0;i<NL;i++){
    vec3 n=cross(uLu[i],uLv[i]);float dn=dot(d,n);vec3 q=uLc[i]-p;float t=dot(q,n)/(abs(dn)<1e-5?1e-5:dn);
    if(t>0.){vec3 h=d*t-q;float lu=dot(uLu[i],uLu[i]),lv=dot(uLv[i],uLv[i]);
      float a=abs(dot(h,uLu[i])/lu),b=abs(dot(h,uLv[i])/lv);
      float wa=uLs[i]+r*t*1.6/sqrt(lu),wb=uLs[i]+r*t*1.6/sqrt(lv);
      float f=smoothstep(1.+wa*.5,1.-wa,a)*smoothstep(1.+wb*.5,1.-wb,b);
      c+=uLe[i]*f*min(1.,1./(1.+r*t*.6/sqrt(lv)));}
  }
  return c;
}
`;
const BACK = /* glsl */`
uniform vec3 uBg0,uBg1,uBg2;      // horizon, top, floor far
vec3 backdrop(vec3 d){float e=d.z;return mix(uBg0,uBg1,smoothstep(0.,.75,max(e,0.)));}
`;
const SHADOW = /* glsl */`
uniform sampler2DShadow uShadow;uniform mat4 uSM;uniform vec3 uSd,uSc;uniform float uSt;   // map, matrix, light direction, colour, texel size in metres
float shadowAt(vec3 p,vec3 n,vec2 j){
  float nl=max(dot(n,uSd),0.);
  vec3 q=p+n*uSt*(1.1+1.6*(1.-nl))+uSd*uSt*.8;
  vec4 s=uSM*vec4(q,1.);s.xyz=s.xyz*.5+.5;
  if(s.x<=0.||s.y<=0.||s.x>=1.||s.y>=1.||s.z>=1.)return 1.;
  vec2 px=vec2(1.)/vec2(textureSize(uShadow,0));
  float a=0.;
  a+=texture(uShadow,vec3(s.xy+px*(vec2(-.6,-.6)+j),s.z));a+=texture(uShadow,vec3(s.xy+px*(vec2(.6,-.6)+j),s.z));
  a+=texture(uShadow,vec3(s.xy+px*(vec2(-.6,.6)+j),s.z));a+=texture(uShadow,vec3(s.xy+px*(vec2(.6,.6)+j),s.z));
  return a*.25;
}
`;
const PMREM_GLSL = /* glsl */`
#define ENVMAP_TYPE_CUBE_UV
#define texture2D texture
#define CUBEUV_TEXEL_WIDTH __TW__
#define CUBEUV_TEXEL_HEIGHT __TH__
#define CUBEUV_MAX_MIP __MM__
#define cubeUV_minMipLevel 4.0
` + THREE.ShaderChunk.cube_uv_reflection_fragment;

const VS_MAIN = COMMON + XFORM + /* glsl */`
in vec3 position;in vec2 aN;in vec2 aP;in float aD;
uniform mat4 uVP;uniform sampler2D uIrr;uniform vec4 uMA[NM],uMB[NM],uMC[NM];
out vec3 vP,vN,vL,vLN,vE;flat out vec4 vA,vB,vC;out float vFade;flat out float vHi;flat out float vCut;flat out vec4 vTint;
void main(){
  Xf x=part(position,aN,aP.x);vCut=x.cut;vTint=x.tint;
  vP=x.p;vN=x.n;vL=position;vLN=oct(aN);vFade=x.fade;vHi=x.hi;
  int m=int(aP.y+.5);vA=uMA[m];vB=uMB[m];vC=uMC[m];
  int dv=int(aD+.5);vE=texelFetch(uIrr,ivec2(dv%${VW},dv/${VW}),0).rgb;
  gl_Position=x.fade<=.002?vec4(2.,2.,2.,1.):uVP*vec4(x.p,1.);
}`;

const FS_LIB = COMMON + STUDIO + SHADOW + BACK + /* glsl */`
__PMREM__
in vec3 vP,vN,vL,vLN,vE;flat in vec4 vA,vB,vC;in float vFade;flat in float vHi;flat in float vCut;flat in vec4 vTint;uniform float uCutY;uniform vec4 uCutN;
uniform vec3 uEye;uniform vec3 uSH[9];uniform float uStill,uSeed,uLamp,uTime;uniform sampler2D uEnv;uniform sampler2DArray uTex;uniform sampler2D uScreen,uPcb;
uniform vec3 uHiC;
out vec4 oC;
float hash(vec3 p){p=fract(p*vec3(.1031,.1030,.0973));p+=dot(p,p.yxz+33.33);return fract((p.x+p.y)*p.z);}
vec3 shIrr(vec3 nw){vec3 n=rig(nw);
  return max(uSH[0]*.282095+uSH[1]*.488603*n.y+uSH[2]*.488603*n.z+uSH[3]*.488603*n.x+uSH[4]*1.092548*n.x*n.y+uSH[5]*1.092548*n.y*n.z+uSH[6]*.315392*(3.*n.z*n.z-1.)+uSH[7]*1.092548*n.x*n.z+uSH[8]*.546274*(n.x*n.x-n.y*n.y),vec3(.02));}
vec2 envAB(float r,float nv){vec4 c0=vec4(-1.,-.0275,-.572,.022),c1=vec4(1.,.0425,1.04,-.04);vec4 q=r*c0+c1;float a=min(q.x*q.x,exp2(-9.28*nv))*q.x+q.y;return vec2(-1.04,1.04)*a+q.zw;}
vec3 envRough(vec3 p,vec3 d,float r){return textureCubeUV(uEnv,rig(d),r).rgb;}
vec3 spec(vec3 p,vec3 d,float r){
  if(r<.12)return studio(p,d,r*r*.9);
  vec3 b=envRough(p,d,r);
  return r<.30?mix(studio(p,d,r*r*.9),b,smoothstep(.12,.30,r)):b;
}
// triplanar detail: xy = slope, z = height
vec3 detail(vec3 n,float layer,float sc,float st,out float h){
  vec3 w=pow(abs(vLN),vec3(4.));w/=w.x+w.y+w.z;vec3 q=vL*sc;
  vec3 a=texture(uTex,vec3(q.yz,layer)).xyz,b=texture(uTex,vec3(q.xz,layer)).xyz,c=texture(uTex,vec3(q.xy,layer)).xyz;
  a.xy=a.xy*2.-1.;b.xy=b.xy*2.-1.;c.xy=c.xy*2.-1.;
  h=a.z*w.x+b.z*w.y+c.z*w.z;
  return normalize(n-st*(vec3(0.,a.xy)*w.x+vec3(b.x,0.,b.y)*w.y+vec3(c.xy,0.)*w.z));
}
`;

const FS_OPAQUE = FS_LIB + /* glsl */`
void main(){
  if(vCut>.5&&(vL.y<uCutY||dot(vP,uCutN.xyz)>uCutN.w))discard;
  if(vFade<.998){float h=hash(vec3(gl_FragCoord.xy,uSeed*61.7));if(h>vFade)discard;}
  vec3 Ng=normalize(vN),V=normalize(uEye-vP);
  if(!gl_FrontFacing)Ng=-Ng;
  vec3 N=Ng;vec3 alb=vA.rgb;float ro=vA.a,me=vB.x,co=vB.y;int layer=int(vB.z+.5),kind=int(vC.y+.5);
  float hgt=.5;
#ifndef CHEAP
  float dist=length(uEye-vP);
  if(layer==7){            // stacked laminations: fine ridges along y
    float s=vL.y*2000.;float f=fwidth(s);float a=1.-smoothstep(.25,.9,f);
    float t=abs(fract(s)-.5)*2.;alb*=mix(1.,.72+.36*t,a*.9);N=normalize(N+vec3(0.,(fract(s)-.5)*.22*a,0.));
  }else if(layer==9){      // lathe marks around the wheel axis
    float r=length(vL.xz-vec2(sign(vL.x)*1.45,.342))*2600.;float f=fwidth(r);float a=1.-smoothstep(.3,1.2,f);ro+=.10*(fract(r)-.5)*a;alb*=1.-.10*a*fract(r*.37);
  }else if(layer==6){
  }else if(layer>0){
    N=detail(N,float(layer-1),vC.x,vB.w,hgt);
    if(layer==1){alb*=.88+.24*hgt;ro=clamp(ro+(hgt-.5)*.25,.05,1.);}
    else if(layer==5){ro=clamp(ro+(hgt-.5)*.30,.05,1.);}
    else if(layer==2){alb*=.80+.28*hgt;}
    else if(layer==3||layer==8){alb*=.62+.62*hgt;}
    else alb*=.90+.2*hgt;
  }
#endif
  float NV=max(dot(N,V),.03);
#ifdef CHEAP
  float aa=.07;
#else
  float aa=clamp(length(fwidth(Ng))*.42-.004,0.,.5);
#endif
  // ---- light
  vec3 E,E0=shIrr(Ng);
  vec3 bounce=floorRad(vP.xy+Ng.xy*.7,4.5)*PI*clamp(.5-.5*N.z,0.,1.);
  float occ=clamp(dot(vE,vec3(.3333))/dot(E0,vec3(.3333)),0.,1.15);
  float occB=clamp(occ*1.25+.10,0.,1.);
#ifdef CHEAP
  E=vE;
#else
  if(uStill>.5){float sh=shadowAt(vP,Ng,vec2(hash(vec3(gl_FragCoord.xy,uSeed))-.5,hash(vec3(gl_FragCoord.yx,uSeed+3.1))-.5)*1.2);E=uSc*max(dot(N,uSd),0.)*step(0.,dot(Ng,uSd))*sh;}
  else E=vE*clamp(dot(shIrr(N),vec3(1.))/dot(E0,vec3(1.)),.4,1.8);
#endif
  E+=bounce*occB;
  E+=vec3(.05)*occB;
  vec3 col;vec3 R=reflect(-V,N);
  float hz=clamp(1.+dot(R,Ng)*1.4,0.,1.);   // no light from below the surface
  float so=clamp(pow(NV+occ,exp2(-16.*ro-1.))-1.+occ,0.,1.)*hz;
  if(kind==1){                               // ---- metallic paint: flakes under clear lacquer
    float NVg=max(dot(Ng,V),.02);
#ifndef CHEAP
    vec3 w=pow(abs(vLN),vec3(4.));w/=w.x+w.y+w.z;vec3 q=vL*vC.x;
    vec3 f1=(texture(uTex,vec3(q.yz,5.)).xyz*w.x+texture(uTex,vec3(q.xz,5.)).xyz*w.y+texture(uTex,vec3(q.xy,5.)).xyz*w.z)*2.-1.;
    vec3 Nf=normalize(Ng+f1*vB.w);
#else
    vec3 Nf=Ng;
#endif
    vec3 Rf=reflect(-V,Nf);
    float so2=clamp(occ*1.05,0.,1.);
    vec3 deep=alb*alb*.9+alb*.10;            // colour gets richer at grazing angles
    vec3 F0=mix(deep,alb*1.25,pow(NVg,1.4));
    vec2 ab=envAB(ro,NVg);
    vec3 base=envRough(vP,Rf,ro)*(F0*ab.x+ab.y*.25)*so2*1.05;
    base+=alb*(1.-me)*E/PI*.80;
    float Fc=.04+.96*pow(1.-NVg,5.);
    vec3 Rg=reflect(-V,Ng);
    vec3 cc=studio(vP,Rg,.0006+aa);
    col=base*(1.-Fc)+cc*Fc*clamp(pow(NVg+occ,1.)-1.+occ+.15,0.,1.);
  }else{
    vec3 F0=mix(vec3(.04),alb,me);vec2 ab=envAB(ro,NV);
    vec3 S=spec(vP,R,min(ro+aa*.7,1.))*(F0*ab.x+ab.y)*so;
    vec3 D=alb*(1.-me)*E/PI;
    col=D+S+alb*me*E/PI*.10;
    if(co>0.){float NVg=max(dot(Ng,V),.03);float Fc=(.04+.96*pow(1.-NVg,5.))*co;vec3 Rg=reflect(-V,Ng);col=col*(1.-Fc)+studio(vP,Rg,.002+aa)*Fc*clamp(NVg+2.*occ-1.+.1,0.,1.);}
    if(kind==6)col+=alb*(.08+uLamp*9.);
    if(kind==7)col+=alb*(.05+uLamp*4.4);
#ifndef CHEAP
    if(kind==4){vec3 g=texture(uScreen,vec2(.5-(vL.y)/uScr.x,(vL.z-uScr.y)/uScr.z)).rgb;col+=g*1.15*step(.25,-vLN.x*sign(1.));}
#endif
  }
  if(vTint.a>0.)col=mix(col,vTint.rgb*(.34+.95*clamp(dot(col,vec3(.4)),0.,1.)),vTint.a);      // colored by temperature, with the light left in
  col=mix(col,uHiC*(.35+1.4*pow(1.-max(dot(Ng,V),0.),2.2)),vHi*.55);
#ifdef CHEAP
  col=min(col,vec3(2.6));
#endif
#ifndef CHEAP
  // while moving, thin rolled edges are smaller than a pixel: keep them from sparkling
  if(uStill<.5)col=min(col,vec3(mix(14.,.55,smoothstep(.02,.16,aa))));
#endif
  oC=vec4(min(col,vec3(14.)),1.);
}`.replace('void main(){', 'uniform vec3 uScr;\nvoid main(){');

const FS_GLASS = FS_LIB + /* glsl */`
void main(){
  vec3 N=normalize(vN),V=normalize(uEye-vP);float NV=max(abs(dot(N,V)),.02);
  float F=.04+.96*pow(1.-NV,5.);F=min(1.,F*1.35);
  vec3 R=reflect(-V,N);float occ=clamp(dot(vE,vec3(.3333))/dot(shIrr(N),vec3(.3333)),0.,1.);
  vec3 rf=min(studio(vP,R,.0004+clamp(length(fwidth(N))*.42-.004,0.,.5)),vec3(7.5))*F*clamp(occ*3.5+.05,0.,1.);
  float T=vC.w;float a=1.-pow(T,1./mix(1.,max(NV,.35),.6));
  vec3 body=vA.rgb*a*(vE+.05)/PI*.8;
  if(int(vC.y+.5)==3)body=vA.rgb*(vE/PI*.55+.03+uLamp*1.6)*a;
  float op=clamp(a+F,0.,1.);
  vec3 col=rf+body;
  col=mix(col,uHiC*(.35+1.4*pow(1.-NV,2.2)),vHi*.5);op=mix(op,1.,vHi*.35);
  oC=vec4(min(col,vec3(14.))*vFade,op*vFade);
}`;

// covers turned to thin glass, so that what moves behind them can be seen: one layer, brightest where it curves away
const VS_GHOST = COMMON + XFORM + /* glsl */`
in vec3 position;in vec2 aN;in vec2 aP;uniform mat4 uVP;uniform vec4 uMA[NM];out vec3 vP,vN;flat out vec3 vC;
void main(){Xf x=part(position,aN,aP.x);vP=x.p;vN=x.n;vC=uMA[int(aP.y+.5)].rgb;gl_Position=uVP*vec4(x.p,1.);}`;
const FS_GHOST = COMMON + /* glsl */`
in vec3 vP,vN;flat in vec3 vC;uniform vec3 uEye;uniform float uGhost;uniform vec3 uGhC;out vec4 oC;
void main(){vec3 V=normalize(uEye-vP);float nv=abs(dot(normalize(vN),V)),e=pow(1.-nv,4.);
  vec3 c=mix(vC*1.3+.04,uGhC,.36+.44*e);float a=(.010+.66*e)*uGhost;oC=vec4(c*a,a);}`;

// where a solid part is cut open, you look at the inside of its far wall. Painted flat, that wall reads as the cut face
const VS_CAP = COMMON + XFORM + /* glsl */`
in vec3 position;in vec2 aN;in vec2 aP;uniform mat4 uVP;uniform vec4 uMA[NM];out vec3 vP;out float vY;flat out vec3 vC;
void main(){Xf x=part(position,aN,aP.x);vP=x.p;vY=position.y;vC=uMA[int(aP.y+.5)].rgb;gl_Position=x.fade<=.5||x.cut<.5?vec4(2.,2.,2.,1.):uVP*vec4(x.p,1.);}`;
const FS_CAP = COMMON + /* glsl */`
in vec3 vP;in float vY;flat in vec3 vC;uniform float uCutY;uniform vec4 uCutN;uniform vec3 uCapC;out vec4 oC;
void main(){if(vY<uCutY||dot(vP,uCutN.xyz)>uCutN.w)discard;oC=vec4(vC*uCapC,1.);}`;

// some parts painted over: whoever paints sees where a point is (vP) and which way it faces (vN)
const VS_SKIN = COMMON + XFORM + /* glsl */`
in vec3 position;in vec2 aN;in vec2 aP;uniform mat4 uVP;out vec3 vP,vN;void main(){Xf x=part(position,aN,aP.x);vP=x.p;vN=x.n;gl_Position=uVP*vec4(x.p,1.);}`;

const VS_DEPTH = COMMON + XFORM + /* glsl */`
in vec3 position;in vec2 aN;in vec2 aP;uniform mat4 uVP;uniform float uCut;uniform vec4 uCutN;out vec2 vY;flat out float vCut;
void main(){Xf x=part(position,aN,aP.x);vY=vec2(position.y,dot(x.p,uCutN.xyz));vCut=x.cut;gl_Position=x.fade<=uCut?vec4(2.,2.,2.,1.):uVP*vec4(x.p,1.);}`;
const FS_DEPTH = `precision highp float;in vec2 vY;flat in float vCut;uniform float uCutY;uniform vec4 uCutN;out vec4 o;void main(){if(vCut>.5&&(vY.x<uCutY||vY.y>uCutN.w))discard;o=vec4(1.);}`;

// every vertex becomes one texel that averages the light it receives
const VS_VLIGHT = COMMON + XFORM + /* glsl */`
in vec3 position;in vec2 aN;in vec2 aP;uniform vec2 uSize;out vec3 vP;flat out vec3 vN;
void main(){Xf x=part(position,aN,aP.x);vP=x.p;vN=x.n;gl_PointSize=1.;
  vec2 t=vec2(float(gl_VertexID%${VW})+.5,float(gl_VertexID/${VW})+.5)/uSize;
  gl_Position=x.fade<=.002?vec4(2.,2.,2.,1.):vec4(t*2.-1.,0.,1.);}`;
const FS_VLIGHT = COMMON + SHADOW + /* glsl */`
in vec3 vP;flat in vec3 vN;uniform float uW;out vec4 o;
void main(){vec3 n=normalize(vN);float nl=dot(n,uSd);float s=nl>0.?nl*shadowAt(vP,n,vec2(0.)):0.;o=vec4(uSc*s,uW);}`;

const VS_QUAD = `precision highp float;in vec3 position;out vec2 vU;void main(){vU=position.xy*.5+.5;gl_Position=vec4(position.xy,0.,1.);}`;
const FS_FLIGHT = COMMON + SHADOW + /* glsl */`
in vec2 vU;uniform vec4 uRect;uniform float uW,uPhi;out vec4 o;
void main(){vec3 p=vec3(uRect.xy+vU*uRect.zw,0.);float s=shadowAt(p,vec3(0.,0.,1.),vec2(0.));o=vec4(uSc*uSd.z*s/uPhi,uW);}`;

const VS_FLOOR = COMMON + /* glsl */`in vec3 position;uniform mat4 uVP;out vec3 vP;void main(){vP=position;gl_Position=uVP*vec4(position,1.);}`;
const FS_FLOOR = COMMON + STUDIO + SHADOW + BACK + /* glsl */`
in vec3 vP;uniform vec3 uEye;uniform float uStill,uSeed,uPhi,uMir;uniform sampler2D uMirror;uniform vec2 uRes;out vec4 oC;
uniform vec4 uGround;uniform float uGrid;uniform vec4 uTrack[4];uniform float uBend[4];uniform vec3 uTrackC;      // where the ground is under the car, how strong the grid is, the four wheel paths
float ruled(vec2 q,float w){vec2 f=max(fwidth(q),vec2(1e-5)),d=abs(fract(q-.5)-.5);vec2 l=(1.-smoothstep(vec2(w)-f*.2,w+f,d))*min(vec2(1.),w*2./f);return max(l.x,l.y)*(1.-smoothstep(.2,.55,max(f.x,f.y)));}
float hash(vec3 p){p=fract(p*vec3(.1031,.1030,.0973));p+=dot(p,p.yxz+33.33);return fract((p.x+p.y)*p.z);}
void main(){
  vec3 d=normalize(vP-uEye);float r=length(vP.xy);
  vec3 c;
  if(uStill>.5){float s=shadowAt(vP,vec3(0.,0.,1.),vec2(hash(vec3(gl_FragCoord.xy,uSeed))-.5,hash(vec3(gl_FragCoord.yx,uSeed+3.1))-.5)*1.4);
    vec2 uv=(vP.xy-uFloorR.xy)*uFloorR.zw;vec2 e=smoothstep(vec2(0.),vec2(.12),uv)*smoothstep(vec2(1.),vec2(.88),uv);
    c=uFloorC*mix(1.,.60,smoothstep(2.5,12.,r))*mix(vec3(1.),uSc*uSd.z*s/uPhi,e.x*e.y);}
  else c=floorRad(vP.xy,0.);
  if(uGrid>.002){
    vec2 g=vec2(uGround.z*vP.x-uGround.w*vP.y,uGround.w*vP.x+uGround.z*vP.y)+uGround.xy;
    float l=max(ruled(g,.006)*.45,ruled(g*.2,.0024));c*=1.-uGrid*.34*l;
    float px=length(fwidth(vP.xy))*.7;
    for(int i=0;i<4;i++){vec2 q=vP.xy-uTrack[i].xy,h=uTrack[i].zw,n=vec2(-h.y,h.x);float k=uBend[i],f=.5*k*dot(q,q)-dot(n,q);vec2 G=k*q-n;float e=abs(f)/max(length(G),1e-3);
      float w=.030,a=(1.-smoothstep(w-px,w+px,e))*(1.-smoothstep(2.5,9.,length(q)))*smoothstep(-.02,.25,dot(q,h));c=mix(c,uTrackC,a*uGrid*.55);}
  }
  float nv=max(-d.z,0.);float F=.03+.97*pow(1.-nv,5.);
  vec2 uv=gl_FragCoord.xy/uRes;
  if(uMir>.5){vec4 m;
    if(uStill>.5){float a=hash(vec3(gl_FragCoord.xy,uSeed+7.))*6.2832,q=sqrt(hash(vec3(gl_FragCoord.yx,uSeed+9.)));m=textureLod(uMirror,uv+vec2(cos(a),sin(a))*q*vec2(.0065,.017),1.);}
    else m=textureLod(uMirror,uv,1.6)*.5+textureLod(uMirror,uv+vec2(0.,.004),2.6)*.5;
    c=c*(1.-F*.5*m.a)+m.rgb*min(F*.72+.008,.38);}
  float fog=smoothstep(5.,22.,length(vP.xy));
  c=mix(c,backdrop(vec3(d.xy,0.)),fog);
  oC=vec4(min(c,vec3(8.)),1.);
}`;
const FS_BG = COMMON + BACK + /* glsl */`in vec2 vU;uniform mat4 uInv;uniform vec3 uEye;out vec4 oC;void main(){vec4 q=uInv*vec4(vU*2.-1.,1.,1.);oC=vec4(backdrop(normalize(q.xyz/q.w-uEye)),1.);}`;
const FS_ACC = `precision highp float;in vec2 vU;uniform sampler2D uT;uniform float uW;out vec4 o;void main(){o=vec4(texture(uT,vU).rgb,uW);}`;
const FS_BLUR = `precision highp float;in vec2 vU;uniform sampler2D uT;uniform vec2 uD;uniform float uTh;out vec4 o;
void main(){vec3 c=vec3(0.);float w=0.;for(int i=-6;i<=6;i++){float k=exp(-float(i*i)/14.);vec3 s=texture(uT,vU+uD*float(i)).rgb;if(uTh>0.){float l=max(s.r,max(s.g,s.b));s*=smoothstep(uTh,uTh*2.2,l);s=min(s,vec3(6.));}c+=s*k;w+=k;}o=vec4(c/w,1.);}`;
const FS_OUT = `precision highp float;in vec2 vU;uniform sampler2D uA,uB,uBl;uniform float uMix,uExp,uSeed;out vec4 o;
vec3 neutral(vec3 c){const float s=.8-.04,d=.15;float x=min(c.r,min(c.g,c.b));float f=x<.08?x-6.25*x*x:.04;c-=f;float p=max(c.r,max(c.g,c.b));if(p<s)return c;float k=1.-s;float n=1.-k*k/(p+k-s);c*=n/p;float g=1.-1./(d*(p-n)+1.);return mix(c,vec3(n),g);}
float h(vec2 p){return fract(sin(dot(p,vec2(12.9898,78.233)))*43758.5453);}
void main(){vec3 a=texture(uA,vU).rgb;if(uMix>0.)a=mix(a,texture(uB,vU).rgb,uMix);
 a+=texture(uBl,vU).rgb*.055;
 vec2 q=vU-.5;a*=1.-dot(q,q)*.30;
 vec3 c=neutral(a*uExp);c=mix(c*12.92,1.055*pow(max(c,vec3(0.)),vec3(1./2.4))-.055,step(.0031308,c));
 c+=(h(gl_FragCoord.xy+uSeed)-.5)/255.;o=vec4(c,1.);}`;

/* ------------------------------------------------------------------ small tiling detail textures */
function detailTextures() {
  const S = 256, L = 8, data = new Uint8Array(S * S * L * 4);
  let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  const noise = (cells) => { // tiling value noise
    const g = new Float32Array(cells * cells); for (let i = 0; i < g.length; i++) g[i] = rnd();
    return (x, y) => { const fx = x * cells, fy = y * cells, ix = Math.floor(fx), iy = Math.floor(fy); let u = fx - ix, v = fy - iy; u = u * u * (3 - 2 * u); v = v * v * (3 - 2 * v);
      const a = g[(iy % cells) * cells + ix % cells], b = g[(iy % cells) * cells + (ix + 1) % cells], c = g[((iy + 1) % cells) * cells + ix % cells], d = g[((iy + 1) % cells) * cells + (ix + 1) % cells];
      return (a * (1 - u) + b * u) * (1 - v) + (c * (1 - u) + d * u) * v; };
  };
  const worley = (cells, jit = 1) => { const px = new Float32Array(cells * cells * 2); for (let i = 0; i < px.length; i++) px[i] = .5 + (rnd() - .5) * jit;
    return (x, y) => { const fx = x * cells, fy = y * cells, ix = Math.floor(fx), iy = Math.floor(fy); let d1 = 9, d2 = 9;
      for (let j = -1; j <= 1; j++) for (let i = -1; i <= 1; i++) { const cx = (ix + i + cells) % cells, cy = (iy + j + cells) % cells, k = (cy * cells + cx) * 2; const dx = ix + i + px[k] - fx, dy = iy + j + px[k + 1] - fy, d = Math.sqrt(dx * dx + dy * dy); if (d < d1) { d2 = d1; d1 = d; } else if (d < d2) d2 = d; }
      return [d1, d2]; }; };
  const n8 = noise(8), n16 = noise(16), n32 = noise(32), n64 = noise(64), n128 = noise(128), w18 = worley(18), w40 = worley(40), w30 = worley(30, .7);
  const H = [
    (x, y) => .30 * n16(x, y) + .30 * n32(x, y) + .25 * n64(x, y) + .15 * n128(x, y),                                  // cast grain
    (x, y) => { const [a, b] = w18(x + .015 * n32(x, y), y); const [c, d] = w40(x, y); return Math.min(1, (b - a) * 2.4) * .75 + Math.min(1, (d - c) * 2.2) * .18; },  // leather
    (x, y) => { const s = 32, u = x * s, v = y * s; const a = Math.abs(Math.sin(u * Math.PI)), b = Math.abs(Math.sin(v * Math.PI)); return ((Math.floor(u) + Math.floor(v)) % 2 ? a : b) * .8 + .2 * n64(x, y); },  // weave
    (x, y) => { const [a, b] = w30(x, y); return Math.min(1, a * 1.3) * .7 + .3 * n64(x, y); },                           // plastic grain
    null, null, null,
    (x, y) => .5 * n64(x, y) + .5 * n128(x, y),                                                                          // carpet
  ];
  const rows = new Float32Array(S); for (let i = 0; i < S; i++) rows[i] = rnd();
  H[4] = (x, y) => { const i = Math.floor(y * S) % S; return .7 * rows[i] + .3 * n16(x * .25, y); };                   // brushed
  const amp = [1.2, 3.2, 3.0, 1.6, 1.3, 0, 0, 3.4];
  const h = new Float32Array(S * S);
  for (let l = 0; l < L; l++) {
    const o = l * S * S * 4;
    if (l === 5) { for (let i = 0; i < S * S; i++) { const a = rnd() * 6.2832, r = Math.sqrt(rnd()); data[o + i * 4] = 128 + 127 * r * Math.cos(a); data[o + i * 4 + 1] = 128 + 127 * r * Math.sin(a); data[o + i * 4 + 2] = 128 + 127 * (rnd() * 2 - 1); data[o + i * 4 + 3] = 255; } continue; }
    if (!H[l]) continue;
    for (let y = 0; y < S; y++) for (let x = 0; x < S; x++) h[y * S + x] = H[l]((x + .5) / S, (y + .5) / S);
    for (let y = 0; y < S; y++) for (let x = 0; x < S; x++) {
      const dx = (h[y * S + (x + 1) % S] - h[y * S + (x + S - 1) % S]) * amp[l], dy = (h[((y + 1) % S) * S + x] - h[((y + S - 1) % S) * S + x]) * amp[l], k = o + (y * S + x) * 4;
      data[k] = Math.max(0, Math.min(255, 128 + 127 * dx)); data[k + 1] = Math.max(0, Math.min(255, 128 + 127 * dy)); data[k + 2] = Math.max(0, Math.min(255, h[y * S + x] * 255)); data[k + 3] = 255;
    }
  }
  const t = new THREE.DataArrayTexture(data, S, S, L); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.minFilter = THREE.LinearMipmapLinearFilter; t.magFilter = THREE.LinearFilter; t.generateMipmaps = true; t.anisotropy = 4; t.needsUpdate = true; return t;
}

const M4 = () => new THREE.Matrix4(), V3 = (x = 0, y = 0, z = 0) => new THREE.Vector3(x, y, z);

export class Engine {
  constructor(canvas, opt = {}) {
    this.canvas = canvas;
    this.r = new THREE.WebGLRenderer({ canvas, antialias: false, alpha: false, powerPreference: 'high-performance', preserveDrawingBuffer: !!opt.keep });
    this.r.autoClear = false; this.r.outputColorSpace = THREE.LinearSRGBColorSpace; this.r.toneMapping = THREE.NoToneMapping;
    this.r.debug.checkShaderErrors = true;
    this.mobile = opt.mobile; this.smap = opt.shadow || (opt.mobile ? 1024 : 2048);
    this.half = THREE.HalfFloatType;
    this.cam = new THREE.PerspectiveCamera(28, 1, .1, 80); this.cam.up.set(0, 0, 1);
    this.rigA = 0; this.lamp = 0; this.count = 0; this.stillN = 0; this.seq = 0; this.box = new THREE.Box3(V3(-2.5, -1, 0), V3(2.5, 1, 1.5));
    this.scene = new THREE.Scene(); this.scene.matrixAutoUpdate = false;
    this.dome = buildDome();
    this.quad = new THREE.Mesh(new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array([-1, -1, 0, 3, -1, 0, -1, 3, 0]), 3)));
    this.quad.frustumCulled = false; this.qs = new THREE.Scene(); this.qs.add(this.quad); this.qc = new THREE.Camera();
    canvas.addEventListener('webglcontextlost', (x) => { x.preventDefault(); opt.lost?.(); });
    this.dirty = true;
  }

  /* ---- geometry: expand every part into shared buffers */
  load(man, raw) {
    const N = man.nv, I = man.ni; let o = 0; const pl = (n) => { const a = raw.subarray(o, o + n); o += n; return a; };
    const pos = [0, 1, 2].map(() => [pl(N), pl(N)]), nor = [0, 1].map(() => [pl(N), pl(N)]), mat = pl(N), dn = [pl(N), pl(N), pl(N)], ix = [pl(I), pl(I), pl(I)];
    const un = (z) => (z & 1) ? -((z + 1) >> 1) : z >> 1;
    // decode prototypes
    const protos = man.protos.map(p => ({ lo: p.lo, ex: p.ex, sub: [] })); let vo = 0, io = 0;
    man.protos.forEach((p, k) => {
      for (const [nv, nt] of p.s) {
        if (!nv) { protos[k].sub.push(null); continue; }
        const P = new Float32Array(nv * 3), Q = new Int16Array(nv * 2);
        for (let c = 0; c < 3; c++) { let a = 0; const [l, h] = pos[c], s = p.ex[c] / 65535, b = p.lo[c]; for (let i = 0; i < nv; i++) { a = (a + un(l[vo + i] | h[vo + i] << 8)) & 65535; P[i * 3 + c] = b + a * s; } }
        for (let c = 0; c < 2; c++) { let a = 0; const [l, h] = nor[c]; for (let i = 0; i < nv; i++) { a = (a + un(l[vo + i] | h[vo + i] << 8)) & 65535; Q[i * 2 + c] = a > 32767 ? a - 65536 : a; } }
        const T = new Uint32Array(nt * 3); let hw = 0;
        for (let i = 0; i < nt * 3; i++) { const j = io + i, v = hw - (ix[0][j] | ix[1][j] << 8 | ix[2][j] << 16); T[i] = v; if (v === hw) hw++; }
        const D = new Int32Array(nv); for (let i = 0; i < nv; i++) D[i] = i + un(dn[0][vo + i] | dn[1][vo + i] << 8 | dn[2][vo + i] << 16);
        protos[k].sub.push({ P, Q, D, m: mat.subarray(vo, vo + nv), T, nv, nt }); vo += nv; io += nt * 3;
      }
    });
    // expand: s = also add the mirror half, f = mirrored (1: y, 2: x), r = array copies (0.1 mm)
    this.nodes = man.nodes; const leaves = []; let tv = 0; const ti = [0, 0];
    man.nodes.forEach((n, i) => { if (n.g === undefined) return; const reps = n.s ? 2 : 1, arr = n.r ? n.r.length / 3 : 1; const L = { node: i, r: [[0, 0], [0, 0]], v: [0, 0], g: protos[n.g], reps, arr, rep: n.r, f: n.f || 0 }; leaves.push(L); for (let c = 0; c < 2; c++) { const s = L.g.sub[c]; if (s) { tv += s.nv * reps * arr; ti[c] += s.nt * 3 * reps * arr; } } });
    const AP = new Float32Array(tv * 3), AN = new Int16Array(tv * 2), AI = new Uint16Array(tv * 2), AD = new Float32Array(tv), IX = [new Uint32Array(ti[0]), new Uint32Array(ti[1])];
    let v = 0; const iw = [0, 0];
    leaves.forEach((L, id) => {
      L.box = new THREE.Box3(); L.v[0] = v; const b = L.box;
      for (let c = 0; c < 2; c++) {
        L.r[c][0] = iw[c]; const s = L.g.sub[c];
        if (s) for (let k = 0; k < L.reps; k++) for (let a = 0; a < L.arr; a++) {
          const my = (k === 1) !== !!(L.f & 1), mx = !!(L.f & 2), ox = L.rep ? L.rep[a * 3] * 1e-4 : 0, oy = L.rep ? L.rep[a * 3 + 1] * 1e-4 : 0, oz = L.rep ? L.rep[a * 3 + 2] * 1e-4 : 0;
          for (let i = 0; i < s.nv; i++) {
            let x = s.P[i * 3] + ox, y = s.P[i * 3 + 1] + oy; const z = s.P[i * 3 + 2] + oz, q = v + i; if (my) y = -y; if (mx) x = -x;
            AP[q * 3] = x; AP[q * 3 + 1] = y; AP[q * 3 + 2] = z;
            AN[q * 2] = mx ? -s.Q[i * 2] : s.Q[i * 2]; AN[q * 2 + 1] = my ? -s.Q[i * 2 + 1] : s.Q[i * 2 + 1];
            AI[q * 2] = id; AI[q * 2 + 1] = s.m[i]; AD[q] = v + s.D[i];
            if (x < b.min.x) b.min.x = x; if (x > b.max.x) b.max.x = x; if (y < b.min.y) b.min.y = y; if (y > b.max.y) b.max.y = y; if (z < b.min.z) b.min.z = z; if (z > b.max.z) b.max.z = z;
          }
          const X = IX[c]; let w = iw[c];
          if (my !== mx) for (let i = 0; i < s.nt * 3; i += 3) { X[w++] = s.T[i] + v; X[w++] = s.T[i + 2] + v; X[w++] = s.T[i + 1] + v; }
          else for (let i = 0; i < s.nt * 3; i++) X[w++] = s.T[i] + v;
          iw[c] = w; v += s.nv;
        }
        L.r[c][1] = iw[c] - L.r[c][0];
      }
      L.v[1] = v; L.g = null;
    });
    // inside faces of every pane first, so the far side of a pane never paints over its near side
    { const X = IX[1], s = new Uint32Array(X.length); for (const L of leaves) { const [o, n] = L.r[1]; let w = o; for (let pass = 0; pass < 2; pass++) for (let i = o; i < o + n; i += 3) {
      const a = X[i] * 3, b = X[i + 1] * 3, c = X[i + 2] * 3, ux = AP[b] - AP[a], uy = AP[b + 1] - AP[a + 1], uz = AP[b + 2] - AP[a + 2], vx = AP[c] - AP[a], vy = AP[c + 1] - AP[a + 1], vz = AP[c + 2] - AP[a + 2];
      const out = (uy * vz - uz * vy) * AP[a] * .5 + (uz * vx - ux * vz) * AP[a + 1] + (ux * vy - uy * vx) * (AP[a + 2] - .6) > 0; if (out === (pass === 1)) { s[w] = X[i]; s[w + 1] = X[i + 1]; s[w + 2] = X[i + 2]; w += 3; } } } X.set(s); }
    this.leaves = leaves; this.AP = AP; this.IX = IX; this.nv = tv; this.mats = man.mats;
    const mk = (idx) => { const g = new THREE.BufferGeometry(); g.setAttribute('position', this.aPos); g.setAttribute('aN', this.aNor); g.setAttribute('aP', this.aPar); g.setAttribute('aD', this.aDon); g.setIndex(new THREE.BufferAttribute(idx, 1)); g.boundingSphere = new THREE.Sphere(V3(), 1e5); return g; };
    this.aDon = new THREE.BufferAttribute(AD, 1); this.aPos = new THREE.BufferAttribute(AP, 3); this.aNor = new THREE.BufferAttribute(AN, 2, true); this.aPar = new THREE.BufferAttribute(AI, 2, false);
    this.geo = [mk(new Uint32Array(ti[0])), mk(new Uint32Array(ti[1]))];
    this.vgeo = mk(new Uint32Array(tv));
    // per-part state: offset+fade, quaternion, pivot+highlight, and for parts held at both ends the other pose and where it takes over
    const np = leaves.length; this.np = np; this.pd = new Float32Array(np * 4 * 7);
    for (let i = 0; i < np; i++) { this.pd[i * 4 + 3] = 1; this.pd[(np + i) * 4 + 3] = 1; }
    this.pt = new THREE.DataTexture(this.pd, np, 7, THREE.RGBAFormat, THREE.FloatType); this.pt.needsUpdate = true;
    this.stats = { verts: tv, tris: (ti[0] + ti[1]) / 3, parts: np };
    this.setup();
  }

  setup() {
    const r = this.r, rt = (w, h, o = {}) => new THREE.WebGLRenderTarget(w, h, { type: this.half, format: THREE.RGBAFormat, minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter, depthBuffer: false, generateMipmaps: false, ...o });
    this.rt = rt;
    const vh = Math.ceil(this.nv / VW);
    this.irr = rt(VW, vh, { minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter }); this.vh = vh;
    this.fl = rt(512, 384, { minFilter: THREE.LinearMipmapLinearFilter, generateMipmaps: true });
    this.sm = new THREE.WebGLRenderTarget(this.smap, this.smap, { minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter, depthBuffer: true });
    this.sm.depthTexture = new THREE.DepthTexture(this.smap, this.smap, THREE.UnsignedIntType); this.sm.depthTexture.compareFunction = THREE.LessEqualCompare; this.sm.depthTexture.minFilter = this.sm.depthTexture.magFilter = THREE.LinearFilter;
    // environment
    const L = LIGHTS, v = (k) => L.map(l => V3(...l[k]));
    const U = this.U = {
      uPart: { value: this.pt }, uIrr: { value: this.irr.texture }, uVP: { value: M4() }, uEye: { value: V3() },
      uLc: { value: v('c') }, uLu: { value: v('u') }, uLv: { value: v('v') }, uLe: { value: v('L') }, uLs: { value: L.map(l => l.s) }, uRig: { value: new THREE.Vector2(1, 0) },
      uFloorL: { value: this.fl.texture }, uFloorR: { value: new THREE.Vector4(-6, -4.5, 1 / 12, 1 / 9) }, uFloorC: { value: V3(.52, .515, .505) },
      uSH: { value: this.dome.sh.map(a => V3(...a)) }, uShadow: { value: this.sm.depthTexture }, uSM: { value: M4() }, uSd: { value: V3(0, 0, 1) }, uSc: { value: V3(1, 1, 1) }, uSt: { value: .005 },
      uStill: { value: 0 }, uSeed: { value: 0 }, uLamp: { value: 0 }, uTime: { value: 0 }, uTex: { value: detailTextures() }, uEnv: { value: null }, uScreen: { value: null }, uPcb: { value: null },
      uHiC: { value: V3(.10, .55, 1.0) }, uScr: { value: V3(.348, .747, .223) }, uPhi: { value: 1 },
      uBg0: { value: V3(.330, .326, .320) }, uBg1: { value: V3(.150, .149, .148) }, uBg2: { value: V3(.4, .4, .4) },
      uMA: { value: [] }, uMB: { value: [] }, uMC: { value: [] },
      uCutY: { value: -99 }, uCutN: { value: new THREE.Vector4(0, 0, 0, 1) }, uGhost: { value: 0 }, uGhC: { value: V3(.95, .96, 1) },
      uGround: { value: new THREE.Vector4(0, 0, 1, 0) }, uGrid: { value: 0 }, uTrack: { value: [0, 1, 2, 3].map(() => new THREE.Vector4(0, 0, 1, 0)) }, uBend: { value: [0, 0, 0, 0] }, uTrackC: { value: V3(.75, .06, .07) },
    };
    // unoccluded floor irradiance, to normalise the floor map
    U.uPhi.value = this.floorE();
    const c = new THREE.Color(), miss = MAT.steel;
    for (const m of this.mats) { const a = MAT[m] || miss; c.set(a[0]); U.uMA.value.push(new THREE.Vector4(c.r, c.g, c.b, a[1])); U.uMB.value.push(new THREE.Vector4(a[2], a[3], a[4], a[5])); U.uMC.value.push(new THREE.Vector4(a[6], a[7], a[8] || 0, a[9] === undefined ? 1 : a[9])); }
    // PMREM of the studio, rendered from the same function the sharp reflections use
    const envMat = new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, side: THREE.BackSide, depthWrite: false, uniforms: U,
      vertexShader: 'precision highp float;in vec3 position;uniform mat4 modelMatrix,viewMatrix,projectionMatrix;out vec3 vD;void main(){vD=position;gl_Position=projectionMatrix*viewMatrix*vec4(position,1.);}',
      fragmentShader: COMMON + STUDIO + 'in vec3 vD;out vec4 o;void main(){vec3 d=normalize(vD);o=vec4(min(studio(vec3(0.,0.,.7),d,.004),vec3(30.)),1.);}' });
    // floor map must read as "unshadowed" for this pass
    const white = new THREE.DataTexture(new Float32Array([1, 1, 1, 1]), 1, 1, THREE.RGBAFormat, THREE.FloatType); white.needsUpdate = true;
    const es = new THREE.Scene(); const eb = new THREE.Mesh(new THREE.BoxGeometry(20, 20, 20), envMat); eb.frustumCulled = false; es.add(eb);
    const pm = new THREE.PMREMGenerator(r);
    this.buildEnv = () => { const rig = U.uRig.value.clone(); U.uRig.value.set(1, 0); U.uFloorL.value = white; const env = pm.fromScene(es, 0, .1, 100); U.uFloorL.value = this.fl.texture; U.uRig.value.copy(rig); this.envRT?.dispose(); this.envRT = env; U.uEnv.value = env.texture; return env; };
    const env = this.buildEnv();
    const h = env.height, mm = Math.log2(h) - 2;
    const pmrem = PMREM_GLSL.replace('__TW__', (1 / (3 * Math.max(Math.pow(2, mm), 7 * 16))).toFixed(10)).replace('__TH__', (1 / h).toFixed(10)).replace('__MM__', mm.toFixed(1));
    const D = `#define NM ${this.mats.length}\n`, fix = (s) => s.replace('__PMREM__', pmrem);
    const mat = (vs, fs, o = {}) => new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, vertexShader: vs, fragmentShader: fs, uniforms: o.u ? { ...U, ...o.u } : U, ...(o.m || {}) });
    this.mMain = mat(D + VS_MAIN, fix(FS_OPAQUE));
    this.mGlass = mat(D + VS_MAIN, fix(FS_GLASS), { m: { transparent: true, depthWrite: false, blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor, blendEquation: THREE.AddEquation } });
    this.uMir = { uVP: { value: M4() }, uEye: { value: V3() }, uStill: { value: 0 } };
    this.mMirror = mat(D + VS_MAIN, '#define CHEAP\n' + fix(FS_OPAQUE), { u: this.uMir, m: { side: THREE.BackSide } });
    this.mMirGlass = mat(D + VS_MAIN, fix(FS_GLASS), { u: this.uMir, m: { side: THREE.BackSide, transparent: true, depthWrite: false, blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor } });
    this.uDep = { uVP: { value: M4() }, uCut: { value: .5 } };
    this.mDepth = mat(VS_DEPTH, FS_DEPTH, { u: this.uDep, m: { side: THREE.DoubleSide, colorWrite: false } });
    const avg = { transparent: true, depthTest: false, depthWrite: false, blending: THREE.CustomBlending, blendSrc: THREE.SrcAlphaFactor, blendDst: THREE.OneMinusSrcAlphaFactor, blendSrcAlpha: THREE.OneFactor, blendDstAlpha: THREE.ZeroFactor };
    this.uW = { value: 1 };
    this.mV = mat(VS_VLIGHT, FS_VLIGHT, { u: { uSize: { value: new THREE.Vector2(VW, vh) }, uW: this.uW }, m: avg });
    this.mF = mat(VS_QUAD, FS_FLIGHT, { u: { uRect: { value: new THREE.Vector4(-6, -4.5, 12, 9) }, uW: this.uW }, m: avg });
    this.uFl = { uMirror: { value: null }, uMir: { value: 1 }, uRes: { value: new THREE.Vector2() } };
    this.mFloor = mat(VS_FLOOR, FS_FLOOR, { u: this.uFl });
    this.uBg = { uInv: { value: M4() } };
    this.mBg = mat(VS_QUAD, FS_BG, { u: this.uBg, m: { depthWrite: false, depthTest: false } });
    this.uAcc = { uT: { value: null }, uW: { value: 1 } };
    this.mAcc = new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, vertexShader: VS_QUAD, fragmentShader: FS_ACC, uniforms: this.uAcc, ...avg });
    this.uBl = { uT: { value: null }, uD: { value: new THREE.Vector2() }, uTh: { value: 0 } };
    this.mBlur = new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, vertexShader: VS_QUAD, fragmentShader: FS_BLUR, uniforms: this.uBl, depthTest: false, depthWrite: false });
    this.uOut = { uA: { value: null }, uB: { value: null }, uBl: { value: null }, uMix: { value: 0 }, uExp: { value: 1.0 }, uSeed: { value: 0 } };
    this.mOut = new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, vertexShader: VS_QUAD, fragmentShader: FS_OUT, uniforms: this.uOut, depthTest: false, depthWrite: false });
    const fg = new THREE.PlaneGeometry(60, 60, 1, 1);
    this.floor = new THREE.Mesh(fg, this.mFloor);
    this.car = new THREE.Mesh(this.geo[0], this.mMain); this.gls = new THREE.Mesh(this.geo[1], this.mGlass); this.pts = new THREE.Points(this.vgeo, this.mV);
    this.dep = new THREE.Mesh(this.geo[0], this.mDepth); this.depG = new THREE.Mesh(this.geo[1], this.mDepth);
    for (const m of [this.floor, this.car, this.gls, this.pts, this.dep, this.depG]) { m.frustumCulled = false; m.matrixAutoUpdate = false; }
    this.one = new THREE.Scene(); this.one.matrixAutoUpdate = false;
    this.bl = [rt(64, 64), rt(64, 64)]; this.extra = [];
    this.mGhost = mat(D + VS_GHOST, FS_GHOST, { m: { side: THREE.DoubleSide, transparent: true, depthWrite: false, depthFunc: THREE.LessEqualDepth, blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor } });
    this.mCap = mat(D + VS_CAP, FS_CAP, { u: { uCapC: { value: V3(.42, .42, .43) } }, m: { side: THREE.BackSide } }); this.glass_ = {}; this.caps_ = {};
    this.mSkin = (fs, u) => mat(D + VS_SKIN, COMMON + fs, { u, m: { transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -2, blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor } });
    this.mGhostZ = mat(D + VS_GHOST, FS_GHOST, { m: { side: THREE.DoubleSide, colorWrite: false } });
  }
  /* some parts of the car as a mesh of their own, on the same buffers */
  subset(keep, list, material) {
    const key = list.join(); if (key === (keep.key || '')) return keep.mesh; keep.key = key; let n = 0; for (const i of list) n += this.leaves[i].r[0][1] + this.leaves[i].r[1][1];
    if (keep.geo) { for (const k of ['position', 'aN', 'aP']) keep.geo.deleteAttribute(k); keep.geo.dispose(); keep.geo = null; }      // the buffers themselves stay: the car uses them too
    if (!n) return keep.mesh = null;
    const X = new Uint32Array(n); let w = 0; for (const i of list) for (let c = 0; c < 2; c++) { const [o, m] = this.leaves[i].r[c]; if (m) { X.set(this.IX[c].subarray(o, o + m), w); w += m; } }
    const g = keep.geo = new THREE.BufferGeometry(); g.setAttribute('position', this.aPos); g.setAttribute('aN', this.aNor); g.setAttribute('aP', this.aPar); g.setIndex(new THREE.BufferAttribute(X, 1)); g.boundingSphere = new THREE.Sphere(V3(), 1e5);
    const mesh = keep.mesh = new THREE.Mesh(g, material); mesh.frustumCulled = false; mesh.matrixAutoUpdate = false; return mesh;
  }
  /* parts to draw as a glass shell */
  setGhost(list) { this.gh = this.subset(this.glass_, list, this.mGhost); }
  /* parts painted over with a shader of their own */
  skin(list, u, fs) { return this.subset({}, list, this.mSkin(fs, u)); }
  /* parts that are cut lengthwise and need their cut faces closed */
  setCaps(list) { this.caps = this.subset(this.caps_, list, this.mCap); }

  floorE() { const s = this.dome.sh, l = (a) => .2126 * a[0] + .7152 * a[1] + .0722 * a[2]; // integrate L*cos directly
    let e = 0; const NT = 64, NP = 128; for (let i = 0; i < NT; i++) for (let j = 0; j < NP; j++) { const z = (i + .5) / NT, r = Math.sqrt(1 - z * z), p = (j + .5) / NP * 6.283185; e += l(studioJS([0, 0, .7], [r * Math.cos(p), r * Math.sin(p), z])) * z; } return e * 2 * Math.PI / (NT * NP); }

  draw(obj, cam, target) { const s = this.one; s.children.length = 0; for (const o of (Array.isArray(obj) ? obj : [obj])) s.children.push(o); this.r.setRenderTarget(target); this.r.render(s, cam || this.qc); }
  full(mat, target) { this.quad.material = mat; this.r.setRenderTarget(target); this.r.render(this.qs, this.qc); }

  /* ---- which parts exist right now: compact the index buffers */
  setVisible(fn) {
    let key = ''; const vis = this.leaves.map((L, i) => { const v = fn(i); key += v ? 1 : 0; return v; });
    if (key === this.vkey) return; this.vkey = key;
    for (let c = 0; c < 2; c++) { const g = this.geo[c], dst = g.index.array, src = this.IX[c]; let w = 0; this.leaves.forEach((L, i) => { if (vis[i] && L.r[c][1]) { dst.set(src.subarray(L.r[c][0], L.r[c][0] + L.r[c][1]), w); w += L.r[c][1]; } }); g.index.clearUpdateRanges(); g.index.addUpdateRange(0, w); g.index.needsUpdate = true; g.setDrawRange(0, w); }
    const d = this.vgeo.index.array; let w = 0; this.leaves.forEach((L, i) => { if (vis[i]) for (let q = L.v[0]; q < L.v[1]; q++) d[w++] = q; });
    this.vgeo.index.clearUpdateRanges(); this.vgeo.index.addUpdateRange(0, w); this.vgeo.index.needsUpdate = true; this.vgeo.setDrawRange(0, w); this.vis = vis; this.gkey = null;
  }
  orderGlass() {
    const c = this.U.uEye.value, d = this.pd, L = this.leaves, list = this.gl || (this.gl = []); list.length = 0;
    for (let i = 0; i < L.length; i++) if (this.vis[i] && L[i].r[1][1]) { const b = L[i].box, x = (b.min.x + b.max.x) / 2 + d[i * 4] - c.x, y = (b.min.y + b.max.y) / 2 + d[i * 4 + 1] - c.y, z = (b.min.z + b.max.z) / 2 + d[i * 4 + 2] - c.z; list.push([x * x + y * y + z * z, i]); }
    list.sort((a, b) => b[0] - a[0]); const key = list.map(q => q[1]).join(); if (key === this.gkey) return; this.gkey = key;
    const g = this.geo[1], dst = g.index.array, src = this.IX[1]; let w = 0; for (const [, i] of list) { dst.set(src.subarray(L[i].r[1][0], L[i].r[1][0] + L[i].r[1][1]), w); w += L[i].r[1][1]; }
    g.index.clearUpdateRanges(); g.index.addUpdateRange(0, w); g.index.needsUpdate = true; g.setDrawRange(0, w);
  }
  setPart(i, x, y, z, fade, hi, q, pv) { const d = this.pd, n = this.np, a = i * 4, b = (n + i) * 4, c = (2 * n + i) * 4; d[a] = x; d[a + 1] = y; d[a + 2] = z; d[a + 3] = fade; if (q) { d[b] = q[0]; d[b + 1] = q[1]; d[b + 2] = q[2]; d[b + 3] = q[3]; } if (pv) { d[c] = pv[0]; d[c + 1] = pv[1]; d[c + 2] = pv[2]; } d[c + 3] = hi; }
  tint(i, c) { this.pd.set(c, (6 * this.np + i) * 4); }
  /* the far end follows another body: pose (quaternion, shift) and the plane where the blend starts, with its length built in */
  bend(i, q, t, n, w) { const d = this.pd, m = this.np; let o = (3 * m + i) * 4; d[o] = t[0]; d[o + 1] = t[1]; d[o + 2] = t[2]; o = (4 * m + i) * 4; d[o] = q[0]; d[o + 1] = q[1]; d[o + 2] = q[2]; d[o + 3] = q[3]; o = (5 * m + i) * 4; d[o] = n[0]; d[o + 1] = n[1]; d[o + 2] = n[2]; d[o + 3] = w; }
  commit() { this.pt.needsUpdate = true; }

  resize(w, h, dprMove, dprStill) {
    this.cw = w; this.ch = h; const a = Math.round(w * dprMove), b = Math.round(h * dprMove), c = Math.round(w * dprStill), d = Math.round(h * dprStill);
    this.r.setPixelRatio(1); this.r.setSize(c, d, false);
    for (const k of ['live', 'mir', 'acc', 'stl']) this[k]?.dispose();
    this.live = this.rt(a, b, { depthBuffer: true, samples: 4 });
    this.stl = this.rt(c, d, { depthBuffer: true });
    this.mir = this.rt(Math.round(a * .6), Math.round(b * .6), { depthBuffer: true, minFilter: THREE.LinearMipmapLinearFilter, generateMipmaps: true });
    this.acc = this.rt(c, d);
    const bw = Math.max(8, Math.round(a / 6)), bh = Math.max(8, Math.round(b / 6)); this.bl.forEach(t => t.setSize(bw, bh));
    this.stillN = 0; this.dirty = true;
  }

  halton(i, b) { let f = 1, r = 0; while (i > 0) { f /= b; r += f * (i % b); i = Math.floor(i / b); } return r; }

  /* ---- one sample of the studio light: shadow map + accumulate into the vertex and floor maps */
  sample(weightMin) {
    const n = this.seq++; // R2 sequence in the CDF, Halton for the rest
    const u = (n * .7548776662466927 + .37) % 1, s = this.dome.sample(u, this.halton(n + 1, 3), this.halton(n + 1, 5));
    const c = Math.cos(this.rigA), q = Math.sin(this.rigA), d = V3(s.d[0] * c - s.d[1] * q, s.d[0] * q + s.d[1] * c, s.d[2]);
    const U = this.U; U.uSd.value.copy(d); U.uSc.value.set(...s.c);
    // fit an orthographic frustum round what is visible
    const b = this.box, ctr = b.getCenter(V3()), R = b.getSize(V3()).length() / 2 + .02;
    const z = d.clone(), x = Math.abs(z.z) > .95 ? V3(1, 0, 0) : V3(0, 0, 1); const ax = V3().crossVectors(x, z).normalize(), ay = V3().crossVectors(z, ax);
    // tight bounds in light space
    let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9, z0 = 1e9, z1 = -1e9; const p = V3();
    for (let i = 0; i < 8; i++) { p.set(i & 1 ? b.max.x : b.min.x, i & 2 ? b.max.y : b.min.y, i & 4 ? b.max.z : b.min.z); const a = p.dot(ax), e = p.dot(ay), f = p.dot(z); x0 = Math.min(x0, a); x1 = Math.max(x1, a); y0 = Math.min(y0, e); y1 = Math.max(y1, e); z0 = Math.min(z0, f); z1 = Math.max(z1, f); }
    const pad = .02; x0 -= pad; x1 += pad; y0 -= pad; y1 += pad; z0 -= 14; z1 += .05;
    const sx = 2 / (x1 - x0), sy = 2 / (y1 - y0), sz = -2 / (z1 - z0);
    const m = this.uDep.uVP.value; m.set(ax.x * sx, ax.y * sx, ax.z * sx, -(x0 + x1) / (x1 - x0), ay.x * sy, ay.y * sy, ay.z * sy, -(y0 + y1) / (y1 - y0), z.x * sz, z.y * sz, z.z * sz, (z1 + z0) / (z1 - z0), 0, 0, 0, 1);
    U.uSM.value.copy(m); U.uSt.value = Math.max(x1 - x0, y1 - y0) / this.smap;
    const r = this.r; r.setRenderTarget(this.sm); r.clear(true, true, false);
    this.uDep.uCut.value = this.halton(n + 1, 7) * .98 + .01;
    const g = this.halton(n + 1, 11) > .55 ? [this.dep, this.depG] : [this.dep]; this.draw(g, null, this.sm);
    this.uW.value = Math.max(weightMin, 1 / (this.count + 1)); this.count++;
    this.draw(this.pts, null, this.irr);
    this.full(this.mF, this.fl);
  }

  setCam() {
    const c = this.cam, U = this.U; c.updateMatrixWorld(); c.matrixWorldInverse.copy(c.matrixWorld).invert();
    U.uVP.value.multiplyMatrices(c.projectionMatrix, c.matrixWorldInverse); U.uEye.value.setFromMatrixPosition(c.matrixWorld);
    this.uBg.uInv.value.copy(U.uVP.value).invert();
    this.uMir.uEye.value.copy(U.uEye.value); this.uMir.uEye.value.z *= -1; this.uMir.uVP.value.copy(U.uVP.value).multiply(M4().makeScale(1, 1, -1));
    U.uRig.value.set(Math.cos(this.rigA), Math.sin(this.rigA)); U.uLamp.value = this.lamp;
  }
  scenePass(target, still) {
    const U = this.U, r = this.r; this.orderGlass(); U.uStill.value = still ? 1 : 0; U.uSeed.value = still ? (this.stillN * .6180339) % 1 * 97 : 1;
    this.car.material = this.mMain; this.gls.material = this.mGlass;
    if (this.uFl.uMir.value > .5 && !(this.lean && !still && (this.tock = !this.tock))) { this.car.material = this.mMirror; this.gls.material = this.mMirGlass; r.setRenderTarget(this.mir); r.setClearColor(0, 0); r.clear(true, true, false); this.draw(this.car, null, this.mir); this.draw(this.gls, null, this.mir); this.car.material = this.mMain; this.gls.material = this.mGlass; }
    this.uFl.uMirror.value = this.mir.texture; this.uFl.uRes.value.set(target.width, target.height);
    r.setRenderTarget(target); r.setClearColor(0, 1); r.clear(true, true, false);
    this.full(this.mBg, target); this.draw(this.floor, null, target); this.draw(this.car, null, target); if (this.caps) this.draw(this.caps, null, target); this.draw(this.gls, null, target);
    for (const m of this.extra) if (m.visible) this.draw(m, null, target);
    if (this.gh && U.uGhost.value > .003) { this.gh.material = this.mGhostZ; this.draw(this.gh, null, target); this.gh.material = this.mGhost; this.draw(this.gh, null, target); }
  }
  bloom(tex) { this.uBl.uT.value = tex; this.uBl.uTh.value = 1.5; this.uBl.uD.value.set(.5 / this.bl[0].width, 0); this.full(this.mBlur, this.bl[0]); this.uBl.uT.value = this.bl[0].texture; this.uBl.uTh.value = 0; this.uBl.uD.value.set(0, 1 / this.bl[0].height); this.full(this.mBlur, this.bl[1]); this.uBl.uT.value = this.bl[1].texture; this.uBl.uD.value.set(1 / this.bl[0].width, 0); this.full(this.mBlur, this.bl[0]); this.uBl.uT.value = this.bl[0].texture; this.uBl.uD.value.set(0, 1 / this.bl[0].height); this.full(this.mBlur, this.bl[1]); }
  output(a, b, mix) { this.uOut.uA.value = a; this.uOut.uB.value = b; this.uOut.uMix.value = mix; this.uOut.uBl.value = this.bl[1].texture; this.full(this.mOut, null); }

  /* ---- a small picture of part numbers, read back: what is really in view (whatever stands behind glass counts as covered) */
  seen(w, h) {
    if (!this.mId) {
      this.mId = new THREE.RawShaderMaterial({ glslVersion: THREE.GLSL3, side: THREE.DoubleSide, uniforms: this.U,
        vertexShader: COMMON + XFORM + 'in vec3 position;in vec2 aN;in vec2 aP;uniform mat4 uVP;flat out float vI;void main(){Xf x=part(position,aN,aP.x);vI=aP.x;gl_Position=x.fade<=.5?vec4(2.,2.,2.,1.):uVP*vec4(x.p,1.);}',
        fragmentShader: COMMON + 'flat in float vI;out vec4 o;void main(){int i=int(vI+.5)+1;o=vec4(float(i&255)/255.,float(i>>8)/255.,0.,1.);}' });
      this.idT = new THREE.WebGLRenderTarget(w, h, { depthBuffer: true, minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter });
    }
    const r = this.r, t = this.idT, b = new Uint8Array(w * h * 4), o = new Int16Array(w * h);
    t.setSize(w, h); r.setRenderTarget(t); r.setClearColor(0, 0); r.clear(true, true, false); this.car.material = this.gls.material = this.mId;
    this.draw([this.car, this.gls], null, t); r.readRenderTargetPixels(t, 0, 0, w, h, b); for (let i = 0; i < o.length; i++) o[i] = (b[i * 4] | b[i * 4 + 1] << 8) - 1;
    this.car.material = this.mMain; this.gls.material = this.mGlass; r.setRenderTarget(null); return o;
  }

  /* ---- live frame while something moves */
  frame(samples = 1, moving = false) {
    for (let i = 0; i < samples; i++) this.sample(moving ? 1 / 14 : 0);
    this.cam.clearViewOffset?.call; this.setCam(); this.scenePass(this.live, false); this.bloom(this.live.texture); this.output(this.live.texture, this.live.texture, 0); this.stillN = 0;
  }
  /* ---- refine a still frame: each call adds one light sample, one sub-pixel offset */
  still() {
    const n = this.stillN, w = this.stl.width, h = this.stl.height; this.sample(0);
    const c = this.cam, P = c.projectionMatrix, a = P.elements[8], b = P.elements[9];
    P.elements[8] = a + (this.halton(n + 1, 2) - .5) * 2 / w; P.elements[9] = b + (this.halton(n + 1, 3) - .5) * 2 / h;
    this.setCam(); this.scenePass(this.stl, true); P.elements[8] = a; P.elements[9] = b;
    this.uAcc.uT.value = this.stl.texture; this.uAcc.uW.value = 1 / (n + 1); this.full(this.mAcc, this.acc);
    this.stillN++; const k = Math.min(1, Math.max(0, (n - 14) / 30));
    if (n % 8 === 0) this.bloom(k > .5 ? this.acc.texture : this.live.texture);
    this.output(this.live.texture, this.acc.texture, k * k * (3 - 2 * k));
  }
  /* moving frames can use fewer pixels than still ones */
  liveScale(dpr) { const a = Math.round(this.cw * dpr), b = Math.round(this.ch * dpr); this.live.setSize(a, b); this.mir.setSize(Math.round(a * .6), Math.round(b * .6)); }
  presample(n) { this.setCam(); for (let i = 0; i < n; i++) this.sample(0); }
  /* bright or dark studio: floor and backdrop change, the softboxes stay */
  studio(night) {
    const U = this.U; this.dark = night; if (night) { U.uFloorC.value.set(.105, .105, .110); U.uBg0.value.set(.030, .030, .032); U.uBg1.value.set(.008, .008, .009); } else { U.uFloorC.value.set(.52, .515, .505); U.uBg0.value.set(.330, .326, .320); U.uBg1.value.set(.150, .149, .148); }
    this.buildEnv(); this.stillN = 0;
  }
  relight() { this.count = Math.min(this.count, 6); this.stillN = 0; }
}

export async function gunzip(buf) {
  if (typeof DecompressionStream !== 'undefined') { const s = new Response(new Blob([buf]).stream().pipeThrough(new DecompressionStream('gzip'))); return new Uint8Array(await s.arrayBuffer()); }
  const f = await import('https://cdn.jsdelivr.net/npm/fflate@0.8.2/esm/browser.js'); return f.gunzipSync(new Uint8Array(buf));
}
