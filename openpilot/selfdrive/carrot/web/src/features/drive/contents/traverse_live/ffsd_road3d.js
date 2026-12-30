// FFSD mode's road as a real 3D scene (three.js), loaded only when that mode starts: js/generated/traverse-ffsd3d.js. What is on the
// road and where comes from pretty_marks.js and pretty_model.js as for the flat drawing; the colours are its palette's, written to
// the screen as they are. Words, cards, badges and the traffic light are drawn over it on the 2D canvas (ffsd_view.js).
//
// World: x to the right, y up, z backward (three.js), in metres; the comma camera is at the middle of it on the road.
import * as THREE from 'three';
import * as M from './pretty_model.js';
import { BEAM_SPREAD, HIGH_BEAM, LOW_BEAM, lampLevels } from './pretty_ego.js';
import { CHEVRON_STEP_M } from './ffsd_layout.js';
import { EGO_MIDDLE_M, carShare, hushed } from './ffsd_camera.js';
import { warnAt, warnLines } from './ffsd_bsm.js';
import { CAR_SCALE, CLEAR_M, EDGE_RISE, EDGE_WIDE_M, EGO_LENGTH_M, FFSD_SHAPE, FRONT_LIGHT, KIND_SCALE, NOSE_M, TAIL_LEVEL, TURN_M } from './ffsd_look.js';
import { DASH_GLSL, SHUTTER_S, dashSoft, edgeSoft, sweep, tailOf } from './ffsd_blur.js';
import { rounded } from './ffsd_lines.js';
import { alongEnds } from './lane_ends.js';
import { readMesh, rolled } from './ffsd_mesh.js';
import { PATH_ENDS_M, mouth, pathStop, softly } from './pretty_sides.js';

export const BEHIND_M = -46;                                // how far behind us the road is drawn
const HATCH_SOFT_M = 0.05;       // the ends of the bars of hatched ground
const OWN = ['traverse', 'bolt', 'elantra'];      // our cars that have a model
const KINDS = ['car', 'truck', 'moto', 'ped'], CHEVRON_MPS = 3.2, POST_MAX = 80;
const EDGE_IN_M = 0, EDGE_OUT_M = EDGE_WIDE_M, { dash: DASH, width: WIDTH, kerb: KERB, path: PATH_HALF_M, least: LEAST } = FFSD_SHAPE.dark;
const SMEAR_MOST_M = 0.8, KERB_SMEAR_MOST_M = 1.2, BEND_SMEAR_MOST_M = 0.06, SMEAR_LEAST = 0.45, MANY = 40;       // how far a line is drawn out sideways (one that runs aside keeps its colour), and what is left of it then at least; corners of an outline that is painted as it is
const TAIL = [[1 / 3, 0.5], [2 / 3, 0.33], [1, 0.17]], NIGHT = 0.86;

const rgb = (c) => `vec3(${c.map((v) => (v / 255).toFixed(4)).join(', ')})`;

// ---------- shaders: each writes the palette's own colour values, no lights, no colour conversion ----------
const COMMON = `
precision highp float;
uniform vec3 uSide;      // the picture's left and right end and how far the road melts away toward them, in the screen's pixels
uniform vec3 uQuiet; uniform float uHush; uniform vec2 uTop;    // the corner with the words (its right end, its lower end from below, how soft) and how much of the road goes there; where the road is gone at the top and where it is whole
uniform vec4 uCard; uniform float uCardShow;      // the next turn's card beside them (its left, right, lower and upper end), and whether it is there
float soft(float t) { t = clamp(t, 0.0, 1.0); return t * t * (3.0 - 2.0 * t); }
float words() {
  vec2 p = gl_FragCoord.xy; float s = 0.5 * uQuiet.z;
  return (1.0 - uHush * soft((uQuiet.x + uQuiet.z - p.x) / uQuiet.z) * soft((p.y - uQuiet.y + uQuiet.z) / uQuiet.z))
    * (1.0 - uHush * uCardShow * soft((p.x - uCard.x) / s + 1.0) * soft((uCard.y - p.x) / s + 1.0) * soft((p.y - uCard.z) / s + 1.0) * soft((uCard.w - p.y) / s + 1.0));
}
float sides() {
  vec2 p = gl_FragCoord.xy;
  return soft(min(p.x - uSide.x, uSide.y - p.x) / uSide.z) * soft((uTop.x - p.y) / (uTop.x - uTop.y)) * words();
}
float away(float f) { return 1.0 - soft((f - ${CLEAR_M.toFixed(1)}) / ${(M.SCENE_FAR_M - CLEAR_M).toFixed(1)}); }
float behind(float f) { return soft((f + ${(-BEHIND_M).toFixed(1)}) / 30.0); }
`;
const FLAT = `
attribute vec2 at;
varying vec2 vAt;
void main() { vAt = at; gl_Position = projectionMatrix * viewMatrix * vec4(at.x, 0.0, -at.y, 1.0); }
`;
const GROUND = `
uniform vec3 uFar, uNear, uGround;
varying vec2 vAt;
void main() {
  gl_FragColor = vec4(mix(uNear, uFar, soft((length(vAt - vec2(0.0, uGround.z)) - uGround.x) / uGround.y)), 1.0);
}`;
const AREA_VERTEX = `
attribute vec2 at; attribute vec3 look;    // look: metres (or share) across, what it is, strength
varying float vF; varying vec3 vLook;
void main() { vF = at.y; vLook = look; gl_Position = projectionMatrix * viewMatrix * vec4(at.x, 0.0, -at.y, 1.0); }
`;
const AREA = `
uniform vec4 uRoad, uEdge, uRise;       // uRise: metres outside of the road where the band begins, is whole, begins to go and is gone
varying float vF; varying vec3 vLook;
float glow(float d) {       // too thin to be a band it goes before the line beside it does
  return soft((d - uRise.x) / (uRise.y - uRise.x)) * (1.0 - soft((d - uRise.z) / (uRise.w - uRise.z))) * soft((${EDGE_WIDE_M.toFixed(2)} / max(fwidth(d), 0.001) - 1.5) / 5.0);
}
void main() {
  vec3 c = uRoad.rgb; float a = uRoad.a, fade = away(vF) * behind(vF);
  if (vLook.y > 1.5) { c = uEdge.rgb; a = uEdge.a * glow(vLook.x); }
  else if (vLook.y > 0.5) a = 1.0 - pow(1.0 - uRoad.a, 1.0 - vLook.x);
  gl_FragColor = vec4(c, a * vLook.z * fade * sides());
}`;
// A painted line: as wide as it is on the road, but never thinner on the screen than a hair, with soft sides, from any direction; a dashed one
// thins out toward the ends of its dashes, and what moves sideways is drawn out that way (ffsd_blur.js).
const FEATHER = `float feather(float h) { return max(min(1.5, 2.0 * h), 0.5 * h); }`;       // how much of its sides is soft, in pixels
const LINE_VERTEX = `
uniform vec2 uScreen; uniform float uHair;      // the screen's pixels; the least half width
attribute vec2 at, across; attribute vec2 half_; attribute vec4 tint; attribute vec3 flow;       // half_: which side of its middle (-1, 1), half its width (m); flow: metres along the road, whether it is dashed, metres it moves sideways
varying float vF, vEdge, vHalf, vSide, vSmear; varying vec4 vTint; varying vec2 vFlow;
${FEATHER}
void main() {
  mat4 pv = projectionMatrix * viewMatrix;
  vec4 c = pv * vec4(at.x, 0.0, -at.y, 1.0);
  float wide = half_.y, edge = wide;
  vF = at.y; vTint = tint; vFlow = flow.xy; vHalf = 1.0; vEdge = half_.x; vSide = half_.x * wide; vSmear = 0.0;
  if (c.w > 0.5) {
    vec4 a = pv * vec4(across.x, 0.0, -across.y, 0.0), t = pv * vec4(-across.y, 0.0, -across.x, 0.0);
    vec2 da = (a.xy * c.w - c.xy * a.w) / (c.w * c.w) * uScreen * 0.5, dt = (t.xy * c.w - c.xy * t.w) / (c.w * c.w) * uScreen * 0.5;
    float la = max(length(da), 1e-4), lt = max(length(dt), 1e-4), lean = max(0.125, abs(da.x * dt.y - da.y * dt.x) / (la * lt)), px = la * lean;   // pixels to a metre across it
    vHalf = max(wide * px, uHair); vSmear = flow.z * px;
    float out_ = vHalf + 0.6 + 0.5 * max(feather(vHalf), vSmear);
    edge = out_ / px;
    vEdge = half_.x * out_;
    vSide = half_.x * edge;
  }
  vec2 p = at + across * half_.x * edge;
  gl_Position = pv * vec4(p.x, 0.0, -p.y, 1.0);
}`;
const LINE = `
uniform float uSoft;     // metres from nothing to whole at the ends of a dash
varying float vF, vEdge, vHalf, vSide, vSmear; varying vec4 vTint; varying vec2 vFlow;
${FEATHER}
${DASH_GLSL(DASH.length, DASH.period)}
void main() {
  float a = 1.0, h = vHalf;
  if (vFlow.y > 0.5) { float p = 1.5 * length(vec2(dFdx(vFlow.x), dFdy(vFlow.x))); a = dashAlpha(vFlow.x, sqrt(uSoft * uSoft + p * p)); h *= dashWide(a); }
  float r = max(feather(h), vSmear), most = min(1.0, 2.0 * h / r);
  a *= clamp((h + 0.5 * r - abs(vEdge)) / r, 0.0, most) * max(1.0, ${SMEAR_LEAST.toFixed(2)} / most);
  gl_FragColor = vec4(vTint.rgb, vTint.a * a * away(vF) * behind(vF) * sides());
}
`;
const PATH = `
uniform vec3 uPath, uPathFar; uniform vec4 uChevron; uniform vec4 uWay;     // uWay: where it begins and ends, its strength, how far the chevrons have moved
uniform vec2 uStop;      // where our road ends, and how sure that is
varying float vF, vSide;
void main() {
  float long_ = uWay.y - uWay.x, t = (vF - uWay.x) / long_;
  float ahead = vF - ${NOSE_M.toFixed(2)};
  vec3 c = mix(mix(uPath, uPathFar, soft((ahead - ${TURN_M[0].toFixed(1)}) / ${(TURN_M[1] - TURN_M[0]).toFixed(1)})), vec3(1.0), 0.3 * (1.0 - soft(ahead / 1.8)));       // brightest at our bumper
  float a = 0.96 * (1.0 - soft((t - 0.62) / 0.38)) * soft((vF - uWay.x + 0.1) / 1.1);
  if (uChevron.a > 0.0) {
    float y = abs(vSide) / ${(PATH_HALF_M * 0.86).toFixed(4)}, x = mod(vF - 1.5 * (1.0 - y) - uWay.x - uWay.w, ${CHEVRON_STEP_M.toFixed(1)}), w = max(fwidth(vF) * 1.2, 0.01);
    c = mix(c, uChevron.rgb, uChevron.a * smoothstep(0.0, w, x) * (1.0 - smoothstep(0.95 - w, 0.95, x)) * step(y, 1.0));
  }
  a *= 1.0 - uStop.y * soft((vF - uStop.x) / ${PATH_ENDS_M.toFixed(1)} + 1.0);
  float grain = max(length(vec2(dFdx(vSide), dFdy(vSide))), 1e-5);       // metres to a pixel across it, everywhere on it: it is wide
  gl_FragColor = vec4(c, a * uWay.z * sides() * clamp((${PATH_HALF_M.toFixed(4)} - abs(vSide)) / (1.5 * grain) + 0.5, 0.0, 1.0));
}`;
const MARK_VERTEX = `
attribute vec2 at; attribute vec4 tint;
varying float vF; varying vec4 vTint;
void main() { vF = at.y; vTint = tint; gl_Position = projectionMatrix * viewMatrix * vec4(at.x, 0.0, -at.y, 1.0); }
`;
const MARK = `
uniform float uStrength;
varying float vF; varying vec4 vTint;
void main() { gl_FragColor = vec4(vTint.rgb, vTint.a * uStrength * (1.0 - soft((vF - 30.0) / 44.0)) * behind(vF) * sides()); }
`;
// Soft patches on the road: shadows, and the glow under a car the blind spot radar means.
const PATCH_VERTEX = `
attribute vec2 at; attribute vec4 box; attribute vec2 blur; attribute vec4 tint;      // box: place in it, half its size; blur: how soft inside and outside of it
varying vec4 vBox, vTint; varying vec2 vBlur;
void main() { vBox = box; vBlur = blur; vTint = tint; gl_Position = projectionMatrix * viewMatrix * vec4(at.x, 0.0, -at.y, 1.0); }
`;
const PATCH = `
varying vec4 vBox, vTint; varying vec2 vBlur;
void main() {
  float r = min(0.6, min(vBox.z, vBox.w));
  vec2 q = abs(vBox.xy) - vBox.zw + r;
  float d = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - r;
  gl_FragColor = vec4(vTint.rgb, vTint.a * (1.0 - soft((d + vBlur.x) / (vBlur.x + vBlur.y))) * sides());
}`;
// The headlamps: a short bright light at either front corner of our car, no cone.
// The light of our headlamps on the road (pretty_ego.js beamLight, cluster_road.beams).
const BEAM_VERTEX = `
attribute vec2 at;
varying vec2 vAt;
void main() { vAt = at; gl_Position = projectionMatrix * viewMatrix * vec4(at.x, 0.0, -at.y, 1.0); }
`;
const BEAM = `
uniform vec4 uField;      // how far the light goes, how strong it is, and where a lamp is: ahead, to the side
uniform vec3 uLight;
varying vec2 vAt;
float spread(float a) {     // how light it is at an angle to the outside, degrees
  ${BEAM_SPREAD.slice(1).map(([b, lb], i) => { const [a, la] = BEAM_SPREAD[i]; return `if (a < ${b.toFixed(1)}) return a < ${a.toFixed(1)} ? 0.0 : mix(${la.toFixed(2)}, ${lb.toFixed(2)}, (a - ${a.toFixed(1)}) / ${(b - a).toFixed(1)});`; }).join('\n  ')}
  return 0.0;
}
float beam(float side) {
  vec2 d = vec2(vAt.y - uField.z, side * vAt.x - uField.w);
  float t = max(0.0, length(d) - 0.15) / uField.x, level = 0.0;
  if (d.x <= 0.0 || t >= 1.0) return 0.0;
  for (int again = 0; again < 3; again++) level = spread(degrees(atan(d.y - 0.12 * level, d.x)));
  return uField.y * pow(1.0 - t, 2.6) * level * smoothstep(0.0, 1.6, d.x);
}
void main() { gl_FragColor = vec4(uLight, (1.0 - (1.0 - beam(-1.0)) * (1.0 - beam(1.0))) * sides()); }`;
const CLAY_VERTEX = `
attribute float light;
varying float vLight;
void main() { vLight = light; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }
`;
const CLAY = `
uniform vec4 uTone; uniform float uOpacity;
varying float vLight;
void main() { gl_FragColor = vec4(mix(uTone.rgb * pow(vLight, 1.45), vec3(1.0), uTone.a), uOpacity * words()); }      // (only what is under the words goes)
`;
const EGO_VERTEX = `
uniform float uUnit;
attribute float light, lamp; attribute vec4 paint;
varying vec3 vNormal_, vPlace; varying vec4 vPaint; varying float vLight, vLamp;
void main() {
  vNormal_ = normal; vPlace = position * uUnit; vPaint = paint; vLight = light; vLamp = lamp;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
}`;
const EGO = `
uniform vec3 uEye; uniform vec4 uLamps; uniform float uGain;       // uEye: the eye from our car; uLamps: left, right, high stop lamp, headlamps
varying vec3 vNormal_, vPlace; varying vec4 vPaint; varying float vLight, vLamp;
void main() {
  vec3 n = normalize(vNormal_), eye = normalize(uEye - vPlace), sun = normalize(vec3(-0.35, 0.25, 0.9)), h = normalize(eye + sun);
  float gloss = vPaint.a, lit = vLight * (0.56 + 0.14 * n.z + 0.32 * max(dot(n, sun), 0.0)) * mix(0.85, 1.0, soft(vPlace.z / 1.1));
  float shine = gloss * vLight * (0.22 * pow(max(dot(n, h), 0.0), 24.0) + 0.12 * pow(1.0 - max(dot(n, eye), 0.0), 4.0));
  vec3 c = (pow(vPaint.rgb, vec3(2.2)) * lit + shine) * uGain;
  if (vLamp > 3.5) c += vec3(0.75, 0.88, 1.0) * uLamps.w;
  else if (vLamp > 0.5) { float on = vLamp < 1.5 ? uLamps.x : vLamp < 2.5 ? uLamps.y : uLamps.z; c = mix(c, vec3(1.0, 0.045, 0.045), on) + vec3(0.12) * on * on; }
  gl_FragColor = vec4(pow(clamp(c, 0.0, 1.0), vec3(1.0 / 2.2)), 1.0);
}`;
// The same with its look on pictures: the skin has the light and the shade in it already, the lamps' light is added over it.
const SKIN_VERTEX = `
uniform float uUnit;
attribute float shine;
varying vec3 vNormal_, vPlace; varying vec2 vUv_; varying float vShine;
void main() {
  vNormal_ = normal; vPlace = position * uUnit; vUv_ = uv; vShine = shine;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
}`;
const SKIN = `
uniform sampler2D uSkin; uniform vec3 uEye; uniform float uGain;
uniform vec4 uQuick;         // how much of a wheel's blur there is, and where: the scale and the way from its place
varying vec3 vNormal_, vPlace; varying vec2 vUv_; varying float vShine;
void main() {
  vec3 n = normalize(vNormal_), eye = normalize(uEye - vPlace), h = normalize(eye + normalize(vec3(-0.35, 0.25, 0.9)));
  float shine = vShine * (0.22 * pow(max(dot(n, h), 0.0), 24.0) + 0.12 * pow(1.0 - max(dot(n, eye), 0.0), 4.0));
  vec3 paint = texture2D(uSkin, vUv_).rgb;
  if (uQuick.x > 0.0) paint = mix(paint, texture2D(uSkin, vUv_ * uQuick.y + uQuick.zw).rgb, uQuick.x);
  gl_FragColor = vec4(uGain * pow(pow(paint, vec3(2.2)) + shine, vec3(1.0 / 2.2)), 1.0);
}`;
const LIT_VERTEX = `
attribute float lamp;
varying vec2 vUv_; varying float vLamp;
void main() { vUv_ = uv; vLamp = lamp; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }
`;
const LIT = `
uniform sampler2D uGlow; uniform vec4 uLamps; uniform vec4 uMore;        // uMore: running and reversing lights and turn signals (left, right) that are apart
uniform vec3 uFront;      // of the headlamps: the running lights, the low beam and the high beam; their glow is no colour but has one of them in each
varying vec2 vUv_; varying float vLamp;
void main() {
  float on = vLamp < 1.5 ? uLamps.x : vLamp < 2.5 ? uLamps.y : vLamp < 3.5 ? uLamps.z : vLamp < 4.5 ? uLamps.w : vLamp < 5.5 ? uMore.x : vLamp < 6.5 ? uMore.y : vLamp < 7.5 ? uMore.z : uMore.w;
  vec3 c = texture2D(uGlow, vUv_).rgb, f = c * uFront;
  gl_FragColor = vec4(on * (vLamp > 3.5 && vLamp < 4.5 ? min(vec3(1.0), f.r * vec3(1.0, 1.0, 0.98) + f.g * vec3(1.0, 0.97, 0.90) + f.b * vec3(0.93, 0.97, 1.0)) : c), 1.0);
}`;
// The two lamps of a car in white clay glow; our own have theirs in their picture (LIT), nothing spreads around them.
const GLOW_VERTEX = `
uniform float uFocal;
attribute vec4 glow;         // colour, strength
attribute float reach;       // metres
varying vec4 vGlow;
void main() { vGlow = glow; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); gl_Position.z -= 0.004 * gl_Position.w; gl_PointSize = glow.a > 0.0 ? 2.0 * reach * uFocal / gl_Position.w : 0.0; }
`;
const GLOW = `
varying vec4 vGlow;
void main() { float d = length(gl_PointCoord - 0.5) * 2.0; gl_FragColor = vec4(vGlow.rgb * vGlow.a * pow(max(0.0, 1.0 - d), 2.2), 1.0); }
`;
const POST_VERTEX = `
uniform float uFocal, uHair;
attribute vec4 post; attribute float striped;    // post: right, height, forward, strength
varying float vUp, vAcross, vStriped, vShow, vF;
void main() {
  vec4 foot = viewMatrix * vec4(post.x, 0.0, -post.z, 1.0);
  float wide = max(0.05, uHair * max(0.1, -foot.z) / uFocal);
  vec3 p = vec3(post.x + position.x * wide, position.y * post.y, -post.z + position.z * wide), n = mat3(viewMatrix) * vec3(position.x, 0.0, position.z);
  vUp = position.y; vAcross = n.x; vStriped = striped; vShow = post.w; vF = post.z;
  gl_Position = projectionMatrix * viewMatrix * vec4(p, 1.0);
}`;
const POST = `
uniform vec3 uRed, uBand, uGrey;
varying float vUp, vAcross, vStriped, vShow, vF;
void main() {
  bool band = (vUp > 0.40 && vUp < 0.55) || (vUp > 0.68 && vUp < 0.83);
  vec3 c = vStriped > 0.5 ? (band ? uBand : uRed) : uGrey;
  float x = vAcross * 0.5 + 0.5, k = x < 0.45 ? mix(0.78, 1.12, x / 0.45) : mix(1.12, 0.6, (x - 0.45) / 0.55);
  gl_FragColor = vec4(min(vec3(1.0), c * (vUp > 0.995 ? 1.08 : k)), vShow * pow(away(vF), 0.6) * behind(vF) * sides());
}`;

// ---------- triangles made anew for every frame ----------
class Sheet {
  /** parts: [[attribute, numbers], ...] in the order push() takes them. */
  constructor(parts, material, order) {
    this.parts = parts; this.stride = parts.reduce((n, [, k]) => n + k, 0);
    this.geometry = new THREE.BufferGeometry();
    this.mesh = new THREE.Mesh(this.geometry, material); this.mesh.frustumCulled = false; this.mesh.renderOrder = order;
    this.room(512, 1024); this.begin();
  }
  room(vertices, corners) {
    const data = new Float32Array(vertices * this.stride), index = new Uint32Array(corners);
    if (this.data) { data.set(this.data); index.set(this.index); this.geometry.dispose(); }
    this.data = data; this.index = index;
    this.buffer = new THREE.InterleavedBuffer(data, this.stride).setUsage(THREE.DynamicDrawUsage);
    let at = 0;
    for (const [name, k] of this.parts) { this.geometry.setAttribute(name, new THREE.InterleavedBufferAttribute(this.buffer, k, at)); at += k; }
    this.geometry.setIndex(new THREE.BufferAttribute(index, 1).setUsage(THREE.DynamicDrawUsage));
  }
  begin() { this.v = 0; this.i = 0; }
  /** The numbers of one vertex. (Thousands of them for every frame: straight into the buffer.) */
  push() {
    if ((this.v + 1) * this.stride > this.data.length) this.room(this.data.length / this.stride * 2, this.index.length);
    const { data } = this, n = arguments.length;
    for (let i = 0, at = this.v * this.stride; i < n; i++) data[at + i] = arguments[i];
    return this.v++;
  }
  corner(a, b, c) {
    if (this.i + 3 > this.index.length) this.room(this.data.length / this.stride, this.index.length * 2);
    this.index[this.i++] = a; this.index[this.i++] = b; this.index[this.i++] = c;
  }
  /** The last two vertices and the two before them, side by side along a strip. */
  join() { const v = this.v; this.corner(v - 4, v - 3, v - 2); this.corner(v - 3, v - 1, v - 2); }
  end() {
    this.geometry.setDrawRange(0, this.i);
    this.mesh.visible = this.i > 0;
    if (!this.i) return;
    this.buffer.clearUpdateRanges(); this.buffer.addUpdateRange(0, this.v * this.stride); this.buffer.needsUpdate = true;
    this.geometry.index.clearUpdateRanges(); this.geometry.index.addUpdateRange(0, this.i); this.geometry.index.needsUpdate = true;
  }
}

const set3 = (u, c) => u.value.set(c[0] / 255, c[1] / 255, c[2] / 255);
const set4 = (u, c, a = c[3]) => u.value.set(c[0] / 255, c[1] / 255, c[2] / 255, a);
/** Asked for anew each time ('no-cache': the comma says when it is still the same): a car and its pictures belong together. */
const load_ = async (target, url) => { const r = await target.fetch(url, { cache: 'no-cache' }); if (!r.ok) throw new Error(`${url} ${r.status}`); return r; };
const loadBinary = async (target, url) => (await load_(target, url)).arrayBuffer();
const loadPicture = async (target, doc, url) => {
  const { URL } = target, local = URL.createObjectURL(await (await load_(target, url)).blob()), image = doc.createElement('img');
  try { await new Promise((done, fail) => { image.onload = done; image.onerror = () => fail(new Error(`${url} is no picture`)); image.src = local; }); } finally { URL.revokeObjectURL(local); }
  return image;
};

/** The road's picture on its own canvas. Throws where WebGL is not to be had. */
export class Road3d {
  constructor({ canvas, target = globalThis, assetsBase = '/assets/pretty/', load = null }) {
    this.canvas = canvas; this.behind = BEHIND_M; this.lost = false; this.checked = false;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false, stencil: true, powerPreference: 'high-performance', failIfMajorPerformanceCaveat: true });
    this.renderer.autoClear = true; this.renderer.setPixelRatio(1);
    this.listens = [['webglcontextlost', () => { this.lost = true; }], ['webglcontextrestored', () => { this.lost = false; }]];
    for (const [name, on] of this.listens) canvas.addEventListener(name, on);
    this.scene = new THREE.Scene(); this.scene.matrixWorldAutoUpdate = false;
    this.camera = new THREE.Camera(); this.camera.matrixAutoUpdate = this.camera.matrixWorldAutoUpdate = false;
    const v = (n) => ({ value: n === 1 ? 0 : n === 2 ? new THREE.Vector2() : n === 3 ? new THREE.Vector3() : new THREE.Vector4() }), U = this.uniforms = {
      uSide: v(3), uQuiet: v(3), uTop: v(2), uScreen: v(2), uHair: v(1), uFocal: v(1), uFar: v(3), uNear: v(3), uGround: v(3), uRoad: v(4), uEdge: v(4), uRise: v(4),
      uPath: v(3), uPathFar: v(3), uChevron: v(4), uWay: v(4), uStop: v(2), uField: v(4), uLight: v(3), uSoft: v(1), uHush: v(1), uCard: v(4), uCardShow: v(1), uRed: v(3), uBand: v(3), uGrey: v(3),
    };
    this.material = (vertexShader, fragmentShader, names, more = {}, own = {}) => new THREE.ShaderMaterial({ vertexShader, fragmentShader: COMMON + fragmentShader,
      uniforms: { uSide: U.uSide, uQuiet: U.uQuiet, uHush: U.uHush, uTop: U.uTop, uCard: U.uCard, uCardShow: U.uCardShow, ...Object.fromEntries(names.map((n) => [n, U[n]])), ...own }, transparent: true, depthTest: false, depthWrite: false, side: THREE.DoubleSide, ...more });
    const line = ['uScreen', 'uHair'], kept = { stencilWrite: true, stencilRef: 1 };
    const quad = (material, order) => {
      const g = new THREE.BufferGeometry(); g.setAttribute('at', new THREE.BufferAttribute(new Float32Array(8), 2)); g.setIndex([0, 1, 2, 1, 3, 2]);
      const mesh = new THREE.Mesh(g, material); mesh.frustumCulled = false; mesh.renderOrder = order; this.scene.add(mesh);
      return { mesh, place(x0, y0, x1, y1) { g.attributes.at.array.set([x0, y0, x1, y0, x0, y1, x1, y1]); g.attributes.at.needsUpdate = true; } };
    };
    this.ground = quad(this.material(FLAT, GROUND, ['uFar', 'uNear', 'uGround']), 0); this.ground.place(-700, -700, 700, 700);
    const lineParts = [['at', 2], ['across', 2], ['half_', 2], ['tint', 4], ['flow', 3]], markParts = [['at', 2], ['tint', 4]];
    this.area = new Sheet([['at', 2], ['look', 3]], this.material(AREA_VERTEX, AREA, ['uRoad', 'uEdge', 'uRise']), 1);
    // where another road meets ours (drawCrossing): the ground of all of them, painted once wherever they lie over each other, and the
    // bands outside of their kerbs, on none of them. `inside` only leaves its mark: from kerb to kerb.
    const parts = [['at', 2], ['look', 3]], names = ['uRoad', 'uEdge', 'uRise'], leaves_ = (bit) => ({ stencilWrite: true, stencilWriteMask: bit, stencilZPass: THREE.ReplaceStencilOp, stencilRef: bit });
    this.inside = new Sheet(parts, this.material(AREA_VERTEX, AREA, names, { ...leaves_(4), colorWrite: false }), 0.5);
    this.floor = new Sheet(parts, this.material(AREA_VERTEX, AREA, names, { ...leaves_(2), stencilFunc: THREE.NotEqualStencilFunc, stencilFuncMask: 2 }), 1);
    this.rim = new Sheet(parts, this.material(AREA_VERTEX, AREA, names, { stencilWrite: true, stencilWriteMask: 0, stencilRef: 4, stencilFuncMask: 4, stencilFunc: THREE.NotEqualStencilFunc }), 1.2);
    this.area.mesh.renderOrder = 1.4;
    this.lines = new Sheet(lineParts, this.material(LINE_VERTEX, LINE, [...line, 'uSoft']), 3);
    this.marks = new Sheet(markParts, this.material(MARK_VERTEX, MARK, [], {}, { uStrength: { value: 1 } }), 4);
    // what is painted on the road under our path shows through it a little: once more, only where the path is
    this.path = new Sheet(lineParts, this.material(LINE_VERTEX, PATH, [...line, 'uPath', 'uPathFar', 'uChevron', 'uWay', 'uStop'], { ...kept, stencilZPass: THREE.ReplaceStencilOp }), 5);
    this.through = new THREE.Mesh(this.marks.geometry, this.material(MARK_VERTEX, MARK, [], { ...kept, stencilFunc: THREE.EqualStencilFunc }, { uStrength: { value: 0.33 } }));
    this.through.frustumCulled = false; this.through.renderOrder = 6;
    this.patches = new Sheet([['at', 2], ['box', 4], ['blur', 2], ['tint', 4]], this.material(PATCH_VERTEX, PATCH, []), 7);
    this.beam = quad(this.material(BEAM_VERTEX, BEAM, ['uField', 'uLight']), 2);      // on the road, under all that is painted on it
    this.sheets = [this.inside, this.floor, this.rim, this.area, this.lines, this.marks, this.path, this.patches];
    this.scene.add(this.inside.mesh, this.floor.mesh, this.rim.mesh, this.area.mesh, this.lines.mesh, this.marks.mesh, this.path.mesh, this.through, this.patches.mesh);
    this.makePosts(); this.cut = new WeakMap();
    this.meshes = {}; this.cars = []; this.waiting = new Set(); this.failed = new Map();
    this.load = load || ((name) => loadBinary(target, `${assetsBase}${name}_mesh.bin`)); this.picture = (name) => loadPicture(target, canvas.ownerDocument, assetsBase + name);
    this.ego = null;
    for (const kind of KINDS) this.want(`clay_${kind}`);      // all of them now: nobody comes into view as a shadow without a body
  }

  // --- vehicles ---
  /** The mesh of that name, or null while it is on its way (asked for once, and again after a failure). */
  want(name) {
    const have = this.meshes[name];
    if (have) return have;
    if (!this.waiting.has(name) && !(performance.now() - (this.failed.get(name) ?? -1e9) < 5000)) {
      this.waiting.add(name);
      Promise.resolve(this.load(name)).then(readMesh).then((mesh) => this.vehicle(mesh)).then((mesh) => { this.meshes[name] = mesh; })
        .catch((error) => { this.failed.set(name, performance.now()); globalThis.console?.warn?.('[ffsd mode] vehicle unavailable', name, error); })
        .finally(() => this.waiting.delete(name));
    }
    return null;
  }
  async vehicle(m) {
    const shape = (part) => {
      const g = new THREE.BufferGeometry(), put = (name, array, n, normalized) => g.setAttribute(name, new THREE.BufferAttribute(array, n, normalized));
      put('position', part.position, 4, false); put('light', part.light, 1, true);
      if (part.normal) { put('normal', part.normal, 4, true); put('paint', part.paint, 4, true); put('lamp', part.lamp, 1, false); }
      if (part.uv) { put('uv', part.uv, 2, true); put('shine', part.shine, 1, true); }
      g.setIndex(new THREE.BufferAttribute(part.index, 1));
      return g;
    };
    const [skin, glow] = m.skin ? await Promise.all([m.skin, m.glow].map(async (name) => this.texture(await this.picture(m.stamp ? `${name}?v=${m.stamp}` : name)))) : [null, null];
    return { geometry: shape(m.body), over: m.over ? shape(m.over) : null, wheels: m.wheels.map((one) => ({ geometry: shape(one), hub: one.hub, radius: one.radius })), quick: m.quick, skin, glow, scale: m.scale, length: m.length, width: m.width, height: m.height, lamps: m.lamps, full: !!m.body.normal };
  }
  /** A picture as it is, smaller ones of it for further away, and sharp where one looks along it. */
  texture(image) {
    const t = new THREE.Texture(image);
    t.flipY = false; t.colorSpace = THREE.NoColorSpace; t.generateMipmaps = true; t.minFilter = THREE.LinearMipmapLinearFilter; t.magFilter = THREE.LinearFilter;
    t.anisotropy = Math.min(8, this.renderer.capabilities.getMaxAnisotropy()); t.needsUpdate = true;
    this.renderer.initTexture(t);
    return t;
  }
  /** Its place: its near end at (lateral, forward), along the road's heading there; back to front if it comes toward us. */
  stand(matrix, mesh, lateral, forward, heading, size, oncoming) {
    const s = Math.sin(heading), c = Math.cos(heading), half = mesh.length / 2 * size, k = mesh.scale * size * (oncoming ? -1 : 1), up = mesh.scale * size;
    return matrix.set(s * k, -c * k, 0, lateral + s * half, 0, 0, up, 0, -c * k, -s * k, 0, -(forward + c * half), 0, 0, 0, 1);
  }
  /** What a car is drawn as, and how large. */
  bodyOf(car) {
    const kind = KINDS.includes(car.kind) ? car.kind : 'car', mesh = this.want(`clay_${kind}`), size = KIND_SCALE[kind];
    return { kind, mesh, length: (mesh?.length ?? 4.1) * size, width: M.KIND_SIZE_M[kind][0] * size };
  }
  drawCars(view, pal, sight, vp) {
    let used = 0;
    const seen = [];
    for (const car of view.cars) {
      const forward = car.depth - M.Z_NEAR, { kind, mesh, length, width } = this.bodyOf(car), opacity = car.opacity * Math.sqrt(M.farFade(forward)) * carShare(sight, vp, car, forward, length, width);
      if (opacity > 0.01) seen.push([sight.at(car.lateral, forward + 2 * Math.cos(car.heading || 0)).depth, car, forward, opacity, { kind, mesh, length, width }]);
    }
    seen.sort((a, b) => b[0] - a[0]);
    const put = (mesh, car, forward, size, opacity, trail = false) => {
      const one = this.cars[used] ||= this.carSlot(); one.show(mesh, 100 + used * 2, opacity, trail); used++;
      this.stand(one.body.matrixWorld, mesh, car.lateral, forward, car.heading || 0, size, car.oncoming); one.first.matrixWorld.copy(one.body.matrixWorld);
      set4(one.tone, pal.scene[car.lead ? 'lead' : 'car']); one.opacity.value = opacity;
    };
    for (const [, car, forward, opacity, { kind, mesh, length, width }] of seen) {
      const heading = car.heading || 0, size = KIND_SCALE[kind];
      this.patch(car.lateral, forward, heading, length, width, [0, 0, 0], pal.scene.shadow * opacity, 0.25, 0.42);
      if (car.glow > 0.01) this.patch(car.lateral, forward, heading, length, width, pal.bsm, 0.6 * car.glow * opacity, 0.2, 1.5);
      if (!mesh) continue;
      put(mesh, car, forward, size, opacity);
      const tail = kind === 'ped' ? null : tailOf(car.rush || 0);       // one that goes by fast leaves a thin trail, where it is not itself
      if (tail && tail.alpha * opacity > 0.02) for (const [at, part] of TAIL) put(mesh, car, forward - Math.sign(car.rush) * tail.long * at, size, tail.alpha * part * opacity, true);
    }
    for (let i = used; i < this.cars.length; i++) this.cars[i].hide();
  }
  carSlot() {
    const tone = { value: new THREE.Vector4() }, opacity = { value: 1 }, solid = { depthTest: true, depthWrite: true, side: THREE.FrontSide };
    // it is drawn into the depth first: where it fades, or goes for the words, only its outside shows then, not what is behind it in itself
    const body = new THREE.Mesh(undefined, this.material(CLAY_VERTEX, CLAY, [], solid, { uTone: tone, uOpacity: opacity }));
    const first = new THREE.Mesh(undefined, this.material(CLAY_VERTEX, CLAY, [], { ...solid, colorWrite: false }, { uTone: tone, uOpacity: opacity }));
    for (const m of [first, body]) { m.frustumCulled = false; this.scene.add(m); }
    return { body, first, tone, opacity,
      show(mesh, order, alpha, trail) {
        body.geometry = first.geometry = mesh.geometry; body.visible = true; first.visible = !trail; first.renderOrder = order; body.renderOrder = order + 1;
        body.material.depthWrite = !trail; body.material.polygonOffset = trail; body.material.polygonOffsetFactor = 1; body.material.polygonOffsetUnits = 8;      // (a trail lies in the car's own planes: under them)
      },
      hide() { body.visible = first.visible = false; } };
  }
  own(state) { return OWN.includes(state?.model) ? this.want(`ego_${state.model}`) : null; }
  /** Our own car: a Traverse, a Bolt or an Elantra as it is, any other one in white clay with two lamps. */
  drawEgo(view, pal, state, sight) {
    const own = this.own(state), mesh = own || this.want('clay_car'), forward = M.REAR_M;
    const size = own ? CAR_SCALE : EGO_LENGTH_M * 0.94 / (mesh?.length || 4.1);
    this.patch(0, forward, 0, (mesh?.length ?? 5) * size, M.CAR_WIDTH_M * CAR_SCALE, [0, 0, 0], pal.scene.shadow, 0.25, 0.5);
    const E = this.ego ||= this.egoSlot(), body = !mesh ? null : own?.skin ? E.skin : own ? E.full : E.clay;
    for (const one of [E.skin, E.full, E.clay]) one.visible = one === body;
    E.glow.visible = !!mesh && !own; E.lit.visible = !!own?.over;
    for (const [i, wheel] of E.wheels.entries()) wheel.visible = i < (own?.wheels.length || 0);
    if (!mesh) return;
    const s = view.signals, l = own ? lampLevels(state, s, TAIL_LEVEL[state.model]) : { left: 0.45, right: 0.45, stop: 0, tail: 0.45 };
    if (!own && state) Object.assign(l, lampLevels(state, s));
    else if (!own) { l.left = Math.max(l.left, (s?.left.lit || 0) * (s?.left.show || 0)); l.right = Math.max(l.right, (s?.right.lit || 0) * (s?.right.show || 0)); }
    body.geometry = mesh.geometry;
    this.stand(body.matrixWorld, mesh, 0, forward, 0, size, false);
    if (own) {
      const middle = forward + mesh.length / 2 * size;
      E.unit.value = mesh.scale; E.gain.value = own.skin ? (pal.dark ? NIGHT : 1) : pal.dark ? 0.92 : 1.12;
      E.eye.value.set((sight.eye[2] - middle) / size, -sight.eye[0] / size, sight.eye[1] / size);
      E.lamps.value.set(l.left, l.right, l.stop, state.lamps > 0 ? 1 : 0); E.front.value.set(...FRONT_LIGHT[Math.max(0, Math.min(3, Math.floor(state.lamps) || 0))]);
      if (own.skin) { E.picture.value = own.skin; E.light.value = own.glow; }
      if (own.over) { E.lit.geometry = own.over; E.lit.matrixWorld.copy(body.matrixWorld); E.more.value.set(l.tail, l.reverse || 0, l.turnLeft || 0, l.turnRight || 0); }
      if (own.wheels.length) this.roll(E, own, body.matrixWorld, (view.speed || 0) * (state.reverse ? -1 : 1), view.now);
    } else set4(E.tone, pal.ego, 0);
    if (own) return;
    const g = E.glow.geometry, k = 1 / mesh.scale;      // its two lamps
    for (const [i, y, level] of [[0, 0.66, l.left], [1, -0.66, l.right]]) {
      g.attributes.position.setXYZ(i, (-mesh.length / 2 - 0.07) * k, y * k, 0.86 * k); g.attributes.reach.setX(i, 0.4 * size);
      g.attributes.glow.setXYZW(i, 1, 0.16, 0.14, level * 0.95 * (pal.dark ? 1 : 0.6));
    }
    for (const name of ['position', 'glow', 'reach']) g.attributes[name].needsUpdate = true;
    E.glow.matrixWorld.copy(body.matrixWorld);
  }
  /** Its wheels, turned as far as it has driven. */
  roll(E, own, place, speed, now) {
    E.roll = rolled(E.roll, speed, Math.max(0, Math.min(0.1, now - (E.rolledAt ?? now))) || 0, own.wheels[0].radius); E.rolledAt = now;
    if (own.quick) E.quick.value.set(E.roll.blur, ...own.quick);
    const c = Math.cos(E.roll.angle), s = Math.sin(E.roll.angle);
    for (const [i, { geometry, hub: [x, , z] }] of own.wheels.entries()) {
      const wheel = E.wheels[i]; wheel.geometry = geometry;
      wheel.matrixWorld.set(c, 0, s, x - c * x - s * z, 0, 1, 0, 0, -s, 0, c, z + s * x - c * z, 0, 0, 0, 1).premultiply(place);        // what is up goes ahead
    }
  }
  egoSlot() {
    const solid = { depthTest: true, depthWrite: true, side: THREE.FrontSide }, added = { blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneFactor }, one = { value: 1 }, slot = { tone: { value: new THREE.Vector4() }, unit: { value: 1 }, eye: { value: new THREE.Vector3() }, lamps: { value: new THREE.Vector4() }, gain: { value: 1 }, picture: { value: null }, light: { value: null }, front: { value: new THREE.Vector3() }, more: { value: new THREE.Vector4() }, still: { value: new THREE.Vector4(0, 1, 0, 0) }, quick: { value: new THREE.Vector4(0, 1, 0, 0) } };
    slot.clay = new THREE.Mesh(undefined, this.material(CLAY_VERTEX, CLAY, [], solid, { uTone: slot.tone, uOpacity: one }));
    slot.full = new THREE.Mesh(undefined, this.material(EGO_VERTEX, EGO, [], solid, { uUnit: slot.unit, uEye: slot.eye, uLamps: slot.lamps, uGain: slot.gain }));
    slot.skin = new THREE.Mesh(undefined, this.material(SKIN_VERTEX, SKIN, [], solid, { uUnit: slot.unit, uEye: slot.eye, uGain: slot.gain, uSkin: slot.picture, uQuick: slot.still }));
    const turning = this.material(SKIN_VERTEX, SKIN, [], solid, { uUnit: slot.unit, uEye: slot.eye, uGain: slot.gain, uSkin: slot.picture, uQuick: slot.quick });
    slot.wheels = [0, 1, 2, 3].map(() => new THREE.Mesh(undefined, turning));
    slot.lit = new THREE.Mesh(undefined, this.material(LIT_VERTEX, LIT, [], { ...solid, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -2, ...added }, { uLamps: slot.lamps, uMore: slot.more, uFront: slot.front, uGlow: slot.light }));
    const g = new THREE.BufferGeometry();
    for (const [name, n] of [['position', 3], ['glow', 4], ['reach', 1]]) g.setAttribute(name, new THREE.BufferAttribute(new Float32Array(2 * n), n).setUsage(THREE.DynamicDrawUsage));
    slot.glow = new THREE.Points(g, this.material(GLOW_VERTEX, GLOW, ['uFocal'], { depthTest: true, ...added }));
    for (const m of [slot.clay, slot.full, slot.skin, ...slot.wheels]) m.renderOrder = 400; slot.lit.renderOrder = 410; slot.glow.renderOrder = 420;
    for (const m of [slot.clay, slot.full, slot.skin, ...slot.wheels, slot.lit, slot.glow]) { m.frustumCulled = false; this.scene.add(m); }
    return slot;
  }
  /** A soft patch under something `length` long from (lateral, forward) on. */
  patch(lateral, forward, heading, length, width, color, alpha, inside, outside) {
    const s = Math.sin(heading), c = Math.cos(heading), hx = width / 2, hy = length / 2, x = lateral + s * hy, f = forward + c * hy, P = this.patches, from = P.v;
    for (const [i, j] of [[-1, -1], [1, -1], [-1, 1], [1, 1]]) {
      const a = i * (hx + outside), b = j * (hy + outside);
      P.push(x + c * a + s * b, f - s * a + c * b, a, b, hx, hy, inside, outside, color[0] / 255, color[1] / 255, color[2] / 255, alpha);
    }
    P.corner(from, from + 1, from + 2); P.corner(from + 1, from + 3, from + 2);
  }

  // --- posts ---
  makePosts() {
    const g = new THREE.InstancedBufferGeometry(), n = 10, at = [], index = [];
    for (const [y, r] of [[0, 1], [0.97, 1], [1, 0.56]]) for (let i = 0; i < n; i++) at.push(r * Math.cos(i / n * 2 * Math.PI), y, r * Math.sin(i / n * 2 * Math.PI));
    at.push(0, 1, 0);
    for (let ring = 0; ring < 2; ring++) for (let i = 0; i < n; i++) { const a = ring * n + i, b = ring * n + (i + 1) % n; index.push(a, a + n, b, b, a + n, b + n); }
    for (let i = 0; i < n; i++) index.push(2 * n + i, 3 * n, 2 * n + (i + 1) % n);
    g.setAttribute('position', new THREE.Float32BufferAttribute(at, 3)); g.setIndex(index);
    g.setAttribute('post', new THREE.InstancedBufferAttribute(new Float32Array(POST_MAX * 4), 4).setUsage(THREE.DynamicDrawUsage));
    g.setAttribute('striped', new THREE.InstancedBufferAttribute(new Float32Array(POST_MAX), 1).setUsage(THREE.DynamicDrawUsage));
    this.posts = new THREE.Mesh(g, this.material(POST_VERTEX, POST, ['uFocal', 'uHair', 'uRed', 'uBand', 'uGrey'], { depthTest: true, depthWrite: true, side: THREE.FrontSide }));
    this.posts.frustumCulled = false; this.posts.renderOrder = 500; this.scene.add(this.posts);
  }
  drawPosts(posts, pal) {
    const g = this.posts.geometry, n = Math.min(posts.length, POST_MAX);
    for (let i = 0; i < n; i++) {        // far ones first
      const p = posts[i];
      g.attributes.post.setXYZW(i, p.y, p.height, p.x, p.alpha); g.attributes.striped.setX(i, p.striped ? 1 : 0);
      this.patch(p.y, p.x, 0, 0.02, 0.02, [0, 0, 0], pal.scene.post.shadow * p.alpha * M.farFade(p.x) ** 0.6, 0.02, 0.26);
    }
    g.instanceCount = n; this.posts.visible = n > 0;
    g.attributes.post.needsUpdate = g.attributes.striped.needsUpdate = true;
  }

  // --- on the road ---
  /** A strip along the road between two offsets from the middle of our lane: d0, d1 and `strength` at station k of S (SteadyLines.stations).
   * whole: only where all of it is there. */
  band(sheet, S, kind, strength, d0, d1, v0 = 0, v1 = 0, whole = false) {
    const { m, x, y, s, c } = S;
    for (let k = 0, last = 0; k < m; k++) {
      const a = d0(k), b = d1(k), w = strength(k);
      sheet.push(y[k] + c[k] * a, x[k] - s[k] * a, v0, kind, w); sheet.push(y[k] + c[k] * b, x[k] - s[k] * b, v1, kind, w);
      if (k && (whole ? w > 0 && last > 0 : w > 0 || last > 0)) sheet.join();
      last = w;
    }
  }
  /** The ground, with the soft band where it ends. roads: [{ lines, w, S }], those there are, the one there is most of first. Where another
   * road meets ours it is one ground from kerb to kerb and round the corners, and the bands go along outside. */
  drawGround(view, roads) {
    const sides = view.road?.sides || [], meets = sides.length > 0 || roads.some(({ lines }) => !lines.whole), { inside } = this, floor = meets ? this.floor : this.area, rim = meets ? this.rim : this.area;
    const ours = Math.min(1, roads.reduce((sum, { w }) => sum + w, 0));
    const beside = (sheet, kind, strength, one, d0, other, d1, v0 = 0, v1 = 0, part = one.part, joined = false) => {
      for (let k = 0; k < one.m; k++) {
        one.beside(k, d0, (f, x) => sheet.push(x, f, v0, kind, strength * part[k])); other.beside(k, d1, (f, x) => sheet.push(x, f, v1, kind, strength * part[k]));
        if (k || joined) sheet.join();
      }
    };
    const ground = (sheet, strength, near, far, d) => {      // from a little on our road
      mouth(near, far, (f, x) => sheet.push(x, f, 0, 0, strength));
      sheet.push(near.y[0], near.x[0], 0, 0, strength); sheet.push(far.y[0], far.x[0], 0, 0, strength); sheet.join();
      beside(sheet, 0, strength, near, d, far, d, 0, 0, near.part, true);
    };
    roads.forEach(({ w, S }, i) => {
      const [left, right] = S.rims, all = meets && !i ? ours : w;       // (one ground is painted once: what lies there first)
      this.band(floor, S, 0, (k) => all * S.road[k], (k) => -left.out[k], (k) => right.out[k]);
      if (meets) this.band(inside, S, 0, (k) => (w * S.road[k] > 0.5 ? 1 : 0), (k) => M.EDGE_OUT_M * left.shut[k] - left.out[k], (k) => right.out[k] - M.EDGE_OUT_M * right.shut[k], 0, 0, true);
    });
    for (const { near, far, inner, alpha } of sides) {
      ground(floor, alpha, near, far, M.EDGE_OUT_M);
      if (alpha > 0.5) ground(inside, 1, near, far, 0);
      if (inner && ours < 1) for (const sheet of alpha > 0.5 ? [floor, inside] : [floor]) {
        const v = sheet.v, w = alpha * (1 - ours);
        for (const [f, x] of [[near.x[0], near.y[0]], [inner[0], inner[1]], [inner[2], inner[3]], [far.x[0], far.y[0]]]) sheet.push(x, f, 0, 0, w);
        sheet.corner(v, v + 1, v + 2); sheet.corner(v, v + 2, v + 3);
      }
    }
    for (const { lines, w, S } of roads) for (const [i, { side, dist, out, shut, glow, free, most, open }] of S.rims.entries()) {
      if (open >= 0.01) this.band(floor, S, 1, (k) => w * S.road[k] * (1 - shut[k]), (k) => side * out[k], (k) => side * (out[k] + M.OPEN_SIDE_M), 0, 1);
      if (most >= 0.01) this.band(rim, S, 2, (k) => w * glow[k], (k) => side * (dist[k] + EDGE_IN_M), (k) => side * (dist[k] + EDGE_OUT_M), EDGE_IN_M, EDGE_OUT_M);
      for (const o of lines.tracks) {      // the last line is all there is of its end
        const part = (o.place > 0.5 ? 1 : 0) === i ? o.edge * o.alpha * w * (1 - lines.rims[i].show) : 0, at = lines.offset(o.place);
        if (part >= 0.01 && o.looks.some(({ ends }) => ends)) {
          const own = Array.from(S.mark, (mark) => lines.lies(o, mark)), to = (d) => (k) => lines.offset(own[k][0]) + side * d;
          this.band(rim, S, 2, (k) => part * free[k] * own[k][1], to(EDGE_IN_M), to(EDGE_OUT_M), EDGE_IN_M, EDGE_OUT_M);
        } else if (part >= 0.01) this.band(rim, S, 2, (k) => part * free[k], () => at + side * EDGE_IN_M, () => at + side * EDGE_OUT_M, EDGE_IN_M, EDGE_OUT_M);
      }
    }
    for (const [curve, strength, part] of this.corners(view, roads)) beside(rim, 2, strength, curve, EDGE_IN_M, curve, EDGE_OUT_M, EDGE_IN_M, EDGE_OUT_M, part);
  }
  /** The kerbs that are not beside our own road: [curve (pretty_sides.js), strength, how much of it at each of its points], ... */
  corners(view, roads) {
    const wall = view.road?.wall, all = (view.road?.sides || []).flatMap(({ near, far, alpha }) => [near, far].map((o) => {
      const met = o === far ? Math.max(o.met, wall?.show || 0) : o.met;
      if (met >= 0.999) return [o, alpha, o.part];
      const part = o.part.slice(0, o.m), head = new Float64Array(o.m), to = softly(o, met, head);
      for (let k = 0; k <= to; k++) part[k] *= head[k];
      return [o, alpha, part];
    }));
    for (const { lines, w } of roads) { const cross = lines.crossKerb(); if (cross) all.push([cross, w * lines.end.w, cross.part]); }
    if (wall) all.push([wall.curve, wall.alpha, wall.curve.part]);
    return all;
  }
  /** A painted line through m places (x, y, s, c: ahead, to the right, sin and cos of the way it runs), off(k) metres to the right of them;
   * part(k): how much of it is there; way: metres along the road where it is dashed; smear: how far it may be drawn out sideways. */
  line(sheet, { m, x, y, s, c }, off, half, [r, g, b, a], part, way = null, smear = SMEAR_MOST_M) {
    const { v, w } = this.flow, dashed = way ? 1 : 0, red = r / 255, green = g / 255, blue = b / 255;
    for (let k = 0, last = 0, alpha = 0, next = m ? a * part(0) : 0; k < m; k++, last = alpha) {
      alpha = next; next = k + 1 < m ? a * part(k + 1) : 0;
      if (!(alpha > 0 || last > 0 || next > 0)) continue;      // nothing of it on either side of here
      const d = off(k), px = x[k] - s[k] * d, py = y[k] + c[k] * d, run = way ? way[k] : 0;
      const aside = Math.min(smear, Math.abs(s[k] * (v + w * py) + c[k] * w * px) * SHUTTER_S);       // how far it goes across its own way while the shutter is open
      sheet.push(py, px, c[k], -s[k], -1, half, red, green, blue, alpha, run, dashed, aside); sheet.push(py, px, c[k], -s[k], 1, half, red, green, blue, alpha, run, dashed, aside);
      if (k && (alpha > 0 || last > 0)) sheet.join();
    }
  }
  /** What is painted along the road, the kerbs beside it (a thin line, much fainter), and a car in the blind spot: the line between our lane and its own. */
  drawLines(view, roads, look, warn) {
    const { lines: sheet } = this, white = look.line.white, zero = () => 0;
    const kerb = (S, off, part, smear) => { for (const [half, share] of KERB) this.line(sheet, S, off, half, look.kerb, (k) => share * part(k), null, smear); };
    for (const { w, S } of roads) for (const { side, dist, glow, most } of S.rims) if (most >= 0.01) kerb(S, (k) => side * dist[k], (k) => w * glow[k]);
    for (const [curve, strength, part] of this.corners(view, roads)) kerb(curve, zero, (k) => strength * part[k], KERB_SMEAR_MOST_M);
    for (const { lines, w, S } of roads) for (const { off, color, alpha, dashed, ends } of lines.paints()) {
      if (!(alpha * w > 0.004)) continue;
      const own = ends && alongEnds(S, off, ends, lines.width);       // (one that begins, ends or runs aside)
      this.line(sheet, own || S, own ? zero : () => off, WIDTH[dashed ? 'dashed' : 'solid'] / 2, look.line[color] || white, own ? (k) => alpha * w * S.lines[k] * ends.part(S.mark[k], S.soft) : (k) => alpha * w * S.lines[k], dashed ? S.way : null, own ? BEND_SMEAR_MOST_M : SMEAR_MOST_M);
    }
    for (const { middle, line, alpha } of view.road?.sides || []) if (line >= 0.01) this.line(sheet, middle, zero, WIDTH.solid / 2, look.line.yellow, (k) => alpha * line * middle.part[k]);
    for (const { lines, w, S } of roads) for (const { off, strength } of warnLines(view.bsm, lines, w)) this.line(sheet, S, () => off, WIDTH.solid / 2, [warn[0], warn[1], warn[2], 1], (k) => strength * S.road[k] * warnAt(S.x[k]));
  }
  /** Crosswalks, arrows, stop lines: their near and far edges as the shutter leaves them. grain(x): metres to a pixel x metres ahead. */
  drawMarks(marks, look, grain) {
    const S = this.marks, swept = edgeSoft(this.flow.v);
    for (const m of marks) {
      const pts = m.pts, n = pts.length >> 1, [r, g, b, a] = (look.mark[m.color] || look.mark.white).map((c, i) => (i < 3 ? c / 255 : c * m.alpha));
      const soft = m.kind === 'hatch' ? HATCH_SOFT_M : swept;      // stripe after stripe would run into one, and its rim fall into pieces
      if (n <= MANY) {
        sweep(pts, Math.hypot(soft, 1.5 * grain((m.x0 + m.x1) / 2)), (x0, x1, y0, y1, w0, w1, first) => { S.push(y0, x0, r, g, b, a * w0); S.push(y1, x1, r, g, b, a * w1); if (!first) S.join(); });
        continue;
      }
      const from = S.v;
      let faces = this.cut.get(pts);
      if (!faces) this.cut.set(pts, faces = cutUp(pts));
      for (let i = 0; i < n; i++) S.push(pts[2 * i + 1], pts[2 * i], r, g, b, a);
      for (const [p, q, t] of faces) S.corner(from + p, from + q, from + t);
    }
  }
  drawPath(view, vp, pal) {
    const U = this.uniforms, near = NOSE_M - 1, end = view.pathEnd ?? M.PATH_FAR_M, look = pal.scene;
    if (!(view.pathOpacity > 0) || view.path.length < 2 || end - near < 1) return;
    set3(U.uPath, look.path); set3(U.uPathFar, look.pathFar);
    if (pal.chevron) set4(U.uChevron, pal.chevron); else U.uChevron.value.w = 0;
    const stop = pathStop(view); U.uStop.value.set(stop ? stop.x : 1000, stop ? stop.w : 0);
    U.uWay.value.set(near, end, view.pathOpacity, ((view.now || 0) * CHEVRON_MPS) % CHEVRON_STEP_M);
    this.line(this.path, rounded(view.path, near, end), () => 0, PATH_HALF_M, [0, 0, 0, 1], () => 1);
  }
  drawBeam(ego, color) {
    const lamps = ego ? ego.lamps : 2, on = !!color && lamps >= 2, U = this.uniforms;
    this.beam.mesh.visible = on;
    if (!on) return;
    const [reach, strength] = lamps >= 3 ? HIGH_BEAM : LOW_BEAM, own = this.own(ego), x = (own ? M.REAR_M + own.length * CAR_SCALE : NOSE_M) - 0.3, y = 0.66 * CAR_SCALE, half = y + reach * 0.45;       // from its lamps on
    U.uField.value.set(reach, strength, x, y); set3(U.uLight, color);
    this.beam.place(-half, x, half, x + reach + 0.2);
  }

  // --- a frame ---
  /** w, h: CSS pixels. */
  resize(w, h, dpr) { this.renderer.setSize(Math.max(1, Math.round(w * dpr)), Math.max(1, Math.round(h * dpr)), false); }
  /** sight: ffsd_camera.js Sight, for the flat drawing's camera vp; scale: the screen's pixels to one of its; card: the next turn's, { x, y, w, h, show, low: down to
   * where there are words at the left }.
   * Returns false when nothing was drawn. */
  draw({ view, pal, ego, sight, vp, scale, card = null }) {
    if (this.lost) return false;
    const U = this.uniforms, look = pal.scene, { width, height } = this.renderer.domElement, road = view.road;
    const { view: seen, projection } = sight.matrices(), ox = (width - vp.w * scale) / 2;
    this.camera.projectionMatrix.fromArray(projection); this.camera.projectionMatrixInverse.copy(this.camera.projectionMatrix).invert();
    this.camera.matrixWorldInverse.fromArray(seen); this.camera.matrixWorld.copy(this.camera.matrixWorldInverse).invert();
    U.uSide.value.set(vp.left * scale + ox, vp.right * scale + ox, Math.max(1, vp.fade * scale)); U.uScreen.value.set(width, height);
    const q = vp.quiet, up = (y) => height - y * scale;        // the screen's pixels are counted from below
    U.uHush.value = hushed(sight); U.uQuiet.value.set(q.x * scale + ox, up(Math.min(q.y, card?.low ?? q.y)), q.soft * scale); U.uTop.value.set(up(q.top), up(q.from));
    U.uCardShow.value = card?.show || 0; if (card?.show) U.uCard.value.set(card.x * scale + ox, (card.x + card.w) * scale + ox, up(card.y + card.h), up(card.y));
    U.uFocal.value = sight.focal * scale; U.uHair.value = LEAST * Math.max(0.6, 0.9 * vp.scale * scale);
    set3(U.uFar, pal.bg0); set3(U.uNear, pal.bg1); U.uGround.value.set(50, 150, EGO_MIDDLE_M);
    set4(U.uRoad, look.road); set4(U.uEdge, look.edge); U.uRise.value.fromArray(EDGE_RISE[pal.dark ? 'dark' : 'light']);
    set3(U.uRed, look.post.red); set3(U.uBand, look.post.band); set3(U.uGrey, look.post.grey);
    for (const sheet of this.sheets) sheet.begin();
    // one road, or the one that goes and the one that comes
    const speed = view.speed || 0, soft = edgeSoft(speed); this.flow = { v: speed, w: view.turning || 0 }; U.uSoft.value = dashSoft(speed);
    const roads = (view.roads || []).filter(({ w }) => w > 0.004).sort((a, b) => b.w - a.w).map(({ lines, w }) => ({ lines, w, S: lines.stations(soft) }));
    this.drawGround(view, roads);
    this.drawLines(view, roads, look, pal.red);
    if (road) this.drawMarks(road.marks, look, (x) => { const p = sight.at(0, x), q = sight.at(0, x + 1); return p.seen && q.seen ? Math.min(3, 1 / (scale * Math.max(0.01, Math.hypot(q.x - p.x, q.y - p.y)))) : 0; });
    this.drawPath(view, vp, pal);
    this.drawBeam(ego, look.beam);
    this.drawCars(view, pal, sight, vp);
    this.drawEgo(view, pal, ego, sight);
    this.drawPosts(road?.posts || [], pal);
    for (const sheet of this.sheets) sheet.end();
    this.through.visible = this.marks.mesh.visible && this.path.mesh.visible;
    this.clear ||= new THREE.Color();
    this.renderer.setClearColor(this.clear.setRGB(pal.bg0[0] / 255, pal.bg0[1] / 255, pal.bg0[2] / 255, THREE.SRGBColorSpace), 1);
    this.renderer.render(this.scene, this.camera);
    if (!this.checked) {
      this.checked = true;
      if (this.renderer.info.programs?.some((p) => p.diagnostics && !p.diagnostics.runnable)) throw new Error('shaders do not work here');
    }
    return true;
  }
  dispose() {
    for (const [name, on] of this.listens) this.canvas.removeEventListener(name, on);
    this.lost = true;
    for (const one of Object.values(this.meshes)) for (const part of [one.geometry, one.over, one.skin, one.glow, ...one.wheels.map((wheel) => wheel.geometry)]) part?.dispose();
    this.scene.traverse((o) => { o.geometry?.dispose?.(); o.material?.dispose?.(); });
    this.renderer.dispose(); this.renderer.forceContextLoss();
  }
}

/** An outline [x, y, ...] as triangles of its corners. */
export function cutUp(pts) {
  const n = pts.length >> 1, cross = (i) => { const a = 2 * ((i + n - 1) % n), b = 2 * i, c = 2 * ((i + 1) % n); return (pts[b] - pts[a]) * (pts[c + 1] - pts[b + 1]) - (pts[b + 1] - pts[a + 1]) * (pts[c] - pts[b]); };
  let left = 0, right = 0;
  for (let i = 0; i < n; i++) if (cross(i) > 0) left++; else right++;
  if (n <= 4 && (!left || !right)) return Array.from({ length: n - 2 }, (_, i) => [0, i + 1, i + 2]);
  return THREE.ShapeUtils.triangulateShape(Array.from({ length: n }, (_, i) => new THREE.Vector2(pts[2 * i], pts[2 * i + 1])), []);
}
