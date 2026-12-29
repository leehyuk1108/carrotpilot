// FFSD mode: the road over the whole screen and quiet type on it. Where everything goes, and its colours; the road, the cars and
// the parts are pretty mode's (pretty_model.js, pretty_view.js), what it is told is in ffsd_data.js.
import { DARK, EGO_DEPTH, EYE_M, LIGHT, PATH_NEAR_M, lateralAt, projectDepth, sceneDepth, sceneViewport } from './pretty_model.js';
import { FFSD_SHAPE } from './ffsd_look.js';

const rgb = (hex, a = 1) => [(hex >> 16) & 255, (hex >> 8) & 255, hex & 255, a];
export const FFSD_DARK = Object.freeze({
  ...DARK, bg0: rgb(0x040506), bg1: rgb(0x050607), fg: rgb(0xF4F5F6), fg2: rgb(0x9B9FA6), fg3: rgb(0x5C6067),
  accent: rgb(0x3B86FF), accentSoft: rgb(0x7FB0FF), line: rgb(0xFFFFFF, 0.13), pill: rgb(0x040506, 0.8), alertBg: rgb(0x18191C, 0.96),
  panel: rgb(0x18191C, 0.9), hint: rgb(0xFFFFFF, 0.055), chevron: null,
  // the road is as black as what is around it; its paint is duller than white words; where it ends there is a thin brown line
  scene: Object.freeze({ ...DARK.scene, road: rgb(0x080809), edge: rgb(0x3E3428, 0.37), kerb: rgb(0x3C3630),
    line: { white: rgb(0xD6CABA), yellow: rgb(0xE0A416), blue: rgb(0x468CFF) }, mark: { white: rgb(0xD6CABA), yellow: rgb(0xE0A416), blue: rgb(0x468CFF) },
    path: rgb(0x1296FF), pathFar: rgb(0x0876FA), car: [202, 184, 162, 0], lead: [214, 197, 175, 0] }),
});
export const FFSD_LIGHT = Object.freeze({
  ...LIGHT, bg0: rgb(0xF0F1F2), bg1: rgb(0xDEDEDC), fg: rgb(0x22262B), fg2: rgb(0x676D75), fg3: rgb(0xA2A7AE),
  accent: rgb(0x1B72E8), accentSoft: rgb(0x7FB0FF), line: rgb(0x14181E, 0.13), pill: rgb(0xF6F7F8, 0.86), alertBg: rgb(0xFBFBFC, 0.97),
  panel: rgb(0xE9EBED, 0.94), hint: rgb(0xFFFFFF, 0.5), chevron: rgb(0xFFFFFF, 0.34),
  // the road is the lightest, what is outside of it a shade darker, and between them a band darker still
  scene: Object.freeze({ ...LIGHT.scene, road: rgb(0xFAFAFA), edge: rgb(0xCCCCCA), kerb: rgb(0xCCCCCA, 0.6), path: rgb(0x2C9BE8), pathFar: rgb(0x3BA4EC) }),
});
export const ffsdPalette = (dark) => (dark ? FFSD_DARK : FFSD_LIGHT);

/** The camera over the whole picture: the horizon and our rear wheels at these shares of its height, the wheels always above `low`.
 * lens: the 3D road's, `eye` metres up and `back` metres behind our rear bumper, looking down by `tilt` degrees. The flat drawing's
 * stands 13.2 m behind and looks level, `flat` metres up: the higher it is, the smaller our car, and the more of the road under its
 * nose shows (pathNear). The road melts away toward both sides. */
export function ffsdScene(W, H, { horizon, wheels, low = Infinity, eye = 10, back = 16, tilt = 23, flat = EYE_M, reach = Infinity, fade = 0.4 }) {
  const hud = sceneViewport(0, 0, 445, 480, 112), top = horizon * H, high = Math.max(20, Math.min(wheels * H, low) - top), down = tilt * Math.PI / 180;
  const focal = high / (Math.tan(down) + Math.tan(Math.atan2(eye, back) - down)), lens = { eye, back, tilt: down, focal, cy: top + focal * Math.tan(down) };
  const k = high / flat;                       // px a metre at our rear, in the flat drawing
  const scale = k * EGO_DEPTH / hud.focal * hud.scale, cx = W / 2, half = Math.min(W / 2, reach * k);
  return { x: 0, y: 0, w: W, h: H, cx, horizon: top, low, focal: k * EGO_DEPTH, camH: flat, lens, pathNear: PATH_NEAR_M - (flat - EYE_M) * 2, scale,
    left: cx - half, right: cx + half, fade: half * fade };
}

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
export const FFSD_CARD = { h: 84, gap: 8, r: 10 };
/** The left column's lines, from its top: the gears, the speed (size), its unit, what openpilot does, what it holds, then a sign of
 * radius r and the lamps. turn: the next turn's box beside the speed. */
const COLUMN = Object.freeze({
  land: Object.freeze({ size: 88, gears: 13, unit: 13, state: 15, set: 13, r: 23, digits: 18, gap: 24, turn: { dy: 26, h: 58, value: 21, road: 13.5, most: 190 } }),
  port: Object.freeze({ size: 76, gears: 13, unit: 13, state: 15, set: 13, r: 23, digits: 18, gap: 14, turn: { dy: 27, h: 58, value: 21, road: 13.5, most: 110 } }),
  small: Object.freeze({ size: 54, gears: 12, unit: 11, state: 13, set: 0, r: 17, digits: 14, gap: 14, turn: { dy: 20, h: 48, value: 18, road: 12, most: 120 } }),
});
/** Everything's place. Lengths are design pixels; W x H is the design's size, `scale` CSS pixels to one of them. land: a wide or
 * squarish screen; port: an upright one; small: a slot of the page, with the speed, the state and the next turn only. insets: what
 * the device keeps free (rounded corners, the camera, the home bar), in CSS pixels. */
export function ffsdLayout(w, h, { cards = 0, insets = {} } = {}) {
  w = Math.max(1, w); h = Math.max(1, h);
  const aspect = w / h, upright = aspect < 0.8, small = h < 300 || (upright ? h < 640 || w < 300 : w < 600);
  const kind = small ? 'small' : upright ? 'port' : 'land', C = COLUMN[kind];
  // as large as drawn on a phone or larger: words never shrink to fit a design made for a bigger screen
  const H = small ? Math.max(h, 320 / aspect, 190) : upright ? Math.max(390 / aspect, 780) : clamp(h, Math.max(430, 760 / aspect), Math.max(540, 880 / aspect));
  const W = H * aspect, scale = h / H, side = (name, own) => { const at = Math.max(0, Number(insets[name]) || 0) / scale; return at > 0 ? Math.max(own, at + 8) : own; };
  const m = small ? 14 : upright ? 20 : 28, left = side('left', m), right = W - side('right', m), top = side('top', small ? 12 : upright ? 18 : 24);
  const floor = H - side('bottom', small ? 10 : 16), { h: ch, gap } = FFSD_CARD, row = small ? 60 : ch;
  const L = { kind, small, W, H, scale, ui: small ? 0.7 : upright ? 0.8 : 0.85, left, right, top, column: C };
  // the road does not move when a card comes or goes: it leaves room for all of them
  const rows = small ? 0 : upright ? 2 : 1, free = floor - rows * ch - Math.max(0, rows - 1) * gap;
  L.scene = ffsdScene(W, H, { low: small ? floor - row - 4 : free - 36, ...(upright ? { horizon: 0.28, wheels: 0.68, eye: 7.5, back: 13.2, fade: 0.14 } : { horizon: 0.18, wheels: small ? 0.74 : 0.64, flat: 9, reach: 28, fade: 0.14 }) });
  // the cards: side by side in the middle, or one over the other
  const n = small ? 0 : Math.min(2, cards);
  if (upright) {
    const x = Math.max(16, side('left', 16)), cw = W - x - Math.max(16, side('right', 16));
    L.cards = Array.from({ length: n }, (_, i) => ({ x, y: floor - ch - (n - 1 - i) * (ch + gap), w: cw, h: ch }));
  } else {
    const cw = clamp((right - left - gap) / 2, 220, 330), x = W / 2 - (n * cw + (n - 1) * gap) / 2;
    L.cards = Array.from({ length: n }, (_, i) => ({ x: x + i * (cw + gap), y: floor - ch, w: cw, h: ch }));
  }
  L.info = { y: L.cards.length ? L.cards[0].y : floor };   // what is written on the road stays above this
  L.scene.floor = L.info.y;
  // seen from above the road would run under the words at the top left and out of the picture's top: it melts away there
  L.scene.quiet = { x: left + C.size * 1.5, y: top + C.size * 2.75, soft: C.size * 0.6, top: upright ? H * 0.1 : 0, from: upright ? H * 0.2 : H * 0.09 };
  L.alert = { cx: W / 2, top: floor - row, below: H - floor, over: H * 0.14 };                // an alert takes the cards' place, never the road's; in reverse it is over the car
  // the map melts into the background on all sides; upright it hangs under the next turn, over the road's far end
  const mw = W * (upright ? 0.42 : aspect <= 1.3 ? 0.3 : 0.26), mx = W - mw - Math.max(0, Number(insets.right) || 0) / scale, my = top + (upright ? 90 : 20);
  const mh = upright ? Math.min(L.scene.horizon + 34 - my, mw * 1.25) : H * 0.55;
  L.map = small || mh < 70 ? null : { x: mx, y: my, w: mw, h: mh };
  return L;
}

/** By day: chevrons on the path, pointing and drifting forward. [[[x, y] x 6]]. phase: metres they have moved. */
export const CHEVRON_STEP_M = 4.2;
export function pathChevrons(vp, path, end, phase) {
  const out = [], half = FFSD_SHAPE.light.path * 0.86, tip = 1.5, thick = 0.95;
  if (!path || path.length < 2) return out;
  const at = (x, off) => projectDepth(vp, lateralAt(path, Math.max(0, x)) + off, sceneDepth(x));
  for (let x = Math.max(0, vp.pathNear ?? PATH_NEAR_M) + (((phase % CHEVRON_STEP_M) + CHEVRON_STEP_M) % CHEVRON_STEP_M); x + tip + thick < end; x += CHEVRON_STEP_M) {
    out.push([at(x, -half), at(x + tip, 0), at(x, half), at(x + thick, half), at(x + tip + thick, 0), at(x + thick, -half)]);
  }
  return out;
}
