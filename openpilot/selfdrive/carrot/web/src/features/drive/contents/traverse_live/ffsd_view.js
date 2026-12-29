// FFSD mode: pretty mode's road, cars, light, alerts and feeds, with the road over the whole screen and quiet type on it.
// Places and colours are in ffsd_layout.js, the words and what only this mode shows in ffsd_data.js.
import * as M from './pretty_model.js';
import { PrettyRenderer, SIGNAL_MAX_PX, SIGNAL_MIN_PX, SIGNAL_UP_M, SIGNAL_W_M, createPrettyView } from './pretty_view.js';
import { LINE_NEAR_M } from './pretty_marks.js';
import { WARN_FROM_M, WARN_TO_M, warnAt, warnLines } from './ffsd_bsm.js';
import { PATH_ENDS_M, pathLeft, pathStop } from './pretty_sides.js';
import { FFSD_CARD, ffsdLayout, ffsdPalette, pathChevrons } from './ffsd_layout.js';
import { ffsdFeeds, ffsdWords, stateWord, timeParts, turnWord } from './ffsd_data.js';
import { Camera, HAND, bendAhead, curveAhead, junctionAhead, roadWidth } from './ffsd_camera.js';
import { followFingers } from './ffsd_touch.js';
import { rounded } from './ffsd_lines.js';
import { FfsdMotion } from './ffsd_motion.js';
import { CAR_SCALE, EGO_LENGTH_M, FFSD_SHAPE, KIND_SCALE } from './ffsd_look.js';

const CHEVRON_MPS = 3.2;             // how fast they drift forward
const WAY_SPAN_M = 700;              // how much of the way ahead the line shows from top to bottom
const TRAFFIC = { slow: [255, 181, 71, 1], jam: [240, 68, 56, 1] };
const TRIP_SHOWN_M = 100;
const plainWords = ffsdWords(null);
// an alert: its title (a critical one's), least, what is under it; between the sign and the title, the title and the detail; the ground under it goes so far beyond the text and up
const ALERT = Object.freeze({ size: 28, critical: 33, least: 20, detail: 19, gap: 11, under: 7, beyond: 110, tall: 62 });
const ALERT_SHADE = Object.freeze({      // the critical one's: [beyond, tall, [[where, colour, how much]]]
  red: [230, 100, [[0, [40, 8, 13], 0.95], [0.32, [50, 10, 15], 0.86], [0.55, [66, 12, 18], 0.54], [0.78, [84, 15, 21], 0.18], [1, [96, 16, 23], 0]]],
  pink: [230, 100, [[0, [255, 226, 226], 0.96], [0.32, [255, 219, 219], 0.88], [0.55, [255, 208, 208], 0.56], [0.78, [255, 196, 196], 0.2], [1, [255, 190, 190], 0]]],
});
const BESIDE_S = 0.3, CORNER_S = 0.2, CARD_S = 0.3;  // the distance over to another side of the car ahead; the clock out of the buttons' way and back; the road away from under the next turn's card

export class FfsdRenderer extends PrettyRenderer {
  constructor(canvas, options) { super(canvas, options); this.road3d = null; this.camera = new Camera(); this.sight = null; }
  resize(w, h, dpr) { super.resize(w, h, dpr); try { this.road3d?.resize(w, h, dpr); } catch (error) { this.no3d?.(error); } }
  get shape() { return FFSD_SHAPE[this.dark === false ? 'light' : 'dark']; }
  place() { return ffsdLayout(this.cssW, this.cssH, { cards: this.cards || 0, insets: this.insets }); }
  draw(view, data, pal) {
    this.speed = view.speed || 0;
    const g = M.guidanceVisible(data.guidance) ? data.guidance : null, way = !!g && (g.goalTime > 0 || g.goalDistance > 0);
    const drive = way || data.trip?.distance >= TRIP_SHOWN_M, cards = (data.music ? 1 : 0) + (drive ? 1 : 0);
    if (this.cards !== cards) { this.cards = cards; this.layout = this.place(); }
    const ctx = this.ctx, L = this.layout, alert = !!view.alert && view.alertOpacity > 0.3;
    this.dark = pal.dark; for (const { lines } of view.roads || []) lines.shape = this.shape;
    this.say = data.say || plainWords; this.before = this.boxes || {}; this.boxes = {};     // boxes: what was drawn where
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.globalAlpha = 1; ctx.globalCompositeOperation = 'source-over';
    if (this.drawRoad3d(view, data, pal)) {      // the road on its own canvas under this one; here only what is written over it
      ctx.clearRect(0, 0, this.canvas.width, this.canvas.height);
      this.base(ctx);
      if (view.road?.signal) this.drawTrafficLight(view.road.signal, pal);
    } else {
      ctx.fillStyle = M.css(pal.bg0); ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);
      this.base(ctx);
      this.drawGround(pal);
      this.drawScene(view, pal, data.ego);
      this.drawCars(view, pal, data.ego);
    }
    this.drawSignals(view, pal);
    this.drawLeadLabel(view, pal);
    this.drawBsmLabels(view, data, pal);
    if (view.road?.strip && !(alert && this.stripBox().low > L.alert.top)) this.boxes.strip = this.drawLaneStrip(view.road.strip, data.laneText, pal);
    const map = L.map && (data.map || data.route) ? L.map : null;
    if (map) this.drawWay(map, data, pal);
    const beside = this.drawInstruments(data, map, pal);
    this.drawClock(data, pal, view.now);
    if (g) this.drawTurn(beside, g, map, pal);
    const slots = alert ? [] : L.cards.slice();   // an alert takes the cards' place
    if (data.music && slots.length) this.drawPlaying(slots.shift(), data.music, pal);
    if (drive && slots.length) this.drawDrive(slots.shift(), data, way ? g : null, pal);
    this.chipBottom = -99;
    this.withUi(() => this.drawAlert(view, pal, data.gear === 'R'));
  }
  /** Without a box under our car, in the cards' place, so that it hides nothing of the road ahead, as on the external HUD (cluster_layout3_draw.py
   * _l3_alert_bare). A critical one is larger, on a red glow. In reverse, with the road behind us there, it stands over the car. */
  drawAlert(view, pal, reverse = false) {
    const { alert, alertOpacity: a } = view, { p, layout: L } = this;
    if (!alert || !(a > 0)) return;
    const [first, second] = [alert.text1, alert.text2].map((text) => String(text || '')), status = Math.max(0, Math.min(2, alert.status || 0)), critical = status >= 2;
    let size = critical ? ALERT.critical : ALERT.size;
    const tone = [pal.accent, pal.warn, pal.red][status], most = Math.min(700, L.W - 60) - ALERT.gap - size, fit = (text, px, weight) => p.ellipsize(text, px, weight, most);
    while (size > ALERT.least && p.measure(first || second, size, 'semibold') > most) size -= 1;
    const title = fit(first || second, size, 'semibold'), detail = first && second ? fit(second, ALERT.detail, 'regular') : '';
    const icon = size * 0.94, wide = icon + ALERT.gap + p.measure(title, size, 'semibold'), half = Math.max(wide, detail ? p.measure(detail, ALERT.detail, 'regular') : 0) / 2;
    const high = size + (detail ? ALERT.under + ALERT.detail : 0), row = L.H - L.alert.top - (L.alert.below || 0), cx = L.alert.cx;
    const top = (reverse ? L.alert.over : L.alert.top + Math.max(0, row - high) / 2) + 10 * (1 - a), cy = top + size / 2, under = top + size + ALERT.under + ALERT.detail / 2, middle = top + high / 2;
    const [beyond, tall, shade] = critical ? ALERT_SHADE[pal.dark ? 'red' : 'pink'] : [ALERT.beyond, ALERT.tall, [[0, 0.95], [0.6, 0.86], [1, 0]].map(([at, much]) => [at, pal.bg0, much])];
    p.ellipseShade(cx, middle, half + beyond, tall, shade.map(([at, color, much]) => [at, M.css([...color.slice(0, 3), 1], much * a)]));
    const x = cx - wide / 2;
    p.circle(x + icon / 2, cy, icon / 2, [...tone.slice(0, 3), a]);
    p.text(status ? '!' : 'i', x + icon / 2, cy, icon * 0.66, pal.alertIconText, 'bold', 'center', 0, a);
    p.text(title, x + icon + ALERT.gap, cy, size, pal.fg, 'semibold', 'left', 0, a);
    if (detail) p.text(detail, cx, under, ALERT.detail, pal.fg2, 'regular', 'center', 0, a);
  }

  /** Where the road is flat too a dash is whole only in its middle and thins out toward both ends (ffsd_blur.js). */
  drawLines(lines, paint, colors, strength) {
    const ctx = this.lctx, vp = this.layout.scene, { fade } = this.shape, { px, py, ph } = lines;
    for (const o of lines.paints()) {
      const color = colors[o.color] || colors.white, part = o.alpha * strength;
      if (part < 0.01) continue;
      lines.brush(vp, o, this.speed, (m) => {
        const { pa } = lines, y0 = py[0], y1 = Math.min(py[m - 1], y0 - 0.5), g = ctx.createLinearGradient(0, y0, 0, y1);
        for (let k = 0, at = 0, was = -1; k < m; k++) {
          const a = pa[k] * part * fade(vp.focal * vp.camH / Math.max(0.1, py[k] - vp.horizon) - M.Z_NEAR); at = Math.max(at, Math.min(1, (y0 - py[k]) / (y0 - y1)));
          if (k === 0 || k === m - 1 || Math.abs(a - was) > 0.01) { g.addColorStop(at, M.css(color, a)); was = a; }
        }
        ctx.fillStyle = g; ctx.beginPath(); ctx.moveTo(px[0] - ph[0], py[0]);
        for (let k = 1; k < m; k++) ctx.lineTo(px[k] - ph[k], py[k]);
        for (let k = m - 1; k >= 0; k--) ctx.lineTo(px[k] + ph[k], py[k]);
        ctx.closePath(); ctx.fill();
      });
    }
  }

  // --- blind spot: no red ground, our lane's line takes the colour (ffsd_bsm.js); on the 3D road ffsd_road3d.js does the same
  drawBsm() {}
  drawBsmLines(vp, view, plain, told, pal) {
    const lines = view.road?.lines, list = told > 0 ? warnLines(view.bsm, lines, told) : [];
    if (!list.length) return;
    const ctx = this.lctx, { width: { solid } } = this.shape, y = (f) => M.project(vp, 0, f)[1], y0 = y(WARN_FROM_M), y1 = y(WARN_TO_M), g = ctx.createLinearGradient(0, y0, 0, y1);
    for (let f = WARN_FROM_M; f <= WARN_TO_M; f++) g.addColorStop(Math.max(0, Math.min(1, (y(f) - y0) / (y1 - y0))), M.css([...pal.red.slice(0, 3), 1], warnAt(f)));
    ctx.fillStyle = g;
    for (const { off, strength } of list) { ctx.beginPath(); lines.strokeRun(ctx, vp, off, WARN_FROM_M, WARN_TO_M, solid); ctx.globalAlpha = strength; ctx.fill(); }
    ctx.globalAlpha = 1;
  }
  // --- the 3D road (ffsd_road3d.js) and what is written over it: places come from its camera, `sight` ---
  /** Returns whether it was drawn; without it the road is drawn flat, from behind. */
  drawRoad3d(view, data, pal) {
    this.sight = null;
    if (!this.road3d) return false;
    const vp = this.layout.scene;
    this.camera.update(vp, { kph: data.speedKph, reverse: data.gear === 'R', width: roadWidth(view), bend: bendAhead(view), junction: junctionAhead(view), curve: curveAhead(view.way, view.speed, view.changing), speed: view.speed, reduced: this.reduced }, view.now);
    // the words and the next turn's card as they were drawn last
    const sight = this.camera.sight(), { turn, ...boxes } = this.before || {}, card = this.card ||= { show: 0, at: view.now }, dt = Math.max(0, view.now - card.at);
    const low = Math.max(...['gears', 'speed', 'state', 'signs'].map((k) => (boxes[k] ? boxes[k].y + boxes[k].h : -Infinity)));
    Object.assign(card, turn, { show: M.approach(card.show, turn ? 1 : 0, dt, CARD_S), at: view.now });
    if (low > 0) card.low = low + (card.low === undefined ? 0 : (card.low - low) * Math.exp(-dt / CARD_S));
    try {
      if (!this.road3d.draw({ view, pal, ego: data.ego, sight, vp, scale: this.layout.scale * this.dpr, card })) return false;
    } catch (error) { this.no3d?.(error); return false; }
    this.sight = sight;
    return true;
  }
  /** What a box standing on the road covers of the screen: { x: its middle, top, ground: its lowest place, w, h, depth, seen }. */
  boxOn(lateral, forward, heading, length, width, height) {
    const s = Math.sin(heading), c = Math.cos(heading);
    let left = Infinity, right = -Infinity, top = Infinity, ground = -Infinity, depth = Infinity;
    for (const ahead of [0, length]) for (const side of [-width / 2, width / 2]) for (const up of [0, height]) {
      const p = this.sight.at(lateral + s * ahead + c * side, forward + c * ahead - s * side, up);
      left = Math.min(left, p.x); right = Math.max(right, p.x); top = Math.min(top, p.y); ground = Math.max(ground, p.y); depth = Math.min(depth, p.depth);
    }
    return { x: (left + right) / 2, top, ground, w: right - left, h: ground - top, depth, seen: depth > 0.5 };
  }
  carSpot(car) {
    if (!this.sight) return super.carSpot(car);
    const [w, h] = M.KIND_SIZE_M[car.kind] || M.KIND_SIZE_M.car, long = car.kind === 'truck' ? 5 : car.kind === 'car' ? 4.1 : car.kind === 'moto' ? 2 : 0.3, k = KIND_SCALE[car.kind] ?? CAR_SCALE;
    const box = this.boxOn(car.lateral, car.depth - M.Z_NEAR, car.heading || 0, long * k, w * k, h * k), { left, right } = this.layout.scene;
    return { ...box, fade: box.seen && box.x > left && box.x < right ? M.sideFade(this.layout.scene, box.x) : 0 };
  }
  carTop(car, box) { return this.sight ? box.top : super.carTop(car, box); }
  /** Beside the car ahead, where the distance to it goes when the light hangs over it, on the right if there is room, else on the left: not
   * over another car, nor over what is written on the screen. Without room on either side it stays over the car. */
  labelSide(view, car, { x, y, far, wide, high }) {
    const { left, right } = this.layout.scene, u = this.layout.ui || 1, dt = this.since('beside', view.now), taken = [];
    for (const c of view.cars) if (c !== car && c.opacity > 0.1) { const b = this.carSpot(c); if (b.seen !== false) taken.push([b.x - b.w / 2, b.ground - b.h, b.x + b.w / 2, b.ground]); }
    for (const [name, b] of Object.entries(this.before || {})) if (b && name !== 'strip') taken.push([b.x, b.y, b.x + b.w, b.y + b.h]);
    const free = (side, more) => {
      const x0 = x + side * far - wide / 2 - more, x1 = x0 + wide + 2 * more, y0 = y - high / 2 - more, y1 = y + high / 2 + more;
      return x0 > left && x1 < right && taken.every(([a, b, c, d]) => c < x0 || a > x1 || d < y0 || b > y1);
    };
    const { side = 0, k = null } = this.beside || {}, to = side && free(side, 2 * u) ? side : free(1, 6 * u) ? 1 : free(-1, 6 * u) ? -1 : 0, now = k === null ? to : M.approach(k, to, dt, BESIDE_S);
    this.beside = { side: to, k: now };
    return Math.sign(now) * M.smooth(Math.abs(now), 0, 1);
  }
  /** The distance to the car ahead makes way for what is written on the screen. */
  leadLabel(view) {
    const at = super.leadLabel(view);
    if (!at?.aside) this.beside = null;
    if (!at || !this.sight) return at;
    const L = this.layout, w = 44, h = 16;
    let free = Math.min(at.y - h, L.info.y - h - at.y);
    for (const [name, b] of Object.entries(this.before)) if (name !== 'strip') free = Math.min(free, Math.max(b.x - at.x - w, at.x - w - b.x - b.w, b.y - at.y - h, at.y - h - b.y - b.h));
    at.fade *= Math.max(0, Math.min(1, free / 10 + 1));
    return at.fade > 0 ? at : null;
  }

  /** The sky stays flat; the ground is a little lighter around our car, and gone at the sides. */
  drawGround(pal) {
    const { scene: vp, W, H } = this.layout, ctx = this.ctx, from = vp.horizon, full = vp.horizon + 0.14 * H;
    const g = ctx.createLinearGradient(0, from, 0, full);
    g.addColorStop(0, M.css(pal.bg1, 0)); g.addColorStop(1, M.css(pal.bg1));
    ctx.fillStyle = g; ctx.fillRect(-2, from, W + 4, full - from + 2);
    ctx.fillStyle = M.css(pal.bg1); ctx.fillRect(-2, full, W + 4, H - full + 2);     // the same colour from here down: no gradient needed
  }
  /** The road's melting ends reach far into the picture here: one picture of them is kept for this size instead of being worked out
   * for every frame. */
  meltSides(ctx, vp) {
    const s = this.layout.scale * this.dpr, w = Math.max(1, Math.ceil(vp.fade * s)), key = `${w}|${this.layer.width}|${this.layer.height}`;
    let c = this.ends;
    if (this.endsKey !== key) {
      c = this.ends = this.doc.createElement('canvas'); c.width = w * 2; c.height = this.layer.height; this.endsKey = key;
      const g = c.getContext('2d'), fade = g.createLinearGradient(0, 0, w, 0), back = g.createLinearGradient(w * 2, 0, w, 0);
      for (let i = 0; i <= 8; i++) for (const one of [fade, back]) one.addColorStop(i / 8, `rgba(0,0,0,${1 - M.smooth(i / 8, 0, 1)})`);
      g.fillStyle = fade; g.fillRect(0, 0, w, c.height); g.fillStyle = back; g.fillRect(w, 0, w, c.height);
    }
    const mid = this.layer.width / 2, half = Math.round((vp.right - vp.cx) * s), left = Math.round(mid) - half, right = Math.round(mid) + half;
    ctx.save();
    ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.fillStyle = '#000';
    if (left > 0) ctx.fillRect(0, 0, left, c.height);
    if (right < this.layer.width) ctx.fillRect(right, 0, this.layer.width - right, c.height);
    ctx.drawImage(c, 0, 0, w, c.height, left, 0, w, c.height);
    ctx.drawImage(c, w, 0, w, c.height, right - w, 0, w, c.height);
    ctx.restore();
  }
  drawScene(view, pal, ego) { this.chevron = pal.chevron; super.drawScene(view, pal, ego); }
  drawPath(vp, view, look, under = null) {
    const { m, x, y } = view.path?.length > 2 ? rounded(view.path, 0, view.path[view.path.length - 1][0]) : { m: 0 };
    if (m > 1) { view = { ...view, path: Array.from({ length: m }, (_, k) => [x[k], y[k]]) }; }
    super.drawPath(vp, view, look, under);
    const color = this.chevron;
    if (!color) return;
    const ctx = this.lctx, end = view.pathEnd ?? M.PATH_FAR_M, y0 = M.project(vp, 0, M.PATH_NEAR_M)[1], y1 = M.project(vp, 0, end)[1];
    if (!(y0 - y1 > 1)) return;
    const g = ctx.createLinearGradient(0, y0, 0, y1), long = end - M.PATH_NEAR_M, stop = pathStop(view);
    for (const f of [0, 0.35, 0.62, 0.74, 0.88, 1].map((t) => M.PATH_NEAR_M + long * t).concat(stop ? [stop.x - PATH_ENDS_M, stop.x - PATH_ENDS_M / 2, stop.x].filter((x) => x > M.PATH_NEAR_M && x < end) : []).sort((a, b) => a - b)) {
      g.addColorStop(Math.max(0, Math.min(1, (y0 - M.project(vp, 0, f)[1]) / (y0 - y1))), M.css(color, view.pathOpacity * M.pathAlpha(f, end) * pathLeft(stop, f)));
    }
    ctx.fillStyle = g; ctx.beginPath();
    for (const pts of pathChevrons(vp, view.path, end, (view.now || 0) * CHEVRON_MPS)) {
      pts.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
      ctx.closePath();
    }
    ctx.fill();
  }
  /** As high over the road as pretty mode's camera sees it, so that from up here it does not cover the car in front. */
  signalBox(signal) {
    if (this.sight) {        // the same place over the road for any camera; seen from above it moves on past the crosswalk
      const vp = this.layout.scene, S = this.sight, s = vp.scale, p = S.at(signal.lateral, signal.forward + 9 * S.above, (SIGNAL_UP_M + vp.camH - M.EYE_M) * (1 - 0.8 * S.above));
      const w = Math.max(SIGNAL_MIN_PX * s, Math.min(SIGNAL_MAX_PX * s, SIGNAL_W_M * p.k)), sky = S.cy - S.focal * Math.tan(S.tilt);
      return { cx: Math.max(vp.left + 70 * s, Math.min(vp.right - 70 * s, p.x)), cy: Math.max(p.y, Math.max(sky, this.layout.top) + 5 * s + w * 0.2), w, seen: p.seen && p.x > vp.left - 20 && p.x < vp.right + 20 && p.y < this.layout.info.y };
    }
    const box = super.signalBox(signal), vp = this.layout.scene, k = vp.focal / M.sceneDepth(signal.forward);
    return { ...box, cy: Math.max(box.cy - k * (vp.camH - M.EYE_M), vp.horizon + 5 * vp.scale + box.w * 0.2) };
  }
  drawTrafficLight(signal, pal) { if (!this.sight || this.signalBox(signal).seen) super.drawTrafficLight(signal, pal); }
  /** Either side of our car, wherever the camera stands. */
  signalPlaces() {
    if (!this.sight) return super.signalPlaces();
    const S = this.sight, back = M.REAR_M + 2.4 * S.above, w = M.CAR_WIDTH_M * CAR_SCALE, h = M.CAR_HEIGHT_M * CAR_SCALE, k = S.at(0, back, h * 0.4).k;
    const r = Math.max(18, Math.min(40, h * k * 0.36)), out = w / 2 + 1.55 * r / k, put = (x, up) => { const p = S.at(x, back, up); return [p.x, p.y]; };
    return { r, left: put(-out, h * 0.4), right: put(out, h * 0.4), hazard: put(0, h * (0.8 + 0.6 * S.above)) };
  }
  /** Under our car, as in pretty mode, but no larger than the other words on a screen where the road is drawn large. */
  lanePlace() {
    const at = super.lanePlace(), u = Math.min(1, at.u), h = 22 * u, W = this.layout.W;
    if (this.sight) {        // under it from any side; when it has been moved off the screen, still on it
      const box = this.boxOn(0, M.REAR_M, 0, EGO_LENGTH_M, M.CAR_WIDTH_M * CAR_SCALE, 0);
      at.cx = Math.max(W * 0.3, Math.min(W * 0.7, box.x)); at.car = box.seen ? Math.max(this.layout.H * 0.5, box.ground) : at.floor;
    }
    return { ...at, u, h, y: Math.min(at.car + 6 * at.u, at.floor - h) };
  }
  stripBox() { const { y, h } = this.lanePlace(); return { y, low: y + h }; }

  /** Top left: gears and fuel, the speed, what openpilot does and holds, the limit, lamps that are on. Returns where the speed ends. */
  drawInstruments(data, map, pal) {
    const p = this.p, L = this.layout, C = L.column, x = L.left, size = C.size, say = this.say, gear = M.gearLetter(data.gear), pitch = C.gears * 0.55;
    const word = stateWord(data.longActive, data.latActive), engaged = word !== 'manual';
    let wide = 0, cx = x, y = L.top + C.gears * 0.55;
    const room = (L.kind === 'port' ? (map ? map.x - 8 : L.right) : L.W / 2 - (L.small ? 24 : 60)) - x;
    const line = (text, px, color, weight, alpha = 1) => { wide = Math.max(wide, p.text(p.ellipsize(text, px, weight, room), x, y, px, color, weight, 'left', 0, alpha)); };
    for (const letter of ['P', 'R', 'N', gear && !'PRN'.includes(gear) ? gear : 'D']) {
      cx += p.text(letter, cx, y, C.gears, letter !== gear ? pal.fg3 : engaged ? pal.accent : pal.fg, 'semibold') + pitch;
    }
    if (data.fuelPct !== null && data.fuelPct !== undefined) {
      cx += pitch * 1.3;
      if (this.icon('fuelpump.fill', cx + C.gears * 0.46, y, C.gears, pal.fg2)) cx += C.gears * 1.3;
      cx += p.text(`${M.roundHalfUp(data.fuelPct)}%`, cx, y, C.gears, pal.fg2, 'medium');
    }
    this.boxes.gears = { x, y: L.top, w: cx - x, h: C.gears * 1.1 };
    const known = data.speedKph !== null && data.speedKph !== undefined, speed = known ? String(M.displaySpeed(data.speedKph)) : '--';
    y += C.gears + size * 0.42;
    p.text(speed, x - size * 0.045, y, size, known ? M.speedColor(data, pal) : pal.fg3, 'light', 'left', -size * 0.045);
    const end = x + p.measure(speed.length >= 3 ? '188' : '88', size, 'light', -size * 0.045);
    y += size * 0.42 + C.unit * 0.7;
    p.text('km/h', x, y, C.unit, pal.fg2, 'medium');
    let low = y + C.unit * 0.5;
    this.boxes.speed = { x, y: L.top + C.gears * 1.1, w: end - x, h: low - L.top - C.gears * 1.1 };
    const under = low;
    if (data.live !== false) {
      y += C.unit * 0.5 + C.state * 1.5;
      line(say(word), C.state, engaged ? pal.accent : pal.fg2, 'semibold');
      low = y + C.state * 0.5;
    }
    const set = C.set ? [data.cruiseKph ? say('set', { speed: M.displaySpeed(data.cruiseKph) }) : '', data.gap ? say('gap', { level: data.gap }) : ''].filter(Boolean).join(' · ') : '';
    if (set) {
      y += 20;
      line(set, C.set, pal.fg2, 'medium', data.cruiseOn ? 1 : 0.6);
      low = y + C.set * 0.5;
    }
    this.boxes.state = { x, y: under, w: wide, h: low - under };
    const signs = low;
    if (data.limitKph) {
      this.limitSign(x + C.r, low + 10 + C.r, C.r, C.r * 0.24, String(data.limitKph), C.digits, pal.red);
      low += 10 + C.r * 2;
    }
    if (!L.small) low = this.drawLamps(data.ego, x, low + 21, pal) ?? low;
    if (low > signs) this.boxes.signs = { x, y: signs, w: L.small ? C.r * 2 : Math.max(C.r * 2, 56), h: low - signs };
    return end;
  }
  /** Tell-tales of what is lit: low beam green, high beam blue, the hazard lamps red. Returns their lower edge, or null without any. */
  drawLamps(ego, x, y, pal) {
    if (!ego || !(ego.lamps >= 2 || ego.hazard)) return null;
    if (ego.lamps >= 2) { this.lampIcon(x + 11, y, 9, ego.lamps >= 3, ego.lamps >= 3 ? pal.accent : pal.signal); x += 34; }
    if (ego.hazard) this.icon('hazardsign.fill', x + 9, y, 18, pal.red);
    return y + 9;
  }
  lampIcon(cx, cy, r, high, color) {
    const ctx = this.ctx;
    ctx.save();
    ctx.strokeStyle = M.css(color); ctx.lineWidth = r * 0.2; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    ctx.beginPath(); ctx.moveTo(cx + r * 0.15, cy - r * 0.8); ctx.bezierCurveTo(cx + r * 1.4, cy - r * 0.7, cx + r * 1.4, cy + r * 0.7, cx + r * 0.15, cy + r * 0.8);
    ctx.quadraticCurveTo(cx - r * 0.25, cy, cx + r * 0.15, cy - r * 0.8); ctx.stroke();
    ctx.beginPath();
    for (const i of [-0.6, -0.2, 0.2, 0.6]) { ctx.moveTo(cx - r * 0.35, cy + r * i); ctx.lineTo(cx - r * 1.2, cy + r * (i + (high ? 0 : 0.3))); }
    ctx.stroke();
    ctx.restore();
  }

  /** Beside the speed: the next turn's arrow, how far it is, the road's name. */
  drawTurn(from, g, map, pal) {
    const p = this.p, L = this.layout, C = L.column, T = C.turn, x = from + C.gap, y = L.top + T.dy, h = T.h, tile = h;
    const room = (L.kind === 'land' && map ? map.x - 8 : L.right) - x - tile - h * 0.28, [value, unit] = M.formatTurnDistance(g.turnDistance);
    const road = p.ellipsize(g.mainText || this.say(turnWord(g.turnInfo)), T.road, 'medium', Math.min(T.most, room));
    const vw = p.measure(value, T.value, 'semibold', -0.3), us = T.value * 0.66, w = tile + Math.max(vw + 4 + p.measure(unit, us, 'medium'), p.measure(road, T.road, 'medium')) + h * 0.28;
    p.rounded(x, y, w, h, FFSD_CARD.r, pal.hint);
    this.turnGlyph(g.turnInfo, x + tile * 0.52, y + h / 2, h * 0.8, pal.fg);
    p.text(value, x + tile, y + h * 0.36, T.value, pal.fg, 'semibold', 'left', -0.3);
    p.text(unit, x + tile + vw + 4, y + h * 0.4, us, pal.fg, 'medium');
    p.text(road, x + tile, y + h * 0.72, T.road, pal.fg2, 'medium');
    this.boxes.turn = { x, y, w, h };
  }
  /** Top right: the outside temperature and the time; in a narrow slot only what there is room for. While the page's buttons are there
   * (corner: px they take from the view's right edge on) it is written on their left: it goes before they are seen and comes back after. */
  drawClock(data, pal, now) {
    const p = this.p, L = this.layout, s = L.column.gears, y = L.top + s * 0.55, dt = this.since('clock', now), aside = this.asideNow ||= { k: 0, by: 0, wait: 0 };
    if (this.corner > 0) { aside.by = Math.max(0, (this.corner + 10 - (this.cssW - L.W * L.scale) / 2) / L.scale - (L.W - L.right)); aside.wait = CORNER_S; } else aside.wait -= dt;
    const k = aside.k = M.approach(aside.k, this.corner > 0 || aside.wait > 0 ? 1 : 0, dt, CORNER_S), alpha = k < 1 / 3 ? 1 - 3 * k : 1.5 * k - 0.5;
    const from = this.boxes.gears.x + this.boxes.gears.w + s, right = L.right - this.insetTopRight / L.scale - (k < 1 / 3 ? 0 : aside.by);
    let x = right;
    const put = (text, size, color, gap) => {
      const w = text ? p.measure(text, size, 'medium') : 0;
      if (!w || x - gap - w < from) return;
      p.text(text, x - gap, y, size, color, 'medium', 'right', 0, alpha);
      x -= gap + w;
    };
    put(data.clock, s * 1.15, pal.fg, 0);
    put(data.outsideC === null || data.outsideC === undefined ? '' : `${data.outsideC.toFixed(1)}°C`, s, pal.fg2, x < right ? s * 0.9 : 0);
    this.boxes.clock = { x, y: L.top, w: right - x, h: s * 1.1 };
  }

  /** The navigation's map without a frame, melting into the background on every side; or only the way ahead as a line. */
  drawWay(r, data, pal) {
    const s = this.layout.scale * this.dpr, w = Math.max(1, Math.round(r.w * s)), h = Math.max(1, Math.round(r.h * s));
    const c = this.wayCanvas || (this.wayCanvas = this.doc.createElement('canvas'));
    if (c.width !== w || c.height !== h) { c.width = w; c.height = h; }
    const main = this.ctx, ctx = c.getContext('2d');
    ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.globalAlpha = 1; ctx.globalCompositeOperation = 'source-over';
    ctx.clearRect(0, 0, w, h);
    ctx.setTransform(w / r.w, 0, 0, h / r.h, 0, 0);
    if (data.map) {
      this.ctx = ctx;
      try { this.drawMapImage(data.map, 0, 0, r.w, r.h); } finally { this.ctx = main; }
    } else this.wayLine(ctx, r, data.route, pal);
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.globalCompositeOperation = 'destination-in';
    ctx.drawImage(this.wayMask(w, h, !!data.map), 0, 0);
    main.drawImage(c, r.x, r.y, r.w, r.h);
    this.boxes.map = { ...r };
  }
  /** What is left of the map toward its sides: made once for its size. */
  wayMask(w, h, map) {
    const key = `${w}|${h}|${map}`;
    if (this.maskKey === key) return this.mask;
    const c = this.mask || (this.mask = this.doc.createElement('canvas')), ctx = c.getContext('2d');
    c.width = w; c.height = h; this.maskKey = key;
    ctx.fillStyle = '#000'; ctx.fillRect(0, 0, w, h);
    ctx.globalCompositeOperation = 'destination-out';
    const melt = (x0, y0, x1, y1, share) => {
      const g = ctx.createLinearGradient(x0, y0, x1, y1);
      for (let i = 0; i <= 6; i++) g.addColorStop(i / 6 * share, `rgba(0,0,0,${1 - M.smooth(i / 6, 0, 1)})`);
      ctx.fillStyle = g; ctx.fillRect(0, 0, w, h);
    };
    for (const [side, share] of map ? [['left', 0.42], ['right', 0.12], ['top', 0.2], ['bottom', 0.36]] : [['left', 0.12], ['right', 0.12], ['top', 0.25], ['bottom', 0.12]]) {
      if (side === 'left') melt(0, 0, w, 0, share); else if (side === 'right') melt(w, 0, 0, 0, share);
      else if (side === 'top') melt(0, 0, 0, h, share); else melt(0, h, 0, 0, share);
    }
    return c;
  }
  wayLine(ctx, r, route, pal) {
    const k = r.h * 0.72 / WAY_SPAN_M, x = r.w * 0.58, y = r.h * 0.78, p = new this.p.constructor(ctx);
    if (route.length > 1) p.stroke(route.map(([a, b]) => [x + a * k, y - b * k]), 4.5, pal.scene.path);
    ctx.beginPath();
    for (const [i, [a, b]] of [[0, -11], [8.5, 9], [0, 4.5], [-8.5, 9]].entries()) (i ? ctx.lineTo(x + a, y + b) : ctx.moveTo(x + a, y + b));
    ctx.closePath(); ctx.fillStyle = M.css(pal.fg); ctx.fill();
  }

  panel(r, pal) {
    if (!pal.dark) for (const [grow, a] of [[7, 0.02], [4, 0.03], [1.5, 0.04]]) this.p.rounded(r.x - grow, r.y - grow + 2, r.w + grow * 2, r.h + grow * 2, FFSD_CARD.r + grow, `rgba(20,30,45,${a})`);
    this.p.rounded(r.x, r.y, r.w, r.h, FFSD_CARD.r, pal.panel);
  }
  /** What the phone plays: its picture to the card's edge, title and artist, a thin line of progress. */
  drawPlaying(r, m, pal) {
    const p = this.p, ctx = this.ctx, art = r.h;
    this.panel(r, pal);
    ctx.save();
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(r.x, r.y, art, art, [FFSD_CARD.r, 0, 0, FFSD_CARD.r]); else ctx.rect(r.x, r.y, art, art);
    ctx.clip();
    if (!m.playing) ctx.globalAlpha = 0.6;
    if (m.art) {
      const iw = m.art.naturalWidth || m.art.width || art, ih = m.art.naturalHeight || m.art.height || art, k = Math.max(art / iw, art / ih);
      ctx.drawImage(m.art, r.x + (art - iw * k) / 2, r.y + (art - ih * k) / 2, iw * k, ih * k);
    } else {
      p.rect(r.x, r.y, art, art, pal.line);
      this.icon('music.note', r.x + art / 2, r.y + art / 2, art * 0.4, pal.fg3);
    }
    ctx.restore();
    const x = r.x + art + 14, right = r.x + r.w - 16, room = right - x - 30, y = m.artist ? r.y + 25 : r.y + 34;
    p.text(p.ellipsize(m.title, 15, 'semibold', room), x, y, 15, pal.fg, 'semibold');
    if (m.artist) p.text(p.ellipsize(m.artist, 13, 'medium', room), x, r.y + 46, 13, pal.fg2, 'medium');
    this.icon(m.playing ? 'waveform' : 'pause.fill', right - 9, r.y + 26, 18, pal.fg2);
    if (m.progress !== null && m.progress !== undefined) this.bar(x, r.y + r.h - 17, right - x, 3, m.progress, pal.line, pal.fg2);
    this.boxes.music = { ...r };
  }
  /** The way to go: when we are there, how long and how far, a line with our place on it (in the traffic's colours where they
   * are known); without a way to go (g null), this drive. */
  drawDrive(r, data, g, pal) {
    const p = this.p, say = this.say, x = r.x + 16, right = r.x + r.w - 16, y = r.y + 27;
    this.panel(r, pal);
    this.boxes.drive = { ...r };
    /** [[value, unit], ...] from x on, or up to it; returns how wide. */
    const numbers = (pairs, at, anchor, size = 17) => {
      const wide = pairs.map(([value, unit]) => [p.measure(value, size, 'semibold', -0.3), unit ? p.measure(unit, 13, 'medium') : 0]);
      const whole = wide.reduce((sum, [v, u]) => sum + v + (u ? u + 3 : 0), 0) + (pairs.length - 1) * 5;
      let left = anchor === 'right' ? at - whole : at;
      pairs.forEach(([value, unit], i) => {
        const [v, u] = wide[i];
        p.text(value, left, y, size, pal.fg, 'semibold', 'left', -0.3);
        if (unit) p.text(unit, left + v + 3, y + 2, 13, pal.fg2, 'medium');
        left += v + (u ? u + 3 : 0) + 5;
      });
      return whole;
    };
    if (!g) {
      const trip = data.trip, ratio = M.tripAutoRatio(trip), share = ratio === null ? '' : say('share', { percent: M.roundHalfUp(ratio) });
      numbers([[(trip.distance / 1000).toFixed(1), 'km']], x, 'left', 21);
      numbers(timeParts(Math.floor(trip.duration / 60) * 60, say), right, 'right');
      p.text(say('drive'), x, r.y + 56, 13, pal.fg2, 'medium');
      if (share) p.text(share, right, r.y + 56, 13, pal.fg2, 'medium', 'right');
      return;
    }
    numbers([[g.goalTime > 0 ? M.clock12(new Date(data.nowMs + g.goalTime * 1000)) : '--', say('arrival')]], x, 'left', 21);
    let at = right;
    if (g.goalDistance > 0) at -= numbers([[(g.goalDistance / 1000).toFixed(1), 'km']], at, 'right') + 14;
    if (g.goalTime > 0) numbers(timeParts(g.goalTime, say), at, 'right');
    // the line: driven, then the rest
    const ctx = this.ctx, ly = r.y + 60, w = right - x, px = x + w * Math.max(0, Math.min(1, data.done || 0));
    p.rounded(x, ly - 1.5, w, 3, 1.5, pal.line);
    if (right - px > 0.5) p.rounded(px, ly - 1.5, right - px, 3, 1.5, pal.accent);
    for (const s of data.traffic || []) {
      const from = Math.max(px, x + w * s.from), to = x + w * s.to;
      if (TRAFFIC[s.level] && to > from) p.rect(from, ly - 1.5, to - from, 3, TRAFFIC[s.level]);
    }
    const nose = Math.min(px + 9, right + 4);
    ctx.beginPath(); ctx.moveTo(nose, ly); ctx.lineTo(nose - 12, ly - 6.5); ctx.lineTo(nose - 9, ly); ctx.lineTo(nose - 12, ly + 6.5); ctx.closePath();
    ctx.fillStyle = M.css(pal.fg); ctx.fill();
  }
}

// ---------- the view ----------
export const FFSD_CSS = `
.ctp-view.is-ffsd{background:#040506}.ctp-view.is-ffsd.is-light{background:#f0f1f2}
.is-ffsd .ctp-idle{border-radius:10px;background:rgba(24,25,28,.92)}.is-ffsd.is-light .ctp-idle{background:rgba(251,251,252,.94)}
.is-ffsd .ctp-conn,.is-ffsd .ctp-theme{bottom:calc(8px + var(--ctp-lift,0px))}
.is-ffsd .ctp-conn.is-live::before{background:#3b86ff}
.is-ffsd .ctp-theme:focus-visible{outline-color:#3b86ff}
.ctp-edges{position:absolute;visibility:hidden;pointer-events:none;width:0;height:0;
  padding:env(safe-area-inset-top,0px) env(safe-area-inset-right,0px) env(safe-area-inset-bottom,0px) env(safe-area-inset-left,0px)}
.is-ffsd.is-3d{touch-action:none;overscroll-behavior:contain;cursor:grab}.is-ffsd.is-3d:active{cursor:grabbing}
.ctp-road{position:absolute;inset:0;width:100%;height:100%;display:block}
.ctp-home{position:absolute;right:var(--ctp-right,12px);bottom:calc(40px + var(--ctp-lift,0px));z-index:2;height:34px;padding:0 14px 0 11px;border-radius:99px;
  display:flex;align-items:center;gap:6px;border:1px solid rgba(255,255,255,.16);background:rgba(24,25,28,.86);color:#f4f5f6;font:inherit;font-size:13px;font-weight:600;
  line-height:1;cursor:pointer;opacity:0;pointer-events:none;transition:opacity .25s}
.ctp-home::before{content:"";width:0;height:0;border:4.5px solid transparent;border-bottom:9px solid #3b86ff;border-top:0;transform:translateY(-.5px)}
.ctp-home.is-shown{opacity:1;pointer-events:auto}
.is-ffsd.is-light .ctp-home{background:rgba(251,251,252,.92);color:#22262b;border-color:rgba(20,24,30,.14)}
.ctp-home:focus-visible{outline:2px solid #3b86ff;outline-offset:2px}
`;
/** What the device keeps free at the view's own edges: nothing at an edge that is not the screen's. */
export function edgeInsets(target, view, probe) {
  const css = target.getComputedStyle?.(probe), at = view.getBoundingClientRect();
  const px = (name) => parseFloat(css?.[`padding${name}`]) || 0;
  return { top: Math.max(0, px('Top') - at.top), left: Math.max(0, px('Left') - at.left),
    right: Math.max(0, px('Right') - ((target.innerWidth || at.right) - at.right)), bottom: Math.max(0, px('Bottom') - ((target.innerHeight || at.bottom) - at.bottom)) };
}
const FFSD = {
  mode: 'ffsd', Renderer: FfsdRenderer, palette: ffsdPalette, themeKey: 'carrot.ffsd.theme', className: 'is-ffsd', styleId: 'carrot-traverse-ffsd-style', css: FFSD_CSS,
  motion: () => new FfsdMotion(),
  open({ target, view, renderer, motion, options }) {
    const doc = view.ownerDocument, probe = doc.createElement('div'); probe.className = 'ctp-edges'; view.append(probe);
    let lift = 0, shown = false, side = null;
    // the road in 3D where the browser can, on a canvas of its own under the one with the words; else (and whenever it stops) flat
    const say = ffsdWords(target), { camera } = renderer, canvas = doc.createElement('canvas'), home = doc.createElement('button');
    canvas.className = 'ctp-road'; home.type = 'button'; home.className = 'ctp-home';
    home.addEventListener('click', (e) => { e.stopPropagation(); camera.release(HAND.homeNow); });
    const still = () => { try { return !!target.matchMedia?.('(prefers-reduced-motion: reduce)')?.matches; } catch (_) { return false; } };
    const active = () => !!renderer.sight, leave = followFingers(view, { camera, active, scale: () => renderer.layout.scale });
    /** The 3D road goes with everything it holds; nothing of it is looked for again. */
    const putAway = () => { const { road3d } = renderer; renderer.road3d = null; try { road3d?.dispose(); } catch (_) { /* gone already */ } };
    renderer.no3d = (error) => {
      if (error) target.console?.warn?.('[ffsd mode] drawing the road flat', error);
      putAway(); renderer.sight = null; motion.reach(LINE_NEAR_M); canvas.remove(); home.classList.remove('is-shown'); view.classList.remove('is-3d');
    };
    if (options?.createRoad) {
      view.prepend(canvas); view.append(home);
      try { renderer.road3d = options.createRoad({ canvas, target, assetsBase: options.assetsBase }); motion.reach(renderer.road3d.behind); view.classList.add('is-3d'); } catch (error) { renderer.no3d(error); }
    }
    return {
      data: ffsdFeeds(target),
      handled: active,
      close() { leave(); putAway(); },
      settle() {
        renderer.reduced = still(); home.textContent = say('autoView');
        const now = edgeInsets(target, view, probe), old = renderer.insets;
        if (old && ['top', 'left', 'right', 'bottom'].every((k) => old[k] === now[k])) return;
        renderer.insets = now; renderer.layout = renderer.place();
      },
      /** The theme button and the connection line stand over the cards where these leave them no room. */
      drawn() {
        renderer.corner = Number(options?.buttonsTake?.()) || 0;
        const L = renderer.layout, card = L.cards[0], up = card && card.x * L.scale < 200 ? Math.round((L.H - card.y) * L.scale) : 0;
        if (up !== lift) { lift = up; view.style.setProperty('--ctp-lift', `${up}px`); }
        const right = Math.round((L.W - L.right) * L.scale), touched = active() && camera.touched;
        if (right !== side) { side = right; view.style.setProperty('--ctp-right', `${right}px`); }
        if (touched !== shown) { shown = touched; home.classList.toggle('is-shown', touched); }
      },
    };
  },
};
export const createFfsdView = (options = {}) => createPrettyView({ ...options, design: FFSD });
