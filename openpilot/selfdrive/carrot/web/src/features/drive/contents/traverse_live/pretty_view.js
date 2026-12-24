// Pretty mode (이쁘니 모드): the external HUD's layout 2 (speed, road scene with the Navdy cars, navigation or trip
// card) drawn with Canvas 2D by the viewing device, from the same /ws/viz stream as the 3D view. The comma only streams
// data; nothing is rendered there. Drawing follows cluster_layout2_draw.py; geometry and text live in pretty_model.js.
import { LiveState, NAVI_FRESH_S, detections, laneTypes } from './state.js';
import { LaneFilter } from './lanes.js';
import { BSM_ADDR, BSM_BUS, BsmCars, sideLaneY, withHistory } from './bsm_cars.js';
import { TraverseLiveLink } from './link.js';
import * as M from './pretty_model.js';
import { drawBeams, drawEgo, egoModel, egoState, loadEgo } from './pretty_ego.js';
import { createMapFeed, createMusicFeed } from './pretty_feeds.js';

export const PRETTY_STYLE_ID = 'carrot-traverse-pretty-style';
export const PRETTY_ASSETS = '/assets/pretty/';
const THEME_KEY = 'carrot.pretty.theme';
const TRIP_KEY = 'carrot.pretty.trip';
const TRIP_RESET_GAP_MS = 10 * 60 * 1000;     // car off this long: the next drive starts a new trip
const FAMILY = '"Wanted Sans Variable","Pretendard","Noto Sans KR","Apple SD Gothic Neo",system-ui,sans-serif';
const DIGITS = `"CarrotPrettyDigits",${FAMILY}`;
const WEIGHTS = { extralight: 200, light: 400, regular: 400, medium: 500, semibold: 600, bold: 700 };
const TAIL_LIGHT = [255, 59, 59];
const SIGNAL_LAMP = [255, 170, 40];   // our car's rear turn lamp, amber
const LIMIT_TEXT = [17, 17, 17, 1];
const WHITE = [255, 255, 255, 1];
const SHADOW = [0, 0, 0, 1];

export const PRETTY_CSS = `
.ctp-view{position:absolute;inset:0;overflow:hidden;background:#07090d;touch-action:manipulation;
  -webkit-user-select:none;user-select:none;font-family:${FAMILY}}
.ctp-view.is-light{background:#e9edf2}
.ctp-canvas{position:absolute;inset:0;width:100%;height:100%;display:block}
.ctp-view [hidden]{display:none!important}
.ctp-idle{position:absolute;left:50%;top:50%;transform:translate(-50%,-50%);padding:14px 22px;border-radius:18px;text-align:center;
  font-size:15px;line-height:1.6;color:#97a2b0;background:rgba(7,9,13,.78);pointer-events:none;max-width:86%;box-sizing:border-box}
.ctp-view.is-light .ctp-idle{color:#5d6876;background:rgba(248,249,251,.86)}
.ctp-idle b{color:#f3f6f9;font-weight:600}.ctp-view.is-light .ctp-idle b{color:#0e141b}
.ctp-conn{position:absolute;right:12px;bottom:8px;font-size:11px;color:rgba(151,162,176,.85);pointer-events:none;white-space:nowrap;
  display:flex;align-items:center;gap:6px;padding:3px 9px;border-radius:99px;background:rgba(7,9,13,.6);opacity:0;transition:opacity .2s}
.ctp-view.is-light .ctp-conn{background:rgba(255,255,255,.75);color:#5d6876}
.ctp-view.show-controls .ctp-conn,.ctp-conn:not(.is-live){opacity:1}
.ctp-conn::before{content:"";width:6px;height:6px;border-radius:50%;background:#a05a1e}
.ctp-conn.is-live::before{background:#36d7bf}.ctp-conn.is-idle::before{background:#58a8ff}
.ctp-theme{position:absolute;left:10px;bottom:8px;z-index:2;width:34px;height:34px;padding:0;border-radius:50%;
  border:1px solid rgba(151,162,176,.35);background:rgba(7,9,13,.7);color:#c4cdd8;font:inherit;font-size:16px;line-height:1;cursor:pointer;
  opacity:0;pointer-events:none;transition:opacity .2s}
.ctp-view.show-controls .ctp-theme{opacity:1;pointer-events:auto}
.ctp-view.is-light .ctp-theme{background:rgba(255,255,255,.7);color:#5d6876;border-color:rgba(10,20,30,.15)}
.ctp-theme:focus-visible{outline:2px solid #36d7bf;outline-offset:2px}
`;

const TEXT = {
  ko: { connecting: '연결 중…', receiving: '수신 중', open: '연결됨 · 시동을 켜면 표시', idleTitle: '콤마에 연결됨',
    idleBody: '시동을 켜면 주행 화면이 나옵니다', theme: '밝게·어둡게 바꾸기', failTitle: '주행 데이터에 연결하지 못했습니다',
    failBody: '원격 접속에서는 볼 수 없습니다. 콤마와 같은 망(핫스팟·와이파이)에서 열어 주세요.' },
  en: { connecting: 'Connecting…', receiving: 'Receiving', open: 'Connected · shows when the car is on', idleTitle: 'Connected to the comma',
    idleBody: 'The drive view appears when the car is on', theme: 'Switch light / dark', failTitle: 'Cannot reach the drive data',
    failBody: 'Not available over remote access. Open it on the same network as the comma (hotspot or Wi-Fi).' },
  zh: { connecting: '正在连接…', receiving: '接收中', open: '已连接 · 车辆启动后显示', idleTitle: '已连接 comma',
    idleBody: '车辆启动后显示行驶画面', theme: '切换明暗', failTitle: '无法连接行驶数据',
    failBody: '远程访问时不可用。请在与 comma 相同的网络（热点或 Wi-Fi）中打开。' },
};
const viewText = (doc) => TEXT[String(doc.documentElement?.lang || 'ko').toLowerCase().split(/[-_]/)[0]] || TEXT.en;

export function injectPrettyStyle(doc) {
  if (!doc || doc.getElementById(PRETTY_STYLE_ID)) return;
  const style = doc.createElement('style');
  style.id = PRETTY_STYLE_ID;
  style.textContent = PRETTY_CSS;
  (doc.head || doc.documentElement).appendChild(style);
}

function storage(target) {
  try { return target.localStorage || null; } catch (_) { return null; }
}
function readJson(target, key) {
  try { return JSON.parse(storage(target)?.getItem(key) || 'null'); } catch (_) { return null; }
}
function writeJson(target, key, value) {
  try { storage(target)?.setItem(key, JSON.stringify(value)); } catch (_) { /* private mode */ }
}

// ---------- live state -> smoother input ----------
const LANE_PROB_MIN = 0.4;
function modelLine(xy) {
  if (!xy || !xy[0] || !xy[1]) return [];
  const out = [];
  for (let i = 0; i < xy[0].length; i++) {
    const x = Number(xy[0][i]), y = Number(xy[1][i]);
    if (Number.isFinite(x) && Number.isFinite(y) && x >= 0 && x <= 110) out.push([x, y]);
  }
  return out;
}

// The lead: radarState's when it has one; otherwise the model's own first lead (cars without a radar flicker around
// radarState's 0.5 cut-off), switched on at 0.35 and kept to 0.25; a lead that drops out briefly is held 0.8 s.
const RADAR_TO_CAMERA_M = 1.52;
const MODEL_LEAD_ON = 0.35, MODEL_LEAD_OFF = 0.25, LEAD_HOLD_S = 0.8;
export function pickLead(st, t, memo = {}) {
  const rs = st.rs, ml = st.md?.lead, v = st.cs.v || 0;
  memo.modelOn = !!ml && ml.x > 2 && ml.prob >= (memo.modelOn ? MODEL_LEAD_OFF : MODEL_LEAD_ON);
  let lead = null;
  if (rs.st && rs.d > 0) {
    lead = { forward: rs.d, lateral: -(rs.y || 0), speed: Number.isFinite(rs.vl) ? rs.vl : v + (rs.vr || 0), radar: !!rs.radar };
  } else if (memo.modelOn) {
    lead = { forward: ml.x - RADAR_TO_CAMERA_M, lateral: ml.y, speed: Number.isFinite(ml.v) ? ml.v : v, radar: false };
  }
  if (lead) { memo.last = { ...lead, t }; return lead; }
  const last = memo.last;
  if (last && t - last.t < LEAD_HOLD_S) return { ...last, forward: Math.max(0.5, last.forward + (last.speed - v) * Math.max(0, t - last.t)) };
  return null;
}

/** The smoother's input from the live state at time t (seconds): model lines, nearby cars and the lead, alert, route.
 * bsmMemo ({cars: BsmCars, hist: Map}, optional): cars beside and behind us estimated from the blind spot message
 * (bsm_cars.js, as in the 3D view), added to the cars and listed in input.bsmCars for their speed labels. */
export function prettyInput(st, t, types, nowMs = Date.now(), leadMemo = {}, bsmMemo = null) {
  const cs = st.cs, sd = st.sd, cc = st.cc, md = st.md;
  const live = t - st.rx.model < 1.5;
  const ego = egoState(st, t);
  const longActive = !!cc.lon || (!!cs.cen && !!sd.en);
  const latActive = !!cc.lat;
  const input = {
    speedKph: ((cs.vc ?? cs.v) || 0) * 3.6, engaged: live && (longActive || latActive), longActive, latActive,
    lanes: [], leftEdge: [], rightEdge: [], path: [], cars: [], leadRadar: !!st.rs.radar, accel: cs.a || 0,
    alert: null, guidance: null, bsm: live ? [!!cs.lbs, !!cs.rbs] : [false, false], camLimitKph: null,
    ego, signals: ego ?? (live ? { left: !!cs.lb, right: !!cs.rb, hazard: !!cs.hz } : null),
  };
  if (live && md) {
    const left = modelLine(md.re?.[0]), right = modelLine(md.re?.[1]);
    input.leftEdge = left; input.rightEdge = right; input.path = modelLine(md.path);
    const l10 = M.lateralAt(left, 10), r10 = M.lateralAt(right, 10);
    for (let i = 0; i < 4; i++) {
      const points = modelLine(md.ll[i]);
      if (points.length < 2 || (md.lp[i] ?? 0) < LANE_PROB_MIN) continue;
      const lat = M.lateralAt(points, 10);
      if (l10 !== null && r10 !== null && r10 - l10 > 2 && (lat < l10 - 0.3 || lat > r10 + 0.3)) continue;   // outside the road
      const typ = types?.[i] ?? 0;
      input.lanes.push({ points, style: typ === 1 || typ === 6 ? 'solid' : 'dashed' });
    }
  }
  if (live) {
    const v = cs.v || 0;
    const lead = pickLead(st, t, leadMemo);
    if (lead) input.leadRadar = lead.radar;
    let leadIndex = -1, best = 4.0;
    const dets = detections(st, t).map((o) => ({ ...o, lateral: -o.y }));
    if (lead) {
      dets.forEach((o, i) => {
        const score = Math.abs(o.x - lead.forward) + Math.abs(o.lateral - lead.lateral) * 3;
        if (score < best || (o.cipv && best >= 4.0)) { best = Math.min(best, score); leadIndex = i; }
      });
    }
    dets.forEach((o, i) => {
      if (i === leadIndex || !(o.x > 0 && o.x < 90) || Math.abs(o.lateral) >= 9) return;
      // drawn as what the camera says it is, as in the 3D view: car, truck, motorcycle, pedestrian
      const kind = M.objectKind(o.type, o.w);
      const blindspot = kind !== 'ped' && o.x < 8 && ((cs.lbs && o.lateral < -1.5) || (cs.rbs && o.lateral > 1.5));
      // the camera gives no speeds: oncoming cars count as moving toward us, the rest (and people) as moving with traffic
      const oncoming = o.oncoming && kind !== 'ped';
      // a radar target the camera does not cover waits RADAR_HOLD_S before it is drawn (barrier and wall returns)
      input.cars.push({ key: o.key, forward: o.x, lateral: o.lateral, speed: oncoming ? -10 : Math.max(10, v), blindspot, kind,
        confirmed: o.src !== 'r' });
    });
    if (bsmMemo) {
      // only what this view draws can take the estimate over (the 3D view draws from 6 m behind, this one ahead)
      const drawn = dets.filter((o) => o.x > 0 && o.x < 90 && Math.abs(o.lateral) < 9 && o.type !== 4);
      const lines = md ? [0, 1, 2, 3].map((i) => ({ pts: modelLine(md.ll[i]).map(([f, l]) => [f, -l]), prob: md.lp[i] ?? 0 })) : [];
      const est = bsmMemo.cars.update(t, st.frame(BSM_BUS, BSM_ADDR, t, 0.5), [sideLaneY(lines, 0), sideLaneY(lines, 1)],
        withHistory(bsmMemo.hist, t, drawn));
      input.bsmCars = [];
      for (const g of est) {
        if (g.alpha < 0.3) continue;   // fading: the smoother fades it out
        input.bsmCars.push({ key: g.key, side: g.side, kph: g.kph, forward: g.x, lateral: -g.y });
        if (g.x > -8) {
          input.cars.push({ key: g.key, forward: g.x, lateral: -g.y, speed: Math.max(10, v + (g.kph ?? 0) / 3.6), blindspot: true,
            kind: 'car' });
        }
      }
    }
    if (lead) {
      const match = leadIndex >= 0 ? dets[leadIndex] : null;
      input.cars.push({ key: 'L1', forward: lead.forward, lateral: lead.lateral, speed: lead.speed, lead: true,
        kind: match ? M.objectKind(match.type, match.w) : 'car' });
    }
    if ((sd.alertSize || 0) > 0 && (sd.a1 || sd.a2)) input.alert = { text1: sd.a1, text2: sd.a2, status: sd.alertStatus || 0, size: sd.alertSize };
  }
  // 'navdy' includes direct phone input. The separate network receiver can still publish an older route
  // in that mode. Keep the source selection even when its guidance expires or the driver ends the route.
  const direct = st.cm?.externalNavigationSource === 'navdy';
  const cn = !direct && t - st.rx.carrotNavi < NAVI_FRESH_S ? st.cn : null;
  const cm = t - st.rx.carrotMan < NAVI_FRESH_S ? st.cm : null;
  const guidance = M.guidanceFromCarrotMan(cm, st.phoneManeuverDistance(t));
  // Prefer the HUD's actively selected route. Older network publishers can supply carrotNavi alone.
  input.guidance = cm?.externalNavigationActive && guidance ? guidance : M.guidanceFromCarrotNavi(cn) ?? guidance;
  const limit = Number(cm?.nRoadLimitSpeed);
  input.limitKph = M.roadLimitFromCarrotNavi(cn) ?? (limit > 0 && limit < 200 ? Math.round(limit) : null);
  input.camLimitKph = M.cameraLimitFromCarrotNavi(cn) ?? M.cameraLimitFromCarrotMan(cm);
  input.nowMs = nowMs;
  return input;
}

// ---------- drawing ----------
class Painter {
  constructor(ctx) { this.ctx = ctx; this.measures = new Map(); this.spacing = 'letterSpacing' in ctx; }
  font(size, weight) {
    const family = weight === 'extralight' ? DIGITS : FAMILY;
    return `${WEIGHTS[weight] || 500} ${size}px ${family}`;
  }
  measure(text, size, weight = 'medium', spacing = 0) {
    if (!text) return 0;
    const key = `${size}|${weight}|${spacing}|${text}`;
    let w = this.measures.get(key);
    if (w === undefined) {
      const ctx = this.ctx;
      ctx.font = this.font(size, weight);
      if (this.spacing) ctx.letterSpacing = `${spacing}px`;
      w = ctx.measureText(text).width + (this.spacing ? 0 : spacing * text.length);
      if (this.measures.size > 3000) this.measures.clear();
      this.measures.set(key, w);
    }
    return w;
  }
  /** Text vertically centred on y; returns its width. */
  text(text, x, y, size, color, weight = 'medium', anchor = 'left', spacing = 0, alpha = 1) {
    if (!text) return 0;
    const ctx = this.ctx, w = this.measure(text, size, weight, spacing);
    ctx.font = this.font(size, weight);
    if (this.spacing) ctx.letterSpacing = `${spacing}px`;
    ctx.textBaseline = 'middle';
    ctx.textAlign = 'left';
    ctx.fillStyle = M.css(color, alpha);
    ctx.fillText(text, anchor === 'center' ? x - w / 2 : anchor === 'right' ? x - w : x, y);
    return w;
  }
  runs(runs, x, y, anchor = 'left', gap = 0) {
    const widths = runs.map(([t, s, , w]) => this.measure(t, s, w));
    const total = widths.reduce((a, b) => a + b, 0) + gap * Math.max(0, runs.length - 1);
    let cursor = anchor === 'center' ? x - total / 2 : anchor === 'right' ? x - total : x;
    runs.forEach(([t, s, c, w], i) => { this.text(t, cursor, y, s, c, w); cursor += widths[i] + gap; });
    return total;
  }
  ellipsize(text, size, weight, maxWidth) {
    if (this.measure(text, size, weight) <= maxWidth) return text;
    let lo = 0, hi = text.length;
    while (lo < hi) {
      const mid = (lo + hi + 1) >> 1;
      if (this.measure(text.slice(0, mid) + '…', size, weight) <= maxWidth) lo = mid; else hi = mid - 1;
    }
    return text.slice(0, lo) + '…';
  }
  rounded(x, y, w, h, r, fill = null, line = null, lineWidth = 1) {
    const ctx = this.ctx;
    r = Math.max(0, Math.min(r, w / 2, h / 2));
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(x, y, w, h, r);
    else {
      ctx.moveTo(x + r, y); ctx.arcTo(x + w, y, x + w, y + h, r); ctx.arcTo(x + w, y + h, x, y + h, r);
      ctx.arcTo(x, y + h, x, y, r); ctx.arcTo(x, y, x + w, y, r); ctx.closePath();
    }
    if (fill) { ctx.fillStyle = typeof fill === 'string' ? fill : M.css(fill); ctx.fill(); }
    if (line) {
      ctx.lineWidth = lineWidth; ctx.strokeStyle = typeof line === 'string' ? line : M.css(line);
      // the stroke sits inside the shape, as raylib's rounded-rectangle lines do
      ctx.beginPath();
      const i = lineWidth / 2, rr = Math.max(0, r - i);
      if (ctx.roundRect) ctx.roundRect(x + i, y + i, w - 2 * i, h - 2 * i, rr);
      else ctx.rect(x + i, y + i, w - 2 * i, h - 2 * i);
      ctx.stroke();
    }
  }
  pill(x, y, w, h, fill = null, line = null, lineWidth = 1) { this.rounded(x, y, w, h, h / 2, fill, line, lineWidth); }
  rect(x, y, w, h, color) { this.ctx.fillStyle = M.css(color); this.ctx.fillRect(x, y, w, h); }
  circle(cx, cy, r, color) {
    const ctx = this.ctx;
    ctx.beginPath(); ctx.arc(cx, cy, Math.max(0, r), 0, Math.PI * 2); ctx.fillStyle = M.css(color); ctx.fill();
  }
  ellipseGradient(cx, cy, rx, ry, inner, outer) {
    if (rx <= 0 || ry <= 0) return;
    const ctx = this.ctx;
    ctx.save();
    ctx.translate(cx, cy); ctx.scale(1, ry / rx);
    const g = ctx.createRadialGradient(0, 0, 0, 0, 0, rx);
    g.addColorStop(0, typeof inner === 'string' ? inner : M.css(inner));
    g.addColorStop(1, typeof outer === 'string' ? outer : M.css(outer));
    ctx.fillStyle = g;
    ctx.beginPath(); ctx.arc(0, 0, rx, 0, Math.PI * 2); ctx.fill();
    ctx.restore();
  }
  ribbonPath(samples) {
    const ctx = this.ctx;
    ctx.beginPath();
    samples.forEach((s, i) => (i ? ctx.lineTo(s.l[0], s.l[1]) : ctx.moveTo(s.l[0], s.l[1])));
    for (let i = samples.length - 1; i >= 0; i--) ctx.lineTo(samples[i].r[0], samples[i].r[1]);
    ctx.closePath();
  }
  stroke(points, width, color) {
    const ctx = this.ctx;
    ctx.beginPath();
    points.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
    ctx.lineWidth = width; ctx.lineCap = 'round'; ctx.lineJoin = 'round'; ctx.strokeStyle = M.css(color); ctx.stroke();
  }
}

/** The Navdy vehicle frames, painted per colour on demand (a small cache: one frame in one paint is one canvas). A
 * frame's lamp mask sits in the lamp atlas cut to its own box (`lamp`: x, y, w, h, offset in the frame); an atlas from
 * before 2026-12-01 has full-frame masks at the frame's own place. */
class Sprites {
  constructor(doc, meta, body, lamp) {
    this.doc = doc; this.index = M.indexSprites(meta); this.body = body; this.lamp = lamp; this.cache = new Map();
  }
  painted(frame, rgb, lampMask) {
    const key = `${lampMask ? 'L' : 'B'}${frame.x},${frame.y}|${rgb.join(',')}`;
    let c = this.cache.get(key);
    if (c) { this.cache.delete(key); this.cache.set(key, c); return c; }
    c = this.doc.createElement('canvas');
    c.width = frame.w; c.height = frame.h;
    const g = c.getContext('2d');
    const src = lampMask ? this.lamp : this.body;
    const [sx, sy, sw, sh, dx, dy] = lampMask && frame.lamp ? frame.lamp : [frame.x, frame.y, frame.w, frame.h, 0, 0];
    g.drawImage(src, sx, sy, sw, sh, dx, dy, sw, sh);
    g.globalCompositeOperation = 'multiply';
    g.fillStyle = `rgb(${rgb[0]},${rgb[1]},${rgb[2]})`;
    g.fillRect(0, 0, frame.w, frame.h);
    g.globalCompositeOperation = 'destination-in';
    g.drawImage(src, sx, sy, sw, sh, dx, dy, sw, sh);
    this.cache.set(key, c);
    while (this.cache.size > 140) this.cache.delete(this.cache.keys().next().value);
    return c;
  }
}

function loadImage(doc, src) {
  return new Promise((resolve, reject) => {
    const img = new (doc.defaultView?.Image || globalThis.Image)();
    img.decoding = 'async';
    img.onload = () => resolve(img);
    img.onerror = () => reject(new Error(`image ${src}`));
    img.src = src;
  });
}

export async function loadPrettyAssets(target, base = PRETTY_ASSETS) {
  const doc = target.document;
  const font = (async () => {
    try {
      if (!target.FontFace || !doc.fonts) return false;
      const face = new target.FontFace('CarrotPrettyDigits', `url(${base}PrettyDigits-ExtraLight.woff2)`, { weight: '200' });
      doc.fonts.add(await face.load());
      return true;
    } catch (_) { return false; }
  })();
  // revalidated every time; the atlases carry its stamp, so an atlas the browser kept from an older version is never
  // drawn with this version's frame places
  const response = await target.fetch(`${base}sprites.json`, { cache: 'no-cache' });
  if (!response.ok) throw new Error(`sprites ${response.status}`);
  const meta = await response.json();
  const icons = (async () => {   // SF Symbols, white; optional (shapes are drawn without them)
    try {
      const r = await target.fetch(`${base}icons.json`);
      if (!r.ok) return null;
      const info = await r.json();
      return { cell: info.cell, map: info.icons || {}, image: await loadImage(doc, base + info.image) };
    } catch (_) { return null; }
  })();
  const stamp = meta.stamp ? `?v=${encodeURIComponent(meta.stamp)}` : '';
  const [body, lamp] = await Promise.all([loadImage(doc, base + meta.body + stamp), loadImage(doc, base + meta.lamp + stamp)]);
  await font;
  const sprites = new Sprites(doc, meta, body, lamp);
  sprites.icons = await icons;
  return sprites;
}

export class PrettyRenderer {
  constructor(canvas, options = {}) {
    this.canvas = canvas; this.doc = canvas.ownerDocument; this.ctx = canvas.getContext('2d');
    this.layer = this.doc.createElement('canvas'); this.lctx = this.layer.getContext('2d');
    this.p = new Painter(this.ctx); this.lp = new Painter(this.lctx);
    this.sprites = options.sprites || null; this.dpr = 1; this.cssW = 1; this.cssH = 1; this.layout = M.prettyLayout(1, 1);
    this.insetTopRight = Math.max(0, Number(options.insetTopRight) || 0);   // CSS px kept free for a host button
  }
  resize(w, h, dpr) {
    this.cssW = Math.max(1, w); this.cssH = Math.max(1, h); this.dpr = dpr;
    const pw = Math.max(1, Math.round(w * dpr)), ph = Math.max(1, Math.round(h * dpr));
    if (this.canvas.width !== pw || this.canvas.height !== ph) { this.canvas.width = pw; this.canvas.height = ph; }
    if (this.layer.width !== pw || this.layer.height !== ph) { this.layer.width = pw; this.layer.height = ph; }
    this.layoutMap = false;
    this.layout = M.prettyLayout(this.cssW, this.cssH);
    this.p.measures.clear(); this.lp.measures.clear();
  }
  base(ctx) {
    const L = this.layout, s = L.scale * this.dpr;
    // centre the design canvas (it is sized to the viewport aspect, so this only absorbs rounding)
    const ox = (this.cssW - L.W * L.scale) / 2 * this.dpr, oy = (this.cssH - L.H * L.scale) / 2 * this.dpr;
    ctx.setTransform(s, 0, 0, s, ox, oy);
  }

  draw(view, data, pal) {
    if (this.layoutMap !== Boolean(data.map)) {   // an upright phone gives a showing map its own band
      this.layoutMap = Boolean(data.map);
      this.layout = M.prettyLayout(this.cssW, this.cssH, { map: this.layoutMap });
    }
    const ctx = this.ctx, L = this.layout;
    this.dark = pal === M.DARK;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.globalAlpha = 1; ctx.globalCompositeOperation = 'source-over';
    ctx.fillStyle = M.css(pal.bg0);
    ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);
    this.base(ctx);
    // radial-gradient(1200x520 at 50% 115%, bg1, bg0 70%), centred under the road
    this.p.ellipseGradient(L.scene.cx, L.H + 72, Math.max(840, L.W * 0.44), 364 * Math.max(1, L.H / 480), pal.bg1, pal.bg0);
    this.drawScene(view, pal, data.ego);
    this.drawCars(view, pal, data.ego);
    this.drawSignals(view, pal);
    this.drawLeadLabel(view, pal);
    this.drawBsmLabels(view, data, pal);
    if (L.kind !== 'wide') { this.drawDashboard(view, data, pal); return; }
    this.group(L.speed, () => this.drawSpeed(view, data, pal));
    this.group(L.card, () => this.drawCard(view, data, pal));
    if (L.music && data.music) this.group(L.music, () => this.drawMusic(L.music.variant, data.music, pal));
    this.withUi(() => {
      this.drawChipAndStatus(data, pal);
      this.drawRoadInfo(view, data, pal);
      this.drawAlert(view, pal);
    });
  }
  /** Draw at the layout's ui scale: everything in fn is that much smaller, at the same places on the screen. */
  withUi(fn) {
    const L = this.layout, u = L.ui || 1;
    if (u === 1) return fn();
    const div = (o) => (o ? Object.fromEntries(Object.entries(o).map(([k, v]) => [k, typeof v === 'number' ? v / u : v])) : o);
    const Lu = { ...L, W: L.W / u, H: L.H / u, scale: L.scale * u, chip: div(L.chip), status: div(L.status), info: div(L.info),
      alert: L.alert && { cx: L.alert.cx / u, top: L.alert.top == null ? null : L.alert.top / u }, scene: div(L.scene) };
    const ctx = this.ctx;
    ctx.save(); ctx.scale(u, u);
    this.layout = Lu;
    try { return fn(); } finally { this.layout = L; ctx.restore(); }
  }
  group(g, fn) {
    const ctx = this.ctx;
    ctx.save(); ctx.translate(g.tx, g.ty); ctx.scale(g.k, g.k);
    try { fn(); } finally { ctx.restore(); }
  }

  // --- road scene: drawn on a layer, faded at its left and right edges as one ---
  drawScene(view, pal, ego) {
    const vp = this.layout.scene, ctx = this.lctx, p = this.lp;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.globalAlpha = 1; ctx.globalCompositeOperation = 'source-over';
    ctx.clearRect(0, 0, this.layer.width, this.layer.height);
    this.base(ctx);
    const surface = M.roadSurface(vp, view.leftEdge, view.rightEdge, view.path);
    if (surface.length) {
      let top = Infinity, bottom = -Infinity;
      for (const s of surface) { top = Math.min(top, s.l[1]); bottom = Math.max(bottom, s.l[1]); }
      const g = ctx.createLinearGradient(0, top, 0, Math.max(top + 1, bottom));
      g.addColorStop(0, M.css(pal.road, 0)); g.addColorStop(0.45, M.css(pal.road, 0.75)); g.addColorStop(1, M.css(pal.road, 1));
      p.ribbonPath(surface); ctx.fillStyle = g; ctx.fill();
    }
    if (pal.dark && ego) drawBeams(ctx, vp, ego.lamps);
    // lane lines and road edges: one colour, faded with distance (a vertical gradient: distance only depends on y)
    const yNear = M.project(vp, 0, M.ROAD_NEAR_M)[1], yFar = M.project(vp, 0, 104.5)[1];
    const lane = ctx.createLinearGradient(0, yNear, 0, yFar);
    for (const f of [M.ROAD_NEAR_M, 0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 104.5]) {
      const y = M.project(vp, 0, f)[1];
      lane.addColorStop(Math.max(0, Math.min(1, (y - yNear) / (yFar - yNear))), M.css(pal.lane, M.distanceFade(f)));
    }
    ctx.fillStyle = lane;
    const fill = (segments, opacity) => {
      for (const seg of segments) {
        ctx.globalAlpha = Math.max(0, Math.min(1, opacity * seg.alpha));
        p.ribbonPath(seg.samples); ctx.fill();
      }
    };
    // blind spot: the neighbouring lane glows red beside us, as in the 3D view
    (view.bsm || []).forEach((a, i) => {
      if (!(a > 0.01)) return;
      const zone = M.bsmZone(vp, view.lanes, i === 0 ? -1 : 1);
      const y0 = zone[0].l[1], y1 = zone[zone.length - 1].l[1];
      const g = ctx.createLinearGradient(0, y0, 0, Math.min(y0 - 1, y1));
      g.addColorStop(0, M.css(pal.red, 0.5 * a)); g.addColorStop(0.55, M.css(pal.red, 0.3 * a)); g.addColorStop(1, M.css(pal.red, 0));
      ctx.globalAlpha = 1; p.ribbonPath(zone); ctx.fillStyle = g; ctx.fill();
      ctx.fillStyle = lane;
    });
    for (const l of view.lanes) fill(M.laneSegments(vp, l.points, l.style, view.travel), l.opacity);
    for (const e of view.edges) fill(M.roadEdgeSegments(vp, e.points), e.opacity);
    ctx.globalAlpha = 1;
    if (view.pathOpacity > 0) {
      const path = M.pathRibbon(vp, view.path);
      const y0 = path.length ? path[0].l[1] : 0, y1 = path.length ? path[path.length - 1].l[1] : 0;
      if (path.length && y0 - y1 > 1) {
        const g = ctx.createLinearGradient(0, y0, 0, y1);
        for (const f of [M.PATH_NEAR_M, 8, 16, 26, 36, 46, 50.55, 56, 62, M.PATH_FAR_M]) {
          const y = M.project(vp, 0, f)[1];
          g.addColorStop(Math.max(0, Math.min(1, (y - y0) / (y1 - y0))), M.css(pal.accent, view.pathOpacity * M.pathAlpha(f)));
        }
        p.ribbonPath(path); ctx.fillStyle = g; ctx.fill();
      }
    }
    // side fade: the scene dissolves into the background at its left and right ends
    ctx.globalCompositeOperation = 'destination-in';
    const side = ctx.createLinearGradient(vp.x, 0, vp.x + vp.w, 0);
    side.addColorStop(0, 'rgba(0,0,0,0)'); side.addColorStop(M.SIDE_FADE_FRACTION, 'rgba(0,0,0,1)');
    side.addColorStop(1 - M.SIDE_FADE_FRACTION, 'rgba(0,0,0,1)'); side.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.fillStyle = side;
    ctx.fillRect(-10000, -10000, 30000, 30000);
    if (vp.y + vp.h < this.layout.H - 1) {
      // the road ends above the panels: fade its near end out instead of cutting it straight
      const bottom = ctx.createLinearGradient(0, vp.y + vp.h - 56, 0, vp.y + vp.h + 4);
      bottom.addColorStop(0, 'rgba(0,0,0,1)'); bottom.addColorStop(1, 'rgba(0,0,0,0)');
      ctx.fillStyle = bottom;
      ctx.fillRect(-10000, -10000, 30000, 30000);
    }
    ctx.globalCompositeOperation = 'source-over';
    const main = this.ctx;
    main.save(); main.setTransform(1, 0, 0, 1, 0, 0); main.drawImage(this.layer, 0, 0); main.restore();
  }

  drawCars(view, pal, state) {
    const vp = this.layout.scene;
    for (const car of view.cars) {
      const box = M.carBox(vp, car.lateral, car.depth, car.kind);
      const fade = M.sideFade(vp, box.cx) * car.opacity;
      if (fade <= 0) continue;
      const ring = car.lead ? pal.lead : (car.glow > 0 ? pal.bsm : null);
      const opacity = (car.oncoming ? 0.55 : 1) * fade;
      this.decals(box, pal, ring, car.lead ? 1 : car.glow, car.glow, opacity);
      const paint = car.lead ? pal.lead : M.bodyTone(car.key, pal.dark);
      this.sprite(car.lateral, car.depth, paint, opacity, !car.oncoming, box, car.heading || 0, car.kind);
    }
    const ego = M.carBox(vp, 0, M.EGO_DEPTH);
    this.decals(ego, pal, null, 1, 0, 1);
    if (this.egoSprite && this.egoSprite.model === state?.model) {
      drawEgo(this.ctx, vp, this.egoSprite, state, view.signals);
      return;
    }
    this.sprite(0, M.EGO_DEPTH, pal.ego, 1, true, ego);
    this.egoSignalLamps(view);
  }
  /** Our car's own rear lamp on a signalling side flashes amber with the tell-tale (its half of the lamp mask). */
  egoSignalLamps(view) {
    const s = view.signals;
    if (!s || !this.sprites) return;
    const ctx = this.ctx, [gx] = M.projectDepth(this.layout.scene, 0, M.EGO_DEPTH);
    for (const [sig, left] of [[s.left, true], [s.right, false]]) {
      const a = sig.lit * sig.show;
      if (!(a > 0.02)) continue;
      ctx.save();
      ctx.beginPath(); ctx.rect(left ? gx - 1e4 : gx, -1e4, 1e4, 3e4); ctx.clip();
      this.spriteLayers(this.spriteFrames(0, M.EGO_DEPTH, 0, 'car'), 0, M.EGO_DEPTH, SIGNAL_LAMP, true, a);
      ctx.restore();
    }
  }

  decals(box, pal, ring, ringAlpha, glow, opacity) {
    const p = this.p, { w, h, gy } = box;
    if (glow > 0) p.ellipseGradient(box.cx, gy - h * 0.2, w * 0.95, h * 0.75, M.css(pal.bsm, 0.55 * glow * opacity), M.css(pal.bsm, 0));
    p.ellipseGradient(box.cx, gy + 1, w * 0.6 + 6, Math.max(3, w * 0.08) + 5, M.css(SHADOW, pal.shadowAlpha * opacity), M.css(SHADOW, 0));
    if (ring) {
      const y = gy + Math.max(5, box.scale * 0.1), thick = Math.max(2.5, box.scale * 0.06), left = box.cx - w / 2;
      p.stroke([[left + w * 0.04, y], [left + w * 0.96, y]], thick, [ring[0], ring[1], ring[2], 0.95 * ringAlpha * opacity]);
    }
  }

  sprite(lateral, depth, paint, opacity, lamps, box, heading = 0, kind = 'car') {
    if (opacity <= 0) return;
    if (!this.sprites) {
      // assets still loading: a plain rounded body
      this.p.rounded(box.cx - box.w / 2, box.gy - box.h * 0.6, box.w, box.h * 0.6, box.h * 0.12, M.css(paint, opacity));
      return;
    }
    const layers = this.spriteFrames(lateral, depth, heading, kind);
    this.spriteLayers(layers, lateral, depth, paint, false, opacity);
    if (lamps) this.spriteLayers(layers, lateral, depth, TAIL_LIGHT, true, opacity * 0.85);
  }
  /** The frames around the viewing angle, cross-faded: frame k over the ones before it with alpha w_k / (w_1 + .. + w_k). */
  spriteFrames(lateral, depth, heading, kind) {
    let cumulative = 0;
    return M.spriteBlend(this.sprites.index, this.layout.scene, lateral, depth, heading, kind)
      .map(([frame, w]) => { cumulative += w; return [frame, w / cumulative]; });
  }
  /** One layer of a sprite: the body in `rgb`, or (lamp) its lamp mask in `rgb`. */
  spriteLayers(layers, lateral, depth, rgb, lamp, alpha) {
    const ctx = this.ctx, vp = this.layout.scene, [gx, gy] = M.projectDepth(vp, lateral, depth);
    for (const [frame, mix] of layers) {
      if (lamp && this.sprites.index.meta.version >= 2 && !frame.lamp) continue;   // a pedestrian has no lamps
      const [x, y, w, h] = M.spriteRect(vp, frame, lateral, depth);
      // the frame has no perspective: level its bumper and keep it upright, as the scene would draw the car
      const [a, b] = M.spriteAffine(frame.yaw, frame.elev);
      ctx.save(); ctx.translate(gx, gy); ctx.transform(a, b, 0, 1, 0, 0); ctx.translate(-gx, -gy);
      ctx.globalAlpha = Math.max(0, Math.min(1, alpha * mix));
      ctx.drawImage(this.sprites.painted(frame, rgb, lamp), x, y, w, h);
      ctx.restore();
    }
    ctx.globalAlpha = 1;
  }

  drawLeadLabel(view, pal) {
    const vp = this.layout.scene;
    const car = view.cars.find((c) => c.lead);
    if (!car || !view.lead) return;
    const [x, ground] = M.projectDepth(vp, car.lateral, car.depth);
    const fade = M.sideFade(vp, x) * car.opacity;
    if (fade <= 0) return;
    let top = ground - M.carBox(vp, car.lateral, car.depth, car.kind).h;
    if (this.sprites) {
      const [frame] = M.spriteBlend(this.sprites.index, vp, car.lateral, car.depth, car.heading || 0, car.kind)[0];
      top = M.spriteRect(vp, frame, car.lateral, car.depth)[1] + 4;
    }
    const u = this.layout.ui || 1;
    this.p.text(`${view.lead.forward.toFixed(1)} m`, x, top - 21 * u, 24 * u, pal.fg, 'semibold', 'center', 0, fade);
  }

  // How much faster a car beside / behind us goes (blind spot message): over it, or on its side at the road's near end
  // while it is still behind the view.
  drawBsmLabels(view, data, pal) {
    const vp = this.layout.scene, u = this.layout.ui || 1, p = this.p;
    for (const b of data.bsmCars || []) {
      if (b.kph === null || b.kph === undefined) continue;
      const car = view.cars.find((c) => c.key === b.key);
      let x, y = Infinity, alpha = 1;
      if (car && car.opacity > 0.3) {
        const [cx, ground] = M.projectDepth(vp, car.lateral, car.depth);
        x = cx; y = ground - M.carBox(vp, car.lateral, car.depth, car.kind).h - 22 * u; alpha = Math.max(0.6, M.sideFade(vp, cx)) * car.opacity;
      }
      if (!(y < vp.y + vp.h - 40 * u)) {   // the car (or its top) not in view yet
        x = M.projectDepth(vp, b.lateral, M.sceneDepth(M.ROAD_NEAR_M))[0];
        y = vp.y + vp.h - 34 * u; alpha = 1;
      }
      x = Math.min(vp.x + vp.w * 0.78, Math.max(vp.x + vp.w * 0.22, x));
      if (!(alpha > 0)) continue;
      const text = `${b.kph > 0 ? '+' : ''}${b.kph} km/h`;
      const h = 34 * u, w = p.measure(text, 20 * u, 'semibold') + 24 * u;
      this.ctx.globalAlpha = alpha;
      p.pill(x - w / 2, y - h / 2, w, h, M.css(pal.bsm, 0.92));
      p.text(text, x, y, 20 * u, [255, 255, 255, 1], 'semibold', 'center');
      this.ctx.globalAlpha = 1;
    }
  }

  // --- turn signals: the cluster's green arrows either side of our car, flashing; hazards add the hazard sign ---
  /** Where the tell-tales go: a round badge each side of our car, level with its rear lamps and clear of its body;
   * the hazard badge on its rear window, where nothing else is ever drawn (over the roof it covered a close lead,
   * under the bumper the HUD's lead line). r: the badges' radius. */
  signalPlaces() {
    const vp = this.layout.scene, ego = M.carBox(vp, 0, M.EGO_DEPTH);
    const r = Math.max(16, Math.min(40, ego.h * 0.27)), y = ego.gy - ego.h * 0.4, dx = ego.w / 2 + r * 1.55;
    return { r, left: [ego.cx - dx, y], right: [ego.cx + dx, y], hazard: [ego.cx, ego.gy - ego.h * 0.8] };
  }
  drawSignals(view, pal) {
    const s = view.signals;
    if (!s || !(s.left.show > 0 || s.right.show > 0 || s.hazard > 0)) return;
    const P = this.signalPlaces();
    for (const [name, sig, at, dir] of [['arrowshape.left.fill', s.left, P.left, -1], ['arrowshape.right.fill', s.right, P.right, 1]]) {
      if (sig.show > 0) this.signalBadge(at, P.r, sig.show, sig.lit, pal.signal, pal, (c) => {
        if (!this.icon(name, at[0], at[1], P.r * 1.22, c)) this.signalArrow(at[0], at[1], P.r * 1.22, dir, c);
      });
    }
    if (s.hazard > 0) {
      const lit = Math.max(s.left.lit, s.right.lit), [x, y] = P.hazard;
      this.signalBadge(P.hazard, P.r * 0.8, s.hazard, lit, pal.red, pal, (c) => {
        if (!this.icon('hazardsign.fill', x, y - P.r * 0.05, P.r * 1.0, c)) this.hazardTriangle(x, y, P.r * 1.0, c);
      });
    }
  }
  /** A tell-tale on a dark round badge (it sits on the road, over lane lines): a glow and a lit rim while the lamp
   * is on; between flashes the symbol stays, dimmed, so its place does not jump. */
  signalBadge([x, y], r, show, lit, tone, pal, symbol) {
    const p = this.p, ctx = this.ctx, on = lit * show;
    if (on > 0.01) p.ellipseGradient(x, y, r * 2.1, r * 2.1, M.css(tone, 0.34 * on), M.css(tone, 0));
    ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2);
    ctx.fillStyle = M.css(pal.pill, show); ctx.fill();
    ctx.lineWidth = Math.max(1, r * 0.08);
    ctx.strokeStyle = M.css([tone[0], tone[1], tone[2], show * (0.25 + 0.6 * lit)]); ctx.stroke();
    symbol([tone[0], tone[1], tone[2], show * (0.28 + 0.72 * lit)]);
  }
  /** Shapes for when the icon atlas has not loaded: a block arrow and a hollow triangle. */
  signalArrow(cx, cy, size, dir, color) {
    const ctx = this.ctx, k = size / 2, pts = [[-0.9, -0.28], [0.05, -0.28], [0.05, -0.75], [0.95, 0], [0.05, 0.75], [0.05, 0.28], [-0.9, 0.28]];
    ctx.beginPath();
    pts.forEach(([x, y], i) => (i ? ctx.lineTo(cx + dir * x * k, cy + y * k) : ctx.moveTo(cx + dir * x * k, cy + y * k)));
    ctx.closePath(); ctx.fillStyle = M.css(color); ctx.fill();
  }
  hazardTriangle(cx, cy, size, color) {
    const ctx = this.ctx, r = size / 2;
    ctx.beginPath(); ctx.moveTo(cx, cy - r); ctx.lineTo(cx + r * 0.95, cy + r * 0.7); ctx.lineTo(cx - r * 0.95, cy + r * 0.7); ctx.closePath();
    ctx.lineWidth = size * 0.14; ctx.lineJoin = 'round'; ctx.strokeStyle = M.css(color); ctx.stroke();
  }

  // --- left: speed, limit, gears, set speed, acceleration (the HUD's left panel) ---
  drawSpeed(view, data, pal) {
    const p = this.p;
    p.text(String(M.displaySpeed(data.speedKph)), 395, 194, 196, M.speedColor(data, pal), 'extralight', 'right', -5);
    p.text('km/h', 384, 317, 22, pal.fg2, 'medium', 'right', 1);
    if (data.limitKph) this.limitSign(458, 162, 40, 9, String(data.limitKph), 31, pal.red);
    const gear = M.gearLetter(data.gear);
    let x = 102;
    for (const letter of ['P', 'R', 'N', gear && !'PRN'.includes(gear) ? gear : 'D']) {
      x += p.text(letter, x, 400, 26, letter === gear ? pal.fg : pal.fg3, 'semibold') + 18;
    }
    this.setSpeedPill(data, pal);
    p.rounded(102, 446, 396, 4, 2, pal.line);
    const [start, width] = M.accelBar(view.accel);
    if (width >= 1) {
      const left = 300 + start, ctx = this.ctx;
      const g = ctx.createLinearGradient(left, 0, left + width, 0);
      if (start >= 0) { g.addColorStop(0, M.css(pal.accent)); g.addColorStop(1, M.css(pal.accentSoft)); }
      else { g.addColorStop(0, 'rgb(255,181,71)'); g.addColorStop(1, M.css(pal.warn)); }
      ctx.fillStyle = g; ctx.fillRect(left, 446, width, 4);
    }
    p.rect(299, 442, 2, 12, pal.fg3);
  }
  limitSign(cx, cy, r, ring, text, size, red) {
    this.p.circle(cx, cy, r, red);
    this.p.circle(cx, cy, r - ring, WHITE);
    this.p.text(text, cx, cy, size, LIMIT_TEXT, 'bold', 'center', -1);
  }
  /** The set-speed pill (cruise icon, set speed, follow-gap bars). Left edge at x0, or right edge at x0 when
   * anchor is 'right'; s scales it. Returns its width. */
  setSpeedPill(data, pal, x0 = 272, y0 = 378, s = 1, anchor = 'left') {
    const p = this.p;
    const alpha = data.cruiseOn ? 1 : 0.45;
    const accent = [pal.accent[0], pal.accent[1], pal.accent[2], alpha];
    const setText = data.cruiseKph ? String(M.displaySpeed(data.cruiseKph)) : '--';
    const vw = p.measure(setText, 24 * s, 'semibold'), uw = p.measure('km/h', 15 * s, 'medium');
    const h = 44 * s;
    const width = (14 + 22 + 10) * s + vw + 10 * s + uw + 16 * s + (4 * 7 + 3 * 4) * s + 18 * s;
    if (anchor === 'right') x0 -= width;
    p.pill(x0, y0, width, h, null, accent, 1.6 * s);
    const cy = y0 + h / 2;
    this.cruiseIcon(x0 + 25 * s, cy, accent, s);
    let x = x0 + 46 * s;
    p.text(setText, x, cy, 24 * s, accent, 'semibold');
    x += vw + 10 * s;
    p.text('km/h', x, cy + s, 15 * s, accent, 'medium', 'left', 0, 0.8);
    x += uw + 16 * s;
    for (let i = 1; i <= 4; i++) {
      const bx = x + (i - 1) * 11 * s;
      if (i <= data.gap) p.rounded(bx, cy - 8 * s, 7 * s, 16 * s, 2 * s, accent);
      else p.rounded(bx, cy - 8 * s, 7 * s, 16 * s, 2 * s, null, [accent[0], accent[1], accent[2], accent[3] * 0.5], 1.5 * s);
    }
    return width;
  }
  cruiseIcon(cx, cy, color, s = 1) {
    const ctx = this.ctx;
    ctx.beginPath(); ctx.arc(cx, cy + 2 * s, 7.9 * s, Math.PI, Math.PI * 2);
    ctx.lineWidth = 2.2 * s; ctx.strokeStyle = M.css(color); ctx.lineCap = 'butt'; ctx.stroke();
    this.p.stroke([[cx - 0.5 * s, cy + 2 * s], [cx + 4 * s, cy - 3 * s]], 1.8 * s, color);
    this.p.circle(cx, cy + 2 * s, 1.6 * s, color);
  }
  accelBar(view, pal, x, y, w) {
    const p = this.p, mid = x + w / 2;
    p.rounded(x, y, w, 4, 2, pal.line);
    const [start, width] = M.accelBar(view.accel).map((v) => v * (w / 2) / 196);
    if (width >= 1) {
      const left = mid + start, ctx = this.ctx;
      const g = ctx.createLinearGradient(left, 0, left + width, 0);
      if (start >= 0) { g.addColorStop(0, M.css(pal.accent)); g.addColorStop(1, M.css(pal.accentSoft)); }
      else { g.addColorStop(0, 'rgb(255,181,71)'); g.addColorStop(1, M.css(pal.warn)); }
      ctx.fillStyle = g; ctx.fillRect(left, y, width, 4);
    }
    p.rect(mid - 1, y - 4, 2, 12, pal.fg3);
  }

  // --- top: status chip, temperature and clock ---
  chipSize(data) {
    const p = this.p;
    const [text, engaged] = M.statusChip(data.longActive, data.latActive);
    const gapText = engaged && data.gap && data.longActive ? `${data.gap}단계` : null;
    const main = p.measure(text, 18, 'semibold');
    const extra = gapText ? 25 + p.measure('차간', 18, 'medium') + 12 + p.measure(gapText, 18, 'semibold') : 0;
    return { text, engaged, gapText, main, width: 46 + main + extra };
  }
  statusItems(data) {
    const items = [];
    if (data.outsideC !== null && data.outsideC !== undefined) items.push(['thermo', `${data.outsideC.toFixed(1)}°C`]);
    if (data.fuelPct !== null && data.fuelPct !== undefined) items.push(['fuel', `연료 ${M.roundHalfUp(data.fuelPct)}%`]);
    return items;
  }
  statusWidth(items, clock) {
    const p = this.p;
    let w = clock ? p.measure(clock, 30, 'regular', 0.5) + 22 : 0;
    for (const [, text] of items) w += p.measure(text, 20, 'medium') + 48;
    return w;
  }
  drawChipAndStatus(data, pal) {
    const p = this.p, L = this.layout;
    const chip = this.chipSize(data);
    let items = this.statusItems(data);
    const clock = data.clock;
    // the host's buttons (close, fullscreen) sit in the top-right corner: keep what is drawn there clear of them
    const inset = this.insetTopRight / L.scale;
    const statusRight = L.status.x - (L.status.x > L.W * 0.8 ? inset : 0);
    let chipX = L.chip.anchor === 'center' ? L.chip.x - chip.width / 2 : L.chip.x;
    if (L.chip.anchor === 'center') chipX = Math.max(8, Math.min(chipX, L.W - inset - 10 - chip.width));
    let chipY = L.chip.y;
    const overlaps = () => chipX < statusRight + 16 && chipX + chip.width + 16 > statusRight - this.statusWidth(items, clock);
    if (overlaps()) items = [];
    if (overlaps()) chipY += L.chip.anchor === 'center' ? 54 : 50;   // no room beside the clock: one row lower
    this.statusLine(items, clock, statusRight, L.status.y, pal);
    // chip
    p.pill(chipX, chipY, chip.width, 40, pal.card, pal.cardLine);
    const ccy = chipY + 20, dot = chip.engaged ? pal.accent : pal.fg3;
    if (chip.engaged) p.ellipseGradient(chipX + 23, ccy, 12, 12, M.css(dot, 0.45), M.css(dot, 0));
    p.circle(chipX + 23, ccy, 5, dot);
    let tx = chipX + 40;
    p.text(chip.text, tx, ccy, 18, pal.fg, 'semibold');
    if (chip.gapText) {
      tx += chip.main + 12;
      p.rect(tx, ccy - 9, 1, 18, pal.cardLine);
      tx += 13;
      p.runs([['차간', 18, pal.fg2, 'medium'], [chip.gapText, 18, pal.fg, 'semibold']], tx, ccy, 'left', 12);
    }
    this.chipBottom = chipY + 40;
  }
  /** The HUD's top-right status: the outside temperature with its thermometer, then the clock, right-aligned. */
  statusLine(items, clock, right, cy, pal) {
    const p = this.p;
    let x = right;
    if (clock) x -= p.text(clock, x, cy, 30, pal.fg, 'regular', 'right', 0.5) + 22;
    for (const [icon, text] of [...items].reverse()) {
      x -= p.text(text, x, cy, 20, pal.fg2, 'medium', 'right');
      x -= 26;
      if (icon === 'thermo' && !this.icon('thermometer.medium', x + 10, cy, 22, pal.fg2)) this.thermoIcon(x + 10, cy, pal.fg2);
      if (icon === 'fuel') this.icon('fuelpump.fill', x + 10, cy, 20, pal.fg2);
      x -= 22;
    }
  }
  thermoIcon(cx, cy, color) {
    const p = this.p, ctx = this.ctx, w = 1.6, top = cy - 9, bulbY = cy + 4.6, r = 4.2;
    p.stroke([[cx - 2, bulbY - 2.6], [cx - 2, top + 2]], w, color);
    p.stroke([[cx + 2, bulbY - 2.6], [cx + 2, top + 2]], w, color);
    ctx.lineWidth = w; ctx.strokeStyle = M.css(color);
    ctx.beginPath(); ctx.arc(cx, top + 2, 2, Math.PI, Math.PI * 2); ctx.stroke();
    ctx.beginPath(); ctx.arc(cx, bulbY, r - w / 2, -Math.PI * 0.2, Math.PI * 1.2); ctx.stroke();
    p.circle(cx, bulbY, 2.1, color);
    p.rect(cx - 0.8, top + 4.5, 1.6, bulbY - top - 5, color);
  }

  // --- bottom of the road: where the road goes and what is ahead ---
  drawRoadInfo(view, data, pal) {
    const p = this.p, L = this.layout, g = data.guidance, lead = view.lead;
    const runs = [];
    if (M.guidanceVisible(g) && g.mainText) runs.push([`${g.mainText} 방면`, 17, pal.fg, 'semibold']);
    if (lead && lead.opacity >= 0.5) {
      runs.push([`앞차 ${lead.forward.toFixed(1)} m`, 17, runs.length ? pal.fg2 : pal.fg, runs.length ? 'medium' : 'semibold']);
      if (Number.isFinite(lead.speedKph)) runs.push([`${M.displaySpeed(lead.speedKph)} km/h`, 17, pal.fg2, 'medium']);
      runs.push([lead.radar ? '레이더' : '카메라', 17, pal.fg2, 'medium']);
    } else runs.push(['앞차 없음', 17, pal.fg2, 'medium']);
    const width = runs.reduce((s, [t, sz, , w]) => s + p.measure(t, sz, w), 0) + 14 * (runs.length - 1) + 32;
    const x0 = Math.max(12, Math.min(L.W - 12 - width, L.info.x - width / 2));
    p.pill(x0, L.info.y, width, 34, pal.pill, pal.cardLine);
    p.runs(runs, x0 + 16, L.info.y + 17, 'left', 14);
  }

  // --- right: navigation or this drive (the HUD's card, at 1432..1880 x 84..436) ---
  drawCard(view, data, pal) {
    const p = this.p, x0 = 1432, y0 = 84, w = 448, h = 352;
    if (!pal.dark) for (const [grow, a] of [[18, 3], [10, 4], [4, 5]]) {
      p.rounded(x0 - grow, y0 + 10 - grow * 0.4, w + grow * 2, h + grow * 0.8, 30 + grow, `rgba(20,30,45,${a / 255})`);
    }
    p.rounded(x0, y0, w, h, 30, pal.card, pal.cardLine);
    if (data.map) { this.mapCard(view, data, pal, x0, y0, w, h, 30); return; }
    if (M.guidanceVisible(data.guidance)) this.naviCard(view, data, pal, x0, y0, w, h);
    else this.tripCard(data, pal, x0, y0, w, h);
  }
  // the HUD card's two faces without a map: the next turn and the remainder, or this drive
  naviCard(view, data, pal, x0, y0, w, h) {
    const p = this.p, g = data.guidance, cx0 = x0 + 30, cy0 = y0 + 28, inner = w - 60;
    p.rounded(cx0, cy0, 98, 98, 24, pal.fg);
    this.turnGlyph(g.turnInfo, cx0 + 49, cy0 + 49, 98, pal.bg0);
    const [value, unit] = M.formatTurnDistance(g.turnDistance);
    const tx = cx0 + 120;
    const vw = p.text(value, tx, cy0 + 30, 58, pal.fg, 'semibold', 'left', -1);
    p.text(unit, tx + vw + 4, cy0 + 40, 26, pal.fg2, 'medium');
    const road = p.ellipsize([g.mainText, M.turnLabel(g.turnInfo)].filter(Boolean).join(' · '), 24, 'medium', x0 + w - 30 - tx);
    p.text(road, tx, cy0 + 84, 24, pal.fg2, 'medium');
    this.bar(cx0, y0 + 148, inner, 6, view.turnProgress, pal.line, pal.accent);
    const [minutes, minUnit] = M.remainingMinutes(g.goalTime);
    const arrival = g.goalTime > 0 ? M.clock12(new Date(data.nowMs + g.goalTime * 1000)) : '--';
    this.statRow([['도착', arrival, ''], ['남은 거리', g.goalDistance > 0 ? (g.goalDistance / 1000).toFixed(1) : '--', 'km'],
      ['남은 시간', g.goalTime > 0 ? minutes : '--', g.goalTime > 0 ? minUnit : '']], cx0, y0 + 182, inner, pal, 32);
    const footTop = y0 + h - 78;
    p.rect(cx0, footTop, inner, 1, pal.cardLine);
    const fy = footTop + 35;
    if (data.limitKph) {
      this.limitSign(cx0 + 17, fy, 17, 4, String(data.limitKph), 13, pal.red);
      p.text('현재 제한속도', cx0 + 44, fy, 19, pal.fg2, 'regular');
    }
    if (g.source === 'navdy') p.text('나브디 경유 안내', x0 + w - 30, fy, 17, pal.fg2, 'regular', 'right');
  }
  tripCard(data, pal, x0, y0, w, h) {
    const p = this.p, cx0 = x0 + 30, cy0 = y0 + 28, inner = w - 60, trip = data.trip;
    p.text('이번 주행', cx0, cy0 + 11, 18, pal.fg2, 'semibold', 'left', 0.5);
    this.statRow(M.tripHeadline(trip), cx0, cy0 + 46, inner, pal, 34);
    const ratio = M.tripAutoRatio(trip), ry = cy0 + 128;
    p.text('자동 주행', cx0, ry, 15, pal.fg2, 'regular');
    p.text(ratio === null ? '--' : `${M.roundHalfUp(ratio)}%`, x0 + w - 30, ry, 17, pal.fg, 'semibold', 'right');
    this.bar(cx0, ry + 16, inner, 6, ratio === null ? null : ratio / 100, pal.line, pal.accent);
    const divY = ry + 44;
    p.rect(cx0, divY, inner, 1, pal.cardLine);
    p.text('이번 주행 기록', cx0, divY + 22, 15, pal.fg3, 'semibold');
    this.statRow(M.tripExtras(trip), cx0, divY + 50, inner, pal, 26);
  }
  bar(x, y, w, h, fraction, track, fill) {
    this.p.rounded(x, y, w, h, h / 2, track);
    if (fraction !== null && fraction > 0) this.p.rounded(x, y, Math.max(h, w * Math.min(1, fraction)), h, h / 2, fill);
  }
  statRow(cells, x, y, w, pal, valueSize, { columns = 3, labelSize = 15, unitSize = 15, gap = 17 } = {}) {
    const p = this.p, colW = w / columns;
    cells.slice(0, columns).forEach(([label, value, unit], i) => {
      const cx = x + i * colW;
      p.text(label, cx, y, labelSize, pal.fg2, 'regular');
      const vw = p.text(value, cx, y + valueSize / 2 + gap, valueSize, pal.fg, 'semibold', 'left', -0.5);
      if (unit) p.text(unit, cx + vw + 3, y + valueSize / 2 + gap + valueSize * 0.18, unitSize, pal.fg2, 'medium');
    });
  }
  cardShell(pal, w, h, r) {
    const p = this.p;
    if (!pal.dark) for (const [grow, a] of [[14, 3], [8, 4], [3, 5]]) {
      p.rounded(-grow, 8 - grow * 0.4, w + grow * 2, h + grow * 0.8, r + grow, `rgba(20,30,45,${a / 255})`);
    }
    p.rounded(0, 0, w, h, r, pal.card, pal.cardLine);
  }
  naviStats(view, data) {
    const g = data.guidance;
    const [minutes, minUnit] = M.remainingMinutes(g.goalTime);
    const arrival = g.goalTime > 0 ? M.clock12(new Date(data.nowMs + g.goalTime * 1000)) : '--';
    return [['도착', arrival, ''], ['남은 거리', g.goalDistance > 0 ? (g.goalDistance / 1000).toFixed(1) : '--', 'km'],
      ['남은 시간', g.goalTime > 0 ? minutes : '--', g.goalTime > 0 ? minUnit : '']];
  }
  turnHeader(data, pal, x, y, box, valueSize, roadSize, maxRight) {
    // maneuver tile, distance and road (the navigation card's head), box px square tile at (x, y)
    const p = this.p, g = data.guidance;
    p.rounded(x, y, box, box, box * 0.24, pal.fg);
    this.turnGlyph(g.turnInfo, x + box / 2, y + box / 2, box, pal.bg0);
    const [value, unit] = M.formatTurnDistance(g.turnDistance);
    const tx = x + box + box * 0.42;
    const vw = p.text(value, tx, y + box * 0.3, valueSize, pal.fg, 'semibold', 'left', -1);
    p.text(unit, tx + vw + 4, y + box * 0.3 + valueSize * 0.18, valueSize * 0.45, pal.fg2, 'medium');
    const road = p.ellipsize([g.mainText, M.turnLabel(g.turnInfo)].filter(Boolean).join(' · '), roadSize, 'medium', maxRight - tx);
    p.text(road, tx, y + box * 0.84, roadSize, pal.fg2, 'medium');
  }

  // --- the navigation map (Carrot Navi video) filling a card, the turn on top and the trip remainder below ---
  mapCard(view, data, pal, x0, y0, w, h, r) {
    const ctx = this.ctx, p = this.p, src = data.map;
    ctx.save();
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(x0, y0, w, h, r); else ctx.rect(x0, y0, w, h);
    ctx.clip();
    const g = data.guidance, nav = M.guidanceVisible(g);
    const box = Math.min(84, h * 0.24), headBottom = 16 + box + 10, fade = h * 0.14;
    const value = Math.max(16, Math.min(26, h * 0.075)), statsTop = y0 + h - value - 34 - 12;
    // with the turn and the remainder written over it, the map fills the part between them, so our position
    // (low in the picture) is not under the remainder
    if (nav) this.drawMapImage(src, x0, y0 + headBottom * 0.7, w, statsTop - y0 - headBottom * 0.7);
    else this.drawMapImage(src, x0, y0, w, h);
    if (nav) {
      // the text sits on bands of the card colour (the map is light by day): solid behind the text, fading into the map
      const top = ctx.createLinearGradient(0, y0, 0, y0 + headBottom + fade);
      top.addColorStop(0, M.css(pal.bg0, 0.94)); top.addColorStop(headBottom / (headBottom + fade), M.css(pal.bg0, 0.86));
      top.addColorStop(1, M.css(pal.bg0, 0));
      ctx.fillStyle = top; ctx.fillRect(x0, y0, w, headBottom + fade);
      this.turnHeader(data, pal, x0 + 18, y0 + 16, box, box * 0.56, Math.max(13, box * 0.22), x0 + w - 18);
      const bottom = ctx.createLinearGradient(0, statsTop - fade, 0, y0 + h);
      bottom.addColorStop(0, M.css(pal.bg0, 0)); bottom.addColorStop(fade / (y0 + h - statsTop + fade), M.css(pal.bg0, 0.86));
      bottom.addColorStop(1, M.css(pal.bg0, 0.94));
      ctx.fillStyle = bottom; ctx.fillRect(x0, statsTop - fade, w, y0 + h - statsTop + fade);
      this.statRow(this.naviStats(view, data), x0 + 18, y0 + h - value - 34, w - 36, pal, value, { labelSize: 12, unitSize: 12, gap: 13 });
    }
    ctx.restore();
    p.rounded(x0, y0, w, h, r, null, pal.cardLine);
  }

  // --- what the phone is playing (TMAP Bridge -> /phone/media): compact 320 x 84, wide 560 x 72 ---
  drawMusic(variant, m, pal) {
    const p = this.p, ctx = this.ctx;
    const wide = variant === 'wide';
    const w = wide ? 560 : 320, h = wide ? 72 : 84, pad = wide ? 10 : 12, art = h - pad * 2;
    ctx.save();
    if (!m.playing) ctx.globalAlpha = 0.6;
    p.rounded(0, 0, w, h, 18, pal.card, pal.cardLine);
    ctx.save();
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(pad, pad, art, art, 10); else ctx.rect(pad, pad, art, art);
    ctx.clip();
    if (m.art) {
      const iw = m.art.naturalWidth || art, ih = m.art.naturalHeight || art, k = Math.max(art / iw, art / ih);
      ctx.drawImage(m.art, pad + (art - iw * k) / 2, pad + (art - ih * k) / 2, iw * k, ih * k);
    } else {
      ctx.fillStyle = M.css(pal.line, 2.5); ctx.fillRect(pad, pad, art, art);
      p.text('♪', pad + art / 2, pad + art / 2, art * 0.46, pal.fg3, 'semibold', 'center');
    }
    ctx.restore();
    const tx = pad + art + 12, maxW = w - tx - 14;
    p.text(p.ellipsize(m.title, 17, 'semibold', maxW), tx, h * (wide ? 0.34 : 0.34), 17, pal.fg, 'semibold');
    if (m.artist) p.text(p.ellipsize(m.artist, 14, 'regular', maxW), tx, h * (wide ? 0.63 : 0.6), 14, pal.fg2, 'regular');
    if (m.progress !== null && m.progress !== undefined) this.bar(tx, h - pad - 3, maxW, 3, m.progress, pal.line, pal.accent);
    ctx.restore();
  }

  turnArrow(kind, cx, cy, scale, color) {
    const ctx = this.ctx;
    const T = ([x, y]) => [cx + ((kind === 'left' ? 100 - x : x) - 50) * scale, cy + (y - 50) * scale];
    const poly = (pts) => { ctx.beginPath(); pts.map(T).forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.closePath(); ctx.fill(); };
    const cubic = (p0, p1, p2, p3, n) => Array.from({ length: n }, (_, i) => {
      const t = (i + 1) / n, u = 1 - t;
      return [u * u * u * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t * t * t * p3[0],
        u * u * u * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t * t * t * p3[1]];
    });
    ctx.fillStyle = M.css(color);
    if (kind === 'left' || kind === 'right') {
      const outer = [[34, 94], [34, 50], ...cubic([34, 50], [34, 35], [44, 26], [59, 26], 10), [68, 26]];
      const inner = [[51, 94], [51, 52], ...cubic([51, 52], [51, 47], [54, 44], [59, 44], 10), [68, 44]];
      poly([...outer, ...inner.reverse()]);
      poly([[68, 10], [94, 36], [68, 62]]);
    } else if (kind === 'uturn') {
      const arc = (r) => Array.from({ length: 17 }, (_, i) => [50 + r * Math.cos(Math.PI * i / 16), 42 - r * Math.sin(Math.PI * i / 16)]);
      const outer = [[74, 94], ...arc(24), [26, 60]], inner = [[58, 94], ...arc(8), [42, 60]];
      poly([...outer, ...inner.reverse()]);
      poly([[14, 58], [54, 58], [34, 86]]);
    } else {
      poly([[42, 94], [42, 40], [58, 40], [58, 94]]);
      poly([[22, 44], [50, 8], [78, 44]]);
    }
  }

  // ---------- the navigation map, centred on our position ----------
  /** The map, cover-cropped so our position marker sits as close to the middle as the picture allows. */
  drawMapImage(src, x, y, w, h) {
    const vw = src.videoWidth || src.naturalWidth || src.width || 16, vh = src.videoHeight || src.naturalHeight || src.height || 9;
    const c = M.mapCrop(vw, vh, w, h, this.mapAnchor(src, vw, vh)), ctx = this.ctx;
    const dim = this.dark && 'filter' in ctx;   // a day map is the brightest thing on a dark screen: take the edge off
    if (dim) { ctx.save(); ctx.filter = 'brightness(0.86)'; }
    try { ctx.drawImage(src, c.sx, c.sy, c.sw, c.sh, x, y, w, h); } catch (_) { /* frame not ready */ }
    if (dim) ctx.restore();
  }
  /** Where the marker is (looked for about once a second on a small copy), eased so the map glides, not jumps;
   * after 4 s without one the crop drifts back to the middle. */
  mapAnchor(src, vw, vh) {
    const now = this.doc.defaultView?.performance?.now?.() ?? Date.now(), D = M.MAP_ANCHOR_DEFAULT;
    const st = this.mapState || (this.mapState = { src: null, looked: -1e9, seen: -1e9, last: now, target: D, x: D.x, y: D.y, snap: true });
    if (st.src !== src) Object.assign(st, { src, looked: -1e9, seen: -1e9, snap: true });
    if (now - st.looked > 900) {
      st.looked = now;
      const found = this.locateMarker(src, vw, vh);
      if (found) { if (now - st.seen > 4000) st.snap = true; st.target = found; st.seen = now; } else if (now - st.seen > 4000) st.target = D;
    }
    const a = st.snap ? 1 : M.ease(Math.min(0.5, (now - st.last) / 1000), 0.4);
    st.x += (st.target.x - st.x) * a; st.y += (st.target.y - st.y) * a; st.last = now; st.snap = false;
    return { x: st.x, y: st.y };
  }
  locateMarker(src, vw, vh) {
    const w = M.MARKER_SAMPLE_W, h = Math.max(1, Math.round(w * vh / vw));
    const c = this.markerCanvas || (this.markerCanvas = this.doc.createElement('canvas'));
    if (c.width !== w || c.height !== h) { c.width = w; c.height = h; this.markerCtx = null; }
    const ctx = this.markerCtx || (this.markerCtx = c.getContext('2d', { willReadFrequently: true }));
    try { ctx.drawImage(src, 0, 0, w, h); return M.findPositionMarker(ctx.getImageData(0, 0, w, h).data, w, h); } catch (_) { return null; }
  }

  // ---------- dashboard: every shape but the HUD, read in one order, almost no boxes ----------
  // Accent means openpilot is acting, red means a limit or an alert; the rest is quiet type.
  drawDashboard(view, data, pal) {
    const L = this.layout;
    if (L.kind === 'row') {
      this.instrumentStrip(L.a, view, data, pal, L.t);
      this.wayPanel(L.c, view, data, pal, L.t);
      this.chipBottom = 0;
      this.withUi(() => {
        const Lu = this.layout;
        this.statusLine(this.statusItems(data), data.clock, Lu.status.x - this.insetTopRight / Lu.scale, Lu.status.y, pal);
        this.drawAlert(view, pal);
      });
      return;
    }
    this.zoneCar(L.a, view, data, pal, L.t);
    this.zoneWay(L.c, view, data, pal, L.t);
    if (L.mapRect && data.map) this.mapPanel(L.mapRect, data.map, pal, L.t);
    if (L.music && data.music) this.musicLine(L.music, data.music, pal, L.t);
    this.chipBottom = 0;
    this.withUi(() => this.drawAlert(view, pal));
  }

  // ---------- SF Symbols ----------
  /** Draws an SF Symbol from the icon atlas, size tall/wide, centred, in color. False when there is no such icon. */
  icon(name, cx, cy, size, color) {
    const icons = this.sprites?.icons, at = icons?.map?.[name];
    if (!at) return false;
    const ctx = this.ctx, k = Math.abs(ctx.getTransform().a) || 1, px = Math.max(8, Math.min(256, Math.ceil(size * k)));
    const key = `${name}|${px}|${color.join(',')}`;
    const cache = this.iconCache || (this.iconCache = new Map());
    let tile = cache.get(key);
    if (!tile) {
      tile = this.doc.createElement('canvas'); tile.width = px; tile.height = px;
      const tc = tile.getContext('2d');
      tc.imageSmoothingQuality = 'high';
      tc.drawImage(icons.image, at[0], at[1], icons.cell, icons.cell, 0, 0, px, px);
      tc.globalCompositeOperation = 'source-in';
      tc.fillStyle = M.css(color); tc.fillRect(0, 0, px, px);
      if (cache.size > 200) cache.clear();
      cache.set(key, tile);
    }
    ctx.drawImage(tile, cx - size / 2, cy - size / 2, size, size);
    return true;
  }
  turnGlyph(info, cx, cy, tile, color) {
    if (!this.icon(M.turnSymbol(info), cx, cy, tile * 0.7, color)) this.turnArrow(M.turnIcon(info), cx, cy, tile * 0.0063, color);
  }

  // ---------- landscape: a driving panel and a way panel ----------
  /** The strip over the road, laid out like a car's own driving panel: the state (an icon for what openpilot holds)
   * on top; the big speed with km/h under it; beside it, stacked tight, the limit, the set speed with the gap, the
   * gears and the acceleration. The column sits after two digits and steps out only for three. */
  instrumentStrip(a, view, data, pal, t) {
    const p = this.p, x = a.x, right = a.x + a.w;
    this.stateLine(data, pal, x, a.y + 38 * t, t);
    const size = Math.max(48 * t, Math.min(124 * t, a.h - 100 * t, a.w * 0.34));
    const top = a.y + 62 * t, ny = top + size * 0.5, speed = String(M.displaySpeed(data.speedKph));
    p.text(speed, x - size * 0.05, ny, size, M.speedColor(data, pal), 'extralight', 'left', -size * 0.03);
    const uy = top + size + 14 * t;
    p.text('km/h', x, uy, 16 * t, pal.fg2, 'medium');
    // the column beside the number
    const cx = x + p.measure(speed.length >= 3 ? '188' : '88', size, 'extralight') + 30 * t, cw = Math.max(90 * t, right - cx);
    const r = 23 * t, span = uy - top + 8 * t;
    let rows = [];
    if (data.limitKph) rows.push(['limit', r * 2 + 4 * t]);
    rows.push(['cruise', 28 * t], ['gears', 20 * t], ['accel', 12 * t]);
    const sum = () => rows.reduce((total, [, h]) => total + h, 0);
    if (sum() + 6 * t * (rows.length - 1) > span) rows = rows.filter(([kind]) => kind !== 'accel');
    const space = Math.max(4 * t, Math.min(16 * t, (span - sum()) / Math.max(1, rows.length - 1)));
    let y = top + Math.max(0, (span - sum() - space * (rows.length - 1)) / 2);
    const gear = M.gearLetter(data.gear);
    for (const [kind, h] of rows) {
      const mid = y + h / 2;
      if (kind === 'limit') this.limitSign(cx + r, mid, r, 5.5 * t, String(data.limitKph), 18 * t, pal.red);
      else if (kind === 'cruise') this.cruiseLine(data, pal, cx, mid, t);
      else if (kind === 'gears') {
        let gx = cx;
        for (const letter of ['P', 'R', 'N', gear && !'PRN'.includes(gear) ? gear : 'D']) {
          gx += p.text(letter, gx, mid, 15 * t, letter === gear ? pal.fg : pal.fg3, 'semibold') + 12 * t;
        }
      } else this.accelBar(view, pal, cx, mid, Math.min(cw, 190 * t));
      y += h + space;
    }
  }
  /** What openpilot holds: a steering wheel while it steers, the cruise gauge while it only keeps the gap, a grey
   * dot when it waits; the words beside it. */
  stateLine(data, pal, x, y, t) {
    const p = this.p, [state, engaged] = M.statusChip(data.longActive, data.latActive);
    const name = data.latActive ? 'steeringwheel' : data.longActive ? 'gauge.with.dots.needle.67percent' : null;
    if (!(name && this.icon(name, x + 9 * t, y, 19 * t, pal.accent))) {
      if (engaged) p.ellipseGradient(x + 6 * t, y, 13 * t, 13 * t, M.css(pal.accent, 0.4), M.css(pal.accent, 0));
      p.circle(x + 6 * t, y, 5 * t, engaged ? pal.accent : pal.fg3);
    }
    p.text(state, x + 24 * t, y, 15 * t, engaged ? pal.accent : pal.fg2, 'semibold');
  }
  /** The way: the clock on top (the right corner belongs to the host's buttons), then the map with the next turn
   * laid over it and the remainder in one line under it; without a map, the turn and the remainder (or this drive)
   * in a card of the same size. What is playing closes the panel. */
  wayPanel(c, view, data, pal, t) {
    const g = data.guidance, nav = M.guidanceVisible(g), gap = 14 * t;
    const top = c.y + 72 * t, musicH = 76 * t, musicY = c.y + c.h - musicH;
    const floor = data.music ? musicY - gap : c.y + c.h;
    if (data.map) {
      const remainder = nav ? this.naviStats(view, data) : null;
      const trip = data.trip, ratio = M.tripAutoRatio(trip), head = M.tripHeadline(trip);
      const auto = ['자동 주행', ratio === null ? '--' : String(M.roundHalfUp(ratio)), ratio === null ? '' : '%'];
      const lineY = floor - 24 * t;
      const card = { x: c.x, y: top, w: c.w, h: lineY - 36 * t - top };
      this.mapPanel(card, data.map, pal, t);
      if (nav) this.turnBanner(card.x + 10 * t, card.y + 10 * t, Math.min(card.w - 20 * t, 400 * t), view, g, pal, t);
      this.summaryRow(remainder || [head[0], head[1], auto], c.x + 4 * t, lineY, c.w - 8 * t, pal, t);
    } else {
      // no map: one column of cards in one style, the next turn (or this drive) first, then the car
      // the vehicle card when it holds a car reading or cells the driver picked; with every cell on Auto and nothing
      // reported, this drive's extremes go into the trip card instead
      const card = data.vehicleCard, vc = card?.cells.length && (card.title === '차량' || !card.auto) ? card : null;
      // this drive's extremes go into the trip card only when no vehicle cell already shows one of them
      const extrasShown = vc?.cells.some((cell) => cell.item >= M.VEHICLE_SLOT.TOP_SPEED);
      let y = nav ? this.compactNavCard(c.x, top, c.w, view, data, pal, t)
        : this.compactTripCard(c.x, top, c.w, data, pal, t, !extrasShown && floor - top - (vc ? 138 * t + gap : 0) >= 226 * t);
      if (vc && floor - (y + gap) >= 138 * t) y = this.vehicleCardBox(c.x, y + gap, c.w, vc, pal, t);
      // with the next turn on top, this drive in one line fills the room a map would have taken
      if (nav && floor - (y + gap) >= 104 * t) this.tripLineCard(c.x, y + gap, c.w, data, pal, t);
    }
    if (data.music) this.musicCard(c.x, musicY, c.w, musicH, data.music, pal, t);
  }
  /** A card in the panel's one style: a soft surface, a hairline edge, a faint shadow on the light theme. */
  softCard(x, y, w, h, pal, t) {
    const p = this.p, r = 18 * t;
    if (!pal.dark) for (const [grow, a] of [[10, 3], [5, 4], [2, 5]]) {
      p.rounded(x - grow * t, y + (4 - grow * 0.3) * t, w + grow * 2 * t, h + grow * 0.6 * t, r + grow * t, `rgba(20,30,45,${a / 255})`);
    }
    p.rounded(x, y, w, h, r, pal.card, pal.cardLine);
  }
  /** The next turn and the remainder in a short card. Returns its bottom. */
  compactNavCard(x, y, w, view, data, pal, t) {
    const pad = 18 * t, h = 160 * t;
    this.softCard(x, y, w, h, pal, t);
    const by = this.turnBlock(x + pad, y + pad, w - pad * 2, view, data.guidance, pal, t, 56 * t, 36 * t);
    this.summaryRow(this.naviStats(view, data), x + pad, by + 20 * t, w - pad * 2, pal, t);
    return y + h;
  }
  /** This drive in a short card: distance, time, average speed, how much of it openpilot drove, and (with room)
   * its top speed and hard accelerations and brakes. Returns its bottom. */
  compactTripCard(x, y, w, data, pal, t, extras = false) {
    const p = this.p, pad = 18 * t, h = (extras ? 226 : 150) * t, iw = w - pad * 2, trip = data.trip, ratio = M.tripAutoRatio(trip);
    this.softCard(x, y, w, h, pal, t);
    p.text('이번 주행', x + pad, y + 26 * t, 14 * t, pal.fg3, 'semibold');
    this.summaryRow(M.tripHeadline(trip), x + pad, y + 72 * t, iw, pal, t);
    let ry = y + 124 * t;
    if (extras) {
      p.rect(x + pad, y + 102 * t, iw, 1, pal.line);
      this.summaryRow(M.tripExtras(trip), x + pad, y + 140 * t, iw, pal, t);
      ry = y + h - 26 * t;
    }
    p.text('자동 주행', x + pad, ry - 14 * t, 12 * t, pal.fg3, 'regular');
    p.text(ratio === null ? '--' : `${M.roundHalfUp(ratio)}%`, x + w - pad, ry - 14 * t, 14 * t, pal.fg, 'semibold', 'right');
    this.bar(x + pad, ry, iw, 4 * t, ratio === null ? null : ratio / 100, pal.line, pal.accent);
    return y + h;
  }
  /** This drive in one line of four under the next turn: distance, time, average speed, openpilot's share. */
  tripLineCard(x, y, w, data, pal, t) {
    const p = this.p, pad = 18 * t, trip = data.trip, ratio = M.tripAutoRatio(trip);
    this.softCard(x, y, w, 104 * t, pal, t);
    p.text('이번 주행', x + pad, y + 24 * t, 13 * t, pal.fg3, 'semibold');
    const cells = [...M.tripHeadline(trip), ['자동 주행', ratio === null ? '--' : String(M.roundHalfUp(ratio)), ratio === null ? '' : '%']];
    this.summaryRow(cells, x + pad, y + 68 * t, w - pad * 2, pal, t, 4);
    return y + 104 * t;
  }
  /** The external HUD's vehicle card in the panel's card style: a small heading, then the readings picked in
   * ClusterHudVehicleSlot1..4 side by side with hairlines between them. Each: the item's SF Symbol and name, the value
   * and unit, a thin gauge where the value has one. Returns its bottom. */
  vehicleCardBox(x, y, w, card, pal, t) {
    const p = this.p, pad = 18 * t, cells = card.cells.slice(0, 4), h = 138 * t;
    this.softCard(x, y, w, h, pal, t);
    const hy = y + 26 * t;
    const hx = this.icon('car.fill', x + pad + 9 * t, hy, 17 * t, pal.fg3) ? x + pad + 26 * t : x + pad;
    p.text(card.title, hx, hy, 13 * t, pal.fg3, 'semibold');
    const iw = w - pad * 2, colW = iw / Math.max(1, cells.length), cy = y + 52 * t;
    cells.forEach((cell, i) => {
      const cx = x + pad + i * colW, maxW = colW - 14 * t, known = cell.value !== '--';
      if (i) p.rect(cx - 7 * t, cy + 4 * t, 1, 62 * t, pal.line);
      const lx = this.icon(M.VEHICLE_ICONS[cell.item], cx + 9 * t, cy + 9 * t, 17 * t, known ? pal.accent : pal.fg3) ? cx + 24 * t : cx;
      p.text(p.ellipsize(cell.label, 12 * t, 'regular', cx + maxW - lx), lx, cy + 9 * t, 12 * t, pal.fg2, 'regular');
      const vw = p.text(cell.value, cx, cy + 40 * t, 24 * t, known ? pal.fg : pal.fg3, 'semibold', 'left', -0.4);
      if (cell.unit && vw + 22 * t < maxW) p.text(cell.unit, cx + vw + 3 * t, cy + 44 * t, 12 * t, pal.fg2, 'medium');
      if (cell.gauge !== null && cell.gauge !== undefined) this.bar(cx, cy + 64 * t, Math.min(maxW, 110 * t), 3 * t, cell.gauge, pal.line, pal.accent);
    });
    return y + h;
  }
  /** What the phone is playing, in the panel's card style: the album art, title and artist, a play state and a
   * progress line along the bottom. */
  musicCard(x, y, w, h, m, pal, t) {
    const p = this.p, ctx = this.ctx, pad = 14 * t, art = h - pad * 2;
    this.softCard(x, y, w, h, pal, t);
    ctx.save();
    if (!m.playing) ctx.globalAlpha = 0.6;
    ctx.save();
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(x + pad, y + pad, art, art, 10 * t); else ctx.rect(x + pad, y + pad, art, art);
    ctx.clip();
    if (m.art) {
      const iw = m.art.naturalWidth || art, ih = m.art.naturalHeight || art, k = Math.max(art / iw, art / ih);
      ctx.drawImage(m.art, x + pad + (art - iw * k) / 2, y + pad + (art - ih * k) / 2, iw * k, ih * k);
    } else {
      ctx.fillStyle = M.css(pal.line, 2.5); ctx.fillRect(x + pad, y + pad, art, art);
      if (!this.icon('music.note', x + pad + art / 2, y + pad + art / 2, art * 0.5, pal.fg3)) p.text('♪', x + pad + art / 2, y + pad + art / 2, art * 0.5, pal.fg3, 'semibold', 'center');
    }
    ctx.restore();
    const tx = x + pad + art + 14 * t, right = x + w - pad, iconW = 22 * t, maxW = right - iconW - 10 * t - tx;
    p.text(p.ellipsize(m.title, 15 * t, 'semibold', maxW), tx, y + h * 0.36, 15 * t, pal.fg, 'semibold');
    if (m.artist) p.text(p.ellipsize(m.artist, 12.5 * t, 'regular', maxW), tx, y + h * 0.36 + 19 * t, 12.5 * t, pal.fg2, 'regular');
    this.icon(m.playing ? 'waveform' : 'pause.fill', right - iconW / 2, y + h * 0.42, iconW, m.playing ? pal.accent : pal.fg3);
    if (m.progress !== null && m.progress !== undefined) this.bar(tx, y + h - pad - 2 * t, right - tx, 3 * t, m.progress, pal.line, pal.accent);
    ctx.restore();
  }
  /** The next turn: a tile with the arrow, the distance, the road; a thin progress line under it. Returns the y below. */
  turnBlock(x, y, w, view, g, pal, t, tile, valueSize) {
    const p = this.p;
    p.rounded(x, y, tile, tile, tile * 0.24, pal.fg);
    this.turnGlyph(g.turnInfo, x + tile / 2, y + tile / 2, tile, pal.bg0);
    const [value, unit] = M.formatTurnDistance(g.turnDistance);
    const tx = x + tile + 14 * t;
    const vw = p.text(value, tx, y + tile * 0.32, valueSize, pal.fg, 'semibold', 'left', -1);
    p.text(unit, tx + vw + 4 * t, y + tile * 0.32 + valueSize * 0.18, valueSize * 0.45, pal.fg2, 'medium');
    const road = [g.mainText, M.turnLabel(g.turnInfo)].filter(Boolean).join(' · ');
    p.text(p.ellipsize(road, 15 * t, 'medium', x + w - tx), tx, y + tile * 0.86, 15 * t, pal.fg2, 'medium');
    y += tile + 14 * t;
    this.bar(x, y, w, 4 * t, view.turnProgress, pal.line, pal.accent);
    return y + 18 * t;
  }
  /** The next turn on a solid banner over the top of the map. */
  turnBanner(x, y, w, view, g, pal, t) {
    const h = 90 * t;
    this.p.rounded(x, y, w, h, 14 * t, pal.alertBg, pal.cardLine);
    this.turnBlock(x + 12 * t, y + 12 * t, w - 24 * t, view, g, pal, t, 50 * t, 34 * t);
  }

  /** Left: what openpilot does, the speed and its limit, then set speed, gap, gears and acceleration. */
  zoneCar(a, view, data, pal, t) {
    const p = this.p, x = a.x;
    const [state, engaged] = M.statusChip(data.longActive, data.latActive);
    const sy = a.y + 38 * t;
    if (engaged) p.ellipseGradient(x + 6 * t, sy, 13 * t, 13 * t, M.css(pal.accent, 0.4), M.css(pal.accent, 0));
    p.circle(x + 6 * t, sy, 5 * t, engaged ? pal.accent : pal.fg3);
    p.text(state, x + 20 * t, sy, 15 * t, engaged ? pal.accent : pal.fg2, 'semibold');
    // the one big number, sized for three digits so it never jumps; the limit sits at the end of the unit line
    const speed = String(M.displaySpeed(data.speedKph));
    // the rest of the zone needs about 185 t below the state line: unit, set speed, gears, acceleration
    const size = Math.max(48 * t, Math.min(132 * t, a.w / 1.75, a.h - 185 * t));
    const ny = sy + 20 * t + size * 0.52;
    p.text(speed, x - size * 0.05, ny, size, M.speedColor(data, pal), 'extralight', 'left', -size * 0.03);
    const uy = ny + size * 0.5 + 12 * t;
    const unitW = p.text('km/h', x, uy, 16 * t, pal.fg2, 'medium');
    if (data.limitKph) {
      const r = 23 * t;
      this.limitSign(x + unitW + 16 * t + r, uy - 2 * t, r, 5.5 * t, String(data.limitKph), 18 * t, pal.red);
    }
    // the quieter readings
    let y = uy + 44 * t;
    this.cruiseLine(data, pal, x, y, t);
    y += 34 * t;
    const gear = M.gearLetter(data.gear);
    let gx = x;
    for (const letter of ['P', 'R', 'N', gear && !'PRN'.includes(gear) ? gear : 'D']) {
      gx += p.text(letter, gx, y, 15 * t, letter === gear ? pal.fg : pal.fg3, 'semibold') + 11 * t;
    }
    if (y + 26 * t < a.y + a.h) this.accelBar(view, pal, x, y + 24 * t, Math.min(a.w - 4 * t, 230 * t));
  }
  cruiseLine(data, pal, x, y, t) {
    const p = this.p, c = [pal.accent[0], pal.accent[1], pal.accent[2], data.cruiseOn ? 1 : 0.45];
    if (!this.icon('gauge.with.dots.needle.67percent', x + 9 * t, y, 20 * t, c)) this.cruiseIcon(x + 8 * t, y - 1 * t, c, 0.9 * t);
    let cx = x + 22 * t;
    cx += p.text(data.cruiseKph ? String(M.displaySpeed(data.cruiseKph)) : '--', cx, y, 22 * t, c, 'semibold') + 4 * t;
    cx += p.text('km/h', cx, y + 1 * t, 13 * t, c, 'medium', 'left', 0, 0.8) + 14 * t;
    for (let i = 1; i <= 4; i++) {
      const bx = cx + (i - 1) * 10 * t;
      if (i <= data.gap) p.rounded(bx, y - 7 * t, 6 * t, 14 * t, 2 * t, c);
      else p.rounded(bx, y - 7 * t, 6 * t, 14 * t, 2 * t, null, [c[0], c[1], c[2], c[3] * 0.5], 1.3 * t);
    }
  }

  /** Right: the time, then the next turn, the map and the remainder, or this drive. */
  zoneWay(c, view, data, pal, t) {
    const p = this.p, L = this.layout, right = c.x + c.w;
    // time and outside temperature, quiet, level with the state line on the left (clear of the host's corner buttons)
    let x = right - (this.insetTopRight / L.scale);
    const ty = c.y + 38 * t;
    if (data.clock) x -= p.text(data.clock, x, ty, 22 * t, pal.fg, 'regular', 'right', 0.3) + 14 * t;
    if (data.outsideC !== null && data.outsideC !== undefined && x - 70 * t > c.x) p.text(`${data.outsideC.toFixed(1)}°C`, x, ty, 15 * t, pal.fg2, 'medium', 'right');
    const g = data.guidance, nav = M.guidanceVisible(g);
    const map = data.map && !L.mapRect ? data.map : null;   // an upright phone draws the map in its own band
    let y = c.y + 74 * t;
    if (nav) {
      const tile = 58 * t;
      p.rounded(c.x, y, tile, tile, tile * 0.24, pal.fg);
      this.turnGlyph(g.turnInfo, c.x + tile / 2, y + tile / 2, tile, pal.bg0);
      const [value, unit] = M.formatTurnDistance(g.turnDistance);
      const tx = c.x + tile + 14 * t;
      const vw = p.text(value, tx, y + tile * 0.32, 40 * t, pal.fg, 'semibold', 'left', -1);
      p.text(unit, tx + vw + 4 * t, y + tile * 0.32 + 7 * t, 18 * t, pal.fg2, 'medium');
      const road = [g.mainText, M.turnLabel(g.turnInfo)].filter(Boolean).join(' · ');
      p.text(p.ellipsize(road, 15 * t, 'medium', right - tx), tx, y + tile * 0.86, 15 * t, pal.fg2, 'medium');
      y += tile + 14 * t;
      this.bar(c.x, y, c.w, 4 * t, view.turnProgress, pal.line, pal.accent);
      y += 18 * t;
    }
    const lineY = c.y + c.h - 34 * t;
    const remainder = nav ? this.naviStats(view, data) : null;
    const trip = data.trip, ratio = M.tripAutoRatio(trip), head = M.tripHeadline(trip);
    const tripCells = [head[0], head[1], ['자동 주행', ratio === null ? '--' : String(M.roundHalfUp(ratio)), ratio === null ? '' : '%']];
    if (map && lineY - 30 * t - y > 80 * t) {
      this.mapPanel({ x: c.x, y, w: c.w, h: lineY - 30 * t - y }, map, pal, t);
      this.summaryRow(remainder || tripCells, c.x, lineY, c.w, pal, t);
    } else if (nav) {
      this.listRows(remainder, c.x, y + 4 * t, c.w, c.y + c.h - 8 * t, pal, t);
    } else {
      p.text('이번 주행', c.x, y + 4 * t, 14 * t, pal.fg3, 'semibold');
      this.listRows([...head, tripCells[2]], c.x, y + 20 * t, c.w, c.y + c.h - 8 * t, pal, t);
    }
  }
  /** Label-value rows down the zone, frameless, spread over the room there is. */
  listRows(rows, x, y, w, bottom, pal, t) {
    // quieter than the next turn above them: smaller numbers, rows no taller than they need
    const p = this.p, rh = Math.max(36 * t, Math.min(52 * t, (bottom - y) / rows.length));
    const value = Math.min(24 * t, rh * 0.46);
    rows.forEach(([label, v, unit], i) => {
      const cy = y + rh * (i + 0.5);
      if (i) p.rect(x, y + rh * i, w, 1, pal.line);
      p.text(label, x, cy, 14 * t, pal.fg2, 'regular');
      const uw = unit ? p.measure(unit, 13 * t, 'medium') + 4 * t : 0;
      p.text(v, x + w - uw, cy, value, pal.fg, 'semibold', 'right', -0.5);
      if (unit) p.text(unit, x + w, cy + value * 0.18, 13 * t, pal.fg2, 'medium', 'right');
    });
  }
  /** Three small label-over-value cells in one line (under the map). */
  summaryRow(cells, x, y, w, pal, t, columns = 3) {
    const p = this.p, col = w / columns;
    cells.slice(0, columns).forEach(([label, v, unit], i) => {
      const cx = x + col * i;
      p.text(label, cx, y - 12 * t, 12 * t, pal.fg3, 'regular');
      const vw = p.text(v, cx, y + 9 * t, 20 * t, pal.fg, 'semibold', 'left', -0.3);
      if (unit) p.text(unit, cx + vw + 3 * t, y + 12 * t, 12 * t, pal.fg2, 'medium');
    });
  }
  /** The navigation map, cropped around our position in a rounded frame, nothing written over it. */
  mapPanel(r, src, pal, t) {
    const ctx = this.ctx, rad = 16 * t;
    ctx.save();
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(r.x, r.y, r.w, r.h, rad); else ctx.rect(r.x, r.y, r.w, r.h);
    ctx.clip();
    this.drawMapImage(src, r.x, r.y, r.w, r.h);
    ctx.restore();
    this.p.rounded(r.x, r.y, r.w, r.h, rad, null, pal.cardLine);
  }
  /** What the phone is playing, one quiet line: album art, title and artist, a hairline of progress. */
  musicLine(r, m, pal, t) {
    const p = this.p, ctx = this.ctx, art = 34 * t, y = r.y;
    ctx.save();
    if (!m.playing) ctx.globalAlpha = 0.55;
    ctx.save();
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(r.x, y - art / 2, art, art, 7 * t); else ctx.rect(r.x, y - art / 2, art, art);
    ctx.clip();
    if (m.art) {
      const iw = m.art.naturalWidth || art, ih = m.art.naturalHeight || art, k = Math.max(art / iw, art / ih);
      ctx.drawImage(m.art, r.x + (art - iw * k) / 2, y - art / 2 + (art - ih * k) / 2, iw * k, ih * k);
    } else {
      ctx.fillStyle = M.css(pal.line, 2.5); ctx.fillRect(r.x, y - art / 2, art, art);
      p.text('♪', r.x + art / 2, y, art * 0.5, pal.fg3, 'semibold', 'center');
    }
    ctx.restore();
    const tx = r.x + art + 10 * t, maxW = r.w - art - 10 * t;
    const title = p.ellipsize(m.title, 14 * t, 'semibold', maxW);
    const tw = p.text(title, tx, y - 7 * t, 14 * t, pal.fg, 'semibold');
    if (m.artist) p.text(p.ellipsize(m.artist, 12 * t, 'regular', maxW), tx, y + 10 * t, 12 * t, pal.fg2, 'regular');
    if (m.progress !== null && m.progress !== undefined) {
      const bw = Math.max(tw, Math.min(maxW, 160 * t));
      this.bar(tx, y + 21 * t, bw, 2 * t, m.progress, pal.line, pal.accent);
    }
    ctx.restore();
  }

  // --- alert banner: a card under the chip, in the layout's own type and colours ---
  drawAlert(view, pal) {
    const alert = view.alert, a = view.alertOpacity, p = this.p, L = this.layout;
    if (!alert || a <= 0) return;
    let title = String(alert.text1 || ''), detail = String(alert.text2 || '');
    if (!title && detail) { title = detail; detail = ''; }
    const status = alert.status || 0;
    const tone = status >= 2 ? pal.red : status === 1 ? pal.warn : pal.accent;
    const big = (alert.size || 1) >= 2;
    let titleSize = big ? 28 : 24;
    const detailSize = big ? 19 : 18;
    const maxText = Math.min(700, L.W - 140, L.kind === 'row' ? L.scene.w - 150 : Infinity);
    while (titleSize > 20 && p.measure(title, titleSize, 'semibold') > maxText) titleSize -= 1;
    title = p.ellipsize(title, titleSize, 'semibold', maxText);
    detail = detail ? p.ellipsize(detail, detailSize, 'regular', maxText) : '';
    const textW = Math.max(p.measure(title, titleSize, 'semibold'), p.measure(detail, detailSize, 'regular'));
    const icon = big ? 38 : 32;
    const w = Math.min(L.kind === 'row' ? L.scene.w - 24 : L.W - 24, Math.max(320, 22 + icon + 16 + textW + 28));
    const h = detail ? (big ? 84 : 76) : (big ? 62 : 56);
    const cxBanner = L.alert?.cx ?? L.scene.cx;
    const lo = L.kind === 'row' ? L.scene.x : 12, hi = L.kind === 'row' ? L.scene.x + L.scene.w : L.W - 12;
    const x0 = Math.max(lo, Math.min(hi - w, cxBanner - w / 2));
    const top = Math.max(L.alert?.top ?? 0, (this.chipBottom ?? 66) + 16);   // the dashboard has no chip (0)
    const y0 = top - 10 * (1 - a);
    if (status >= 2) p.ellipseGradient(x0 + w / 2, y0 + h / 2, w * 0.62, h * 1.1, M.css(tone, 0.28 * a), M.css(tone, 0));
    p.rounded(x0, y0, w, h, 22, M.css(pal.alertBg, a));
    p.rounded(x0, y0, w, h, 22, null, M.css(tone, (status >= 1 ? 0.75 : 0.45) * a), status >= 2 ? 2 : 1.5);
    const cx = x0 + 22 + icon / 2, cy = y0 + h / 2;
    if (!this.icon(status >= 1 ? 'exclamationmark.triangle.fill' : 'info.circle.fill', cx, cy, icon * 1.05, [tone[0], tone[1], tone[2], a])) {
      p.circle(cx, cy, icon / 2, [tone[0], tone[1], tone[2], a]);
      p.text(status >= 1 ? '!' : 'i', cx, cy, icon * 0.66, pal.alertIconText, 'bold', 'center', 0, a);
    }
    const tx = x0 + 22 + icon + 16;
    if (detail) {
      p.text(title, tx, cy - h * 0.18, titleSize, pal.fg, 'semibold', 'left', 0, a);
      p.text(detail, tx, cy + h * 0.22, detailSize, pal.fg2, 'regular', 'left', 0, a);
    } else p.text(title, tx, cy, titleSize, pal.fg, 'semibold', 'left', 0, a);
  }
}

// ---------- the view ----------
export function createPrettyView(options = {}) {
  const root = options.root;
  if (!root) throw new TypeError('Pretty mode needs a root element');
  const doc = root.ownerDocument;
  const target = options.target || doc.defaultView || globalThis;
  injectPrettyStyle(doc);
  const maxFps = Number(options.maxFps) > 0 ? Number(options.maxFps) : 60;

  const view = doc.createElement('div'); view.className = 'ctp-view';
  const canvas = doc.createElement('canvas'); canvas.className = 'ctp-canvas';
  const idle = doc.createElement('div'); idle.className = 'ctp-idle'; idle.hidden = true;
  const idleTitle = doc.createElement('b'), idleBody = doc.createElement('span');
  idle.append(idleTitle, doc.createElement('br'), idleBody);
  const conn = doc.createElement('div'); conn.className = 'ctp-conn';
  const themeButton = doc.createElement('button'); themeButton.type = 'button'; themeButton.className = 'ctp-theme'; themeButton.textContent = '◐';
  view.append(canvas, idle, conn, themeButton);
  root.append(view);

  const st = new LiveState(), LF = new LaneFilter(), smoother = new M.PrettySmoother();
  const musicFeed = options.musicFeed || createMusicFeed(target);
  // what each cell of the vehicle card shows: the external HUD's own ClusterHudVehicleSlot1..4 (carrot web Connected devices >
  // External HUD > Vehicle Card), read every 5 s so a change shows here too
  let vehicleSlots = [0, 0, 0, 0], slotTimer = 0, slotsOn = false, slotGeneration = 0;
  async function pollSlots() {
    slotTimer = 0;
    const mine = slotGeneration;
    try {
      const r = await target.fetch(`/api/params_bulk?names=CarName,${M.VEHICLE_SLOT_PARAMS.join(',')}`, { cache: 'no-store' });
      const j = r.ok ? await r.json() : null;
      if (j?.ok && j.values && slotsOn && mine === slotGeneration) {
        vehicleSlots = M.VEHICLE_SLOT_PARAMS.map((name) => Number(j.values[name]));
        const model = egoModel(j.values.CarName);
        st.egoModel = model;
        if ((renderer.egoSprite?.model ?? 'generic') !== model) {
          renderer.egoSprite = null;
          const sprite = await loadEgo(doc, options.assetsBase || PRETTY_ASSETS, model, loadImage);
          if (slotsOn && mine === slotGeneration) renderer.egoSprite = sprite;
        }
      }
    } catch (_) { /* keep the last slots */ }
    if (slotsOn && mine === slotGeneration) slotTimer = target.setTimeout(pollSlots, 5000);   // one loop per start
  }
  const mapFeed = options.mapFeed || createMapFeed(target, { host: view });
  const renderer = new PrettyRenderer(canvas, { insetTopRight: options.insetTopRight });
  let theme = (() => { try { return storage(target)?.getItem(THEME_KEY) || 'auto'; } catch (_) { return 'auto'; } })();
  const savedTrip = readJson(target, TRIP_KEY);
  const trip = new M.TripTracker(savedTrip && Date.now() - Number(savedTrip.savedAt) < TRIP_RESET_GAP_MS ? savedTrip.trip : null);
  let lastCarState = 0, lastTripSave = 0, startedAt = 0, everOpen = false;
  const leadMemo = {};
  const bsmMemo = { cars: new BsmCars(), hist: new Map() };

  const link = new TraverseLiveLink({
    raw(svc, d, t) {
      if (svc === 'carState') {
        st.onCarState(d, t);
        const nowMs = Date.now();
        if (lastCarState && nowMs - lastCarState > TRIP_RESET_GAP_MS) trip.reset();
        lastCarState = nowMs;
        trip.update(t, st.cs.v, st.cs.a, !!st.sd.en);
        if (nowMs - lastTripSave > 5000) { lastTripSave = nowMs; writeJson(target, TRIP_KEY, { savedAt: nowMs, trip: trip.s }); }
      } else if (svc === 'selfdriveState') st.onSelfdrive(d);
      else if (svc === 'carControl') st.onCarControl(d);
      else if (svc === 'modelV2') st.onModel(d, t);
      else if (svc === 'radarState') st.onRadar(d);
      else if (svc === 'carrotMan') st.onCarrotMan(d, t);
      else if (svc === 'carrotNavi') st.onCarrotNavi(d, t);
      else if (svc === 'navInstructionCarrot') st.onNavInstructionCarrot(d, t);
    },
    can(frames, t) { st.onCanFrames(frames, t); },
    status() { renderStatus(); },
  }, { base: options.socketBase, decoder: options.decoder, navi: true });

  if (options.sprites) renderer.sprites = options.sprites;
  else loadPrettyAssets(target, options.assetsBase).then((sprites) => { renderer.sprites = sprites; renderer.p.measures.clear(); })
    .catch((error) => target.console?.warn?.('[pretty mode] vehicle images unavailable', error));

  function isDark() {
    if (theme === 'dark') return true;
    if (theme === 'light') return false;
    const attr = doc.documentElement?.getAttribute?.('data-theme');
    if (attr === 'light' || attr === 'dark') return attr === 'dark';
    try { return !target.matchMedia?.('(prefers-color-scheme: light)')?.matches; } catch (_) { return true; }
  }

  let rafId = 0, running = false, destroyed = false, lastDraw = 0, frames = 0, fpsT = 0, fps = 0;
  const perf = { ms: 0, n: 0, text: '' };
  let size = { w: 0, h: 0 }, lastView = null;

  function resize() {
    const rect = view.getBoundingClientRect();
    const w = Math.max(1, Math.round(rect.width)), h = Math.max(1, Math.round(rect.height));
    if (w === size.w && h === size.h) return false;
    size = { w, h };
    renderer.resize(w, h, Math.min(target.devicePixelRatio || 1, 2));
    return true;
  }
  const resizeObserver = typeof target.ResizeObserver === 'function' ? new target.ResizeObserver(() => { if (resize() && !running) frame(performance.now()); }) : null;
  resizeObserver?.observe(view);

  function renderStatus() {
    const T = viewText(doc), t = performance.now() / 1000;
    const live = t - st.rx.model < 1.5, open = link.isOpen();
    conn.textContent = `${live ? T.receiving : (open ? T.open : T.connecting)}${running ? `  ·  ${fps.toFixed(0)} fps${perf.text}` : ''}`;
    conn.className = live ? 'ctp-conn is-live' : (open ? 'ctp-conn is-idle' : 'ctp-conn');
    // never connected after a few seconds: most often remote access, which does not carry /ws/viz
    const failed = running && !open && !everOpen && performance.now() - startedAt > 5000;
    idleTitle.textContent = failed ? T.failTitle : T.idleTitle; idleBody.textContent = failed ? T.failBody : T.idleBody;
    if (open) everOpen = true;
    idle.hidden = !((open && !live) || failed);
    themeButton.title = T.theme; themeButton.setAttribute('aria-label', T.theme);
  }

  function frame(nowMs) {
    const t = performance.now() / 1000;
    st.advance(t);
    const c0 = performance.now();
    const types = laneTypes(st, t).map((x, i) => LF.stableType(i, x, t));
    const input = prettyInput(st, t, types, Date.now(), leadMemo, bsmMemo);
    const sview = smoother.update(input, t);
    lastView = sview;
    const d3fc = st.frame(0, 0x3FC, t, 2.0), tripNow = trip.snapshot();
    const carInfo = M.vehicleInfo(t - st.rx.raw < 1.5 ? st.cs : null, d3fc ? d3fc[4] * 0.5 - 40 : null);
    const live = t - st.rx.model < 1.5;
    const data = {
      speedKph: live ? input.speedKph : 0, gear: live ? st.cs.gear : '', limitKph: input.limitKph ?? null,
      camLimitKph: input.camLimitKph ?? null,
      cruiseOn: live && (!!st.cs.cen || !!st.sd.en), cruiseKph: live && st.cs.cspdKph > 0 && st.cs.cspdKph < 250 ? st.cs.cspdKph : null,
      gap: st.cs.gap || (Number.isFinite(st.sd.personality) ? st.sd.personality + 1 : 0),
      longActive: live && input.longActive, latActive: live && input.latActive,
      ego: input.ego, guidance: input.guidance, trip: tripNow, clock: M.clock12(new Date()), nowMs: Date.now(),
      music: musicFeed.current(), map: mapFeed.source(),
      outsideC: d3fc ? d3fc[4] * 0.5 - 40 : null,
      vehicleCard: M.vehicleCardCells(carInfo, tripNow, vehicleSlots), fuelPct: carInfo?.fuel ?? null,
      bsmCars: live ? input.bsmCars || [] : [],
    };
    const dark = isDark();
    view.classList.toggle('is-light', !dark);
    renderer.draw(sview, data, M.palette(dark));
    perf.ms += performance.now() - c0; perf.n++;
    frames++;
    if (!fpsT) fpsT = nowMs;
    if (nowMs - fpsT > 1000) {
      fps = frames * 1000 / (nowMs - fpsT); frames = 0; fpsT = nowMs;
      perf.text = perf.n ? `  ·  js ${(perf.ms / perf.n).toFixed(1)} ms` : '';
      perf.ms = perf.n = 0;
      renderStatus();
    }
  }

  function loop(nowMs) {
    rafId = 0;
    if (!running || destroyed) return;
    rafId = target.requestAnimationFrame(loop);
    if (nowMs - lastDraw < 1000 / maxFps - 2) return;
    lastDraw = nowMs;
    resize();
    frame(nowMs);
  }

  // the theme button and the connection line stay out of the picture until the view is tapped
  let controlsTimer = 0;
  function showControls() {
    view.classList.add('show-controls');
    if (controlsTimer) target.clearTimeout(controlsTimer);
    controlsTimer = target.setTimeout(() => { controlsTimer = 0; view.classList.remove('show-controls'); }, 3500);
  }
  view.addEventListener('pointerdown', showControls);

  function onTheme(e) {
    e.stopPropagation();
    showControls();
    theme = isDark() ? 'light' : 'dark';
    try { storage(target)?.setItem(THEME_KEY, theme); } catch (_) { /* private mode */ }
    if (!running) frame(performance.now());
  }
  themeButton.addEventListener('click', onTheme);

  function start() {
    if (destroyed || running) return false;
    running = true;
    startedAt = performance.now(); everOpen = false;
    link.start();
    musicFeed.start(); mapFeed.start();
    if (!slotsOn) { slotsOn = true; slotGeneration += 1; void pollSlots(); }
    resize();
    renderStatus();
    rafId = target.requestAnimationFrame(loop);
    return true;
  }
  function stop() {
    if (!running) return false;
    running = false;
    link.stop();
    musicFeed.stop(); mapFeed.stop();
    slotsOn = false; slotGeneration += 1; if (slotTimer) target.clearTimeout(slotTimer); slotTimer = 0;
    if (rafId) target.cancelAnimationFrame(rafId);
    rafId = 0;
    writeJson(target, TRIP_KEY, { savedAt: Date.now(), trip: trip.s });
    renderStatus();
    return true;
  }
  function destroy() {
    if (destroyed) return false;
    stop();
    destroyed = true;
    resizeObserver?.disconnect();
    if (controlsTimer) target.clearTimeout(controlsTimer);
    view.removeEventListener('pointerdown', showControls);
    themeButton.removeEventListener('click', onTheme);
    view.remove();
    return true;
  }
  function status() {
    const t = performance.now() / 1000;
    return Object.freeze({
      mode: 'pretty', running, destroyed, socket: { ...link.stat }, legacy: link.legacy, bytes: link.bytes,
      receiving: t - st.rx.model < 1.5, canReceiving: t - st.rx.can < 1.5, carrotMan: t - st.rx.carrotMan < NAVI_FRESH_S,
      carrotNavi: t - st.rx.carrotNavi < NAVI_FRESH_S,
      egoModel: renderer.egoSprite?.model ?? 'generic',
      fps: Math.round(fps), size: { ...size }, layout: renderer.layout.kind, dark: isDark(), sprites: !!renderer.sprites,
      cars: lastView ? lastView.cars.length : 0, lanes: lastView ? lastView.lanes.length : 0,
    });
  }

  return Object.freeze({ root: view, start, stop, destroy, resize, status, state: st, renderer });
}
