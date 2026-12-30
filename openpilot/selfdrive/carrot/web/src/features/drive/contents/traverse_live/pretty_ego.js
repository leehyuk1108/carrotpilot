// The same ego frames and lamp regions as the external HUD (cluster_layout2_draw.py).
// CarName comes with the existing vehicle-card request. No CarParams or VIN is streamed.
import { EGO_DEPTH, EGO_SCALE, FRONT_M, Z_NEAR, project, signalSides, spriteRect } from './pretty_model.js';

export function egoModel(name) {
  if (name === 'CHEVROLET_TRAVERSE') return 'traverse';
  if (name === 'CHEVROLET_BOLT' || String(name).startsWith('CHEVROLET_BOLT_')) return 'bolt';
  if (name === 'HYUNDAI_ELANTRA') return 'elantra';      // the AD of 2015 to 2019. Only HLV mode has a model of it: elsewhere it is drawn as any other car
  return 'generic';
}

export function egoState(st, t) {
  const cs = st.cs, model = st.egoModel;
  if (!model) return null;
  const silent = t - st.rx.raw >= 1.5 || cs.canReady === false;
  if (model === 'generic' && (silent || cs.lamps == null)) return null;      // any other car, where card does not know its lamps (carState.exteriorLamps)
  if (silent) {
    return { model, brake: false, lamps: 0, reverse: false, hazard: false, left: false, right: false };
  }
  if (model === 'generic' || model === 'elantra') {
    return { model, brake: !!(cs.brakeLamp ?? cs.brake), lamps: cs.lamps ?? 0, reverse: cs.gear === 'R', hazard: !!cs.hz, left: !!cs.lb, right: !!cs.rb };
  }
  // Only the supported vehicles use this BCM frame. Ignore echoed frames and expire a lost 1 Hz signal.
  const packet = st.frame(0, 0x140, t, 3);
  const bcm = packet && (model === 'bolt' ? packet.length === 4 : packet.length >= 3) ? packet : null;
  const flags = bcm?.[0] ?? 0;
  return { model, brake: bcm ? !!(flags & 0x40) : !!(cs.brakeLamp ?? cs.brake),
    lamps: flags & 0x80 ? 3 : flags & 0x10 ? 2 : flags & 2 ? 1 : 0,
    reverse: cs.gear === 'R', hazard: !!(bcm?.[2] & 0x80) || !!cs.hz, left: !!cs.lb, right: !!cs.rb };
}

/** tailLevel: how bright the tail lamps are (HLV mode's models), else as on these pictures. */
export function lampLevels(state, signals, tailLevel) {
  const [left, right] = signalSides(state);
  const brake = Number(state.brake), bolt = state.model === 'bolt';
  const tail = state.lamps > 0 ? tailLevel ?? (bolt ? 0.72 : 0.38) : 0;
  // An Elantra's turn signals are amber and lamps of their own, and it goes on braking beside them. Where it has no model it is any other car.
  if (state.model === 'elantra' && tailLevel) {
    return { left: brake, right: brake, stop: brake, tail, reverse: Number(!!state.reverse), turnLeft: left ? signals?.left?.lit ?? 0 : 0, turnRight: right ? signals?.right?.lit ?? 0 : 0 };
  }
  // The rear red turn signal takes over only its own side, never the high stop lamp.
  const side = (on, light) => Math.max(bolt ? 0 : tail, on ? (light?.lit ?? 0) : brake);
  return { left: side(left, signals?.left), right: side(right, signals?.right), stop: brake,
    tail, reverse: Number(bolt && state.reverse) };
}

export async function loadEgo(doc, base, model, loadImage) {
  if (model !== 'bolt' && model !== 'traverse') return null;
  const root = base + 'ego_' + model;
  const [body, mask] = await Promise.all([loadImage(doc, root + '.png?v=2'), loadImage(doc, root + '_lamp.png?v=2')]);
  const w = body.naturalWidth, h = body.naturalHeight;
  if (w !== mask.naturalWidth || h !== mask.naturalHeight || !w || !h) return null;
  // Tint once on load. The dashboard composites only the active strips at frame time.
  const glow = doc.createElement('canvas');
  glow.width = w; glow.height = h;
  const ctx = glow.getContext('2d');
  ctx.drawImage(mask, 0, 0);
  ctx.globalCompositeOperation = 'source-in';
  ctx.fillStyle = 'rgb(255,59,59)';
  ctx.fillRect(0, 0, w, h);
  if (model === 'bolt') {
    ctx.globalCompositeOperation = 'source-atop';
    ctx.fillStyle = 'rgb(218,236,255)';
    ctx.fillRect(0, 270, w, h - 270);
  }
  return { model, body, glow, w, h, ax: w / 2, ay: h, ppm: 160 };
}

export function drawEgo(ctx, vp, sprite, state, signals) {
  const [x, y, w, h] = spriteRect(vp, sprite, 0, EGO_DEPTH, EGO_SCALE);
  const l = lampLevels(state, signals);
  ctx.drawImage(sprite.body, x, y, w, h);
  ctx.save();
  ctx.globalCompositeOperation = 'lighter';
  const part = (u, v, width, height, level) => {
    if (!(level > 0)) return;
    ctx.globalAlpha = level;
    ctx.drawImage(sprite.glow, u, v, width, height, x + u * w / sprite.w, y + v * h / sprite.h,
      width * w / sprite.w, height * h / sprite.h);
  };
  if (sprite.model === 'bolt') {
    part(0, 0, 324, 119, l.stop);
    part(0, 119, 324, 87, l.tail);
    part(0, 206, 162, 64, l.left);
    part(162, 206, 162, 64, l.right);
    part(0, 270, 324, 46, l.reverse);
  } else {
    const cut = sprite.w * 0.35;
    part(0, 0, cut, sprite.h, l.left * 0.85);
    part(cut, 0, sprite.w - cut * 2, sprite.h, l.stop * 0.85);
    part(sprite.w - cut, 0, cut, sprite.h, l.right * 0.85);
  }
  ctx.restore();
}

/** The light in front of our headlamps, as cluster_road.beams spreads it: [reach (m), strength]; how light at an angle to
 * the outside (degrees). */
export const LOW_BEAM = [22, 0.6], HIGH_BEAM = [36, 0.72];
const LAMP_X = FRONT_M - 0.7, LAMP_Y = 0.66;
export const BEAM_SPREAD = [[-16, 0], [-9, 0.42], [-2, 0.85], [6, 1], [13, 0.5], [20, 0]];
export function beamLight(lamps, x, y) {
  const [reach, strength] = lamps >= 3 ? HIGH_BEAM : LOW_BEAM;
  let dark = 1;
  for (const side of [-1, 1]) {
    const dx = x - LAMP_X, dy = side * y - LAMP_Y, t = Math.max(0, Math.hypot(dx, dy) - 0.15) / reach;
    let level = 0;
    for (let again = 0; again < 3; again++) {      // the brighter it is, the further out it is spread
      const angle = Math.atan2(dy - 0.12 * level, dx) * 180 / Math.PI;
      level = 0;
      for (let i = 1; i < BEAM_SPREAD.length; i++) {
        const [a, la] = BEAM_SPREAD[i - 1], [b, lb] = BEAM_SPREAD[i];
        if (angle >= a && angle < b) level = la + (lb - la) * (angle - a) / (b - a);
      }
    }
    if (t < 1 && dx > 0) dark *= 1 - strength * (1 - t) ** 2.6 * level;
  }
  return 1 - dark;
}
const beamArt = new Map();
/** Our beams on the road: worked out once for a picture's size, then one small image a frame. */
export function drawBeams(ctx, vp, lamps, color, doc) {
  if (!(lamps >= 2) || !doc) return;
  const reach = lamps >= 3 ? HIGH_BEAM[0] : LOW_BEAM[0], half = vp.focal * 0.24, top = project(vp, 0, LAMP_X + reach)[1], bottom = project(vp, 0, LAMP_X)[1];
  const key = `${lamps >= 3}|${vp.focal}|${vp.horizon}|${color}`;
  let art = beamArt.get(key);
  if (art === undefined) {
    const w = 200, h = 160;
    art = doc.createElement('canvas'); art.width = w; art.height = h;
    const g = art.getContext('2d'), image = g.createImageData?.(w, h);
    if (image) {
      for (let j = 0; j < h; j++) {
        const depth = vp.focal * vp.camH / (top + (bottom - top) * (j + 0.5) / h - vp.horizon);
        for (let i = 0; i < w; i++) {
          const at = 4 * (j * w + i), y = ((i + 0.5) / w * 2 - 1) * half * depth / vp.focal;
          image.data[at] = color[0]; image.data[at + 1] = color[1]; image.data[at + 2] = color[2];
          image.data[at + 3] = Math.round(255 * beamLight(lamps, depth - Z_NEAR, y));
        }
      }
      g.putImageData(image, 0, 0);
    } else art = null;
    if (beamArt.size > 8) beamArt.clear();
    beamArt.set(key, art);
  }
  if (art) ctx.drawImage(art, vp.cx - half, top, half * 2, bottom - top);
}
