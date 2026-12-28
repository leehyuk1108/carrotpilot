// FFSD mode's road users: one track each, on the ground (ffsd_clock.js), from the front radar and the stock camera together. The radar says
// how far and how fast, the camera what it is, how wide and how far to the side; when one of them loses it the other goes on alone. Whom
// neither tells of is where the Jetson sees him in the road camera's picture (roadMarks.others): in a car without these sensors that is
// everybody but the one we follow. Between what they say a track goes on at its own speed; what is drawn glides to it.
import { SCENE_FAR_M, Z_NEAR, approach, objectKind, smooth } from './pretty_model.js';
import { WINDOW_COVER } from './bsm_cars.js';
import { cameraObject, radarObject } from './state.js';
import { Follow, settle } from './ffsd_clock.js';

const CAMERA_LATE_S = 0.07, RADAR_LATE_S = 0.11, LEAD_LATE_S = 0.06;       // measured on logs: when what they say was so
const FADE_S = 0.35, WAIT_S = 0.2, RADAR_WAIT_S = 0.6, HOLD_S = 0.45, PERSON_HOLD_S = 0.6;
/** What the Jetson sees comes 6 times a second. Its directions are good, its distances a tenth off: where a sensor has spoken in this time it
 * is not asked, and whoever is in line with him, and not much farther or nearer, is him. */
const SEEN_HOLD_S = 0.7, SEEN_BETTER_S = 0.5, SEEN_FAR = 0.3, SEEN_ASIDE_M = 1.3, SEEN_TWICE_M = 1, SEEN_TWICE_FAR = 0.1;
/** Who drives the other way after all is turned round once that has been told for so long. No car turns on the spot: its circle is so wide. */
const ROUND_S = 0.5, CIRCLE_M = 5.5, CREEP = 4 * Math.PI / 180;
const KIND_AFTER_S = 0.6, KIND_FADE_S = 0.3, LANE_AFTER_S = 0.5, LANE_ROOM_M = 0.45;
const FAR_M = 90, BACK_M = -7, SIDE_M = 9, SIDE_SMALL_M = 14, SIDE_FADE_M = 2, CLEAR_M = 2.6;
const GLIDE = 5, GLIDE_MPS = 4, TURN = 4, TURN_MOST = Math.PI / 3;
const FAMILY = { car: 1, truck: 1, moto: 2, ped: 3 };
/** A radar target that is a car by the radar's own word: sure, and it moves or has moved. */
const ALONE_S = 1, good = (o) => o.sure && o.dyn >= 2 && o.dyn <= 4;
/** How far to the side they are drawn: people and motorcycles (only the camera tells those) further than the others, but thinner and thinner. */
const sideOf = (kind) => (kind === 'ped' || kind === 'moto' ? SIDE_SMALL_M : SIDE_M);
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v)), RAD = Math.PI / 180;

/** How sure a track is of where it is and how fast, along one axis; `gain` gives what of a difference goes into its place and its speed. */
class Doubt {
  constructor(place, speed) { this.a = place * place; this.b = 0; this.c = speed * speed; }
  pass(dt, push) { this.a += dt * (2 * this.b + dt * this.c) + push * dt ** 3 / 3; this.b += dt * this.c + push * dt * dt / 2; this.c += push * dt; }
  place(noise) { const s = this.a + noise * noise, k = this.a / s, l = this.b / s; this.c -= l * this.b; this.b *= 1 - k; this.a *= 1 - k; return [k, l]; }
  speed(noise) { const s = this.c + noise * noise, k = this.b / s, l = this.c / s; this.a -= k * this.b; this.b *= 1 - l; this.c *= 1 - l; return [k, l]; }
}

let made = 0;
class Track {
  constructor(t, x, y, vx, vy, kind, sure) {
    this.key = `t${++made}`; this.t = t; this.born = t; this.x = x; this.y = y; this.vx = vx; this.vy = vy;
    this.on = new Doubt(1.5, sure ? 1 : 6); this.side = new Doubt(0.8, 1.5);
    this.camera = this.radar = this.told = this.seen = -99; this.cameraId = this.radarId = this.seenId = 0; this.off = 0;     // off: how much further the camera puts it than the radar
    this.kind = kind; this.next = kind; this.nextFor = 0; this.old = null; this.mix = 1; this.width = 0;
    this.left = new Float64Array(2); this.going = new Float64Array(2); this.show = 0; this.shown = false; this.lead = false; this.oncoming = false; this.faces = 0; this.roundFor = 0;
    this.turn = new Follow(); this.lane = null; this.laneFor = 0; this.shift = new Follow(); this.glow = 0; this.confirmed = false; this.heard = 0;
  }
  at(t) { const d = t - this.t; return [this.x + this.vx * d, this.y + this.vy * d]; }
  get last() { return Math.max(this.camera, this.radar, this.told, this.seen); }
  /** When somebody told of it last who measures. */
  get measured() { return Math.max(this.camera, this.radar, this.told); }
  /** What was seen at `t` from the pose p: dx, dy (metres on and to the right of where it should have been), noise of either, rate: how much
   * faster it goes on than it should (or null) and its noise. */
  correct(t, p, now, dx, dy, noise, noiseSide, rate = null, noiseRate = 1) {
    const [bx, by] = this.at(now), ux = this.vx, uy = this.vy, dt = t - this.t, person = this.kind === 'ped';
    if (dt > 0) { this.x += this.vx * dt; this.y += this.vy * dt; this.t = t; this.on.pass(dt, person ? 1.5 : 5); this.side.pass(dt, person ? 1.5 : 0.8); }
    const [k, l] = this.on.place(noise), [m, n] = this.side.place(noiseSide);
    let ax = k * dx, vx = l * dx; const ay = m * dy, vy = n * dy;
    if (rate !== null) { const [q, r] = this.on.speed(noiseRate), d = rate - vx; ax += q * d; vx += r * d; }
    const c = Math.cos(p.h), s = Math.sin(p.h);
    this.x += ax * c + ay * s; this.y += -ax * s + ay * c; this.vx += vx * c + vy * s; this.vy += -vx * s + vy * c;
    const [x, y] = this.at(now);
    this.left[0] += bx - x; this.left[1] += by - y; this.going[0] += ux - this.vx; this.going[1] += uy - this.vy;
    this.heard++;
  }
  /** Where it is drawn now, on the ground. */
  drawn(now, dt) {
    settle(this.left, this.going, 0, GLIDE, dt, GLIDE_MPS); settle(this.left, this.going, 1, GLIDE, dt, GLIDE_MPS);
    const [x, y] = this.at(now);
    return [x + this.left[0], y + this.left[1]];
  }
  /** Its kind changes once another one has been told for a while; both are drawn while one takes over. */
  become(kind, dt) {
    if (kind !== this.next) { this.next = kind; this.nextFor = 0; } else this.nextFor += dt;
    if (this.next === this.kind || (this.nextFor < KIND_AFTER_S && this.show > 0)) return;
    if (this.show > 0) { this.old = this.kind; this.mix = 0; }
    this.kind = this.next;
  }
}

export class Tracks {
  constructor() { this.all = []; this.t = null; this.beside = new Map(); this.names = new Map(); this.sin = 0; this.cos = 1; this.ox = this.oy = 0; }
  /** The name under which a car of the blind spot radar's is drawn now. */
  named(key) { return this.names.get(key) ?? key; }
  reset() { this.all = []; this.t = null; this.beside.clear(); }

  /** Those near enough of what is seen at x, y (right) from the pose p, the nearest pairs first. gate(track, dx, dy): how far apart they are (1: too far). */
  pair(seen, t, p, name, gate) {
    const c = Math.cos(p.h), s = Math.sin(p.h), pairs = [], taken = new Set();
    for (const o of seen) for (const k of this.all) {
      const [gx, gy] = k.at(t), ax = gx - p.x, ay = gy - p.y, dx = o.x - (ax * c - ay * s), dy = o.y - (ax * s + ay * c), far = gate(k, o, dx, dy);
      if (far < 1) pairs.push([far - (k[`${name}Id`] === o.id ? 0.6 : 0), o, k, dx, dy]);
    }
    pairs.sort((a, b) => a[0] - b[0]);
    for (const [, o, k, dx, dy] of pairs) if (!o.track && !taken.has(k)) { o.track = k; o.dx = dx; o.dy = dy; taken.add(k); }
  }
  start(t, p, o, kind, speed, sure) {
    const c = Math.cos(p.h), s = Math.sin(p.h), k = new Track(t, p.x + o.x * c + o.y * s, p.y - o.x * s + o.y * c, speed * c, -speed * s, kind, sure);
    this.all.push(k);
    return k;
  }
  /** One burst of the camera, or of the radar: all it saw at once. */
  camera(seen, t, clock, now) {
    const p = clock.at(t - CAMERA_LATE_S);
    this.pair(seen, t - CAMERA_LATE_S, p, 'camera', (k, o, dx, dy) => {
      const mine = FAMILY[k.kind], other = FAMILY[o.kind], known = k.camera > -99, d = dx - (k.radar > -99 && known ? k.off : 0);
      if (mine !== other && (known || o.kind === 'ped') && !(k.cameraId === o.id && Math.abs(d) < 1.5 && Math.abs(dy) < 0.8)) return 1;
      return Math.hypot(d / (2.5 + (o.kind === 'ped' ? 0.06 : 0.14) * o.x), dy / (1.2 + 0.02 * o.x));
    });
    for (const o of seen) {
      let k = o.track;
      if (!k) {
        if (!(o.x < FAR_M && Math.abs(o.y) < sideOf(o.kind) + 1)) continue;
        // it tells no speed: people stand, the others go as we do until it shows how fast they are
        k = this.start(t - CAMERA_LATE_S, p, o, o.kind, o.kind === 'ped' ? 0 : o.oncoming ? -Math.max(5, p.v * 0.8) : p.v, o.kind === 'ped'); o.dx = o.dy = 0;
        if (o.kind === 'ped') { k.on = new Doubt(1, 1.5); k.side = new Doubt(0.5, 1.5); }
      }
      const both = t - k.radar < 0.4;
      if (both) k.off += (o.dx - k.off) * (k.camera > -99 ? 0.15 : 1); else k.off *= 0.99;
      k.correct(t - CAMERA_LATE_S, p, now, o.dx - k.off, o.dy, both ? 4 + 0.1 * o.x : 0.5 + 0.035 * o.x, 0.15 + 0.006 * o.x);
      k.camera = t; k.cameraId = o.id; k.seenAs = o.kind; k.width = o.w; k.confirmed = true; k.toUs = o.oncoming;
    }
  }
  radar(seen, t, clock, now) {
    const p = clock.at(t - RADAR_LATE_S);
    this.pair(seen, t - RADAR_LATE_S, p, 'radar', (k, o, dx, dy) => (o.dyn === 1 && k.camera < 0 && k.radarId !== o.id ? 1 : Math.hypot(dx / (2.5 + (k.radar > -99 ? 0.03 : 0.14) * o.x), dy / (1.4 + 0.03 * o.x))));
    for (const o of seen) {
      let k = o.track;
      if (!k) {
        // what stands beside the road is no car: it takes the camera's word, or the lead's
        if (!good(o) || !(o.x < FAR_M && Math.abs(o.y) < SIDE_M + 1)) continue;
        k = this.start(t - RADAR_LATE_S, p, o, 'car', p.v + o.rate, true); o.dx = o.dy = 0;
      } else if (k.radar < 0 && k.camera > -99) k.off = -o.dx;
      // where nobody but the radar knows it, it goes on only as it began: what stands there, or may be nothing, says no more of a car
      if (!good(o) && t - Math.max(k.camera, k.told) > ALONE_S) continue;
      const c = Math.cos(p.h), s = Math.sin(p.h), side = o.y / Math.max(3, o.x);
      // it tells how fast that goes away along the ray: that much of it is along our way
      const on = p.v + o.rate * Math.sqrt(1 + side * side) - (k.vx * s + k.vy * c) * side;
      k.correct(t - RADAR_LATE_S, p, now, o.dx, o.dy, 0.3, (k.camera > t - 0.4 ? 1.2 : 0.35) + 0.02 * o.x, on - (k.vx * c - k.vy * s), 0.35);
      k.radar = t; k.radarId = o.id; k.dyn = o.dyn;
    }
  }
  /** What the Jetson has seen in the picture taken at t: [{ id, kind, x, y (right), speed, across }]. */
  look(seen, t, clock, now) {
    const p = clock.at(t), c = Math.cos(p.h), s = Math.sin(p.h), sure = (k) => t - k.measured < SEEN_BETTER_S;
    const apart = (k, o, x, y) => {
      const mine = FAMILY[k.kind], other = FAMILY[o.kind], known = Math.max(k.camera, k.seen) > t - 1;
      if ((mine !== other && (known || mine === 3 || other === 3)) || x < 1) return 1;
      const aside = Math.abs(o.y - y * o.x / Math.max(2, x)) / (SEEN_ASIDE_M + 0.015 * o.x), far = Math.abs(Math.log(o.x / x)) / (SEEN_FAR + 3 / o.x);
      if (aside < 1 && far < 1) return (aside + far) / 2.01;
      return k.seenId === o.id && !sure(k) && aside < 4 && far < 2 ? 0.99 : 1;      // it has followed him from picture to picture
    };
    this.pair(seen, t, p, 'seen', (k, o, dx, dy) => { const far = apart(k, o, o.x - dx, o.y - dy); return far < 1 && sure(k) ? far - 0.25 : far; });
    for (const o of seen) {
      let k = o.track;
      if (!k) {
        if (!(o.x < FAR_M && Math.abs(o.y) < sideOf(o.kind) + 1)) continue;
        // where one is whom a sensor knows and who is in the picture already: him again. In line with one who is not: him as well
        if (this.all.some((other) => {
          if (!sure(other)) return false;
          const [gx, gy] = other.at(t), ax = gx - p.x, ay = gy - p.y, he = seen.find((q) => q.track === other);
          if (!he) return apart(other, o, ax * c - ay * s, ax * s + ay * c) < 1;
          return FAMILY[he.kind] === FAMILY[o.kind] && Math.abs(he.y - o.y) < SEEN_TWICE_M && Math.abs(Math.log(he.x / o.x)) < SEEN_TWICE_FAR + 1 / o.x;
        })) continue;
        k = this.start(t, p, o, o.kind, o.kind === 'ped' ? 0 : o.speed, o.kind === 'ped'); o.dx = o.dy = 0;
        k.on = new Doubt(0.6 + 0.07 * o.x, o.kind === 'ped' ? 1.5 : 4);
        if (o.kind !== 'ped') { k.vx += o.across * s; k.vy += o.across * c; k.side = new Doubt(0.8, 3); }      // he may cross our way
      }
      if (!sure(k)) k.correct(t, p, now, o.dx, o.dy, 0.6 + 0.07 * o.x, 0.25 + 0.012 * o.x, o.kind === 'ped' ? null : o.speed - (k.vx * c - k.vy * s), 3);
      if (k.camera < t - 1) { k.seenAs = o.kind; k.width = o.kind === 'truck' ? 2.5 : 1.9; k.toUs = o.faces ? o.faces < 0 : o.speed < -2; }
      k.faces = o.faces || 0;
      k.seen = t; k.seenId = o.id; k.confirmed = true;
    }
  }
  /** Whom the comma follows: { x, y (right), speed, radar }, told at t. */
  follow(lead, t, clock, now) {
    const p = clock.at(t - LEAD_LATE_S), c = Math.cos(p.h), s = Math.sin(p.h);
    let best = null, far = 1;
    for (const k of this.all) {
      if (k.kind === 'ped') continue;
      const [gx, gy] = k.at(t - LEAD_LATE_S), ax = gx - p.x, ay = gy - p.y, dx = lead.x - (ax * c - ay * s), dy = lead.y - (ax * s + ay * c);
      const d = Math.hypot(dx / (3 + (lead.radar ? 0.06 : 0.14) * lead.x), dy / (1.6 + 0.03 * lead.x)) - (k.lead ? 0.4 : 0);
      if (d < far) { far = d; best = { k, dx, dy }; }
    }
    if (!best) { best = { k: this.start(t - LEAD_LATE_S, p, lead, 'car', lead.speed, true), dx: 0, dy: 0 }; }
    const { k, dx, dy } = best;
    for (const o of this.all) o.lead = o === k;
    k.confirmed = true;
    if (t - k.radar > 0.3) k.correct(t - LEAD_LATE_S, p, now, dx, dy, lead.radar ? 0.5 : 1 + 0.05 * lead.x, t - k.camera > 0.3 ? 0.4 + 0.01 * lead.x : 2, lead.speed - (k.vx * c - k.vy * s), lead.radar ? 0.5 : 1.5);
    k.told = t;
  }
  nobody() { for (const k of this.all) k.lead = false; }
  /** Nobody tells the one we follow just now (t): it is not gone yet. */
  hold(t) { for (const k of this.all) if (k.lead) k.told = Math.max(k.told, t); }

  /** Once a drawn frame. frames: LiveState.seen, emptied here; beside: the cars the blind spot radar means [{ key, side (0 left), forward }];
   * lines: our road (ffsd_lines.js) or null; others: what the Jetson has seen meanwhile, { at, all }, or null. Returns view.cars. */
  update(frames, clock, t, beside, lines, lamps, others = null) {
    const dt = this.t === null ? 0 : t - this.t; this.t = t;
    this.sin = clock.sin; this.cos = clock.cos; this.ox = clock.x; this.oy = clock.y;
    this.take(frames, clock, t);
    if (others && t - others.at < 1) this.look(others.all, others.at, clock, t);
    const out = [], { cos: c, sin: s } = clock;
    for (const k of this.all) {
      const age = t - k.last, alone = k.camera < 0 && !k.confirmed, [gx, gy] = k.drawn(t, dt), dx = gx - clock.x, dy = gy - clock.y;
      let x = dx * c - dy * s, y = dx * s + dy * c;
      const on = k.vx * c - k.vy * s, across = k.vx * s + k.vy * c, speed = Math.hypot(on, across);
      if (age < 0.3) k.become(Math.max(k.camera, k.seen) > t - 1 ? objectKind({ car: 1, truck: 2, moto: 3, ped: 4 }[k.seenAs], k.width) : k.kind, dt);
      k.mix = approach(k.mix, 1, dt, KIND_FADE_S); if (k.mix >= 1) k.old = null;
      const room = k.show > 0 ? 1.5 : 0, here = x > BACK_M - room && x < FAR_M + 3 * room && Math.abs(y) < sideOf(k.kind) + room && age < (t - k.seen < SEEN_HOLD_S ? SEEN_HOLD_S : k.kind === 'ped' ? PERSON_HOLD_S : HOLD_S);
      const wanted = here && k.heard > 2 && (t - k.born > (alone ? RADAR_WAIT_S : k.on.c < 9 ? WAIT_S : 2 * WAIT_S) || k.lead) && !this.covered(k, t);
      const fresh = wanted && !k.shown;
      if (fresh) { k.shown = true; k.left.fill(0); k.going.fill(0); [x, y] = this.adopt(k, clock, t, beside, lines, [x, y]); }
      k.show = approach(k.show, wanted ? 1 : 0, dt, FADE_S);
      if (k.show <= 0) { k.shown = false; continue; }
      // which way it looks: along the road, or the way it goes where that is another one
      const way = lines ? Math.atan(lines.slopeAt(clamp(x + 2, 0, SCENE_FAR_M))) : 0;
      const only = k.kind !== 'ped' && k.measured < t - SEEN_BETTER_S && k.seen > t - 1, crosses = only && !k.faces;
      const toward = only && k.faces ? k.faces < 0 : on < -2.5 || (k.toUs && on < -1) ? true : on > 1 ? false : k.oncoming;
      if (toward === k.oncoming) k.roundFor = 0; else if (fresh || (k.roundFor += dt) > ROUND_S) { k.oncoming = toward; k.roundFor = 0; }
      const sign = k.oncoming ? -1 : 1, bend = Math.atan2(across * sign, on * sign), off = Math.atan2(Math.sin(bend - way), Math.cos(bend - way)), odd = Math.abs(off) / RAD;
      const was = k.turn.value;
      let heading = way + clamp(off, -2.4, 2.4) * smooth(speed, 2, 5) * smooth(odd, 7, 18);
      if (crosses) {
        // seen from the side: where he creeps to, or else where he looks already, or away from the side where he stands; and the faster he is
        // the more just where he drives, over from there and not from the way the road runs
        const looks = was === null ? 0 : was - way, aside = speed * Math.sin(off), side = Math.abs(aside) > 0.4 ? aside : !fresh && Math.abs(Math.sin(looks)) > 0.5 ? looks : -y * sign, from = Math.sign(side || 1) * Math.PI / 2;
        heading = way + from + (clamp(off, -2.4, 2.4) * smooth(odd, 7, 18) - from) * smooth(speed, 2, 5);
      } else if (only) heading = way + (odd < 35 ? off * smooth(speed, 2, 5) * smooth(odd, 12, 24) : 0);        // (what the picture shakes is no turn)
      if (fresh || was === null) k.turn.jump(heading); else k.turn.to(heading, TURN, dt, TURN_MOST);
      if (!fresh && was !== null && dt > 0) { const most = (k.kind === 'ped' ? TURN_MOST : Math.min(TURN_MOST, speed / CIRCLE_M + CREEP)) * dt; if (Math.abs(k.turn.value - was) > most) k.turn.jump(was + Math.sign(k.turn.value - was) * most); }
      const shift = this.settleIn(k, x, y, odd, lines, dt);
      k.glow = approach(k.glow, k.kind !== 'ped' && x < 8 && ((lamps[0] && y < -1.5) || (lamps[1] && y > 1.5)) ? 1 : 0, dt, 0.25);
      const thin = sideOf(k.kind) > SIDE_M ? 1 - smooth(Math.abs(y), SIDE_SMALL_M - SIDE_FADE_M, SIDE_SMALL_M) : 1, opacity = k.show * k.show * (3 - 2 * k.show) * thin, one = { key: k.key, lateral: y + shift, forward: x, depth: Z_NEAR + x, lead: k.lead, oncoming: k.oncoming, glow: k.glow,
        opacity, heading: k.turn.value, kind: k.kind, speed: on, rush: on - clock.v, radar: t - k.radar < 0.5 };
      if (k.old && k.mix < 1) { out.push({ ...one, key: `${k.key}~`, kind: k.old, lead: false, glow: 0, opacity: opacity * Math.min(1, 2 - 2 * k.mix) }); one.opacity *= Math.min(1, 2 * k.mix); }
      out.push(one);
    }
    this.all = this.all.filter((k) => k.show > 0 || t - k.last < 1);
    out.push(...this.behind(beside, clock, t, dt, lines));
    return out.sort((a, b) => b.depth - a.depth);
  }
  /** What came since the last frame, burst by burst. */
  take(frames, clock, t) {
    if (!frames.length) return;
    const bursts = [];
    for (const f of frames.splice(0)) {
      const radar = f.addr >= 0x461, camera = (f.addr >= 0x421 && f.addr <= 0x426) || (f.addr >= 0x441 && f.addr <= 0x446);
      if (!radar && !camera) continue;
      const o = radar ? radarObject(f.d) : cameraObject(f.d), last = bursts.findLast((b) => b.radar === radar);
      const b = last && Math.abs(f.t - last.t) < 0.02 ? last : { radar, t: f.t, seen: [] };
      if (b !== last) bursts.push(b);
      if (o) { o.y = -o.y; o.kind = radar ? 'car' : objectKind(o.type, 9); if (!b.seen.some((k) => k.id === o.id)) b.seen.push(o); }
    }
    bursts.sort((a, b) => a.t - b.t);
    for (const b of bursts) if (t - b.t < 1) { if (b.radar) this.radar(b.seen, b.t, clock, t); else this.camera(b.seen, b.t, clock, t); }
  }
  /** Two of them where only one can be: the one the camera knows stays, or the older. */
  covered(k, t) {
    const pictured = k.seen > t - 1, [x, y] = k.at(t), only = k.measured < t - SEEN_BETTER_S, away = only ? Math.hypot(x - this.ox, y - this.oy) : 0;      // (whom only the Jetson sees may be as far off as his distance is)
    for (const o of this.all) {
      if (o === k || t - o.last > 0.3 || o.kind === 'ped' || k.kind === 'ped' || (pictured && o.seen === k.seen)) continue;        // (in one picture they are two)
      const better = (o.lead - k.lead) || ((o.measured > t - 0.5) - (k.measured > t - 0.5)) || (only && o.seen - k.seen) || ((o.camera > t - 0.5) - (k.camera > t - 0.5)) || (k.born - o.born) || (o.key < k.key ? 1 : -1);
      if (!(better > 0)) continue;
      const [a, b] = o.at(t), dx = a - x, dy = b - y;
      if (Math.hypot(dx, dy) < 2.2 || (Math.hypot(dx, dy) < 6 + 0.12 * away && Math.abs(dx * this.sin + dy * this.cos) < 1.6 + 0.015 * away)) return true;
    }
    return false;
  }
  /** Cars in the lane next to ours run near its middle: how far over it is drawn. One that changes lanes does it once it has been over the line for a while. */
  settleIn(k, x, y, odd, lines, dt) {
    let to = 0;
    // the lanes are counted from another one when we go over into it: his own is the same
    if (k.road !== lines) k.lane = null; else if (lines && k.lane !== null) k.lane -= lines.lanes - k.lanes;
    k.road = lines; k.lanes = lines?.lanes;
    const sure = lines && k.kind !== 'ped' && k.kind !== 'moto' && odd < 25 ? lines.show * (1 - smooth(x, 55, 85)) : 0;
    if (sure > 0) {
      const w = lines.width, d = (y - lines.at(lines.lat, x)) * lines.at(lines.cos, x), n = Math.round(d / w);
      const rim = lines.rims[n < 0 ? 0 : 1], past = lines.at(rim.glow, x) > 0.5 && Math.abs(n) * w + 0.3 > lines.at(rim.dist, x);
      if (past || (lines.ended ? !lines.hasLane(n, lines.markOf(x)) : Math.abs(n) > 1 && (n < lines.left - 0.5 || n + 1 > lines.right + 0.5))) k.lane = null;        // no lane of ours there
      else {
        if (k.lane === null) { k.lane = n; k.laneFor = 0; } else if (n !== k.lane) { k.laneFor += dt; if (k.laneFor >= LANE_AFTER_S || Math.abs(d / w - k.lane) > 1.2) { k.lane = n; k.laneFor = 0; } } else k.laneFor = 0;
        const off = d - k.lane * w, r = LANE_ROOM_M * Math.tanh(off / LANE_ROOM_M);
        to = (r - off) * sure;
      }
    } else k.lane = null;
    if (k.shift.value === null) return k.shift.jump(to);
    return k.shift.to(to, 3, dt, 1.6);
  }
  /** A car the blind spot radar meant, now that the front sensors have it: it goes on from where it was drawn. */
  adopt(k, clock, t, beside, lines, [x, y]) {
    for (const [key, b] of this.beside) {
      if (b.show < 0.2 || b.taken || k.kind === 'ped' || Math.abs(b.y - y) > 2 || Math.abs(b.x - x) > 11 || (b.window && x > WINDOW_COVER)) continue;
      const dx = b.x - x, dy = b.y - y;
      k.left[0] = dx * clock.cos + dy * clock.sin; k.left[1] = -dx * clock.sin + dy * clock.cos;
      k.show = b.show; k.glow = b.glow; b.taken = true; this.names.set(key, k.key); if (this.names.size > 40) this.names.delete(this.names.keys().next().value);
      return [b.x, b.y];
    }
    return [x, y];
  }
  /** Cars beside and behind us: in the middle of the lane next to ours, but never nearer to us than CLEAR_M: while we change lanes that middle
   * comes under our car. When we are over the line another lane is next to ours: they glide over to it. */
  behind(beside, clock, t, dt, lines) {
    const out = [], heard = new Set();
    for (const b of beside) {
      heard.add(b.key);
      let o = this.beside.get(b.key);
      if (!o) { o = { x: b.forward, speed: 0, show: 0, glow: 0, follow: new Follow(b.forward), last: b.forward, taken: false, side: b.side, over: new Follow(0) }; this.beside.set(b.key, o); }
      if (dt > 0) o.speed += ((b.forward - o.last) / dt - o.speed) * Math.min(1, dt / 0.3);
      o.last = b.forward; o.x = o.follow.to(b.forward, 3, dt, 12); o.lamp = b.lamp !== false; o.window = !!b.window;   // (seen through our window)
    }
    for (const [key, o] of this.beside) {
      const side = o.side ? 1 : -1, x = o.x, w = lines?.width || 3.4;
      if (lines && o.road === lines && o.lanes !== lines.lanes) o.over.jump(o.over.value + (lines.lanes - o.lanes) * -w);
      o.road = lines; o.lanes = lines?.lanes;
      o.y = side * Math.max(CLEAR_M, side * ((lines ? lines.at(lines.lat, Math.max(-20, x + 2)) + side * w / lines.at(lines.cos, Math.max(-20, x + 2)) : side * w) + o.over.to(0, 3, dt)));
      if (o.taken) { this.beside.delete(key); continue; }
      if (!heard.has(key)) o.window = false;
      o.show = approach(o.show, heard.has(key) ? 1 : 0, dt, FADE_S); o.glow = approach(o.glow, heard.has(key) && o.lamp ? 1 : 0, dt, 0.25);
      if (o.show <= 0 && !heard.has(key)) { this.beside.delete(key); continue; }
      out.push({ key, lateral: o.y, forward: x, depth: Z_NEAR + x, lead: false, oncoming: false, glow: o.glow, opacity: o.show * o.show * (3 - 2 * o.show), heading: lines ? Math.atan(lines.slopeAt(Math.max(-20, x + 2))) : 0, kind: 'car', speed: clock.v, rush: 0, radar: false });
    }
    return out;
  }
}
