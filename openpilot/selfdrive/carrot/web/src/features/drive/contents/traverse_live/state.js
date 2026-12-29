// Ported from the Traverse Live phone app (~/Documents/traverse-viz-app/web/src/state.js, 2026-11-05); keep in sync.
// Live vehicle state fed by the comma streams, and the GM camera/radar CAN decoding (ported from drive_viz render.py / render2.py).
// World frame everywhere: x forward (m, from the comma camera), y left, z up.

import { changeOf } from './lane_change.js';
import { CommaTime } from './ffsd_clock.js';

const GEAR = { park: 'P', drive: 'D', reverse: 'R', neutral: 'N', sport: 'D', low: 'D', manumatic: 'D', eco: 'D', brake: 'D' };

// The comma forwards CAN in 100 ms batches: a frame can be up to one batch older when it is drawn than on the car.
const CAN_BATCH_SLACK = 0.12;
export const NAVI_FRESH_S = 4; // local receive times, shared by the route and the phone's instruction
export const STALE_S = 1.5;    // what a service said counts no longer than this (each by when it came itself)
export const RADAR_STALE_S = 0.5;

// ---------- what cannot be ----------
// A message is looked at once, where it comes in. One with numbers that cannot be is dropped whole: the last good one goes on for as long
// as it is fresh, and nothing of the bad one is kept anywhere.
export const ANOTHER_FOR = 3;         // so many in a row from another time: the comma has begun anew
const SPEED_MOST = 100, TURN_MOST = 3, WHEEL_MOST = 1500, PLACE_MOST = 1000, STEP_LEAST_M = 0.1, STEEP_MOST = 5, LIVE_S = 1.5;
const every = (list, good) => { for (let i = 0; i < (list?.length || 0); i++) if (!good(list[i])) return false; return true; };
const unlikely = (v, most) => Math.abs(v) >= most;      // (one that is no number is left out where it is read)
const below = (v, most) => v === undefined || Math.abs(v) < most;
/** A road's middle [x, y, x, y, ...]: ever further ahead, and no steeper than a road can run away to the side. */
export function soundMiddle(xy) {
  if (xy.length % 2) return false;
  for (let i = 0; i < xy.length; i += 2) {
    if (!(Math.abs(xy[i]) < PLACE_MOST && Math.abs(xy[i + 1]) < PLACE_MOST)) return false;
    if (i && !(xy[i] - xy[i - 2] >= STEP_LEAST_M && Math.abs(xy[i + 1] - xy[i - 1]) <= STEEP_MOST * (xy[i] - xy[i - 2]))) return false;
  }
  return true;
}
/** Whether every number in it is one, however deep: a list, or something with numbers and lists in it. */
const numbers = (o) => (typeof o === 'number' ? Number.isFinite(o) : !o || typeof o !== 'object' || every(Array.isArray(o) || ArrayBuffer.isView(o) ? o : Object.values(o), numbers));
/** Whether a roadMarks message holds together: nothing in it that is no number, be it of a single post, and no picture taken after it was
 * sent (that is from another run of the comma). What is a number but cannot be drawn is left out one by one where it is drawn. */
export function soundMarks({ madeAt, ...m }) {
  const made = Number(madeAt) || 0, { others, lines, ...road } = m;      // (0: not known; the others are looked at one by one: soundOthers; so is where a line begins, ends and bends: lane_ends.js)
  return numbers(road) && every(lines, (l) => numbers(l && typeof l === 'object' ? { ...l, begin: 0, end: 0, bends: 0 } : l)) && below(m.speed, SPEED_MOST) && below(m.yawRate, TURN_MOST) && below(m.laneWidth, PLACE_MOST) && soundMiddle(m.center || [])
    && !(made > 0 && made < Number(m.timestampEof));
}
const WHO = { car: 1, truck: 2, moto: 3, ped: 4 };
/** roadMarks.others that can be drawn: [{ id, kind, x (ahead of the camera), y (right), speed, across, faces }]. */
export function soundOthers(all) {
  const out = [];
  for (const o of all || []) {
    if (!WHO[o.kind] || !(o.x > 0 && o.x < 200) || !(Math.abs(o.y) < 60) || !(Math.max(Math.abs(o.speed), Math.abs(o.across)) < SPEED_MOST) || out.some((k) => k.id === o.id)) continue;
    out.push({ id: o.id, kind: o.kind, x: o.x, y: o.y, speed: o.speed, across: o.across, faces: o.kind === 'ped' ? 0 : Math.sign(o.faces) || 0 });
  }
  return out;
}
/** times: seconds, ever later. */
export function rising(times) { for (let i = 0; i < times.length; i++) if (!Number.isFinite(times[i]) || (i && !(times[i] > times[i - 1]))) return false; return true; }

function modelLead(l) {
  const x = Number(l?.x?.[0]), y = Number(l?.y?.[0]), v = Number(l?.v?.[0]), prob = Number(l?.prob);
  return Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(prob) ? { prob, x, y, v: Number.isFinite(v) ? v : null } : null;
}

const TURN_FOR_S = 1.2;
function turnPlan(rate) {
  const times = [], rates = [], n = Math.min(rate?.z?.length || 0, rate?.t?.length || 0);
  for (let i = 0; i < n && !(rate.t[i] > TURN_FOR_S); i++) { if (!(Math.abs(rate.z[i]) < TURN_MOST)) return null; times.push(rate.t[i]); rates.push(-rate.z[i]); }
  return times.length > 1 && times[0] === 0 && rising(times) ? { times, rates } : null;
}

export function signed(v, bits) { return (v & (1 << (bits - 1))) ? v - (1 << bits) : v; }

export class LiveState {
  constructor() {
    this.cs = {}; this.sd = {}; this.cc = {}; this.md = null; this.rs = {}; this.cm = null; this.cn = null;
    this.can = new Map();                 // (bus << 16 | addr) -> { t, d }
    this.turnSeen = [0, -99];             // [code, t] last 0x427 turn code >= 2
    this.seen = null;                     // FFSD mode puts a list here: every camera and radar object frame, for its tracks (ffsd_tracks.js)
    this.dist = 0; this.lastT = null;
    this.maneuver = null;
    this.rx = { raw: -99, can: -99, model: -99, carrotMan: -99, carrotNavi: -99, roadMarks: -99, plan: -99, selfdrive: -99, control: -99 };
    this.rmTime = new CommaTime();        // the comma's clock on ours, as its roadMarks tell it
    this.rmLate = 0; this.mdEof = 0;      // roadMarks' pictures from long before the last one; the newest picture of modelV2
    this.rm = null; this.plan = null;     // pretty mode: what is painted on the road, the plan's traffic light state
    // FFSD mode (ffsd_motion.js): when the comma sent the last carState, modelV2 and radarState (`made`, seconds of its own clock, 0
    // where that is not known), when each came (`at`), and how many of them there were (of modelV2: how many pictures)
    this.told = { cs: { made: 0, at: -99, n: 0 }, md: { made: 0, at: -99, n: 0 }, rs: { made: 0, at: -99, n: 0 } };
  }
  tell(name, t, made) { const o = this.told[name]; o.made = made; o.at = t; o.n++; }
  onCarState(c, t, made = 0) {
    if (!c || !(Math.abs(c.vEgo ?? 0) < SPEED_MOST) || unlikely(c.steeringAngleDeg, WHEEL_MOST)) return;
    this.tell('cs', t, made);
    this.cs = {
      v: c.vEgo ?? 0, a: c.aEgo ?? 0, lb: !!c.leftBlinker, rb: !!c.rightBlinker,
      lbs: !!c.leftBlindspot, rbs: !!c.rightBlindspot, brake: !!c.brakePressed,
      gear: GEAR[String(c.gearShifter || '').toLowerCase()] || '-',
      cen: !!c.cruiseState?.enabled, cspdKph: Number(c.vCruiseCluster) || 0,
      // Carrot web 3D view extras
      sa: Number.isFinite(Number(c.steeringAngleDeg)) ? Number(c.steeringAngleDeg) : 0,
      gas: !!c.gasPressed, steerPressed: !!c.steeringPressed, standstill: !!c.standstill,
      // stock camera own-lane markings as card publishes them for Navdy: [left, right], -1 unknown / 0 dashed / 1 solid
      slm: c.stockLaneMarkings?.supported || c.stockLaneMarkings?.displayOnly ? [c.stockLaneMarkings.left, c.stockLaneMarkings.right] : null,
      // pretty mode: the cluster speed and the car's own follow-gap setting (1..4, 0 unknown)
      vc: Number.isFinite(Number(c.vEgoCluster)) && Number(c.vEgoCluster) > 0 ? Number(c.vEgoCluster) : null,
      gap: Number(c.pcmCruiseGap) >= 1 && Number(c.pcmCruiseGap) <= 4 ? Number(c.pcmCruiseGap) : 0,
      // pretty mode's vehicle card: the display-only readings the HUD's vehicle card shows
      care: c.vehicleCare || null, oat: c.outsideAirTemp || null, fuelGauge: Number(c.fuelGauge), rpm: Number(c.engineRpm),
      // pretty mode's turn-signal tell-tales: the Traverse hazard switch (BCM 0x140; both blinkers stay off then)
      hz: !!c.hazardLights,
      canReady: c.canValid !== false && !c.canTimeout,
      brakeLamp: c.brakeLightsValid ? !!c.brakeLights : null,
      // our lamps as the external HUD has them: 0 off, 1 tail lamps, 2 low beam, 3 high beam, null where card does not know them
      lamps: c.exteriorLamps?.valid ? (c.exteriorLamps.highBeam ? 3 : c.exteriorLamps.lowBeam ? 2 : c.exteriorLamps.parkingLights ? 1 : 0) : null,
    };
    this.rx.raw = t;
  }
  onSelfdrive(s, t) {
    if (!s) return;
    this.rx.selfdrive = t;
    const personality = Number.isFinite(Number(s.personality)) ? Number(s.personality) : null;
    this.sd = { a1: s.alertText1 || '', a2: s.alertText2 || '', en: !!s.enabled, state: String(s.state || ''),
      exp: !!s.experimentalMode, personality, alertStatus: Number(s.alertStatus) || 0, alertSize: Number(s.alertSize) || 0 };
  }
  onCarControl(c, t) { if (c) { this.cc = { lat: !!c.latActive, lon: !!c.longActive }; this.rx.control = t; } }
  // navigation (next turn, road speed limit, arrival); only the pretty mode draws it.
  onCarrotNavi(c, t) { this.cn = c; this.rx.carrotNavi = c ? t : -99; }
  onCarrotMan(c, t) {
    if (!c) return;
    const prev = this.cm;
    if (prev && (prev.externalNavigationSource !== c.externalNavigationSource || prev.nTBTTurnType !== c.nTBTTurnType ||
        prev.szTBTMainText !== c.szTBTMainText || t - this.rx.carrotMan >= NAVI_FRESH_S ||
        !(c.externalNavigationActive || c.activeCarrot >= 2))) {
      this.maneuver = null;
    }
    this.cm = c; this.rx.carrotMan = t;
  }
  onNavInstructionCarrot(c, t) {
    const raw = c?.maneuverDistance;
    if (!Number.isFinite(raw) || raw <= 0) { this.maneuver = null; return; }
    const m = this.maneuver;
    // carrot_serv republishes a distance many times between phone updates. Repeats are heartbeats,
    // not a new starting distance. Match the external HUD's PhoneManeuverDistance.
    if (!m || m.raw !== raw || t - m.received >= NAVI_FRESH_S) {
      this.maneuver = { raw, received: t, last: t, driven: 0 };
    } else m.received = t;
  }
  /** The same picture sent again, or one from just before it, is nothing new and keeps nothing on the screen. One from long before it came
   * late; only when the next ones are from then as well has the comma begun anew. */
  onRoadMarks(m, t) {
    if (!m || (m.valid === true && !soundMarks(m))) return;
    const eof = m.valid === true ? Number(m.timestampEof) || 0 : 0, back = (this.rmEof || 0) - eof;
    if (eof > 0 && this.rmEof > 0 && back >= 0 && (back < 1e9 || ++this.rmLate < ANOTHER_FOR)) return;
    this.rmLate = 0;
    if (eof > 0) this.rmEof = eof;
    this.rm = m; this.rx.roadMarks = t; this.rmTime.hear(Number(m.madeAt) * 1e-9, t);
  }
  onLongitudinalPlan(p, t, made = 0) {
    if (!p) return;
    this.plan = { traffic: Number(p.trafficState) || 0, observed: Number(p.signalObservationColor) || 0, made };
    this.rx.plan = t;
  }
  phoneManeuverDistance(t) {
    const m = this.maneuver;
    if (!m || t - m.received >= NAVI_FRESH_S) return 0;
    if (t - this.rx.raw < 0.5 && Number.isFinite(this.cs.v)) {
      m.driven += Math.max(0, this.cs.v) * Math.min(0.5, Math.max(0, t - m.last));
    }
    m.last = t;
    return Math.max(0, Math.round(m.raw - m.driven));
  }
  onRadar(r, t, made = 0) {
    const l = r?.leadOne;      // (where it says there is none, the rest of it means nothing)
    if (l?.status && (unlikely(l.dRel, PLACE_MOST) || unlikely(l.yRel, PLACE_MOST) || unlikely(l.vRel, SPEED_MOST) || unlikely(l.vLead, SPEED_MOST))) return;
    this.tell('rs', t, made);
    this.rs = l ? { st: !!l.status, d: l.dRel ?? 0, vr: l.vRel ?? 0, vl: Number.isFinite(l.vLead) ? l.vLead : null, radar: !!l.radar,
      y: Number.isFinite(l.yRel) ? l.yRel : 0 } : {};
  }
  onModel(m, t, made = 0) {
    if (!m || !Array.isArray(m.laneLines) || m.laneLines.length !== 4) return;
    if (![...m.laneLines, ...(m.roadEdges || []), m.position].every((l) => every(l?.x, (v) => !unlikely(v, PLACE_MOST)) && every(l?.y, (v) => !unlikely(v, PLACE_MOST)))) return;
    // the same picture sent again keeps the screen on, but nothing in it is seen once more; one from before it is nothing at all (but one from
    // long before it, when nothing newer comes any more: the comma has started again)
    const eof = Number(m.timestampEof) * 1e-9 || 0, back = this.mdEof - eof, on = t - this.rx.model < LIVE_S;
    if (this.md && eof > 0 && back >= 0 && (back < 1 || on)) { if (back === 0 && on) this.rx.model = t; return; }
    this.mdEof = eof; this.tell('md', t, made);
    const xy = (l) => [Array.from(l?.x || []), Array.from(l?.y || [])];
    this.md = {
      ll: m.laneLines.map(xy), lp: Array.from(m.laneLineProbs || [0, 0, 0, 0]),
      re: (m.roadEdges || []).map(xy), rs: Array.from(m.roadEdgeStds || []), path: xy(m.position),
      // the model's own first lead (x from the camera, y right-positive), for cars without a radar lead
      lead: modelLead(m.leadsV3?.[0]),
      // when its picture was taken (seconds of the comma's clock) and how it means to turn: [seconds on, rad/s to the left]
      eof, turn: turnPlan(m.orientationRate),
      change: changeOf(m.meta),      // into the next lane: -1 left, 1 right
    };
    this.rx.model = t;
  }
  onCanFrames(frames, t) {
    for (const f of frames) {
      const ft = t - f.age;
      this.can.set((f.bus << 16) | f.addr, { t: ft, d: f.d });
      if (this.seen && f.bus === 1 && f.d.length === 8 && f.addr > 0x420 && f.addr < 0x475) { this.seen.push({ addr: f.addr, t: ft, d: f.d }); if (this.seen.length > 4000) this.seen.splice(0, 2000); }
      if (f.bus === 1 && f.addr === 0x427 && f.d.length === 8) {
        const code = ((f.d[3] & 3) << 1) | (f.d[4] >> 7);
        if (code >= 2) this.turnSeen = [code, ft];
      }
    }
    this.rx.can = t;
  }
  advance(t) {
    if (this.lastT !== null) this.dist += (this.cs.v || 0) * Math.max(0, Math.min(0.2, t - this.lastT));
    this.lastT = t;
  }
  frame(bus, addr, t, maxAge = 0.3) {
    const x = this.can.get((bus << 16) | addr);
    return x && t - x.t <= maxAge + CAN_BATCH_SLACK ? x.d : null;
  }
}

// ---------- GM front camera objects (F_Vision_Obj_Track, bus 1) ----------
export function visionObjects(st, t) {
  const objs = []; let cipv = 0;
  const h = st.frame(1, 0x420, t);
  if (h) cipv = (h[3] >> 1) & 0x3F;
  const addrs = [0x421, 0x422, 0x423, 0x424, 0x425, 0x426, 0x441, 0x442, 0x443, 0x444, 0x445, 0x446];
  for (const a of addrs) {
    const d = st.frame(1, a, t, 0.15), o = d && d.length === 8 ? cameraObject(d) : null;
    if (o) objs.push({ ...o, cipv: o.id === cipv && a === 0x421 });
  }
  return objs;
}
/** One F_Vision_Obj_Track frame: { id, type (1 car, 2 truck or bus, 3 two wheels, 4 person), x, y (left), w, oncoming } or null. */
export function cameraObject(d) {
  const oid = d[0] >> 2;
  if (oid === 0) return null;
  const typ = (d[1] >> 3) & 0xF;
  const az = signed(((d[1] & 7) << 7) | (d[2] >> 1), 10) * 0.1 * Math.PI / 180;
  const rng = (((d[2] & 1) << 11) | (d[3] << 3) | (d[4] >> 5)) * 0.1;
  if (rng < 1) return null;
  return { id: oid, type: [1, 2, 3, 4].includes(typ) ? typ : 1, x: rng * Math.cos(az), y: rng * Math.sin(az),
    w: (d[7] & 0x3F) * 0.25, oncoming: (d[1] >> 7) === 0 };
}
/** One F_LRR_Obj_Track frame: { id, x (from the comma camera), y (left), rate (m/s, how fast it goes away), dyn (1 stands, 2 stopped, 3 our
 * way, 4 toward us), sure } or null. */
export function radarObject(d) {
  const meas = d[0] >> 6, oid = d[7] & 0x3F;
  if (meas === 0 || oid === 0) return null;
  const rng = (((d[0] & 0x3F) << 5) | (d[1] >> 3)) * 0.125, az = signed(((d[4] & 0xF) << 8) | d[5], 12) * 0.125 * Math.PI / 180;
  if (rng > 140) return null;
  return { id: oid, x: rng * Math.cos(az) + RADAR_AHEAD_M, y: rng * Math.sin(az), rate: signed(((d[1] & 7) << 8) | d[2], 11) * 0.125, dyn: (d[4] >> 4) & 7, sure: (d[6] & 3) >= 2 };
}
export const RADAR_AHEAD_M = 1.6;         // the front radar is so far ahead of the comma camera

// camera objects + moving radar targets that the camera does not already cover
/** lead: whom the comma follows, { forward, lateral (right) }, where he is drawn anyway */
export function detections(st, t, lead = null) {
  const vis = visionObjects(st, t);
  const dets = vis.map((o) => ({ key: 'v' + o.id, src: 'v', type: o.type, x: o.x, y: o.y, w: o.w, cipv: o.cipv, oncoming: o.oncoming }));
  for (let a = 0x461; a < 0x475; a++) {
    const d = st.frame(1, a, t, 0.25);
    if (!d || d.length !== 8) continue;
    const o = radarObject(d);
    if (!o || !o.sure || ![2, 3, 4].includes(o.dyn)) continue;
    const { x, y } = o;
    if (vis.some((o) => Math.abs(o.x - x) < 5 && Math.abs(o.y - y) < 1.8)) continue;
    dets.push({ key: 'r' + o.id, src: 'r', type: 0, x, y, w: 1.8, cipv: false, oncoming: o.dyn === 4 });
  }
  const followed = lead && !dets.some((o) => Math.abs(o.x - lead.forward) + Math.abs(o.y + lead.lateral) * 3 < 4) ? [{ x: lead.forward, y: -lead.lateral, type: 0 }] : [];
  return dets.concat(seenByJetson(st, t, [...dets, ...followed]));
}
const OTHERS_MOST_NS = 0.7e9;
/** When the picture was taken that a roadMarks message tells of others from (ns, by the comma's clock). 0: from none, or from one that cannot be:
 * later than the road's own, or so much older that nobody is there any more (the clusters: cluster_roadmarks.py). */
export function othersSeenAt(m) {
  const eof = Number(m?.othersEof) || 0, before = (Number(m?.timestampEof) || 0) - eof;
  return eof > 0 && before > -1e3 && before <= OTHERS_MOST_NS ? eof : 0;
}

/** Whether somebody drives in the lane right beside us, [left, right], as the Jetson sees through our windows in the driver camera's picture. */
export function seenBeside(st, t) {
  const m = st.rm, eof = Number(m?.besideEof || 0);
  if (!m?.valid || !(eof > 0) || !(Math.abs(Number(m.timestampEof) - eof) < 0.7e9)) return [false, false];
  const by = st.rx.roadMarks - ((Number(m.madeAt) || Number(m.timestampEof)) - eof) * 1e-9;     // when, by our clock, or before that if it was
  if (!(t - st.rmTime.ours(eof * 1e-9, by) < 0.7)) return [false, false];                       // longer on its way than others
  return [!!m.leftBeside, !!m.rightBeside];
}
/** Whom only the Jetson sees, in the road camera's picture (roadMarks.others): in a car without a radar and a camera of its own that is
 * everybody. Its directions are good, its distances a tenth off: whoever is in line with a known one, and about as far, is him. */
function seenByJetson(st, t, known) {
  const m = st.rm, eof = m?.valid ? othersSeenAt(m) : 0, late = t - st.rx.roadMarks + ((Number(m?.madeAt) || Number(m?.timestampEof) || 0) - eof) * 1e-9;
  if (!eof || !(late < 0.7)) return [];
  const all = [], pairs = [], met = new Map();
  for (const o of soundOthers(m.others)) {
    const past = Math.max(0, late), x = o.x + (o.speed - (st.cs.v || 0)) * past, y = -(o.y + o.across * past);
    if (!(x > 0.5)) continue;
    all.push({ o, x, y });
    for (const k of known) {
      const aside = Math.abs(y - k.y * x / Math.max(2, k.x)) / (1.3 + 0.015 * x), far = Math.abs(x - k.x) / (3 + 0.3 * x);
      if ((k.type === 4) === (o.kind === 'ped') && aside < 1 && far < 1) pairs.push([aside + far, k, o]);
    }
  }
  for (const [, k, o] of pairs.sort((a, b) => a[0] - b[0])) {       // whoever is nearest to him first
    if (met.has(k) || met.has(o)) continue;
    met.set(k, o); met.set(o, k);
    if (!k.type) k.type = WHO[o.kind];
  }
  return all.filter(({ o }) => !met.has(o)).map(({ o, x, y }) => ({ key: 'j' + o.id, src: 'j', type: WHO[o.kind], x, y, w: o.kind === 'truck' ? 2.5 : 1.9, cipv: false, oncoming: o.faces < 0 || (!o.faces && o.speed < -2) }));
}

// stock camera lane marking types for [left-left, left, right, right-right] (0x352/0x350/0x354/0x355)
export function laneTypes(st, t) {
  const d352 = st.frame(1, 0x352, t), d350 = st.frame(1, 0x350, t);
  let lt = d352 ? (d352[6] >> 3) & 7 : 0, rt = d352 ? d352[6] & 7 : 0;
  if (d350) { if ((d350[0] >> 2) & 1) lt = 0; if (d350[0] & 1) rt = 0; }
  // own lane: same source as Navdy (carState.stockLaneMarkings) when it knows; CAN code otherwise (also keeps other codes)
  const slm = st.cs.slm, fromCs = (v, raw) => (v === 1 ? 1 : v === 0 ? 2 : raw);
  if (slm) { lt = fromCs(slm[0], lt); rt = fromCs(slm[1], rt); }
  const d354 = st.frame(1, 0x354, t), d355 = st.frame(1, 0x355, t);
  return [d354 ? (d354[0] >> 2) & 7 : 0, lt, rt, d355 ? (d355[0] >> 2) & 7 : 0];
}

export function leadLights(st, t) {
  const d427 = st.frame(1, 0x427, t);
  const brake = d427 ? ((d427[4] >> 5) & 3) === 2 : false;
  const [code, last] = st.turnSeen;
  return { brake, turn: t - last < 1.2 ? code : 0 };
}
