// Pretty mode's side feeds: what the phone is playing (the TMAP Bridge app posts it to the comma's /phone/media) and
// the navigation map video (the comma's Carrot Navi stream: the CarrotNavi app, or TMAP Bridge relaying Naver / TMAP
// from Android Auto). Both are optional: nothing is drawn while they have nothing to show.
import { createTransport } from '../carrot_navi/transport.js';
import { DEFAULT_MIME, createMse, isMseSupported } from '../carrot_navi/mse.js';

export const MUSIC_POLL_MS = 2500;
export const MUSIC_STALE_MS = 30000;      // the bridge repeats a playing track about every 5 s
export const MUSIC_PAUSED_SHOW_MS = 60000;

/** What to show of the phone's media answer, judged against the comma's own clock (the HTTP Date header). */
export function musicView(media, serverNowMs) {
  if (!media || !String(media.title || '').trim()) return null;
  const received = Number(media.receivedAtMs) || 0;
  const age = Number.isFinite(serverNowMs) && received > 0 ? serverNowMs - received : 0;
  const playing = Boolean(media.isPlaying);
  if (age > (playing ? MUSIC_STALE_MS : MUSIC_PAUSED_SHOW_MS)) return null;
  const duration = Number(media.durationMs) > 0 ? Number(media.durationMs) : 0;
  const position = Number(media.positionMs) > 0 ? Number(media.positionMs) : 0;
  return { title: String(media.title).trim(), artist: String(media.artist || '').trim(), playing, duration, position,
    package: String(media.package || ''), artHash: String(media.artHash || ''), receivedAt: received, age: Math.max(0, age) };
}

/** Polls /phone/media without the picture; fetches the picture only when its hash changes. */
export function createMusicFeed(target, { pollMs = MUSIC_POLL_MS } = {}) {
  let timer = 0, running = false, view = null, art = null, artHash = '', localAt = 0, generation = 0;
  const doc = target.document;
  async function loadArt(hash) {
    try {
      const r = await target.fetch('/phone/media', { cache: 'no-store' });
      const m = r.ok ? (await r.json())?.media : null;
      if (!m?.artBase64 || m.artHash !== hash) return;
      const img = new (doc.defaultView?.Image || target.Image)();
      img.src = `data:${m.artMime || 'image/jpeg'};base64,${m.artBase64}`;
      if (img.decode) await img.decode();
      if (artHash === hash) art = img;
    } catch (_) { /* keep the placeholder */ }
  }
  async function poll() {
    timer = 0;
    const mine = generation;
    try {
      const r = await target.fetch('/phone/media?art=0', { cache: 'no-store' });
      if (r.ok) {
        const date = Date.parse(r.headers.get('date') || '');
        view = musicView((await r.json())?.media, Number.isFinite(date) ? date : NaN);
        localAt = target.performance?.now?.() ?? Date.now();
        const hash = view?.artHash || '';
        if (hash !== artHash) { artHash = hash; art = null; if (hash) void loadArt(hash); }
      } else view = null;
    } catch (_) { view = null; }
    if (running && mine === generation) timer = target.setTimeout(poll, pollMs);
  }
  return {
    start() { if (running) return; running = true; generation += 1; void poll(); },
    stop() { running = false; generation += 1; if (timer) target.clearTimeout(timer); timer = 0; },
    /** { title, artist, playing, progress 0..1|null, art } or null */
    current() {
      if (!view) return null;
      const elapsed = view.playing ? (target.performance?.now?.() ?? Date.now()) - localAt + view.age : 0;
      const position = view.duration ? Math.min(view.duration, view.position + elapsed) : 0;
      return { title: view.title, artist: view.artist, playing: view.playing, progress: view.duration ? position / view.duration : null, art };
    },
  };
}

/** The navigation map as a drawable source: the Carrot Navi pane's own video when it is already playing (two viewers
 * would take the single stream from each other), otherwise our own stream into a hidden video. Over remote access only
 * the former: the stream would be taken from the screen in the car, and goes over the comma's LTE. */
export function createMapFeed(target, { host, gateMs = 3000, remote = false } = {}) {
  const doc = target.document;
  let running = false, gateTimer = 0, own = null, ownVideo = null, generation = 0;
  const progress = new WeakMap();   // video -> [currentTime, when it last moved]
  const now = () => target.performance?.now?.() ?? Date.now();

  function playing(video) {
    if (!video || video.readyState < 2 || !video.videoWidth) return false;
    const t = video.currentTime, seen = progress.get(video);
    if (!seen || seen[0] !== t) progress.set(video, [t, now()]);
    return !video.paused && now() - (progress.get(video)?.[1] ?? 0) < 2500;
  }
  function paneVideo() {
    const video = doc.getElementById?.('carrotNaviVideo');
    return video && video !== ownVideo && playing(video) ? video : null;
  }
  function startOwn() {
    if (own || !isMseSupported(DEFAULT_MIME, target)) return;
    try {
      ownVideo = doc.createElement('video');
      ownVideo.muted = true; ownVideo.autoplay = true; ownVideo.playsInline = true;
      ownVideo.setAttribute('playsinline', ''); ownVideo.setAttribute('aria-hidden', 'true');
      // kept in the document (some browsers stop decoding detached or display:none videos), but out of sight
      ownVideo.style.cssText = 'position:absolute;width:2px;height:2px;opacity:0;pointer-events:none;left:0;top:0';
      (host || doc.body).appendChild(ownVideo);
      const mse = createMse(ownVideo, { target, onFrame: () => {}, onError: () => {} });
      const transport = createTransport({
        target,
        onWorkerMessage: (m) => {
          if (m.type === 'mse-init' && m.segment instanceof ArrayBuffer) mse.start(m.segment, String(m.mime || DEFAULT_MIME));
          else if (m.type === 'mse-segment' && m.segment instanceof ArrayBuffer) mse.append(m.segment, m);
          else if (m.type === 'clear') mse.markClear(m.reason);
        },
      });
      own = { mse, transport };
      transport.start();
      transport.requestOwnershipTakeover();
    } catch (error) {
      target.console?.warn?.('[pretty mode] map stream unavailable', error);
      stopOwn();
    }
  }
  function stopOwn() {
    try { own?.transport.stop(); } catch (_) {}
    try { own?.mse.destroy(); } catch (_) {}
    own = null;
    ownVideo?.remove();
    ownVideo = null;
  }
  async function gate() {
    gateTimer = 0;
    if (!running) return;
    const mine = generation;
    let allowed = false;
    if (!remote && !paneVideo()) {
      try {
        const r = await target.fetch('/api/carrot_navi/status', { cache: 'no-store' });
        allowed = r.ok && (await r.json())?.streamAllowed === true;
      } catch (_) { allowed = false; }
    }
    // stopped (or stopped and started again) while asking: this answer belongs to a view that is gone, and opening
    // the stream now would take it from whoever has it
    if (!running || mine !== generation) return;
    if (allowed) startOwn(); else stopOwn();
    gateTimer = target.setTimeout(gate, gateMs);
  }
  return {
    start() { if (running) return; running = true; generation += 1; void gate(); },
    stop() { running = false; generation += 1; if (gateTimer) target.clearTimeout(gateTimer); gateTimer = 0; stopOwn(); },
    /** a video showing the map, or null */
    source() { return paneVideo() || (ownVideo && playing(ownVideo) ? ownVideo : null); },
  };
}
