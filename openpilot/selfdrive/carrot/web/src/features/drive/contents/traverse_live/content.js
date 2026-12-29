/* Drive tab content "traverse_live", shown as "3D 뷰" / "3D View": the Traverse Live phone app's driving scene in a drive slot.
 * The same content also runs pretty mode ("이쁘니 모드"), the external HUD's layout 2 drawn with Canvas 2D, and HLV mode
 * ("HLV 모드"), the same road over the whole screen: both in js/generated/traverse-pretty.js (no three.js), from the same
 * /ws/viz stream. HLV mode draws its road in 3D with js/generated/traverse-ffsd3d.js (three.js), loaded with it alone.
 *
 * This module is part of the always-loaded drive bundle and stays small: the
 * three.js scene, HUD and socket live in js/generated/traverse-live.js and are
 * only downloaded when someone starts the view, together with the carrot web's
 * raw capnp decoder and the vehicle models. The comma only streams /ws/viz while
 * the view runs; the viewing device does all the drawing. */

import {
  DRIVE_FULLSCREEN_ATTR, createTapDetector, driveSlotFor, enterSlotFullscreen, exitSlotFullscreen, syncDriveFullscreenButtons,
  toggleSlotFullscreen,
} from "../../core/fullscreen.js";

export const TRAVERSE_LIVE_CONTENT_ID = "traverse_live";
export const TRAVERSE_LIVE_SUPPORTED_SLOTS = Object.freeze(["primary", "secondary"]);
export const TRAVERSE_LIVE_SUPPORTED_SOURCES = Object.freeze(["live"]);
export const TRAVERSE_LIVE_BUNDLE_ID = "drive.traverse-live";
export const TRAVERSE_LIVE_MODELS_URL = "/assets/traverse_live/models_kenney.json";
// Workers pin older copies with their own ?v=. This version includes the route's traffic (carrotMan routeTraffic*).
export const TRAVERSE_LIVE_DECODER_URL = "/js/realtime/raw_capnp.js?v=traverse-live-8";
export const TRAVERSE_LIVE_START_BUTTON_ID = "btnStartTraverseLive";
export const TRAVERSE_PRETTY_BUNDLE_ID = "drive.traverse-pretty";
export const TRAVERSE_FFSD3D_BUNDLE_ID = "drive.traverse-ffsd3d";
export const TRAVERSE_PRETTY_START_BUTTON_ID = "btnStartTraversePretty";
export const TRAVERSE_FFSD_START_BUTTON_ID = "btnStartTraverseFfsd";
export const TRAVERSE_LIVE_MODES = Object.freeze(["3d", "pretty", "ffsd"]);
/** The buttons, in their order: the mode, the start screen's button, its label (js/translations) and what to say when it does not load. */
const MODE_BUTTONS = Object.freeze([
  { mode: "3d", id: TRAVERSE_LIVE_START_BUTTON_ID, label: ["start_traverse_live", "3D View"], failed: ["traverse_live_load_failed", "Could not load the 3D view."] },
  { mode: "pretty", id: TRAVERSE_PRETTY_START_BUTTON_ID, label: ["start_traverse_pretty", "Pretty mode"], failed: ["traverse_pretty_load_failed", "Could not load pretty mode."] },
  { mode: "ffsd", id: TRAVERSE_FFSD_START_BUTTON_ID, label: ["start_traverse_ffsd", "HLV mode"], failed: ["traverse_ffsd_load_failed", "Could not load HLV mode."] },
]);

const STYLE_ID = "carrot-traverse-live-content-style";
const CSS = `
.ctl-content{position:relative;width:100%;height:100%;min-height:0;overflow:hidden;background:#06080a;color:#eef1f4;
  --ctl-tr-gap:108px}
.ctl-content[hidden],.ctl-content [hidden]{display:none!important}
.ctl-host{position:absolute;inset:0}
.ctl-panel{position:absolute;inset:0;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:12px;
  padding:16px;text-align:center;background:linear-gradient(#06080a,#16191c)}
.ctl-panel__title{font-size:1.25rem;font-weight:700;letter-spacing:.01em}
.ctl-panel__desc{max-width:420px;font-size:.92rem;line-height:1.5;color:#8a929a}
.ctl-panel__message{min-height:1.4em;font-size:.88rem;color:#d8a24a}
.ctl-panel .btn{font-size:1.1rem;padding:14px 30px;border-radius:99px}
.ctl-panel .ctl-panel__alt{font-size:1rem;padding:11px 26px;border:1px solid rgba(255,255,255,.24);background:rgba(16,19,22,.72);
  color:#eef1f4;font-weight:700;box-shadow:none}
.ctl-actions{position:absolute;top:10px;right:10px;z-index:3;display:flex;align-items:center;gap:8px}
.ctl-close{padding:6px 14px;border-radius:99px;border:1px solid rgba(255,255,255,.18);
  background:rgba(20,23,26,.78);color:#eef1f4;font:inherit;font-size:.85rem;cursor:pointer}
.ctl-fs{display:inline-grid;place-items:center;width:34px;height:31px;padding:0;border-radius:99px;border:1px solid rgba(255,255,255,.18);
  background:rgba(20,23,26,.78);color:#eef1f4;cursor:pointer}
.ctl-close:focus-visible,.ctl-fs:focus-visible{outline:2px solid #3088ff;outline-offset:2px}
.ctl-actions--auto{opacity:0;pointer-events:none;transition:opacity .2s}
.ctl-actions--auto.is-shown,.ctl-actions--auto:focus-within{opacity:1;pointer-events:auto}
.vision-start-overlay .vision-start-overlay__alt{border:1px solid rgba(255,255,255,.24);background:rgba(16,19,22,.72);color:#eef1f4;
  font-weight:700;box-shadow:none}
.vision-start-overlay .vision-start-overlay__alt:hover{background:rgba(40,45,50,.86)}
.vision-start-overlay .vision-start-overlay__alt:focus-visible{outline:2px solid #eef1f4;outline-offset:2px}
/* a phone's 16:9 slot is 220 px high: all the buttons still fit */
.ctl-content,.vision-start-overlay{container-type:size}
@container (max-height:240px){.vision-start-overlay__alt{margin-top:-6px}}
@container (max-height:359px){.ctl-panel{gap:8px;padding:10px 16px}.ctl-panel__desc,.ctl-panel__message:empty{display:none}}
`;

const contentSingletons = new WeakMap();
const scriptLoads = new Map();
let modelsLoad = null;
let pendingAutoStart = null;   // the mode to start when the content next activates (TRAVERSE_LIVE_MODES)
const normalizeMode = (mode) => (TRAVERSE_LIVE_MODES.includes(mode) ? mode : "3d");

function uiText(target, key, fallback) {
  try {
    const value = target.getUIText?.(key, fallback);
    if (typeof value === "string" && value) return value;
  } catch (_) {}
  const lang = String(target.document?.documentElement?.lang || "en").toLowerCase().split(/[-_]/)[0];
  const table = target.CarrotTranslations?.strings?.[lang] || {};
  return typeof table[key] === "string" && table[key] ? table[key] : fallback;
}

function injectStyle(doc) {
  if (!doc || doc.getElementById(STYLE_ID)) return;
  const style = doc.createElement("style");
  style.id = STYLE_ID;
  style.textContent = CSS;
  (doc.head || doc.documentElement).appendChild(style);
}

function loadScript(doc, src) {
  if (scriptLoads.has(src)) return scriptLoads.get(src);
  const promise = new Promise((resolve, reject) => {
    const script = doc.createElement("script");
    script.src = src;
    script.async = true;
    script.onload = () => resolve(true);
    script.onerror = () => {
      scriptLoads.delete(src);
      script.remove();
      reject(new Error(`load failed: ${src}`));
    };
    (doc.head || doc.documentElement).appendChild(script);
  });
  scriptLoads.set(src, promise);
  return promise;
}

function resolveBundleUrl(target, id, fallback) {
  try {
    const url = target.CarrotAssetUrl?.resolve?.(id);
    if (url) return String(url);
  } catch (_) {}
  return fallback;
}

export function resolveTraverseLiveBundleUrl(target = globalThis) {
  return resolveBundleUrl(target, TRAVERSE_LIVE_BUNDLE_ID, "/js/generated/traverse-live.js");
}

export function resolveTraversePrettyBundleUrl(target = globalThis) {
  return resolveBundleUrl(target, TRAVERSE_PRETTY_BUNDLE_ID, "/js/generated/traverse-pretty.js");
}

async function loadModels(target) {
  if (!modelsLoad) {
    modelsLoad = target.fetch(TRAVERSE_LIVE_MODELS_URL)
      .then((response) => {
        if (!response.ok) throw new Error(`models ${response.status}`);
        return response.json();
      })
      .catch((error) => {
        modelsLoad = null;
        throw error;
      });
  }
  return modelsLoad;
}

export async function loadTraverseLiveRuntime(target = globalThis) {
  const doc = target.document;
  const loads = [];
  if (!target.CarrotRawCapnp) loads.push(loadScript(doc, TRAVERSE_LIVE_DECODER_URL));
  if (!target.CarrotTraverseLive) loads.push(loadScript(doc, resolveTraverseLiveBundleUrl(target)));
  const [models] = await Promise.all([loadModels(target), ...loads]);
  if (!target.CarrotTraverseLive?.createView || !target.CarrotRawCapnp) throw new Error("Traverse Live runtime is unavailable");
  return { runtime: target.CarrotTraverseLive, models };
}

export async function loadTraversePrettyRuntime(target = globalThis) {
  const doc = target.document;
  const loads = [];
  if (!target.CarrotRawCapnp) loads.push(loadScript(doc, TRAVERSE_LIVE_DECODER_URL));
  if (!target.CarrotTraversePretty) loads.push(loadScript(doc, resolveTraversePrettyBundleUrl(target)));
  await Promise.all(loads);
  if (!target.CarrotTraversePretty?.createView || !target.CarrotRawCapnp) throw new Error("pretty mode runtime is unavailable");
  return { runtime: target.CarrotTraversePretty, models: null };
}

/** HLV mode's 3D road (js/generated/traverse-ffsd3d.js, three.js), or null: it then draws the road flat. */
export async function loadFfsdRoad3d(target = globalThis) {
  try {
    if (!target.CarrotTraverseFfsd3d) await loadScript(target.document, resolveBundleUrl(target, TRAVERSE_FFSD3D_BUNDLE_ID, "/js/generated/traverse-ffsd3d.js"));
    return target.CarrotTraverseFfsd3d?.createRoad || null;
  } catch (error) {
    target.console?.warn?.("[traverse live] HLV mode without its 3D road", error);
    return null;
  }
}

// The workspace shows the 3D view where Carrot Vision was, and back again.
function workspaceRuntime(target) {
  return target.DriveWorkspaceRuntime || null;
}

export function requestTraverseLiveInPlaceOfVision(target = globalThis, mode = "3d") {
  const runtime = workspaceRuntime(target);
  const existing = contentSingletons.get(target);
  if (existing && runtime?.slotForContent?.(TRAVERSE_LIVE_CONTENT_ID)) {
    existing.requestStart(normalizeMode(mode));
    return true;
  }
  pendingAutoStart = normalizeMode(mode);
  if (!runtime?.replaceContent?.("vision", TRAVERSE_LIVE_CONTENT_ID)) {
    pendingAutoStart = null;
    return false;
  }
  return true;
}

export function createTraverseLiveContent(options = {}) {
  const target = options.target || globalThis;
  const driveContentApi = options.driveContentApi || target.DriveContent;
  const doc = target.document;
  if (typeof driveContentApi?.create !== "function" || !doc) return null;
  injectStyle(doc);

  const root = doc.createElement("div");
  root.className = "ctl-content";
  root.dataset.driveContent = TRAVERSE_LIVE_CONTENT_ID;
  const host = doc.createElement("div");
  host.className = "ctl-host";
  const panel = doc.createElement("div");
  panel.className = "ctl-panel";
  const title = doc.createElement("div");
  title.className = "ctl-panel__title";
  title.textContent = "3D View";
  const desc = doc.createElement("div");
  desc.className = "ctl-panel__desc";
  const startButtons = MODE_BUTTONS.map(({ mode: own }) => {
    const button = doc.createElement("button");
    button.type = "button";
    button.className = own === "3d" ? "btn btn--filled" : "btn ctl-panel__alt";
    return button;
  });
  const message = doc.createElement("div");
  message.className = "ctl-panel__message";
  message.setAttribute("aria-live", "polite");
  panel.append(title, desc, ...startButtons, message);
  const closeButton = doc.createElement("button");
  closeButton.type = "button";
  closeButton.className = "ctl-close";
  // fills the screen with this slot (core/fullscreen.js handles every data-drive-fullscreen button)
  const fullscreenButton = doc.createElement("button");
  fullscreenButton.type = "button";
  fullscreenButton.className = "ctl-fs";
  fullscreenButton.setAttribute(DRIVE_FULLSCREEN_ATTR, "");
  const actions = doc.createElement("div");
  actions.className = "ctl-actions";
  actions.hidden = true;
  actions.append(fullscreenButton, closeButton);
  root.append(host, panel, actions);
  // pretty and HLV mode draw their clock in the top-right corner: the buttons there show for a few seconds after a tap
  let actionsTimer = 0;
  root.addEventListener("pointerdown", () => {
    if (!actions.classList.contains("ctl-actions--auto")) return;
    actions.classList.add("is-shown");
    if (actionsTimer) (target.clearTimeout || clearTimeout)(actionsTimer);
    actionsTimer = (target.setTimeout || setTimeout)(() => { actionsTimer = 0; actions.classList.remove("is-shown"); }, 3500);
  }, true);

  /** How much of the view's top right corner the buttons take now, in px from its right edge: HLV mode moves its clock out of their way. */
  const buttonsTake = () => {
    if (actions.hidden || !(actions.classList.contains("is-shown") || actions.contains?.(doc.activeElement))) return 0;
    return Math.max(0, host.getBoundingClientRect().right - actions.getBoundingClientRect().left);
  };

  let active = false;
  let mode = "3d";
  let loading = false;
  let error = "";
  let view = null;
  let startToken = 0;
  let mountedHost = null;
  const blocked = Boolean(target.__CARROT_BOOTSTRAP__?.remoteAccess);   // js/pages/remote_mode.js

  function render() {
    title.textContent = uiText(target, "traverse_live_title", "3D View");
    desc.textContent = uiText(target, "traverse_live_desc",
      "Road, lanes and nearby cars in 3D. This device draws it; the comma only sends data.");
    MODE_BUTTONS.forEach(({ mode: own, label }, i) => {
      startButtons[i].textContent = loading && mode === own
        ? uiText(target, "traverse_live_loading", "Loading…")
        : `▶ ${uiText(target, ...label)}`;
      startButtons[i].disabled = loading;
      startButtons[i].hidden = blocked;
    });
    message.textContent = blocked
      ? uiText(target, "remote_access_drive_views", "Not shown over remote access. Open this page on the comma's own network.")
      : error;
    closeButton.textContent = uiText(target, "traverse_live_close", "Close");
    panel.hidden = Boolean(view);
    actions.hidden = !view;
    actions.classList.toggle("ctl-actions--auto", Boolean(view) && mode !== "3d");
    syncDriveFullscreenButtons(target);
  }

  async function start(nextMode = mode) {
    nextMode = normalizeMode(nextMode);
    if (view && nextMode !== mode) stop();
    if (blocked || view || loading) return false;
    mode = nextMode;
    const token = ++startToken;
    loading = true;
    error = "";
    render();
    let mine = null;
    try {
      const [{ runtime, models }, createRoad] = await Promise.all([mode === "3d" ? loadTraverseLiveRuntime(target) : loadTraversePrettyRuntime(target),
        mode === "ffsd" ? loadFfsdRoad3d(target) : null]);
      if (token !== startToken || !active) return false;
      // Same origin by default; CarrotTraverseLiveSocketBase (e.g. "ws://127.0.0.1:8790") is for a local preview / mock comma.
      const socketBase = typeof target.CarrotTraverseLiveSocketBase === "string" ? target.CarrotTraverseLiveSocketBase : undefined;
      // pretty and HLV mode's clock sits in the top-right corner; the buttons there show only after a tap (ctl-actions--auto)
      view = mine = runtime.createView({ mode, root: host, models, target, socketBase, insetTopRight: 0, createRoad, buttonsTake });
      view.start();
      return true;
    } catch (caught) {
      try { mine?.destroy(); } catch (_) { /* as much of it as there was */ }       // half a view would hide the start buttons and go on receiving
      if (token !== startToken) return false;      // called off long ago: what is on the screen, or being loaded, is another one's
      view = null;
      error = uiText(target, ...MODE_BUTTONS.find((one) => one.mode === mode).failed);
      target.console?.warn?.("[traverse live] start failed", caught);
      return false;
    } finally {
      if (token === startToken) loading = false;
      render();
    }
  }

  function stop() {
    startToken += 1;
    loading = false;
    for (const one of Object.values(taps)) one.cancel();
    const slot = driveSlotFor(root);
    if (slot) exitSlotFullscreen(slot, target);
    if (view) {
      try { view.destroy(); } catch (caught) { target.console?.warn?.("[traverse live] stop failed", caught); }
      view = null;
    }
    render();
  }

  function requestStart(nextMode = "3d") {
    if (active) return start(nextMode);
    pendingAutoStart = normalizeMode(nextMode);
    return false;
  }

  // Starting fills the screen at once (inside the tap, where the browser allows fullscreen).
  const fullscreenSlot = () => {
    const slot = driveSlotFor(root);
    if (slot) Promise.resolve(enterSlotFullscreen(slot, target)).finally(() => syncDriveFullscreenButtons(target));
  };
  MODE_BUTTONS.forEach(({ mode: own }, i) => startButtons[i].addEventListener("click", () => { fullscreenSlot(); start(own); }));

  // A tap on the running view switches between fullscreen and the slot. The 3D view keeps its double tap (camera
  // reset), drag (look around) and pinch (zoom); capture-phase listeners see taps before the view stops them.
  const toggleTap = () => {
    const slot = driveSlotFor(root);
    if (view && slot) Promise.resolve(toggleSlotFullscreen(slot, target)).finally(() => syncDriveFullscreenButtons(target));
  };
  // HLV mode's 3D road is handled by fingers too (view.handled)
  const taps = { "3d": createTapDetector({ onTap: toggleTap, waitForDoubleMs: 330 }), hand: createTapDetector({ onTap: toggleTap, waitForDoubleMs: 330, slopPx: 8 }), flat: createTapDetector({ onTap: toggleTap }) };
  const tapFor = () => taps[mode] || (view?.handled?.() ? taps.hand : taps.flat);
  const onTapDown = (e) => { if (view) tapFor().down(e); };
  const onTapMove = (e) => tapFor().move(e);
  const onTapUp = (e) => tapFor().up(e);
  host.addEventListener("pointerdown", onTapDown, true);
  host.addEventListener("pointermove", onTapMove, true);
  host.addEventListener("pointerup", onTapUp, true);
  host.addEventListener("pointercancel", onTapUp, true);
  closeButton.addEventListener("click", () => {
    stop();
    // Opened from the vision start screen: give the slot back to Carrot Vision.
    const runtime = workspaceRuntime(target);
    if (runtime?.contentReplacement?.()?.to === TRAVERSE_LIVE_CONTENT_ID) runtime.restoreContent?.();
  });
  target.addEventListener?.("carrot:languagechange", render);
  render();

  const content = driveContentApi.create(TRAVERSE_LIVE_CONTENT_ID, {
    mount(nextHost) {
      if (!nextHost || typeof nextHost.appendChild !== "function") {
        throw new TypeError("Traverse Live content requires a slot host");
      }
      if (root.parentNode !== nextHost) nextHost.appendChild(root);
      mountedHost = nextHost;
    },
    activate() {
      active = true;
      if (pendingAutoStart) {
        const nextMode = pendingAutoStart;
        pendingAutoStart = null;
        start(nextMode);
      }
      return true;
    },
    deactivate() {
      active = false;
      // Off screen: close the socket so the comma stops streaming for this view.
      stop();
      return true;
    },
    resize() {
      view?.resize?.();
      return Boolean(view);
    },
    status() {
      return {
        mountedHostId: String(mountedHost?.id || ""),
        mode,
        loading,
        error,
        view: view?.status?.() || null,
      };
    },
    destroy() {
      stop();
      target.removeEventListener?.("carrot:languagechange", render);
      root.remove();
      mountedHost = null;
      if (contentSingletons.get(target)?.content === content) contentSingletons.delete(target);
    },
  });
  if (!content) return null;
  contentSingletons.set(target, { content, requestStart });
  return content;
}

export function getOrCreateTraverseLiveContent(options = {}) {
  const target = options.target || globalThis;
  const existing = contentSingletons.get(target);
  if (existing) return existing.content;
  return createTraverseLiveContent({ ...options, target });
}

export function createTraverseLiveContentFactory(defaultOptions = {}) {
  return function traverseLiveContentFactory(context = {}) {
    const target = defaultOptions.target || globalThis;
    return getOrCreateTraverseLiveContent({ ...defaultOptions, target, context });
  };
}

export function installTraverseLiveContentGlobal(target = globalThis, content = null) {
  target.DriveContentTraverseLive = content;
  return content;
}

/* The "3D 뷰 시작" (3D View), "이쁘니 모드" (pretty mode) and "HLV 모드" (HLV mode) buttons under "Carrot Vision" on the drive
 * start screen. */
export function installTraverseLiveLauncher(target = globalThis) {
  const doc = target.document;
  if (!doc || target.__carrotTraverseLiveLauncher) return false;
  target.__carrotTraverseLiveLauncher = true;
  injectStyle(doc);
  const label = () => {
    for (const { id, label: words } of MODE_BUTTONS) {
      const button = doc.getElementById(id);
      if (button) button.textContent = `▶ ${uiText(target, ...words)}`;
    }
  };
  doc.addEventListener("click", (event) => {
    const chosen = MODE_BUTTONS.find(({ id }) => event.target?.closest?.(`#${id}`));
    if (!chosen) return;
    const button = event.target.closest(`#${chosen.id}`);
    event.preventDefault();
    // fill the screen with the slot the view is about to take (inside the tap, where fullscreen is allowed)
    const slot = driveSlotFor(button);
    if (slot) Promise.resolve(enterSlotFullscreen(slot, target)).finally(() => syncDriveFullscreenButtons(target));
    requestTraverseLiveInPlaceOfVision(target, chosen.mode);
  });
  target.addEventListener?.("carrot:languagechange", label);
  if (doc.readyState === "loading") doc.addEventListener("DOMContentLoaded", label, { once: true });
  else label();
  return true;
}
