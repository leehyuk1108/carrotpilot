"use strict";

/* An open page after an update. The comma restarts with the new version, and a page that was already open would go on
   running its old code: old words, and features that are missing or that no longer fit the server. Every answer of the
   API names the version that runs (server/services/server_version.py), and some page asks every two seconds while it is
   visible. When that is not the version this page came from, the page opens again where it was.

   It never does so while somebody would lose something: something was just sent (several values are written one after
   another), a dialog, the remote or the first guide is open, something was typed or picked but not sent yet, the terminal
   or full screen is used, or this browser plays the alert sounds (after a reload it may not make a sound before the first
   tap). The next answer after that does it. It only happens right after an answer, so the server is there. */
(function initAppVersion(target) {
  const STORAGE_KEY = "hl_app_version_reopened";
  const PAGES = ["carrot", "setting", "car", "tools", "logs"];
  const SENT_MS = 5000;
  const TOUCHED_MS = 5 * 60 * 1000;
  const TRIES = 3;
  const TRIES_MS = 10 * 60 * 1000;
  const own = String(target.__CARROT_BOOTSTRAP__?.serverVersion || "");
  let reopening = false;
  let sending = 0;
  let sentAt = -Infinity;
  let presses = 0;
  let pressedAt = -Infinity;
  const touched = new Map();  // Fields that somebody typed in or chose from, and when

  function read() {
    try { return JSON.parse(target.sessionStorage.getItem(STORAGE_KEY)) || {}; } catch (_) { return {}; }
  }

  function write(value) {
    try {
      target.sessionStorage.setItem(STORAGE_KEY, JSON.stringify(value));
      return true;
    } catch (_) {
      return false;
    }
  }

  function shown(element) {
    return element.getClientRects().length > 0 && getComputedStyle(element).visibility !== "hidden";
  }

  function holdsText(field) {
    const text = field.tagName === "TEXTAREA" || (field.tagName === "INPUT" && !/^(?:button|checkbox|radio|range|submit|reset|file|color|image)$/.test(field.type));
    return text && Boolean(field.value);
  }

  // Text, or a choice that waits for its button, for a few minutes after the last touch. Also when the focus went on to the
  // next box. Whether it was sent since then cannot be seen here, so what stays on the screen only delays.
  function unsent() {
    for (const [field, at] of touched) {
      if (!field.isConnected || performance.now() - at > TOUCHED_MS) touched.delete(field);
      else if (shown(field) && (field.tagName === "SELECT" || field.isContentEditable || holdsText(field))) return true;
    }
    return false;
  }

  document.addEventListener("input", (event) => {
    for (const field of touched.keys()) if (!field.isConnected) touched.delete(field);
    if (event.target?.tagName) touched.set(event.target, performance.now());
  }, true);
  for (const name of ["pointerdown", "keydown", "click"]) {  // A click can also come alone, or long after the finger went down.
    document.addEventListener(name, () => { presses += 1; pressedAt = performance.now(); }, true);
  }

  // While a request runs that changes something, until its whole answer was read, and a moment longer, for the next one of
  // the row. Several can run at once.
  async function sent(request) {
    sending += 1;
    try {
      return await request;
    } finally {
      sending -= 1;
      sentAt = performance.now();
    }
  }

  // Some panels call fetch themselves. Only what follows a tap counts: the drive page sends something again and again.
  const send = target.fetch?.bind(target);
  if (send) {
    target.fetch = (url, options) => {
      const request = send(url, options);
      if (!/^(?:GET|HEAD)$/i.test(options?.method || url?.method || "GET") && performance.now() - pressedAt < SENT_MS) {
        sent(request.then((response) => response.clone().text())).catch(() => {});
      }
      return request;
    };
  }

  function dialogOpen() {
    if (document.body.classList.contains("dialog-open")) return true;
    return [...document.querySelectorAll('dialog[open], [role="dialog"], .intro-pane, .training-guide-modal, .dashcam-player-overlay.is-open')].some(shown);
  }

  function busy() {
    if (sending || performance.now() - sentAt < SENT_MS) return true;
    if (CURRENT_PAGE === "terminal" || unsent()) return true;
    if (document.fullscreenElement || document.webkitFullscreenElement || document.documentElement.classList.contains("has-drive-slot-fullscreen")) return true;
    return Boolean(target.CarrotWebSound?.isEnabled?.()) || dialogOpen();
  }

  // Where somebody is inside a page, as the history of the browser has it. The wide settings show two columns and write
  // only a part of that there.
  function view(page) {
    const state = target.history?.state?.page === page ? target.history.state : null;
    if (page !== "setting" || !shouldUseSettingSplitLayout(page)) return state;
    if (CURRENT_SETTING_TAB === "device") return { page, tab: "device", screen: "items", deviceGroup: CURRENT_DEVICE_GROUP };
    return { page, screen: CURRENT_SETTING_DETAIL ? "detail" : "items", group: CURRENT_GROUP, settingName: CURRENT_SETTING_DETAIL,
      inlineSearchQuery: state?.inlineSearchQuery };
  }

  function heard(version) {
    if (reopening || !own || !version) return;
    if (version === own) {  // Page and server fit: the same version can come once more as a new update.
      if (!settled) write({ tries: read().tries });
      settled = true;
      return;
    }
    if (busy()) return;
    // Once for each version: when the page that comes then is an old one again, it was kept somewhere on the way. And only
    // a few times in ten minutes, whatever the answers say.
    const { version: tried, tries: before } = read();
    const tries = (Array.isArray(before) ? before : []).filter((at) => Math.abs(Date.now() - at) < TRIES_MS);
    if (tried === version || tries.length >= TRIES) return;
    // Without this note it could go round in circles, so then the page stays.
    const page = CURRENT_PAGE === "branch" ? "tools" : CURRENT_PAGE;
    if (!write({ version, tries: [...tries, Date.now()], page, view: view(page), told: false })) return;
    reopening = true;
    target.location.reload();
  }

  const note = read();
  const reopened = Boolean(own) && note.version === own && note.told === false;
  let settled = false;
  if (reopened) write({ version: own, tries: note.tries });

  // The menu inside the settings or the car list, the way the back button of the browser returns to it. The start page is
  // there by then, after the first guide when that comes first. Not when somebody does something meanwhile.
  async function restore() {
    const back = reopened ? note.view : null;
    if (!["setting", "car"].includes(back?.page) || back.page !== CURRENT_PAGE) return;
    const before = presses;
    const late = () => presses !== before || back.page !== CURRENT_PAGE || dialogOpen();
    try {
      // The words of the page are written at its "load", over the title of the menu too.
      if (document.readyState !== "complete") await new Promise((resolve) => target.addEventListener("load", () => setTimeout(resolve), { once: true }));
      if (late()) return;  // This draws the settings again, over what somebody has just typed there.
      if (CURRENT_PAGE === "setting") await loadSettings();
      if (late()) return;
      target.history.replaceState(back, "");
      target.dispatchEvent(new PopStateEvent("popstate", { state: back }));
    } catch (error) {
      console.warn("[version] the menu could not be opened again", error);
    }
  }

  if (reopened) {
    target.addEventListener("load", () => {
      if (typeof showAppToast === "function") showAppToast(getUIText("app_updated", "Updated. This page was opened again."), { tone: "success", duration: 6000 });
    }, { once: true });
  }

  target.CarrotAppVersion = Object.freeze({
    heard,
    sent,
    // Where the page was before it opened itself again, instead of the start page.
    page: () => (reopened && PAGES.includes(note.page) ? note.page : ""),
    restore,
  });
})(window);
