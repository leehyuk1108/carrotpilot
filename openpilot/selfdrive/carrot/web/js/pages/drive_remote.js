"use strict";

/* Drive-screen remote window (#driveRemote), opened by the remote button at the top of the stage control stack.
   - The car's driving state from the drive screen's live stream (carrot:drivestatechange, the live state provider's
     snapshot; a "drive_remote" data lease keeps it flowing while the window is open, Carrot Vision started or not):
     speed, gear, what openpilot controls, set and road speed limits, the lane-change phase, the
     turn signals (the car's own and the ones the OBD dongle flashes), the blind-spot monitors, the 12 V battery and the
     OBD dongle link (carrot:obdstatus from js/pages/obd_lamps.js). Redrawn at most every RENDER_MS, and only while open.
   - The car-control buttons live inside it; js/pages/obd_lamps.js drives them. The cruise set-speed buttons (-5/+5) are
     always there, with the set speed between them; this window marks their group "on"/"off" from the live state. The
     OBD dongle ones (lane change, hazards, high beam, reverse high beam) show while their settings are on; the window
     says so when all of those are off.
   Live drive only: CSS hides the button and the window in replay. Leaving the drive page closes the window; a hidden
   browser tab drops the lease until it shows again. */
(function () {
  const RENDER_MS = 200;
  const STALE_MS = 3000;     // no live frame for this long: the values are shown as stopped
  const OBD_FRESH_MS = 8000; // the dongle status is polled every 3 s (15 s while its buttons are hidden)

  const T = (key, fallback) => (typeof getUIText === "function" ? getUIText(key, fallback) : fallback);
  const num = (v) => {
    const n = Number(v);
    return Number.isFinite(n) ? n : null;
  };
  const GEARS = { park: "P", reverse: "R", neutral: "N", drive: "D", sport: "D", eco: "D", low: "L", manumatic: "M", brake: "B" };

  function side(dir) {
    return dir === "left" ? T("drive_remote_left", "Left") : T("drive_remote_right", "Right");
  }

  function fill(text, sideName) {
    return String(text).replace("{side}", sideName);
  }

  /* Milliseconds since the newest selfdriveState-carrying update (the service's own receipt, else the live runtime
     poll that carries it), on the provider clock; null when unknown. */
  function serviceAge(snap, clock, service) {
    const rec = (snap && snap.receivedAtMonotonic) || {};
    const at = Number.isFinite(rec[service]) ? rec[service] : (Number.isFinite(rec.liveRuntime) ? rec.liveRuntime : null);
    return at === null || clock === null || !Number.isFinite(clock) ? null : Math.max(0, clock - at);
  }

  /* openpilot engaged, for the set-speed buttons: "on"/"off" from a selfdriveState no older than STALE_MS, "" when
     there is none (a tap then goes to the car, which takes it only while engaged). Only selfdriveState counts: the
     compact stream's controlsState.enabled is a placeholder. */
  function engagedState(snap, sdMs) {
    const sd = snap && snap.hudState && snap.hudState.selfdriveState;
    if (!sd || typeof sd.enabled !== "boolean" || typeof sdMs !== "number" || !(sdMs <= STALE_MS)) return "";
    return sd.enabled ? "on" : "off";
  }

  /* What the window shows for one live snapshot, the latest OBD status and their ages. Pure, for the tests. */
  function describe(snap, obd, ages = {}) {
    const hud = (snap && snap.hudState) || {};
    const ov = (snap && snap.overlayState) || {};
    const cs = hud.carState || {};
    const sd = hud.selfdriveState || {};
    const ctl = hud.controlsState || {};
    const cc = ov.carControl || hud.carControl || {};
    const lp = ov.lateralPlan || null;
    const cm = hud.carrotMan || {};
    const ps = hud.peripheralState || {};
    const stale = !snap || ages.dataMs === null || (ages.dataMs ?? 0) > STALE_MS;
    const out = {};

    const vc = num(cs.vEgoCluster);
    const v = vc !== null && vc > 0 ? vc : num(cs.vEgo);
    out.speed = v === null ? "--" : String(Math.round(Math.max(0, v * 3.6)));
    out.gear = GEARS[String(cs.gearShifter || "").toLowerCase()] || "-";

    // what openpilot does and the set speed follow the engagement the set-speed buttons go by (a current
    // selfdriveState), so the window never shows "Off" while a tap would still go to the car
    const engaged = stale ? "" : engagedState(snap, ages.sdMs);
    const enabled = engaged === "on";
    if (!engaged) out.op = ["-", ""];
    else if (!enabled) out.op = [T("drive_remote_op_off", "Off"), "off"];
    else if (cc.latActive && cc.longActive) out.op = [T("drive_remote_op_both", "Steering + speed"), "on"];
    else if (cc.latActive) out.op = [T("drive_remote_op_lat", "Steering only"), "on"];
    else if (cc.longActive) out.op = [T("drive_remote_op_long", "Speed only"), "on"];
    else out.op = [T("drive_remote_op_standby", "On, standing by"), "warn"];

    const cruise = num(ctl.vCruiseCluster) || num(cs.vCruiseCluster);
    out.set = cruise && cruise > 0 && cruise < 250 && enabled ? `${Math.round(cruise)} km/h` : "-";
    // the set-speed buttons' look (js/pages/obd_lamps.js decides a tap on engagement() at that moment)
    out.cruiseState = engaged;
    out.cruiseSet = cruise && cruise > 0 && cruise < 250 && enabled ? String(Math.round(cruise)) : "-";
    const limit = num(cm.nRoadLimitSpeed);
    out.limit = limit && limit > 0 && limit < 250 ? `${Math.round(limit)} km/h` : "-";

    const lcs = lp ? num(lp.laneChangeState) : null;
    const lcd = lp ? num(lp.laneChangeDirection) : null;
    const lcSide = lcd === 1 ? "left" : lcd === 2 ? "right" : null;
    if (lcs === null) out.lane = ["-", ""];
    else if (lcs === 0 || !lcSide) out.lane = [T("drive_remote_none", "None"), "off"];
    else if (lcs === 1) out.lane = [fill(T("drive_remote_lane_wait", "Waiting, {side}"), side(lcSide)), "warn"];
    else if (lcs === 2) out.lane = [fill(T("drive_remote_lane_cross", "Moving {side}"), side(lcSide)), "on"];
    else out.lane = [fill(T("drive_remote_lane_finish", "Finishing, {side}"), side(lcSide)), "on"];

    const obdFresh = obd && (ages.obdMs ?? 0) <= OBD_FRESH_MS ? obd : null;
    // the side the dongle flashes, once the car's body computer answered it (a refused flash lights nothing)
    const obdTurn = obdFresh && ["left", "right", "hazard"].includes(obdFresh.turn) && obdFresh.ack === obdFresh.turn
      ? obdFresh.turn : null;
    const lb = !!cs.leftBlinker;
    const rb = !!cs.rightBlinker;
    if ((lb && rb) || obdTurn === "hazard") out.blinker = [T("drive_remote_hazard", "Hazards"), "alert"];
    else if (lb || rb) out.blinker = [side(lb ? "left" : "right"), "warn"];
    else if (obdTurn) out.blinker = [fill(T("drive_remote_blinker_comma", "{side} (comma)"), side(obdTurn)), "warn"];
    else if (cs.leftBlinker === undefined && !obdFresh) out.blinker = ["-", ""];
    else out.blinker = [T("drive_remote_off", "Off"), "off"];

    if (cs.leftBlindspot === undefined && cs.rightBlindspot === undefined) out.bsd = ["-", ""];
    else if (cs.leftBlindspot && cs.rightBlindspot) out.bsd = [T("drive_remote_bsd_both", "Both sides"), "alert"];
    else if (cs.leftBlindspot || cs.rightBlindspot) {
      out.bsd = [fill(T("drive_remote_bsd_side", "Car on the {side}"), side(cs.leftBlindspot ? "left" : "right")), "alert"];
    } else out.bsd = [T("drive_remote_none", "None"), "off"];

    const mv = num(ps.voltage);
    out.volt = mv && mv > 0 ? `${(mv / 1000).toFixed(1)} V` : "-";

    if (!obdFresh) out.dongle = ["-", ""];
    else if (obdFresh.connected) out.dongle = [T("drive_remote_connected", "Connected"), "on"];
    else out.dongle = [T("drive_remote_not_connected", "Not connected"), "off"];

    const alert = [sd.alertText1, sd.alertText2].map((t) => String(t || "").trim()).filter(Boolean).join(" · ");
    out.alert = stale ? "" : alert;

    const link = snap ? String(snap.connectionState || "idle") : "idle";
    if (snap && stale && ages.dataMs !== null && link !== "connecting") {
      out.link = ["disconnected", T("drive_remote_link_stopped", "Updates stopped")];
    }
    else if (link === "connected") out.link = ["connected", T("drive_remote_link_live", "Live")];
    else if (link === "connecting") out.link = ["connecting", T("drive_remote_link_connecting", "Connecting")];
    else if (link === "disconnected") out.link = ["disconnected", T("drive_remote_link_lost", "Disconnected")];
    else out.link = ["idle", T("drive_remote_link_idle", "Waiting for the car")];
    if (stale) {   // nothing old shown as now: what openpilot does, the lane change, the lamps and the blind spots too
      out.speed = "--";
      out.gear = "-";
      for (const k of ["op", "set", "cruiseSet", "limit", "lane", "blinker", "bsd"]) {
        if (Array.isArray(out[k])) out[k] = ["-", ""];
        else if (k in out) out[k] = "-";
      }
    }
    return out;
  }

  window.CarrotDriveRemote = { describe, engagedState, serviceAge };

  const btn = document.getElementById("btnDriveRemote");
  const panel = document.getElementById("driveRemote");
  if (!btn || !panel) return;
  const $ = (id) => document.getElementById(id);
  const el = {
    speed: $("driveRemoteSpeed"), gear: $("driveRemoteGear"), op: $("driveRemoteOp"), set: $("driveRemoteSet"),
    limit: $("driveRemoteLimit"), lane: $("driveRemoteLane"), blinker: $("driveRemoteBlinker"), bsd: $("driveRemoteBsd"),
    volt: $("driveRemoteVolt"), dongle: $("driveRemoteDongle"), alert: $("driveRemoteAlert"), link: $("driveRemoteLink"),
    close: $("driveRemoteClose"), title: $("driveRemoteTitle"), cruise: $("driveRemoteCruise"),
    cruiseSet: $("driveRemoteCruiseSet"),
  };
  const LABELS = {
    op: ["drive_remote_op", "openpilot"], set: ["drive_remote_set", "Set speed"], limit: ["drive_remote_limit", "Speed limit"],
    lane: ["drive_remote_lane", "Lane change"], blinker: ["drive_remote_blinker", "Turn signals"],
    bsd: ["drive_remote_bsd", "Blind spot"], volt: ["drive_remote_volt", "Battery"], dongle: ["drive_remote_dongle", "OBD dongle"],
    turnGroup: ["drive_remote_turn_group", "Lane change · hazards"], beamGroup: ["drive_remote_beam_group", "High beam"],
    reverseGroup: ["drive_remote_reverse_group", "Reverse high beam"],
    cruiseGroup: ["drive_remote_cruise_group", "Cruise set speed (steps of 5)"],
    empty: ["drive_remote_empty",
      "The OBD dongle buttons (lane change, hazards, high beam) are all off. Turn them on in Settings › OBD & ESP32 board."],
  };
  let open = false;
  let latest = null;
  let obd = null;
  let obdAt = 0;
  let lastRender = -Infinity;
  let trailing = null;
  let ticker = null;
  let lease = null;

  function holdData(want) {
    if (want && !lease) {
      const activity = window.CarrotDriveDataActivity;
      try {
        lease = activity && typeof activity.acquire === "function"
          ? activity.acquire({ owner: "drive_remote", hud: true, overlay: true })
          : null;
      } catch (_) {
        lease = null;
      }
    } else if (!want && lease) {
      try { lease.release(); } catch (_) { /* already gone */ }
      lease = null;
    }
  }

  const now = () => (typeof performance !== "undefined" && performance.now ? performance.now() : Date.now());

  function label() {
    const text = T("drive_remote", "Remote");
    btn.setAttribute("aria-label", text);
    btn.title = text;
    if (el.title) el.title.textContent = text;
    if (el.close) {
      const close = T("drive_remote_close", "Close");
      el.close.setAttribute("aria-label", close);
      el.close.title = close;
    }
    for (const node of panel.querySelectorAll("[data-remote-label]")) {
      const entry = LABELS[node.dataset.remoteLabel];
      if (entry) node.textContent = T(entry[0], entry[1]);
    }
    if (open) render();
  }

  function snapshot() {
    if (latest) return latest;
    const provider = window.CarrotDriveLiveStateProvider;
    return provider && typeof provider.snapshot === "function" ? provider.snapshot() : null;
  }

  function providerClock() {
    const provider = window.CarrotDriveLiveStateProvider;
    return provider && typeof provider.nowMs === "function" ? provider.nowMs() : null;
  }

  // the set-speed buttons ask at the tap: the newest state received, not the last drawn one
  window.CarrotDriveRemote.engagement = () => {
    const snap = snapshot();
    return engagedState(snap, serviceAge(snap, providerClock(), "selfdriveState"));
  };

  /* Milliseconds since the newest service arrived (null: nothing yet). The snapshot's own time moves on activity
     changes too, so it cannot tell a live stream from a stopped one. */
  function dataAge(snap, clock) {
    const received = snap && snap.receivedAtMonotonic ? Object.values(snap.receivedAtMonotonic).filter(Number.isFinite) : [];
    if (!received.length) return null;
    return clock === null ? 0 : Math.max(0, clock - Math.max(...received));
  }

  function setFact(node, value) {
    if (!node) return;
    const [text, tone] = Array.isArray(value) ? value : [value, ""];
    if (node.textContent !== text) node.textContent = text;
    if (node.dataset.tone !== undefined || tone) node.dataset.tone = tone;
  }

  function render() {
    lastRender = now();
    const snap = snapshot();
    const clock = providerClock();
    const d = describe(snap, obd, { dataMs: dataAge(snap, clock), obdMs: now() - obdAt,
                                    sdMs: serviceAge(snap, clock, "selfdriveState") });
    setFact(el.speed, d.speed);
    setFact(el.gear, d.gear);
    if (el.gear) el.gear.dataset.gear = d.gear;
    for (const key of ["op", "set", "limit", "lane", "blinker", "bsd", "volt", "dongle", "cruiseSet"]) {
      setFact(el[key], d[key]);
    }
    if (el.cruise && el.cruise.dataset.state !== d.cruiseState) el.cruise.dataset.state = d.cruiseState;
    if (el.alert) {
      el.alert.hidden = !d.alert;
      if (el.alert.textContent !== d.alert) el.alert.textContent = d.alert;
    }
    if (el.link) {
      el.link.dataset.state = d.link[0];
      el.link.textContent = d.link[1];
    }
  }

  function scheduleRender() {
    if (!open) return;
    const wait = RENDER_MS - (now() - lastRender);
    if (wait <= 0) {
      render();
      return;
    }
    if (trailing === null) {
      trailing = setTimeout(() => {
        trailing = null;
        if (open) render();
      }, wait);
    }
  }

  function setOpen(want) {
    if (want === open) return;
    open = want;
    panel.hidden = !open;
    btn.classList.toggle("is-open", open);
    btn.setAttribute("aria-expanded", open ? "true" : "false");
    clearInterval(ticker);
    ticker = null;
    holdData(open && !document.hidden);
    if (open) {
      render();
      ticker = setInterval(render, 1000);   // keeps the "stopped" state honest when no frame comes in
      window.dispatchEvent(new CustomEvent("carrot:obdstatusrequest"));
    }
  }

  btn.addEventListener("click", () => setOpen(!open));
  if (el.close) el.close.addEventListener("click", () => setOpen(false));
  document.addEventListener("keydown", (event) => {
    if (open && event.key === "Escape") setOpen(false);
  });
  window.addEventListener("carrot:drivestatechange", (event) => {
    latest = event.detail || latest;
    scheduleRender();
  });
  window.addEventListener("carrot:obdstatus", (event) => {
    obd = event.detail || null;
    obdAt = now();
    scheduleRender();
  });
  window.addEventListener("carrot:languagechange", label);
  window.addEventListener("carrot:pagechange", (event) => {
    if (event.detail && event.detail.page !== "carrot") setOpen(false);
  });
  document.addEventListener("visibilitychange", () => {
    holdData(open && !document.hidden);
    if (open && !document.hidden) render();
  });
  label();
})();
