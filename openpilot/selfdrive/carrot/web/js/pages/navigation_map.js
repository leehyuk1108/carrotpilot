"use strict";

// What the navigation model gets, and the map it is drawn. Read only: the route comes from the phone.
(() => {
  const $ = (id) => document.getElementById(id);
  if (!$("pipelineStatus")) {
    // The main app has history-based settings routes, not /settings URLs.
    const target = new URLSearchParams(window.location.search).get("navigation_settings");
    if (target === "source") {
      let opened = false;
      const openSettings = () => {
        // Bootstrap can be deferred by the first-run intro. Its pagechange
        // event fires before the bootstrap flag is committed, hence the microtask.
        Promise.resolve().then(async () => {
          const names = ["loadSettings", "showPage", "switchSettingTab", "activateSettingGroup", "focusSettingItem", "findSettingItemByName"];
          if (opened || document.readyState === "loading" || window.__CARROT_WEB_HAS_BOOTSTRAPPED_PAGE !== true
              || !names.every((name) => typeof window[name] === "function")) return;
          opened = true;
          window.showPage("setting", false);
          await window.loadSettings();
          const group = window.findSettingItemByName("CarrotNaviSource")?.group;
          if (typeof group !== "string" || !group.trim()) {
            window.showAppToast?.("Navigation Input (CarrotNaviSource) is unavailable in the current settings.", { tone: "error" });
            return;
          }
          await window.switchSettingTab("carrot");
          await window.activateSettingGroup(group, false, { animateGroups: false, animateItems: false });
          window.focusSettingItem("CarrotNaviSource");
          history.replaceState({ page: "setting", screen: "items", group }, "", "/");
        }).catch(() => window.showAppToast?.("Could not open navigation settings.", { tone: "error" }));
      };
      window.addEventListener("DOMContentLoaded", openSettings);
      window.addEventListener("carrot:pagechange", openSettings);
      openSettings();
    }
    return;
  }

  let language = navigator.language || "en";
  try { language = localStorage.getItem("carrot_web_lang") || language; } catch (_) {}
  const ko = language.startsWith("ko");
  const tr = (k, e, z = e) => ko ? k : language.startsWith("zh") ? z : e;
  document.documentElement.lang = ko ? "ko" : "en";
  const labels = {
    title: tr("HL Pilot 내비게이션", "HL Pilot Navigation"),
    sourceLabel: tr("설정된 입력 소스", "Configured source"),
    sourceSettings: tr("입력 설정", "Source settings"),
    previewTitle: tr("지도 미리보기", "Map preview"), refresh: tr("상태 새로고침", "Refresh status"),
    previewNote: tr("지도 미리보기 · 모델 입력 상태는 별도 확인", "Map preview · Model input status checked separately"),
  };
  Object.entries(labels).forEach(([id, label]) => { $(id).textContent = label; });
  $("map").alt = tr("경로 지도 미리보기", "Route map preview");

  const unavailable = tr("내비 모델 입력 상태 미확인", "Navigation model input unverified");
  const checking = tr("내비 입력 상태 확인 중", "Checking navigation input");
  const checkingRoute = tr("확인 중", "Checking");
  const checkingMap = tr("지도 상태 확인 중", "Checking map status");
  const optionalInput = tr("카메라 추론과 별개의 선택적 내비 입력입니다.", "Camera inference is independent of this optional navigation input.");
  const inputReasons = new Map([
    ["ready", tr("N16 내비 입력 준비됨", "N16 navigation input ready")],
    ["model_status_missing", tr("모델 상태 없음", "Model status unavailable")],
    ["model_status_stale", tr("모델 상태 만료", "Model status expired")],
    ["model_status_unavailable", unavailable],
    ["model_inactive", tr("내비 모델 비활성", "Navigation model inactive")],
    ["unsupported_model", tr("현재 모델은 N16 내비 입력 미지원", "Current model does not support N16 navigation input")],
    ["route_unavailable", tr("전체 경로 없음", "Complete route unavailable")],
    ["route_changed", tr("경로 또는 입력 소스 변경됨", "Route or navigation source changed")],
    ["tbt_unavailable", tr("현재 경로 안내 없음", "Current turn guidance unavailable")],
    ["context_expired", tr("경로 안내 만료", "Route guidance expired")],
    ["map_not_yet_available", tr("모델 지도 입력 대기 중", "Waiting for model map input")],
    ["navigation_not_yet_available", tr("내비 입력 대기 중", "Waiting for navigation input")],
    ["navigation_unavailable", tr("내비 입력 없음", "Navigation input unavailable")],
    ["source_unavailable", tr("내비 입력 소스 미확인", "Navigation source unverified")],
    ["provenance_unverified", tr("현재 소스·경로 연결 미확인", "Current source and route unverified")],
  ]);
  const mapReasons = new Map([
    ["position", tr("현재 GPS 위치 없음", "Current GPS position unavailable")],
    ["route", tr("전체 경로 없음", "Complete route unavailable")],
    ["instruction", tr("현재 경로 안내 없음", "Current turn guidance unavailable")],
    ["route_position", tr("현재 위치와 경로 불일치", "Current position does not match the route")],
    ["context_changed", tr("경로 또는 입력 소스 변경됨", "Route or navigation source changed")],
    ["slow", tr("지도 생성 지연", "Map rendering delayed")],
    ["stale", tr("지도 미리보기 만료", "Map preview expired")],
    ["source_unavailable", tr("내비 입력 소스 미확인", "Navigation source unverified")],
    ["provenance_unverified", tr("현재 소스·경로 연결 미확인", "Current source and route unverified")],
    ["idle", tr("지도 생성 대기 중", "Waiting for map rendering")],
    ["waiting", tr("지도 생성 대기 중", "Waiting for map rendering")],
    ["offroad", tr("현재 지도 미리보기 없음", "Map preview currently unavailable")],
    ["tiles", tr("지도 데이터 없음", "Map data unavailable")],
  ]);
  // Answers that come and go between two messages of the phone or of the model. What is on the screen stays through
  // them for HOLD_MS, so that a map that works does not blink; every other answer is shown at once, above all that the
  // route is over or another one (routeOver), from whichever of the renderer and the model knows it first and with
  // whichever answer, the status or the map, it comes.
  const HOLD_MS = 3000;
  const ANSWER_MAX_MS = 2000;  // an answer that took longer says nothing about now
  const passingInput = new Set(["model_status_stale", "context_expired", "tbt_unavailable", "map_not_yet_available",
    "navigation_not_yet_available", "provenance_unverified"]);
  const passingMap = new Set(["position", "instruction", "route_position", "context_changed", "slow", "stale",
    "provenance_unverified", "idle", "waiting"]);
  const routeOver = new Map([["route_unavailable", "route"], ["route_changed", "context_changed"]]);
  let snapshot = null, alive = true, answered = false;
  // {source, key, at, why}: the last good answer, while it is on the screen, and what has been wrong since
  let shownInput = null, shownMap = null, shownRoute = null;
  let statusGeneration = 0, mapGeneration = 0;
  let statusController, mapController, imageUrl, refreshTimer, modelExpiryTimer, mapExpiryTimer, routeExpiryTimer;
  const requests = new Set();
  const sourceMatches = (configured, actual) => configured === "navdy" ? actual === "navdy"
    : configured === "network" && ["network-v1", "network-v2"].includes(actual);
  // Whose route an answer is about, "" while it does not say or it is not of the configured source.
  const identity = (configured, actual, route) => sourceMatches(configured, actual)
    && typeof route === "string" && /^[1-9][0-9]{0,19}$/.test(route) ? `${actual}/${route}` : "";

  const sourceName = (configured) => ({
    network: tr("네트워크", "Network", "网络"), navdy: tr("Navdy · 폰 블루투스", "Navdy · phone Bluetooth", "Navdy · 手机蓝牙"),
  })[configured] || tr("알 수 없음", "Unknown");

  const offline = tr("서비스에 연결할 수 없습니다. 잠시 후 다시 시도하세요.", "Service unavailable. Check the connection and try again.");

  async function request(path, controller, kind = "json") {
    requests.add(controller);
    const started = performance.now();
    const timeout = setTimeout(() => controller.abort(), 12000);
    try {
      const response = await fetch(`/api/navigation/${path}`, {
        cache: "no-store", credentials: "same-origin", redirect: "error", signal: controller.signal,
      });
      if (!response.ok) throw Object.assign(new Error("request failed"), { status: response.status });
      if (kind === "map") {
        const reason = response.headers.get("X-Nav-Map-Status");
        const type = response.headers.get("Content-Type") || "";
        const blob = response.status === 200 && reason === "ready" && type.split(";")[0] === "image/png"
          ? await response.blob() : null;
        const lifetime = Number(response.headers.get("X-Nav-Map-Valid-For-Ms"));
        return { reason, blob, configured: response.headers.get("X-Nav-Map-Input"),
          source: response.headers.get("X-Nav-Map-Source"), route: response.headers.get("X-Nav-Map-Route"),
          lifetime: Number.isFinite(lifetime) && lifetime > 0 && lifetime <= 2000 ? lifetime - (performance.now() - started) : 0 };
      }
      return await response.json();
    } finally {
      clearTimeout(timeout);
      requests.delete(controller);
    }
  }

  const held = (shown, source, key) => shown !== null && performance.now() - shown.at < HOLD_MS
    && source === shown.source && (!key || key === shown.key);

  function inputOver(message) {
    clearTimeout(modelExpiryTimer);
    shownInput = null;
    $("pipelineStatus").textContent = message;
    $("pipelineStatus").setAttribute("data-ready", "false");
  }

  function forgetRoute(message) {
    clearTimeout(routeExpiryTimer);
    shownRoute = null;
    $("sourceStatus").textContent = message;
  }

  const routeText = (verified) => `${snapshot.name} · ${verified
    ? tr("현재 경로 확인됨", "current route verified") : tr("실행 상태 미확인", "runtime unverified")}`;

  function renderRoute(verified) {
    if (verified) {
      clearTimeout(routeExpiryTimer);
      shownRoute = { source: snapshot.navigation_source, key: snapshot.key, at: performance.now() };
      const expired = routeText(false);
      routeExpiryTimer = setTimeout(() => forgetRoute(expired), HOLD_MS);
      $("sourceStatus").textContent = routeText(true);
    } else if (snapshot.over || !held(shownRoute, snapshot.navigation_source, snapshot.key)) {
      forgetRoute(routeText(false));
    }
  }

  function routeIsOver(reason) {
    waiting(mapReasons.get(routeOver.get(reason)));
    forgetRoute(routeText(false));
    if (shownInput) inputOver(inputReasons.get(reason));  // what is wrong with the model anyway stays
  }

  function renderSnapshot(value, elapsed) {
    const configured = value.navigation_source;
    const key = identity(configured, value.map_navigation_source, value.map_route_id);
    const modelKey = identity(configured, value.model_navigation_source, value.model_route_id);
    // The model may name the next route while the renderer says nothing. That verifies nothing, it only ends the old one.
    const named = identity(configured, value.model_named_source, value.model_named_route_id);
    const another = named !== "" && named !== key && [shownInput, shownMap, shownRoute].some((shown) => shown && shown.key !== named);
    snapshot = { navigation_source: configured, key,
      over: routeOver.get(value.pipeline_status) || (value.map_reason === "route" ? "route" : another ? "context_changed" : ""),
      name: sourceName(configured) };
    const modelVerified = value.model_provenance_verified === true && key !== "" && modelKey === key;
    const good = Math.min(ANSWER_MAX_MS, Number(value.map_provenance_valid_for_ms) || 0);  // it may run out on its way here
    renderRoute(!snapshot.over && key !== "" && elapsed < good && (value.map_provenance_verified === true || modelVerified));
    // The picture on the screen is of the route and source it was drawn for: the next one may be slow to come.
    if (shownMap && (snapshot.over || shownMap.source !== configured || (key && key !== shownMap.key))) {
      waiting(mapReasons.get(snapshot.over || "context_changed"));
    }
    // A ready PNG or model selection alone must never promote inference status.
    const lifetime = value.model_input_valid_for_ms;
    const complete = typeof lifetime === "number" && lifetime > 0 && lifetime <= 2500
      && value.model_input_ready === true && value.model_status_fresh === true
      && value.model_active === true && value.nav_model === true && value.nav_input_supported === true
      && value.nav_route_available === true && value.nav_tbt_available === true && value.nav_map_available === true
      && value.pipeline_status === "ready" && modelVerified && !snapshot.over;
    const ready = complete && lifetime > elapsed;
    const reason = ready || value.pipeline_status !== "ready" ? value.pipeline_status
      : complete ? "model_status_stale" : "model_status_unavailable";  // complete: it ran out on its way here
    if (ready) {
      clearTimeout(modelExpiryTimer);
      shownInput = { source: configured, key, at: performance.now(), why: "model_status_stale" };
      $("pipelineStatus").textContent = inputReasons.get("ready");
      $("pipelineStatus").setAttribute("data-ready", "true");
      modelExpiryTimer = setTimeout(() => inputOver(inputReasons.get(shownInput.why)), HOLD_MS);
    } else if (!snapshot.over && passingInput.has(reason) && held(shownInput, configured, key)) {
      shownInput.why = reason;
    } else {
      inputOver(inputReasons.get(reason) || unavailable);
    }
    $("pipelineReason").textContent = optionalInput;
  }

  function waiting(message) {
    clearTimeout(mapExpiryTimer);
    shownMap = null;
    $("map").hidden = true;
    $("map").removeAttribute("src");
    if (imageUrl) URL.revokeObjectURL(imageUrl);
    imageUrl = undefined;
    $("mapStatus").textContent = message;
    $("mapStatus").hidden = false;
    $("attribution").hidden = true;
  }

  function invalidateMap() {
    mapGeneration += 1;
    mapController?.abort();
    waiting(checkingMap);
  }

  async function preview() {
    const generation = ++mapGeneration;
    mapController?.abort();
    mapController = new AbortController();
    try {
      const { reason, blob, configured, source, route, lifetime } = await request("map.png", mapController, "map");
      if (!alive || generation !== mapGeneration || !snapshot) return;
      if (configured && configured !== snapshot.navigation_source) {
        // Nothing is known of the other source yet but its name; the next status brings the rest.
        snapshot = { navigation_source: configured, key: "", over: "", name: sourceName(configured) };
        routeIsOver("route_changed");
        return;
      }
      const key = identity(snapshot.navigation_source, source, route), matched = key !== "" && key === snapshot.key;
      const changed = key && [shownInput, shownMap, shownRoute].some((shown) => shown && shown.key !== key);
      if (snapshot.over) {
        waiting(mapReasons.get(snapshot.over));  // asked for all the same: that keeps the renderer at work
      } else if (reason === "route" || changed) {
        routeIsOver(reason === "route" ? "route_unavailable" : "route_changed");
      } else if (blob?.size && matched && lifetime > 0) {
        clearTimeout(mapExpiryTimer);
        const previous = imageUrl;
        imageUrl = URL.createObjectURL(blob);
        $("map").src = imageUrl;  // the old picture stays until the new one is decoded
        if (previous) URL.revokeObjectURL(previous);
        $("map").hidden = false;
        $("mapStatus").hidden = true;
        $("attribution").hidden = false;
        shownMap = { source: snapshot.navigation_source, key, at: performance.now(), why: "stale" };
        mapExpiryTimer = setTimeout(() => waiting(mapReasons.get(shownMap.why)), HOLD_MS);
      } else {
        const why = blob?.size ? (matched ? "stale" : "context_changed") : reason;
        if (passingMap.has(why) && held(shownMap, snapshot.navigation_source, key || snapshot.key)) shownMap.why = why;
        else waiting(mapReasons.get(why) || tr("지도 미리보기 없음", "Map preview unavailable"));
      }
    } catch (_) {
      if (alive && generation === mapGeneration) waiting(offline);
    }
  }

  async function refresh() {
    clearTimeout(refreshTimer);
    if (!alive || document.hidden) return;
    const generation = ++statusGeneration;
    statusController?.abort();
    statusController = new AbortController();
    if (!answered) {
      invalidateMap();
      forgetRoute(checkingRoute);
      inputOver(checking);
    }
    try {
      const started = performance.now();
      const value = await request("status", statusController);
      if (!alive || generation !== statusGeneration) return;
      answered = true;
      renderSnapshot(value, performance.now() - started);
      await preview();
    } catch (_) {
      if (!alive || generation !== statusGeneration) return;
      snapshot = null;
      forgetRoute(tr("알 수 없음", "Unknown"));
      inputOver(unavailable);
      $("pipelineReason").textContent = offline;
      waiting(offline);
    } finally {
      // Keep the two-second render demand alive only while the page is visible.
      // Schedule after completion so slow requests never accumulate.
      if (alive && !document.hidden && generation === statusGeneration) {
        refreshTimer = setTimeout(refresh, 1000);
      }
    }
  }

  $("refresh").addEventListener("click", refresh);
  $("map").addEventListener("error", () => waiting(tr("지도 이미지를 읽을 수 없습니다.", "Map image could not be decoded.")));
  window.addEventListener("pagehide", () => {
    alive = answered = false;
    clearTimeout(refreshTimer);
    statusGeneration += 1; mapGeneration += 1;
    requests.forEach((controller) => controller.abort());
    forgetRoute(checkingRoute);
    inputOver(unavailable);
    waiting(tr("지도 미리보기 없음", "Map preview unavailable"));
  });
  window.addEventListener("pageshow", (event) => {
    if (event.persisted) { alive = true; refresh(); }
  });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) {
      clearTimeout(refreshTimer);
      statusGeneration += 1;
      statusController?.abort();
      invalidateMap();
      snapshot = null;
      answered = false;
      forgetRoute(checkingRoute);
      inputOver(unavailable);
    } else if (alive) refresh();
  });
  refresh();
})();
