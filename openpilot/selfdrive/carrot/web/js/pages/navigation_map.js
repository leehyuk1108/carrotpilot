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
  const optionalInput = tr("카메라 추론과 별개의 선택적 내비 입력입니다.", "Camera inference is independent of this optional navigation input.");
  const inputReasons = new Map([
    ["ready", tr("N16 내비 입력 준비됨", "N16 navigation input ready")],
    ["model_status_missing", tr("모델 상태 없음", "Model status unavailable")],
    ["model_status_stale", tr("모델 상태 만료", "Model status expired")],
    ["model_status_unavailable", unavailable],
    ["model_inactive", tr("내비 모델 비활성", "Navigation model inactive")],
    ["unsupported_model", tr("현재 모델은 N16 내비 입력 미지원", "Current model does not support N16 navigation input")],
    ["route_unavailable", tr("전체 경로 없음", "Complete route unavailable")],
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
  let snapshot = null, alive = true;
  let statusGeneration = 0, mapGeneration = 0;
  let statusController, mapController, imageUrl, refreshTimer, modelExpiryTimer, mapExpiryTimer;
  const requests = new Set();
  const sourceMatches = (configured, actual) => configured === "navdy" ? actual === "navdy"
    : configured === "network" && ["network-v1", "network-v2"].includes(actual);
  const routeId = (value) => typeof value === "string" && /^[1-9][0-9]{0,19}$/.test(value);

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
        return { reason, blob, source: response.headers.get("X-Nav-Map-Source"), route: response.headers.get("X-Nav-Map-Route"),
          lifetime: Number.isFinite(lifetime) && lifetime > 0 && lifetime <= 2000 ? lifetime - (performance.now() - started) : 0 };
      }
      return await response.json();
    } finally {
      clearTimeout(timeout);
      requests.delete(controller);
    }
  }

  function renderSnapshot(value, elapsed) {
    clearTimeout(modelExpiryTimer);
    snapshot = { navigation_source: value.navigation_source,
      map_navigation_source: value.map_navigation_source, map_route_id: value.map_route_id };
    const source = { network: tr("네트워크", "Network", "网络"), navdy: tr("Navdy · 폰 블루투스", "Navdy · phone Bluetooth", "Navdy · 手机蓝牙") }[snapshot.navigation_source] || tr("알 수 없음", "Unknown");
    const mapVerified = value.map_provenance_verified === true && routeId(value.map_route_id)
      && sourceMatches(snapshot.navigation_source, value.map_navigation_source);
    const modelVerified = value.model_provenance_verified === true && routeId(value.model_route_id)
      && sourceMatches(snapshot.navigation_source, value.model_navigation_source)
      && value.model_navigation_source === value.map_navigation_source && value.model_route_id === value.map_route_id;
    $("sourceStatus").textContent = `${source} · ${mapVerified || modelVerified
      ? tr("현재 경로 확인됨", "current route verified") : tr("실행 상태 미확인", "runtime unverified")}`;
    // A ready PNG or model selection alone must never promote inference status.
    const lifetime = typeof value.model_input_valid_for_ms === "number" && Number.isFinite(value.model_input_valid_for_ms)
      && value.model_input_valid_for_ms <= 2500 ? value.model_input_valid_for_ms - elapsed : 0;
    const ready = lifetime > 0 && value.model_input_ready === true && value.model_status_fresh === true
      && value.model_active === true && value.nav_model === true && value.nav_input_supported === true
      && value.nav_route_available === true && value.nav_tbt_available === true && value.nav_map_available === true
      && value.pipeline_status === "ready" && modelVerified;
    const reason = value.pipeline_status === "ready" && !ready ? "model_status_unavailable" : value.pipeline_status;
    $("pipelineStatus").textContent = inputReasons.get(reason) || unavailable;
    $("pipelineStatus").setAttribute("data-ready", String(ready));
    if (ready) modelExpiryTimer = setTimeout(() => {
      $("pipelineStatus").textContent = inputReasons.get("model_status_stale");
      $("pipelineStatus").setAttribute("data-ready", "false");
    }, lifetime);
    $("pipelineReason").textContent = optionalInput;
  }

  function waiting(message) {
    clearTimeout(mapExpiryTimer);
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
    waiting(tr("지도 상태 확인 중", "Checking map status"));
  }

  async function preview() {
    invalidateMap();
    const generation = mapGeneration;
    mapController = new AbortController();
    try {
      const { reason, blob, source, route, lifetime } = await request("map.png", mapController, "map");
      if (!alive || generation !== mapGeneration) return;
      const matched = sourceMatches(snapshot?.navigation_source, source) && routeId(route)
        && source === snapshot?.map_navigation_source && route === snapshot?.map_route_id;
      if (blob?.size && matched && lifetime > 0) {
        imageUrl = URL.createObjectURL(blob);
        $("map").src = imageUrl;
        $("map").hidden = false;
        $("mapStatus").hidden = true;
        $("attribution").hidden = false;
        mapExpiryTimer = setTimeout(() => waiting(mapReasons.get("stale")), lifetime);
      } else {
        waiting(mapReasons.get(blob?.size ? (matched ? "stale" : "context_changed") : reason) || tr("지도 미리보기 없음", "Map preview unavailable"));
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
    snapshot = null;
    clearTimeout(modelExpiryTimer);
    invalidateMap();
    $("pipelineStatus").textContent = checking;
    $("pipelineStatus").setAttribute("data-ready", "false");
    try {
      const started = performance.now();
      const value = await request("status", statusController);
      if (!alive || generation !== statusGeneration) return;
      renderSnapshot(value, performance.now() - started);
      await preview();
    } catch (_) {
      if (!alive || generation !== statusGeneration) return;
      $("sourceStatus").textContent = tr("알 수 없음", "Unknown");
      $("pipelineStatus").textContent = unavailable;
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
    alive = false;
    clearTimeout(refreshTimer);
    clearTimeout(modelExpiryTimer);
    statusGeneration += 1; mapGeneration += 1;
    requests.forEach((controller) => controller.abort());
    $("pipelineStatus").textContent = unavailable;
    $("pipelineStatus").setAttribute("data-ready", "false");
    waiting(tr("지도 미리보기 없음", "Map preview unavailable"));
  });
  window.addEventListener("pageshow", (event) => {
    if (event.persisted) { alive = true; refresh(); }
  });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) {
      clearTimeout(refreshTimer);
      clearTimeout(modelExpiryTimer);
      statusGeneration += 1;
      statusController?.abort();
      invalidateMap();
      snapshot = null;
      $("pipelineStatus").textContent = unavailable;
      $("pipelineStatus").setAttribute("data-ready", "false");
    } else if (alive) refresh();
  });
  refresh();
})();
