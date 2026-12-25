"use strict";

// The Korean road map of the navigation models, on the Map search page. Server: /api/navigation/road-map (navigation/road_map.py).
(() => {
  const $ = (id) => document.getElementById(id);
  let language = navigator.language || "en";
  try { language = localStorage.getItem("carrot_web_lang") || language; } catch (_) {}
  const ko = language.startsWith("ko");
  const tr = (k, e) => ko ? k : e;
  const amount = (bytes) => `${Math.round(bytes / 1e6)} MB`;
  let value = null, asking = false, busy = false, failed = false, timer = null, generation = 0;

  const waits = {
    offline: tr("인터넷에 연결되면 이어서 받습니다.", "It continues when the comma is online."),
    wifi: tr("데이터 요금이 들지 않는 Wi-Fi에 연결되면 받습니다.", "It starts on Wi-Fi that is not metered."),
    space: tr("콤마의 저장 공간이 부족합니다. 공간이 생기면 이어서 받습니다.", "Not enough space on the comma. It continues when there is."),
    server: tr("서버에 연결하지 못했습니다. 1분 뒤 스스로 다시 시도합니다.", "Could not reach the server. It tries again in a minute."),
  };

  /* What the card says: [state, detail, buttons as [label, action, main]] */
  function describe(v) {
    const purpose = tr("내비 모델이 갈 길을 볼 때 쓰는 한국 도로 지도입니다. 한 번 받아 두면 인터넷 없이 씁니다.",
      "The roads of Korea for the navigation models. Once downloaded, it works without the Internet.");
    const cancel = [tr("취소", "Cancel"), "cancel"];
    if (v.state === "ready") return [tr("준비됨", "Ready"), `${purpose} (${v.version} · ${amount(v.size)})`, []];
    if (v.state === "downloading") {
      return [tr("받는 중", "Downloading") + ` ${Math.floor(100 * v.done / v.size)}%`,
        tr(`${amount(v.done)} / ${amount(v.size)}. 이 화면을 닫아도 계속 받습니다.`, `${amount(v.done)} of ${amount(v.size)}. It goes on when this page is closed.`), [cancel]];
    }
    if (asking) {
      return [tr("받을까요?", "Download it?"), v.network === "none"
        ? tr(`콤마가 인터넷에 연결되어 있지 않습니다. Wi-Fi가 없으면 모바일 데이터를 약 ${amount(v.size)} 쓸 수 있습니다.`, `The comma is offline. Without Wi-Fi it can use about ${amount(v.size)} of mobile data.`)
        : tr(`지금은 모바일 데이터나 요금이 드는 연결입니다. 약 ${amount(v.size)}를 씁니다.`, `This connection is mobile or metered. It takes about ${amount(v.size)}.`),
      [[tr("모바일 데이터로 받기", "Use mobile data"), "mobile", true], [tr("Wi-Fi에서만 받기", "Only on Wi-Fi"), "wifi"], [tr("닫기", "Close"), "close"]]];
    }
    if (v.state === "waiting") {
      const more = v.reason === "wifi" && v.network !== "none" ? [[tr("모바일 데이터로 받기", "Use mobile data"), "ask"]] : [];
      return [tr("기다리는 중", "Waiting"), waits[v.reason] || tr("곧 시작합니다.", "It starts shortly."), [...more, cancel]];
    }
    const get = [`${v.installed ? tr("새 지도 받기", "Get the new map") : tr("지도 받기", "Download")} (${amount(v.size)})`, "get", true];
    const why = v.reason === "damaged" ? tr("받은 파일이 온전하지 않아 지웠습니다. 다시 받아 주세요.", "The file arrived damaged and was deleted. Download it again.") : waits[v.reason] || purpose;
    return [v.installed ? tr("새 지도 있음", "New map") : tr("없음", "Not downloaded"), why, [get]];
  }

  function render() {
    $("roadMap").hidden = !value;
    if (!value) return;
    $("roadMapTitle").textContent = tr("한국 도로 지도", "Road map of Korea");
    const [state, detail, buttons] = describe(value);
    $("roadMapState").textContent = state;
    $("roadMapDetail").textContent = failed ? tr("요청을 보내지 못했습니다. 다시 눌러 주세요.", "The request failed. Press again.") : detail;
    $("roadMapProgress").hidden = value.state !== "downloading";
    $("roadMapBar").style.width = `${100 * value.done / value.size}%`;
    $("roadMapActions").replaceChildren(...buttons.map(([label, action, main]) => {
      const button = document.createElement("button");
      button.type = "button";
      button.textContent = label;
      button.className = main ? "is-main" : "";
      button.disabled = busy;
      button.addEventListener("click", () => press(action));
      return button;
    }));
  }

  async function send(options) {
    const response = await fetch("/api/navigation/road-map", { cache: "no-store", credentials: "same-origin", redirect: "error", ...options });
    const body = await response.json();
    if (!response.ok || !Number.isFinite(body.size) || typeof body.state !== "string") throw new Error("request failed");
    return body;
  }

  function press(action) {
    if (busy) return undefined;
    failed = false;
    if (action === "ask" || (action === "get" && value.network !== "wifi")) { asking = true; render(); return undefined; }
    asking = false;
    if (action === "close") { render(); return undefined; }
    return change(action === "cancel" ? { method: "DELETE" }
      : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ mobile: action === "mobile" }) });
  }

  async function change(options) {
    busy = true;
    const mine = ++generation;
    render();
    try { value = await send(options); } catch (_) { failed = true; }
    if (mine !== generation) return;
    busy = false;
    render();
    schedule(1000);
  }

  function schedule(delay) {
    clearTimeout(timer);
    if (!document.hidden) timer = setTimeout(refresh, delay);
  }

  async function refresh() {
    clearTimeout(timer);
    if (busy || document.hidden) return;
    const mine = ++generation;
    try {
      const next = await send({});
      if (mine !== generation) return;
      value = next;
      if (value.state === "downloading" || value.state === "ready") asking = false;
      render();
    } catch (_) {}  // The last answer stays; a server without the map shows no card.
    if (mine === generation && value?.state !== "ready") schedule(value?.state === "downloading" ? 1000 : 5000);
  }

  document.addEventListener("visibilitychange", () => { if (document.hidden) clearTimeout(timer); else refresh(); });
  refresh();
})();
