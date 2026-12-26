"use strict";

// The Korean road map of the navigation models, on the navigation map page. Server: /api/navigation/road-map (navigation/road_map.py).
(() => {
  const $ = (id) => document.getElementById(id);
  let language = navigator.language || "en";
  try { language = localStorage.getItem("carrot_web_lang") || language; } catch (_) {}
  const tr = (k, e, z) => language.startsWith("ko") ? k : language.startsWith("zh") ? z : e;
  const amount = (bytes) => `${Math.round(bytes / 1e6)} MB`;
  // What the owner is asked about: a change of it takes the question back
  const matter = (v) => JSON.stringify([v.network, v.deletes_drives, v.installed, v.file, v.version, v.job]);
  let value = null, asking = "", busy = false, failed = "", timer = null, generation = 0;

  const waits = {
    offline: tr("인터넷에 연결되면 이어서 받습니다.", "It continues when the comma is online.", "连接互联网后会继续下载。"),
    wifi: tr("Wi-Fi에 연결되면 받습니다. 요금이 드는 것으로 표시됐거나 요금 여부를 알 수 없는 Wi-Fi는 쓰지 않습니다.", "It starts on Wi-Fi, except one that is metered or may be for all the comma knows.", "连接 Wi-Fi 后开始下载，标记为计费或无法确认是否计费的 Wi-Fi 除外。"),
    again: tr("서버가 이어받기를 해 주지 않아 처음부터 다시 받아야 합니다. 누르기 전에는 데이터를 더 쓰지 않습니다.",
      "The server did not continue the file, so it has to start over. It spends no more data until you press.", "服务器不支持断点续传，需要从头下载。在您点击之前不会再消耗流量。"),
    hotspot: tr("지금 Wi-Fi가 휴대폰 핫스팟일 수도 있어 기다리고 있습니다. 핫스팟이면 받는 만큼 데이터를 씁니다.",
      "This Wi-Fi may be a phone's hotspot, which would spend its data, so it waits.", "当前 Wi-Fi 可能是手机热点，会消耗流量，因此正在等待。"),
    drives: tr("받는 동안 저장 공간이 줄어, 계속 받으면 오래된 주행 기록이 지워질 수 있어서 멈췄습니다. 공간이 생기면 이어서 받습니다.",
      "It stopped because the storage ran low: going on may delete the oldest drives. It continues when there is space.", "存储空间变少，继续下载可能会删除最早的行车记录，因此已暂停。有空间后会继续下载。"),
    changed: tr("요청한 뒤에 콤마의 지도 파일이 바뀌어서 멈췄습니다. 지금 있는 파일을 그대로 두고 있습니다.",
      "The map file on the comma has changed since you asked, so it stopped. The file that is there stays.", "请求之后 comma 上的地图文件发生了变化，因此已停止。现有文件保持不变。"),
    space: tr("콤마의 저장 공간이 부족합니다. 공간이 생기면 이어서 받습니다.", "Not enough space on the comma. It continues when there is.", "comma 存储空间不足。有空间后会继续下载。"),
    server: tr("서버에 연결하지 못했습니다. 잠시 뒤 스스로 다시 시도합니다.", "Could not reach the server. It tries again by itself shortly.", "无法连接服务器，稍后会自动重试。"),
  };
  const failures = {
    403: tr("콤마의 IP 주소로 연 웹설정에서만 할 수 있습니다.", "Only possible on the web settings opened at the comma's IP address.", "只能在通过 comma 的 IP 地址打开的网页设置中操作。"),
    409: tr("그사이 연결이나 지도 상태가 바뀌었습니다. 확인하고 다시 눌러 주세요.", "The connection or the map has changed meanwhile. Look at it and press again.", "连接或地图状态已发生变化，请确认后重试。"),
  };

  /* What the card says: [state, detail, buttons as [label, action, main]] */
  function describe(v) {
    const size = amount(v.size);
    const purpose = tr("내비 모델이 갈 길을 볼 때 쓰는 한국 도로 지도입니다. 한 번 받아 두면 인터넷 없이 씁니다.",
      "The roads of Korea for the navigation models. Once downloaded, it works without the Internet.", "导航模型查看路线时使用的韩国道路地图。下载一次后无需联网即可使用。");
    const drives = v.deletes_drives ? tr(` 저장 공간이 거의 차 있어 가장 오래된 주행 기록이 약 ${size}만큼 먼저 지워질 수 있습니다.`,
      ` The storage is almost full, so about ${size} of the oldest drives may be deleted sooner.`, ` 存储空间几乎已满，最早的约 ${size} 行车记录可能会提前被删除。`) : "";
    const theirs = v.installed === "other" ? tr(" 다 받으면 직접 넣은 지도는 지워집니다.", " Your own map is deleted once this one is there.", " 下载完成后，您自行放入的地图会被删除。") : "";
    const cancel = [tr("취소", "Cancel", "取消"), "cancel"];
    if (v.state === "ready") return [tr("준비됨", "Ready", "已就绪"), `${purpose} (${v.version} · ${size})`, []];
    if (v.state === "checking") return [tr("확인 중", "Checking", "正在检查"), tr("콤마에 있는 지도 파일을 확인하고 있습니다.", "Looking at the map file on the comma.", "正在检查 comma 上的地图文件。"), []];
    if (v.state === "downloading") {
      return [tr("받는 중", "Downloading", "正在下载") + ` ${Math.floor(100 * v.done / v.size)}%`,
        tr(`${amount(v.done)} / ${size}. 이 화면을 닫아도 계속 받습니다.`, `${amount(v.done)} of ${size}. It goes on when this page is closed.`, `${amount(v.done)} / ${size}。关闭此页面后仍会继续下载。`), [cancel]];
    }
    if (asking) {
      const close = [tr("닫기", "Close", "关闭"), "close"], title = tr("받을까요?", "Download it?", "要下载吗？");
      const line = v.network === "guessed" ? tr(`지금 연결된 Wi-Fi로 약 ${size}를 받습니다. 휴대폰 핫스팟이면 그만큼 데이터를 씁니다.`,
        `It takes about ${size} over this Wi-Fi. A phone's hotspot spends that much of its data.`, `将通过当前 Wi-Fi 下载约 ${size}。如果是手机热点，会消耗相应流量。`) : drives ? "" : purpose;
      if (["wifi", "guessed"].includes(v.network)) return [title, (line + drives + theirs).trim(),
        [[tr("받기", "Download", "下载"), v.network === "wifi" ? "free" : "wifi", true], close]];
      const wifi = tr(" 'Wi-Fi에서만 받기'는 휴대폰 핫스팟에 연결됐을 때도 받을 수 있습니다.", " \"Only on Wi-Fi\" may take a phone's hotspot as well.", " “仅在 Wi-Fi 下载”也可能使用手机热点。");
      return [title, (v.network === "none"
        ? tr(`콤마가 인터넷에 연결되어 있지 않습니다. Wi-Fi가 없으면 모바일 데이터를 약 ${size} 쓸 수 있습니다.`, `The comma is offline. Without Wi-Fi it can use about ${size} of mobile data.`,
          `comma 未连接互联网。没有 Wi-Fi 时可能会使用约 ${size} 移动数据。`)
        : tr(`지금은 모바일 데이터나 요금이 드는 연결입니다. 약 ${size}를 씁니다.`, `This connection is mobile or metered. It takes about ${size}.`, `当前为移动数据或计费连接，约需 ${size}。`)) + wifi + drives + theirs,
      [[tr("모바일 데이터로 받기", "Use mobile data", "使用移动数据下载"), "mobile", true], [tr("Wi-Fi에서만 받기", "Only on Wi-Fi", "仅在 Wi-Fi 下载"), "wifi"], close]];
    }
    if (v.state === "waiting") {
      const more = v.reason === "changed" ? [[tr("이 지도로 바꾸기", "Replace it", "更换为此地图"), "ask"]] : v.reason === "drives" ? [[tr("계속 받기", "Continue", "继续下载"), "ask"]]
        : ["wifi", "again", "hotspot"].includes(v.reason) && !["none", "wifi"].includes(v.network) ? [[v.network === "guessed" ? tr("이 Wi-Fi로 받기", "Use this Wi-Fi", "使用此 Wi-Fi 下载")
          : tr("모바일 데이터로 받기", "Use mobile data", "使用移动数据下载"), "ask"]] : [];
      return [tr("기다리는 중", "Waiting", "等待中"), (waits[v.reason] || tr("곧 시작합니다.", "It starts shortly.", "即将开始。")) + (v.reason === "drives" ? "" : drives), [...more, cancel]];
    }
    const [state, detail, label] = {
      older: [tr("새 지도 있음", "New map", "有新地图"), purpose, tr("새 지도 받기", "Get the new map", "下载新地图")],
      other: [tr("직접 넣은 지도 사용 중", "Using your own map", "正在使用自行放入的地图"),
        tr("콤마에 직접 넣은 지도를 그대로 씁니다. 바꾸고 싶을 때만 받으세요. 다 받으면 지금 지도는 지워집니다.", "The map you put on the comma stays in use. Download this one only to replace it: yours is deleted then.", "继续使用您放入 comma 的地图。仅在想更换时下载，完成后现有地图会被删除。"),
        tr("이 지도로 바꾸기", "Replace it", "更换为此地图")],
      broken: [tr("읽을 수 없음", "Unreadable", "无法读取"), tr("콤마에 있는 지도 파일을 읽을 수 없습니다. 다시 받아 주세요.", "The map file on the comma cannot be read. Download it again.", "无法读取 comma 上的地图文件，请重新下载。"),
        tr("지도 받기", "Download", "下载地图")],
      unchecked: [tr("확인하지 못함", "Not checked", "未能检查"), tr("콤마에 있는 지도 파일을 읽지 못했습니다. 다시 받으면 그 파일을 바꿉니다.", "The comma could not read the map file it has. Downloading replaces that file.",
        "comma 未能读取现有的地图文件。重新下载会替换该文件。"), tr("지도 받기", "Download", "下载地图")],
    }[v.installed] || [tr("없음", "Not downloaded", "未下载"), purpose, tr("지도 받기", "Download", "下载地图")];
    const why = v.reason === "damaged" ? tr("받은 파일이 온전하지 않아 지웠습니다. 다시 받아 주세요.", "The file arrived damaged and was deleted. Download it again.", "下载的文件已损坏并被删除，请重新下载。")
      : waits[v.reason] || detail;
    return [state, why, [[`${label} (${size})`, "get", true]]];
  }

  function render() {
    $("roadMap").hidden = !value;
    if (!value) return;
    $("roadMap").lang = tr("ko", "en", "zh");  // the page around it has no Chinese
    $("roadMapTitle").textContent = tr("한국 도로 지도", "Road map of Korea", "韩国道路地图");
    const [state, detail, buttons] = describe(value);
    $("roadMapState").textContent = state;
    $("roadMapDetail").textContent = failed || detail;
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
    const stop = new AbortController(), late = setTimeout(() => stop.abort(), 20000);  // no answer: the buttons come back, and the next look tells what became of it
    try {
      const response = await fetch("/api/navigation/road-map", { cache: "no-store", credentials: "same-origin", redirect: "error", signal: stop.signal, ...options });
      if (response.status === 403) throw Object.assign(new Error("refused"), { words: failures[403] });
      const body = await response.json().catch(() => ({}));
      if (response.status === 409) throw Object.assign(new Error("changed"), { words: failures[409], value: body });
      if (!response.ok || !Number.isFinite(body.size) || typeof body.state !== "string") throw new Error("request failed");
      return body;
    } finally {
      clearTimeout(late);
    }
  }

  function press(action) {
    if (busy) return undefined;
    failed = "";
    if (action === "ask" || (action === "get" && (value.network !== "wifi" || value.deletes_drives))) { asking = matter(value); render(); return undefined; }
    asking = "";
    if (action === "close") { render(); return undefined; }
    return change(action === "cancel" ? { method: "DELETE" }
      : { method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ line: ["wifi", "mobile"].includes(action) ? action : "free", drives: value.deletes_drives, version: value.version, installed: value.installed, file: value.file, job: value.job }) });
  }

  async function change(options) {
    busy = true;
    const mine = ++generation;
    render();
    try { value = await send(options); } catch (error) { value = error.value?.state ? error.value : value; failed = error.words || tr("요청을 보내지 못했습니다. 다시 눌러 주세요.", "The request failed. Press again.", "请求失败，请重试。"); }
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
      if (["state", "job", "installed", "file"].some((name) => next[name] !== value?.[name])) failed = "";  // that press has done its work after all
      value = next;
      if (asking && asking !== matter(value) && !["downloading", "ready"].includes(value.state)) failed = failures[409];
      if (failed || ["downloading", "ready"].includes(value.state)) asking = "";  // it goes on, or is there: nothing to ask any more
      render();
    } catch (_) {}  // The last answer stays; a server without the map shows no card.
    if (mine === generation && value?.state !== "ready") schedule(["downloading", "checking"].includes(value?.state) ? 1000 : 5000);
  }

  document.addEventListener("visibilitychange", () => { if (document.hidden) clearTimeout(timer); else refresh(); });
  refresh();
})();
