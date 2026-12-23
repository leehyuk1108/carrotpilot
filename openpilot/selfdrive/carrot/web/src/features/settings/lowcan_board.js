// The Carrot-B1 board (an ESP32 on the car's low-speed CAN) in Settings → Connected devices: find it, register it to this comma and
// see its link and its firmware, which comes with the comma's own update. Same rows and pills as the OBD scanner above it (obd_devices.js).
// Door locks and remote start are left out on purpose: the local page has no login.
const text = {
  ko: {
    title: "ESP32 보드", unregistered: "미등록", connected: "연결됨", searching: "찾는 중", resting: "보드가 안 보임",
    starting: "준비 중", wrong_key: "등록이 맞지 않음", old_firmware: "펌웨어가 낮음", unsupported: "지원 대상 아님",
    offline: "상태 확인 불가", loading: "확인 중",
    scan: "보드 찾기", select: "선택", register: "연결", cancel: "취소", forget: "등록 해제", find: "다시 찾기",
    scanning: "주변의 보드를 찾고 있어요…", registering: "보드에 연결하고 있어요. 1분쯤 걸릴 수 있어요…", removing: "등록을 해제하고 있어요…",
    intro: "차의 저속 CAN에 물린 Carrot-B1(ESP32) 보드를 찾아 연결하세요. 처음 쓰는 보드는 전원을 켠 지 3분 안에 연결해야 해요.",
    ready: "콤마 알림이 시트 진동으로 오고, 콤마가 켠 깜빡이와 비상등이 계기판에도 같이 떠요.",
    restingNote: "보드의 전원과 거리를 확인하세요. 몇 분마다 저절로 다시 찾아요.",
    wrong_keyNote: "보드가 이 콤마를 몰라요. 등록을 해제하고 다시 연결하세요.",
    old_firmwareNote: "보드 펌웨어를 tx13 이상으로 올려야 해요.",
    stationary: "정차 후 주행 보조를 해제해야 보드를 관리할 수 있어요.",
    car: "GM 차에서만 사용할 수 있어요. 차량 인식 상태를 확인하세요.",
    found: "찾은 보드", empty: "보드를 찾지 못했어요. 전원이 들어왔는지, 콤마와 가까운지 확인하고 다시 찾으세요.",
    confirm: "이 보드를 연결할까요?", remove: "해제하면 시트 진동, 계기판 깜빡이, 휴대폰 앱 제어가 멈춰요. 해제할까요?",
    registered: "보드를 연결했어요.", oldRegistered: "연결했지만 펌웨어가 낮아 아직 쓸 수 없어요. tx13 이상으로 올리세요.",
    forgotten: "등록을 해제했어요. 같은 보드는 언제든 다시 연결할 수 있어요.", finding: "보드를 다시 찾고 있어요.",
    closed: "다른 기기에 이미 등록된 보드예요. 맥 앱 Carrot CAN에서 '콤마 등록 창 열기'를 누르고 3분 안에 다시 연결하세요.",
    unreachable: "보드가 답하지 않아요. 보드를 껐다 켜고 3분 안에 다시 연결하세요.",
    offlineBoard: "보드가 연결된 뒤에 다시 눌러 주세요.",
    expired: "검색 결과가 만료됐어요. 다시 찾으세요.", changed: "등록 정보가 바뀌었어요. 다시 확인하세요.",
    bluetooth: "당근웹 도구 → 블루투스에서 콤마의 블루투스를 켜고 다시 찾으세요.", busy: "다른 블루투스 작업이 끝나면 다시 시도하세요.",
    update: "업데이트", upToDate: "최신", updateReady: "새 펌웨어가 있어요({version}). 시동을 끄고 세워 두면 저절로 업데이트돼요.",
    sending: "보드를 업데이트하고 있어요 · {percent}%", restarting: "보드가 새 펌웨어로 켜지고 있어요…",
    failed: "업데이트가 안 됐어요. 보드는 전에 쓰던 펌웨어로 그대로 동작해요.",
    updating: "업데이트를 시작했어요. 1분쯤 걸려요.", latest: "이미 최신이에요.", driving: "시동을 끄고 세운 뒤에 업데이트할 수 있어요.",
    storage: "등록 정보를 저장하지 못했어요.", local: "콤마의 로컬 당근웹에서 관리할 수 있어요.", error: "연결을 확인하고 다시 시도하세요.",
  },
  en: {
    title: "ESP32 board", unregistered: "Not registered", connected: "Connected", searching: "Searching", resting: "Board not found",
    starting: "Getting ready", wrong_key: "Registration mismatch", old_firmware: "Old firmware", unsupported: "Unsupported",
    offline: "Unavailable", loading: "Loading",
    scan: "Find board", select: "Select", register: "Connect", cancel: "Cancel", forget: "Forget", find: "Search again",
    scanning: "Searching nearby…", registering: "Connecting to the board. This can take a minute…", removing: "Removing registration…",
    intro: "Find the Carrot-B1 (ESP32) board wired to the car's low-speed CAN and connect it. A new board must be connected within 3 minutes of powering on.",
    ready: "Comma alerts vibrate the seat, and signals or hazards the comma turns on also show in the cluster.",
    restingNote: "Check the board's power and distance. It is searched for again every few minutes.",
    wrong_keyNote: "The board does not know this comma. Forget it and connect again.",
    old_firmwareNote: "The board needs firmware tx13 or later.",
    stationary: "Stop and disengage driving assistance to manage the board.", car: "Only available on a recognized GM car.",
    found: "Boards found", empty: "No board found. Check that it has power and is near the comma, then search again.",
    confirm: "Connect this board?", remove: "This stops seat vibration, cluster turn arrows and phone app control. Forget the board?",
    registered: "Board connected.", oldRegistered: "Connected, but its firmware is too old to use. Update it to tx13 or later.",
    forgotten: "Registration removed. The same board can be connected again any time.", finding: "Searching for the board again.",
    closed: "This board is already registered to another device. Open the comma registration window in the Carrot CAN Mac app and connect within 3 minutes.",
    unreachable: "The board did not answer. Power it off and on, then connect within 3 minutes.",
    offlineBoard: "Try again once the board is connected.",
    expired: "Results expired. Search again.", changed: "Registration changed. Check it again.",
    bluetooth: "Enable Bluetooth under Tools → Bluetooth and try again.", busy: "Bluetooth is busy. Try again shortly.",
    update: "Update", upToDate: "up to date", updateReady: "New firmware is ready ({version}). It installs by itself while the car is parked and off.",
    sending: "Updating the board · {percent}%", restarting: "The board is starting its new firmware…",
    failed: "The update did not go through. The board keeps working on its previous firmware.",
    updating: "Update started. It takes about a minute.", latest: "Already up to date.", driving: "Park and switch the car off to update.",
    storage: "Could not save registration.", local: "Manage the board in the local Carrot web interface.", error: "Check your connection and try again.",
  },
  zh: {
    title: "ESP32 板", unregistered: "未注册", connected: "已连接", searching: "正在查找", resting: "未找到板子",
    starting: "准备中", wrong_key: "注册不匹配", old_firmware: "固件过旧", unsupported: "不支持",
    offline: "状态未知", loading: "加载中",
    scan: "查找板子", select: "选择", register: "连接", cancel: "取消", forget: "取消注册", find: "重新查找",
    scanning: "正在搜索附近的板子…", registering: "正在连接板子，可能需要一分钟…", removing: "正在取消注册…",
    intro: "查找接在车辆低速 CAN 上的 Carrot-B1（ESP32）板并连接。新板子需在通电后 3 分钟内连接。",
    ready: "comma 警报会震动座椅，comma 打开的转向灯和双闪也会同时显示在仪表上。",
    restingNote: "请检查板子的电源和距离。每隔几分钟会自动重新查找。",
    wrong_keyNote: "板子不认识此 comma。请取消注册后重新连接。",
    old_firmwareNote: "板子固件需为 tx13 或更高版本。",
    stationary: "停车并退出驾驶辅助后才能管理板子。", car: "仅适用于已识别的 GM 车型。",
    found: "找到的板子", empty: "未找到板子。请确认已通电并靠近 comma，然后重新查找。",
    confirm: "要连接此板子吗？", remove: "取消后，座椅震动、仪表转向指示和手机应用控制将停止。要取消注册吗？",
    registered: "已连接板子。", oldRegistered: "已连接，但固件过旧，暂时无法使用。请升级到 tx13 或更高版本。",
    forgotten: "已取消注册。同一块板子可随时重新连接。", finding: "正在重新查找板子。",
    closed: "此板子已注册到其他设备。请在 Mac 应用 Carrot CAN 中打开 comma 注册窗口，并在 3 分钟内重新连接。",
    unreachable: "板子没有响应。请重新通电，并在 3 分钟内连接。",
    offlineBoard: "请在板子连接后再试。",
    expired: "结果已过期，请重新查找。", changed: "注册信息已变更，请重新确认。",
    bluetooth: "请在工具 → 蓝牙中打开蓝牙后重试。", busy: "蓝牙正忙，请稍后再试。",
    update: "更新", upToDate: "已是最新", updateReady: "有新固件（{version}）。熄火停车后会自动更新。",
    sending: "正在更新板子 · {percent}%", restarting: "板子正在启动新固件…",
    failed: "更新未成功。板子仍以之前的固件正常工作。",
    updating: "已开始更新，大约需要一分钟。", latest: "已经是最新。", driving: "请熄火停车后再更新。",
    storage: "无法保存注册信息。", local: "请在本地 Carrot 网页管理板子。", error: "请检查连接并重试。",
  },
};

const NOTES = { connected: "ready", resting: "restingNote", wrong_key: "wrong_keyNote", old_firmware: "old_firmwareNote" };

async function request(operation, body = {}) {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), operation ? 95000 : 5500);
  try {
    const response = await fetch("/api/lowcan/board" + (operation ? "/" + operation : ""), {
      cache: "no-store", signal: controller.signal,
      ...(operation ? { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) } : {}),
    });
    if (response.status === 403) throw new Error("local");
    const data = await response.json();
    if (!response.ok || !data.ok) throw new Error(data.error === "offline" ? "offlineBoard" : data.error || "error");
    return data;
  } finally {
    clearTimeout(timeout);
  }
}

function node(tag, className, value) {
  const el = document.createElement(tag);
  if (className) el.className = className;
  if (value) el.textContent = value;
  return el;
}

export function mountLowCanBoard(parent, language, onStatus = () => {}) {
  const t = text[language] || text.en;
  const root = node("section", "obd-device");
  root.setAttribute("aria-label", t.title);
  const panel = node("div", "obd-device__panel");
  const notice = node("p", "obd-device__notice");
  notice.setAttribute("role", "status");
  root.append(panel, notice);
  parent.append(root);

  let status = null, candidates = null, choice = null, busy = "", fetching = false, loaded = false, generation = 0;

  function message(key, isError = false) {
    notice.textContent = key ? (t[key] || t.error) : "";
    notice.classList.toggle("is-error", isError);
  }

  function button(label, action, className) {
    const el = node("button", className, t[label]);
    el.type = "button";
    el.onclick = action;
    return el;
  }
  const pill = (label, action, kind = "fill") => button(label, action, "obd-device__pill obd-device__pill--" + kind);
  const link = (label, action, danger = false) => button(label, action, "obd-device__link" + (danger ? " obd-device__link--danger" : ""));

  // name over "state · firmware · address"; returns the column for notes and links
  function row(name, state, details = [], side = null) {
    const line = node("div", "obd-device__row");
    const main = node("div", "obd-device__main");
    main.append(node("strong", "obd-device__name", name));
    const sub = node("span", "obd-device__sub");
    if (state) {
      const label = node("span", "obd-device__state", t[state] || t.offline);
      label.dataset.state = ["resting", "wrong_key", "old_firmware"].includes(state) ? "disconnected" : state;
      label.setAttribute("role", "status");
      sub.append(label);
    }
    for (const detail of details) if (detail) sub.append(node("span", "obd-device__address", detail));
    if (sub.childNodes.length) main.append(sub);
    line.append(main);
    if (side) line.append(side);
    panel.append(line);
    return main;
  }

  function note(main, key, className = "") {
    const said = t[key].replace("{version}", status?.latest || "").replace("{percent}", status?.update?.percent ?? 0);
    main.append(node("span", "obd-device__note" + (className ? " " + className : ""), said));
  }

  function render() {
    onStatus(status, loaded);
    panel.replaceChildren();
    if (!status) {
      row(t.title, loaded ? "offline" : "loading");
      return;
    }
    const { state, registered } = status;
    const details = registered ? [status.firmware, status.address] : [];
    if (busy || !status.supported) {
      note(row(t.title, state, details), busy || "car", busy ? "is-busy" : "");
      return;
    }
    if (choice) {
      const removing = choice.operation === "forget";
      if (registered) row(t.title, state, details);
      const box = node("div", "obd-device__confirm");
      box.append(node("strong", "obd-device__question", t[removing ? "remove" : "confirm"]));
      if (!removing) {
        const who = node("span", "obd-device__sub");
        who.append(node("span", "obd-device__chosen", choice.device.name), node("span", "obd-device__address", choice.device.address));
        box.append(who);
      }
      const actions = node("div", "obd-device__actions");
      actions.append(pill("cancel", cancel), pill(choice.operation, () => submit(choice.operation, choice.device), removing ? "danger" : "ink"));
      box.append(actions);
      panel.append(box);
      return;
    }
    if (candidates?.length) {
      const head = node("div", "obd-device__group");
      head.append(node("span", "obd-device__group-title", t.found), link("cancel", cancel));
      panel.append(head);
      for (const item of candidates) {
        row(item.name, "", [item.address, item.rssi + " dBm"], pill("select", () => {
          choice = { operation: "register", device: item };
          render();
        }));
      }
      return;
    }
    if (!registered) {
      note(row(t.title, "unregistered", [], status.stationary ? pill("scan", () => submit("scan"), "ink") : null),
        status.stationary ? "intro" : "stationary");
      return;
    }
    const phase = status.update?.state, moving = phase === "sending" || phase === "restarting";
    if (state === "connected" && !status.latest && !phase) details.splice(1, 0, t.upToDate);
    const main = row(t.title, state, details, state === "resting" ? pill("find", () => submit("find"), "ink") :
      status.latest && !moving && !status.started ? pill("update", () => submit("update"), "ink") : null);
    if (phase) note(main, phase, moving ? "is-busy" : "");
    else if (status.latest) note(main, "updateReady");
    else if (NOTES[state]) note(main, NOTES[state]);
    if (status.stationary && !moving) {
      const links = node("div", "obd-device__links");
      links.append(link("forget", () => {
        message("");
        choice = { operation: "forget" };
        render();
      }, true));
      main.append(links);
    }
  }

  function cancel() {
    choice = candidates = null;
    message("");
    render();
  }

  async function refresh() {
    if (fetching || busy || !root.isConnected || document.hidden || !root.getClientRects().length) return;
    const token = generation;
    fetching = true;
    try {
      const data = await request();
      loaded = true;
      if (token !== generation || JSON.stringify(data) === JSON.stringify(status)) return;
      if (status && (status.registered !== data.registered || !data.stationary || !data.supported)) choice = candidates = null;
      if (!status || (status.state !== data.state && notice.classList.contains("is-error"))) message("");
      status = data;
      render();
    } catch (e) {
      loaded = true;
      if (token !== generation) return;
      status = choice = candidates = null;
      message(e.message, true);
      render();
    } finally {
      fetching = false;
    }
  }

  async function submit(operation, device) {
    if (busy || !status) return;
    generation++;
    busy = { scan: "scanning", register: "registering", forget: "removing" }[operation] || "";
    message("");
    if (busy) render();
    try {
      const result = await request(operation, { address: device?.address });
      choice = candidates = null;
      if (operation === "scan") {
        candidates = result.devices;
        if (!candidates.length) message("empty");
      } else {
        message({ register: result.old ? "oldRegistered" : "registered", forget: "forgotten", find: "finding", update: "updating" }[operation], !!result.old);
        if (operation === "update") status = { ...status, update: { state: "sending", percent: 0 } };
        if (operation === "register") status = { ...status, registered: true, state: "starting", firmware: result.firmware, address: device.address };
        if (operation === "forget") status = { ...status, registered: false, state: "unregistered", firmware: null, address: null };
      }
    } catch (e) {
      choice = candidates = null;
      message(e.message, true);
    } finally {
      busy = "";
      render();
      await refresh();
    }
  }

  // Cached across tabs like the OBD rows: no network work while hidden, and stop once a new render replaces this panel.
  function poll() {
    if (!root.isConnected) return;
    refresh();
    setTimeout(poll, 2000);
  }
  if (globalThis.__CARROT_BOOTSTRAP__?.remoteAccess) {
    note(row(t.title, ""), "local");
    return;
  }
  render();
  requestAnimationFrame(poll);
}
