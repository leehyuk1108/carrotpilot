const text = {
  ko: {
    title: "OBD 스캐너", unregistered: "미등록", connected: "연결됨", disconnected: "연결 끊김",
    standby: "연결 대기", disabled: "제어 꺼짐", releasing: "제어 반환 중", unsupported: "지원 대상 아님",
    offline: "상태 확인 불가", loading: "확인 중", scan: "스캐너 찾기", scanOther: "다른 스캐너 찾기", reconnect: "재연결",
    forget: "등록 해제", register: "등록", cancel: "취소", select: "선택",
    scanning: "주변 스캐너를 찾고 있어요…", checking: "동글 응답을 확인하고 있어요…", removing: "등록을 해제하고 있어요…",
    intro: "시동을 켜고 P에 둔 뒤, 내 차의 블루투스 OBD 동글을 찾아 등록하세요. ELM327 명령에 응답하는 블루투스 동글이면 이름과 상관없이, 클래식이든 BLE든 쓸 수 있어요.",
    waiting: "시동을 켜면 연결돼요.", ready: "OBD 기능을 사용할 때 이 스캐너에 자동으로 연결해요.",
    off: "OBD 제어를 켜면 등록한 스캐너에 자동으로 연결해요.",
    inUse: "스캐너를 바꾸거나 해제하려면 위의 OBD 제어를 끄고 연결이 끝날 때까지 기다려 주세요.",
    stationary: "정차 후 주행 보조를 해제해야 기기를 관리할 수 있어요.",
    car: "GM 차에서만 사용할 수 있어요. 차량 인식 상태를 확인하세요.",
    found: "검색 결과", compare: "주변 블루투스 기기가 모두 보여요. 등록할 때 ELM327 응답을 확인해요. 이름이 같아도 주소가 다를 수 있으니 내 차의 동글 주소를 확인하세요.",
    known: "이미 등록한 스캐너만 찾았어요.",
    empty: "스캐너를 찾지 못했어요. 시동을 켜고 폰의 OBD 앱 연결을 끊은 뒤 다시 검색하세요.",
    confirm: "이 스캐너를 등록할까요?", replace: "기존 스캐너를 이 기기로 교체할까요?",
    remove: "등록을 해제하면 자동 연결이 중단돼요. 해제할까요?",
    registered: "응답을 확인하고 등록했어요.", reconnected: "스캐너 응답을 확인했어요. OBD 기능을 쓸 때 연결을 유지해요.",
    forgotten: "등록을 해제했어요.", probe: "ELM327 응답을 받지 못했어요. ELM327 동글인지, 전원과 다른 앱의 연결을 확인하세요.",
    expired: "검색 결과가 만료됐어요. 다시 검색하세요.", changed: "등록 정보가 바뀌었어요. 다시 확인하세요.",
    bluetooth: "웹설정 도구 → 블루투스에서 콤마의 블루투스를 켜고 다시 검색하세요.", busy: "다른 블루투스 작업이 끝나면 다시 시도하세요.",
    storage: "등록 정보를 저장하지 못했어요.", local: "콤마의 로컬 웹설정에서 관리할 수 있어요.",
    error: "연결을 확인하고 다시 시도하세요.",
  },
  en: {
    title: "OBD scanner", unregistered: "Not registered", connected: "Connected", disconnected: "Disconnected",
    standby: "Standby", disabled: "Control off", releasing: "Releasing control", unsupported: "Unsupported",
    offline: "Unavailable", loading: "Loading", scan: "Find scanners", scanOther: "Find another scanner", reconnect: "Reconnect",
    forget: "Forget", register: "Register", cancel: "Cancel", select: "Select",
    scanning: "Searching nearby…", checking: "Checking scanner response…", removing: "Removing registration…",
    intro: "Turn the ignition on and shift to Park. Find your Bluetooth OBD adapter. Any Bluetooth adapter that answers ELM327 commands works, classic or BLE, whatever its name.",
    waiting: "Connects when the ignition is on.", ready: "Connects to this scanner automatically when an OBD feature needs it.",
    off: "Turn on OBD control to enable automatic connection.",
    inUse: "To change or forget the scanner, switch off OBD control above and wait for it to disconnect.",
    stationary: "Stop and disengage driving assistance to manage devices.", car: "Only available on a recognized GM car.",
    found: "Nearby scanners", compare: "Every nearby Bluetooth device is listed; registering checks for an ELM327 answer. Names can match, so check the address is your adapter's.",
    known: "Only your registered scanner was found.",
    empty: "No scanners found. Check ignition, disconnect other OBD apps and search again.",
    confirm: "Register this scanner?", replace: "Replace your current scanner with this one?",
    remove: "Forget this scanner and stop automatic connections?",
    registered: "Scanner verified and registered.", reconnected: "Scanner responded. The connection stays open while in use.",
    forgotten: "Registration removed.", probe: "No ELM327 answer. Check it is an ELM327 adapter, its power, and disconnect other OBD apps.",
    expired: "Results expired. Search again.", changed: "Registration changed. Check the current scanner.",
    bluetooth: "Enable Bluetooth under Tools → Bluetooth and try again.", busy: "Bluetooth is busy. Try again shortly.",
    storage: "Could not save registration.", local: "Manage scanners in the local Carrot web interface.",
    error: "Check your connection and try again.",
  },
  zh: {
    title: "OBD 扫描仪", unregistered: "未注册", connected: "已连接", disconnected: "已断开",
    standby: "待连接", disabled: "控制已关闭", releasing: "正在交还控制权", unsupported: "不支持",
    offline: "状态未知", loading: "加载中", scan: "查找扫描仪", scanOther: "查找其他扫描仪", reconnect: "重新连接",
    forget: "取消注册", register: "注册", cancel: "取消", select: "选择",
    scanning: "正在搜索附近的设备…", checking: "正在确认扫描仪响应…", removing: "正在取消注册…",
    intro: "启动车辆并挂入 P 挡，查找本车的蓝牙 OBD 适配器。只要是能响应 ELM327 指令的蓝牙适配器（经典蓝牙或 BLE），名称不限都可使用。",
    waiting: "启动车辆后会连接。", ready: "使用 OBD 功能时会自动连接此扫描仪。", off: "打开 OBD 控制后会自动连接。",
    inUse: "若要更换或取消注册，请关闭上方的 OBD 控制并等待连接断开。",
    stationary: "停车并退出驾驶辅助后才能管理设备。", car: "仅适用于已识别的 GM 车型。",
    found: "附近的扫描仪", compare: "会列出附近所有蓝牙设备，注册时会确认 ELM327 响应。名称可能相同，请核对本车适配器地址。",
    known: "只找到了已注册的扫描仪。",
    empty: "未找到扫描仪。请启动车辆，断开其他 OBD 应用并重新搜索。",
    confirm: "要注册此扫描仪吗？", replace: "要将原扫描仪换成此设备吗？", remove: "取消注册并停止自动连接吗？",
    registered: "已验证并注册扫描仪。", reconnected: "扫描仪响应正常。使用 OBD 功能时会保持连接。",
    forgotten: "已取消注册。", probe: "未收到 ELM327 响应。请确认是 ELM327 适配器，并检查电源、断开其他 OBD 应用。",
    expired: "结果已过期，请重新搜索。", changed: "注册信息已变更，请重新确认。",
    bluetooth: "请在工具 → 蓝牙中打开蓝牙后重试。", busy: "蓝牙正忙，请稍后再试。",
    storage: "无法保存注册信息。", local: "请在本地 Carrot 网页管理扫描仪。", error: "请检查连接并重试。",
  },
};

async function request(operation, body) {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), operation ? 45000 : 5500);
  try {
    const response = await fetch("/api/obd/device" + (operation ? "/" + operation : ""), {
      cache: "no-store", signal: controller.signal,
      ...(operation ? { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) } : {}),
    });
    if (response.status === 403) throw new Error("local");
    const data = await response.json();
    if (!response.ok || !data.ok) throw new Error(data.error || "error");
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

// Rows in the Bluetooth sheet's 2026-11-27 design, set inside the settings card under the OBD switch: the device
// name over "state · address", one plain note, quiet links for the rest, a pill on the right for the one thing the
// row is for (ink when it is the next step, fill otherwise), red only for forgetting the scanner.
export function mountObdDevices(parent, language, onStatus = () => {}) {
  const t = text[language] || text.en;
  const root = node("section", "obd-device");
  root.setAttribute("aria-label", t.title);
  const panel = node("div", "obd-device__panel");
  const notice = node("p", "obd-device__notice");
  notice.setAttribute("role", "status");
  root.append(panel, notice);
  parent.append(root);

  let status = null, candidates = null, choice = null, busy = "", fetching = false, loaded = false;
  let generation = 0;
  const address = () => status?.registered?.address || null;

  function message(key, isError = false) {
    notice.textContent = key ? (t[key] || t.error) : "";
    notice.classList.toggle("is-error", isError);
  }

  function pill(label, action, kind = "fill") {
    const el = node("button", "obd-device__pill obd-device__pill--" + kind, t[label]);
    el.type = "button";
    el.onclick = action;
    return el;
  }

  function link(label, action, danger = false) {
    const el = node("button", "obd-device__link" + (danger ? " obd-device__link--danger" : ""), t[label]);
    el.type = "button";
    el.onclick = action;
    return el;
  }

  // name over "state · address" (or just the address for a search result); returns the column for notes and links
  function row(device, state, side) {
    const line = node("div", "obd-device__row");
    const main = node("div", "obd-device__main");
    main.append(node("strong", "obd-device__name", (device?.name || t.title) + (device?.transport === "ble" ? " (BLE)" : "")));
    const sub = node("span", "obd-device__sub");
    if (state) {
      const label = node("span", "obd-device__state", t[state] || t.offline);
      label.dataset.state = state;
      label.setAttribute("role", "status");
      sub.append(label);
    }
    if (device?.address) sub.append(node("span", "obd-device__address", device.address));
    main.append(sub);
    line.append(main);
    if (side) line.append(side);
    panel.append(line);
    return main;
  }

  function note(main, key, className = "") {
    main.append(node("span", "obd-device__note" + (className ? " " + className : ""), t[key]));
  }

  function render() {
    onStatus(status, loaded);
    panel.replaceChildren();
    if (!status) {
      row(null, loaded ? "offline" : "loading");
      return;
    }
    const state = status.state || "offline";
    const device = status.registered;
    const blocked = !status.supported ? "car" : !status.stationary ? "stationary"
      : ["connected", "releasing"].includes(state) ? "inUse" : "";
    if (busy || blocked) {
      note(row(device, state), busy || blocked, busy ? "is-busy" : "");
      return;
    }
    if (choice) {
      const removing = choice.operation === "forget";
      if (device) row(device, state);
      const box = node("div", "obd-device__confirm");
      box.append(node("strong", "obd-device__question", t[removing ? "remove" : device ? "replace" : "confirm"]));
      if (!removing) {
        const who = node("span", "obd-device__sub");
        who.append(node("span", "obd-device__chosen", choice.device.name || t.title),
          node("span", "obd-device__address", choice.device.address));
        box.append(who);
      }
      const actions = node("div", "obd-device__actions");
      actions.append(pill("cancel", cancel), pill(choice.operation, () => submit(choice.operation, choice.device),
        removing ? "danger" : "ink"));
      box.append(actions);
      panel.append(box);
      return;
    }
    if (candidates?.length) {
      row(device, device ? state : "unregistered");
      const head = node("div", "obd-device__group");
      head.append(node("span", "obd-device__group-title", t.found), link("cancel", cancel));
      panel.append(head, node("p", "obd-device__caption", t.compare));
      for (const item of candidates) {
        row(item, "", pill("select", () => {
          choice = { operation: "register", device: item };
          render();
        }));
      }
      return;
    }
    if (!device) {
      note(row(null, "unregistered", pill("scan", () => submit("scan"), "ink")), "intro");
      return;
    }
    const main = row(device, state, status.enabled ? pill("reconnect", () => submit("reconnect")) : null);
    note(main, !status.enabled ? "off" : status.started ? "ready" : "waiting");
    const links = node("div", "obd-device__links");
    links.append(link("scanOther", () => submit("scan")), link("forget", () => {
      message("");
      choice = { operation: "forget" };
      render();
    }, true));
    main.append(links);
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
      if (status && (address() !== (data.registered?.address || null) || !data.stationary || !data.supported ||
          ["connected", "releasing"].includes(data.state))) {
        choice = candidates = null;
        message("");
      }
      if (!status) message("");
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
    busy = operation === "scan" ? "scanning" : operation === "forget" ? "removing" : "checking";
    message("");
    render();
    try {
      const result = await request(operation, { expected: address(), address: device?.address });
      choice = candidates = null;
      if (operation === "scan") {
        candidates = result.devices.filter(item => item.address !== address());
        if (!candidates.length) message(result.devices.length ? "known" : "empty");
      } else {
        message({ register: "registered", forget: "forgotten", reconnect: "reconnected" }[operation]);
        status = { ...status, registered: operation === "register" ? device : operation === "forget" ? null : status.registered,
          state: operation === "forget" ? "unregistered" : "standby" };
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

  // The settings page is cached across tabs. Do no network work while hidden,
  // and stop polling as soon as a new settings render replaces this panel.
  function poll() {
    if (!root.isConnected) return;
    refresh();
    setTimeout(poll, 2000);
  }
  if (globalThis.__CARROT_BOOTSTRAP__?.remoteAccess) {
    note(row(null, ""), "local");
    return;
  }
  render();
  requestAnimationFrame(poll);
}
