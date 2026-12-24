// The phone that opens the doors when it comes near and locks them when it leaves (server/features/phone_doors.py), as one more
// row under the ESP32 board in Settings → Connected devices, there only while a board is registered. The phone works like a car
// key, so the comma takes one only with the ignition on in P. Nothing here opens a door. Sensitivity is set in the phone app.
const text = {
  ko: {
    title: "근접도어 폰", unregistered: "미등록", near: "폰이 보임", away: "폰이 안 보임", driving: "쉬는 중", starting: "준비 중",
    phones: "폰 등록", select: "선택", register: "등록", cancel: "취소", forget: "등록 해제",
    listing: "짝지은 폰을 확인하고 있어요…", registering: "폰과 앱을 확인하고 있어요. 20초쯤 걸려요…", removing: "등록을 해제하고 있어요…",
    intro: "등록한 폰을 들고 걸어오면 문이 열리고, 멀어지면 잠겨요. My Traverse Next 앱을 깐 안드로이드 폰 한 대를 쓸 수 있어요.",
    ignition: "시동을 켜고 P에 세워 둔 동안에만 등록할 수 있어요. 등록한 폰은 차 열쇠처럼 문을 열기 때문이에요.",
    ready: "걸어오면 문이 열리고, 멀어지면 잠겨요. 감도는 폰 앱의 설정에서 바꿀 수 있어요.",
    found: "콤마와 짝지은 폰", empty: "콤마와 짝지은 폰이 없어요. 웹설정 도구 → 블루투스에서 폰을 먼저 짝지어 주세요.",
    confirm: "이 폰으로 문을 열고 잠글까요?", remove: "해제하면 폰이 가까이 와도 문이 열리거나 잠기지 않아요. 해제할까요?",
    registered: "등록했어요. 시동을 끄고 내리면 작동해요.", forgotten: "등록을 해제했어요.",
    unreachable: "폰이 답하지 않아요. 폰을 차 안에 두고 블루투스가 켜져 있는지 확인하세요.",
    insecure: "안전하게 연결되지 않아요. 도구 → 블루투스에서 이 폰을 지우고 다시 짝지어 주세요.",
    app: "폰 앱이 답하지 않아요. My Traverse Next 앱을 열어 둔 채 다시 등록하세요.",
    expired: "콤마와 짝지은 폰이 아니에요. 도구 → 블루투스에서 다시 짝지어 주세요.", changed: "등록 정보가 바뀌었어요. 다시 확인하세요.",
    board: "ESP32 보드를 먼저 연결하세요.", unsupported: "GM 차에서만 사용할 수 있어요.",
    bluetooth: "웹설정 도구 → 블루투스에서 콤마의 블루투스를 켜세요.", busy: "다른 블루투스 작업이 끝나면 다시 시도하세요.",
    storage: "등록 정보를 저장하지 못했어요.", error: "연결을 확인하고 다시 시도하세요.",
  },
  en: {
    title: "Phone for the doors", unregistered: "Not registered", near: "Phone in range", away: "Phone out of range", driving: "Resting", starting: "Getting ready",
    phones: "Register phone", select: "Select", register: "Register", cancel: "Cancel", forget: "Forget",
    listing: "Looking up paired phones…", registering: "Checking the phone and its app. This takes about 20 seconds…", removing: "Removing registration…",
    intro: "The doors unlock when you walk up with the registered phone and lock when you leave. One Android phone with the My Traverse Next app can be used.",
    ignition: "A phone can only be registered with the ignition on in P, because it opens the doors like a car key.",
    ready: "The doors unlock when you walk up and lock when you leave. Set the sensitivity in the phone app's settings.",
    found: "Phones paired with the comma", empty: "No phone is paired with the comma. Pair it first under Tools → Bluetooth.",
    confirm: "Unlock and lock the doors with this phone?", remove: "The doors will no longer unlock or lock with this phone. Forget it?",
    registered: "Phone registered. It works once you switch off and get out.", forgotten: "Registration removed.",
    unreachable: "The phone did not answer. Keep it in the car with Bluetooth on.",
    insecure: "No secure connection. Remove this phone under Tools → Bluetooth and pair it again.",
    app: "The phone app did not answer. Open My Traverse Next and register again.",
    expired: "This phone is not paired with the comma. Pair it again under Tools → Bluetooth.", changed: "Registration changed. Check it again.",
    board: "Connect the ESP32 board first.", unsupported: "Only available on a GM car.",
    bluetooth: "Enable Bluetooth under Tools → Bluetooth.", busy: "Bluetooth is busy. Try again shortly.",
    storage: "Could not save registration.", error: "Check your connection and try again.",
  },
  zh: {
    title: "感应开门手机", unregistered: "未注册", near: "手机在附近", away: "手机不在附近", driving: "休息中", starting: "准备中",
    phones: "注册手机", select: "选择", register: "注册", cancel: "取消", forget: "取消注册",
    listing: "正在查看已配对的手机…", registering: "正在检查手机和应用，大约需要 20 秒…", removing: "正在取消注册…",
    intro: "带着已注册的手机走近时车门解锁，离开后上锁。可使用一部装有 My Traverse Next 应用的安卓手机。",
    ignition: "只有在打开点火并挂 P 挡停车时才能注册，因为注册的手机像车钥匙一样能开门。",
    ready: "走近时车门解锁，离开后上锁。灵敏度可在手机应用的设置中调整。",
    found: "已与 comma 配对的手机", empty: "没有与 comma 配对的手机。请先在工具 → 蓝牙中配对。",
    confirm: "要用此手机开关车门锁吗？", remove: "取消后，手机靠近时车门不再解锁或上锁。要取消注册吗？",
    registered: "已注册。熄火下车后即可使用。", forgotten: "已取消注册。",
    unreachable: "手机没有响应。请把手机放在车内并打开蓝牙。",
    insecure: "无法建立安全连接。请在工具 → 蓝牙中删除此手机后重新配对。",
    app: "手机应用没有响应。请打开 My Traverse Next 后重新注册。",
    expired: "此手机未与 comma 配对。请在工具 → 蓝牙中重新配对。", changed: "注册信息已变更，请重新确认。",
    board: "请先连接 ESP32 板。", unsupported: "仅适用于 GM 车型。",
    bluetooth: "请在工具 → 蓝牙中打开 comma 的蓝牙。", busy: "蓝牙正忙，请稍后再试。",
    storage: "无法保存注册信息。", error: "请检查连接并重试。",
  },
};

async function request(operation, body = {}) {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), operation ? 45000 : 8000);
  try {
    const response = await fetch("/api/phone-doors" + (operation ? "/" + operation : ""), {
      cache: "no-store", signal: controller.signal,
      ...(operation ? { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) } : {}),
    });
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

export function mountPhoneDoor(parent, language) {
  if (globalThis.__CARROT_BOOTSTRAP__?.remoteAccess) return;
  const t = text[language] || text.en;
  const root = node("section", "obd-device");
  root.setAttribute("aria-label", t.title);
  root.hidden = true;
  const panel = node("div", "obd-device__panel");
  const notice = node("p", "obd-device__notice");
  notice.setAttribute("role", "status");
  root.append(panel, notice);
  parent.append(root);

  let status = null, phones = null, choice = null, busy = "", fetching = false, generation = 0;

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

  function row(name, state, detail, side) {
    const line = node("div", "obd-device__row");
    const main = node("div", "obd-device__main");
    main.append(node("strong", "obd-device__name", name));
    const sub = node("span", "obd-device__sub");
    if (state) {
      const label = node("span", "obd-device__state", t[state]);
      label.dataset.state = state === "near" ? "connected" : state;
      label.setAttribute("role", "status");
      sub.append(label);
    }
    if (detail) sub.append(node("span", "obd-device__address", detail));
    if (sub.childNodes.length) main.append(sub);
    line.append(main);
    if (side) line.append(side);
    panel.append(line);
    return main;
  }
  const note = (main, key, className = "") => main.append(node("span", "obd-device__note" + className, t[key]));

  function confirm() {
    const removing = choice.operation === "forget";
    const box = node("div", "obd-device__confirm");
    box.append(node("strong", "obd-device__question", t[removing ? "remove" : "confirm"]));
    if (!removing) {
      const who = node("span", "obd-device__sub");
      who.append(node("span", "obd-device__chosen", choice.phone.name));
      box.append(who);
    }
    const actions = node("div", "obd-device__actions");
    actions.append(pill("cancel", cancel), pill(choice.operation, () => submit(choice.operation, choice.phone), removing ? "danger" : "ink"));
    box.append(actions);
    panel.append(box);
  }

  function render() {
    root.hidden = !status?.supported || !status.board;
    panel.replaceChildren();
    if (root.hidden) return;
    const { state, registered, name, parked } = status;
    if (busy) note(row(t.title, state, name), busy, " is-busy");
    else if (choice) {
      if (registered) row(t.title, state, name);
      confirm();
    } else if (phones?.length) {
      const head = node("div", "obd-device__group");
      head.append(node("span", "obd-device__group-title", t.found), link("cancel", cancel));
      panel.append(head);
      for (const phone of phones) {
        row(phone.name, "", phone.address, pill("select", () => {
          choice = { operation: "register", phone };
          render();
        }));
      }
    } else if (!registered) {
      const main = row(t.title, state, "", parked ? pill("phones", () => submit("phones"), "ink") : null);
      note(main, "intro");
      if (!parked) note(main, "ignition");
    } else {
      const main = row(t.title, state, name);
      note(main, "ready");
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
    choice = phones = null;
    message("");
    render();
  }

  // Hidden by itself while there is no board, so the page around it says whether anybody is looking.
  async function refresh() {
    if (fetching || busy || !root.isConnected || document.hidden || !parent.getClientRects().length) return;
    const token = generation;
    fetching = true;
    let data = null;
    try {
      data = await request();
    } catch {
      // The board's row above says that the comma does not answer.
    }
    fetching = false;
    if (token !== generation || JSON.stringify(data) === JSON.stringify(status)) return;
    if (!data || data.registered !== status?.registered || (!data.registered && !data.parked)) choice = phones = null;
    status = data;
    render();
  }

  async function submit(operation, phone) {
    if (busy || !status) return;
    generation++;
    busy = { phones: "listing", register: "registering", forget: "removing" }[operation];
    message("");
    render();
    try {
      const result = await request(operation, { address: phone?.address });
      choice = phones = null;
      if (operation === "phones") {
        phones = result.phones;
        if (!phones.length) message("empty", true);
      } else {
        message(operation === "register" ? "registered" : "forgotten");
        status = operation === "register" ? { ...status, registered: true, state: "starting", name: phone.name } : { ...status, registered: false, state: "unregistered", name: null };
      }
    } catch (e) {
      choice = phones = null;
      message(e.message, true);
    } finally {
      busy = "";
      render();
      await refresh();
    }
  }

  function poll() {
    if (!root.isConnected) return;
    refresh();
    setTimeout(poll, 2000);
  }
  requestAnimationFrame(poll);
}
