// The turn-signal test of Settings → Connected devices. One press flashes the exterior lamps (OBD dongle) and the car's
// cluster (ESP32 board) together, so the card shows the two side by side and says "linked" only when both went through.
const text = {
  ko: {
    title: "깜빡이 연동 시험", outside: "바깥 깜빡이", inside: "계기판", outsideBy: "OBD 동글", insideBy: "ESP32 보드", left: "왼쪽",
    hazard: "비상등", right: "오른쪽", ready: "준비됨", waiting: "시동을 켜면 연결돼요", loading: "확인 중", unregistered: "연결 필요", off: "제어 꺼짐", searching: "찾는 중",
    unavailable: "연결 안 됨", old: "펌웨어가 낮음", running: "켜는 중", ok: "성공", failed: "실패", skipped: "시험 안 함",
    hint: "누르면 바깥 깜빡이와 계기판이 같이 네 번 깜빡여요.", needBoth: "두 기기를 모두 연결하면 시험할 수 있어요.", needObd: "위에서 OBD 스캐너를 등록하면 시험할 수 있어요.",
    needBoard: "위에서 ESP32 보드를 연결하면 시험할 수 있어요.", needControl: "위의 'OBD 제어 켜기'를 켜면 시험할 수 있어요.",
    needIgnition: "시동을 켜고 P에 두면 시험할 수 있어요.", needWait: "기기 상태를 확인하고 있어요.", local: "콤마의 로컬 당근웹에서 시험할 수 있어요.",
    car: "GM 차에서만 사용할 수 있어요.", testing: "같이 켜고 있어요. 동글을 새로 연결하면 20초쯤 걸릴 수 있어요…",
    linked: "연동 성공! 차가 두 신호를 모두 받았어요. 바깥과 계기판이 같은 박자로 깜빡였는지 눈으로도 확인해 주세요.", error: "연결을 확인하고 다시 눌러 주세요.",
    obd_off: "OBD 제어가 꺼져 있어요. 위의 'OBD 제어 켜기'를 켜고 다시 눌러 주세요.", obd_unregistered: "OBD 스캐너가 등록되지 않았어요. 위에서 먼저 등록하세요.",
    no_dongle: "OBD 동글에 연결하지 못해 깜빡이를 켜지 못했어요. 동글 전원과 다른 앱의 연결을 확인하세요.", not_parked: "P에 두고 세운 뒤 다시 눌러 주세요.",
    driver: "깜빡이 레버나 비상등이 켜져 있어요. 끄고 다시 눌러 주세요.", lamps_busy: "콤마가 다른 등을 쓰는 중이에요. 잠시 뒤 다시 눌러 주세요.",
    lamps_failed: "차가 바깥 깜빡이 명령을 받지 않았어요. 잠시 뒤 다시 눌러 주세요.", cluster_offline: "바깥 깜빡이는 켜졌지만 보드 연결이 끊겨 계기판에는 보내지 못했어요.",
    cluster_old: "바깥 깜빡이는 켜졌지만 계기판 비상등은 보드 펌웨어 tx15부터 돼요.", cluster_failed: "바깥 깜빡이는 켜졌지만 보드가 계기판 신호를 내보내지 못했어요.",
    ignition: "시동을 켜고 P에 둔 뒤 다시 눌러 주세요.",
  },
  en: {
    title: "Turn signal link test", outside: "Exterior lamps", inside: "Cluster", outsideBy: "OBD dongle",
    insideBy: "ESP32 board", left: "Left", hazard: "Hazards", right: "Right", ready: "Ready", waiting: "Connects when the ignition is on", loading: "Checking",
    unregistered: "Not connected", off: "Control off", searching: "Searching", unavailable: "No link",
    old: "Old firmware", running: "Flashing", ok: "Passed", failed: "Failed", skipped: "Not tested",
    hint: "Flashes the exterior lamps and the cluster together, four times.",
    needBoth: "Connect both devices to run this test.", needObd: "Register the OBD scanner above to run this test.",
    needBoard: "Connect the ESP32 board above to run this test.",
    needControl: "Turn on 'OBD control' above to run this test.",
    needIgnition: "Turn the ignition on and shift to Park to run this test.", needWait: "Checking the devices.",
    local: "Run this test in the local Carrot web interface.", car: "Only available on a GM car.",
    testing: "Flashing both. Connecting the dongle first can take about 20 seconds…",
    linked: "Linked! The car took both signals. Check with your own eyes that the lamps and the cluster flashed in step.",
    error: "Check your connection and try again.", obd_off: "OBD control is off. Turn it on above and try again.",
    obd_unregistered: "No OBD scanner is registered. Register it above first.",
    no_dongle: "Could not reach the OBD dongle, so no lamp was lit. Check its power and other apps using it.",
    not_parked: "Stop, shift to Park and try again.",
    driver: "The turn signal lever or the hazards are on. Switch them off and try again.",
    lamps_busy: "The comma is using other lamps. Try again shortly.",
    lamps_failed: "The car did not take the exterior lamp command. Try again shortly.",
    cluster_offline: "The exterior lamps flashed, but the board lost its link, so the cluster got nothing.",
    cluster_old: "The exterior lamps flashed, but hazards on the cluster need board firmware tx15.",
    cluster_failed: "The exterior lamps flashed, but the board could not send the cluster signal.",
    ignition: "Turn the ignition on, shift to Park and try again.",
  },
  zh: {
    title: "转向灯联动测试", outside: "车外转向灯", inside: "仪表", outsideBy: "OBD 适配器", insideBy: "ESP32 板", left: "左侧", hazard: "双闪",
    right: "右侧", ready: "就绪", waiting: "启动车辆后会连接", loading: "确认中", unregistered: "需要连接", off: "控制已关闭", searching: "正在查找", unavailable: "未连接",
    old: "固件过旧", running: "正在点亮", ok: "成功", failed: "失败", skipped: "未测试", hint: "点按后车外转向灯和仪表会一起闪四次。",
    needBoth: "连接两个设备后即可测试。", needObd: "请先在上方注册 OBD 扫描仪。", needBoard: "请先在上方连接 ESP32 板。",
    needControl: "请先打开上方的“启用 OBD 控制”。", needIgnition: "启动车辆并挂入 P 挡后即可测试。", needWait: "正在确认设备状态。",
    local: "请在本地 Carrot 网页测试。", car: "仅适用于 GM 车型。", testing: "正在同时点亮。若需重新连接适配器，可能需要约 20 秒…",
    linked: "联动成功！车辆已接收两个信号。请再目视确认车外转向灯与仪表是否同步闪烁。", error: "请检查连接并重试。", obd_off: "OBD 控制已关闭，请在上方打开后再试。",
    obd_unregistered: "尚未注册 OBD 扫描仪，请先在上方注册。", no_dongle: "无法连接 OBD 适配器，未能点亮转向灯。请检查适配器电源及其他应用的连接。",
    not_parked: "请停车并挂入 P 挡后再试。", driver: "转向拨杆或双闪已打开，请关闭后再试。", lamps_busy: "comma 正在使用其他车灯，请稍后再试。",
    lamps_failed: "车辆未接受车外转向灯指令，请稍后再试。", cluster_offline: "车外转向灯已闪烁，但板子连接中断，未能发送到仪表。",
    cluster_old: "车外转向灯已闪烁，但仪表双闪需要板子固件 tx15。", cluster_failed: "车外转向灯已闪烁，但板子未能发送仪表信号。", ignition: "请启动车辆并挂入 P 挡后再试。",
  },
};

export const signalTestTitle = (language) => (text[language] || text.en).title;

const SIDES = ["left", "hazard", "right"];
const ICONS = {
  outside: "M3.5 15.5v-3l2-5.2a1.6 1.6 0 0 1 1.5-1h10a1.6 1.6 0 0 1 1.5 1l2 5.2v3M3.5 15.5h17M5 15.5v2.3h2.6v-2.3M16.4 15.5v2.3H19v-2.3M6.8 12.2h1.6M15.6 12.2h1.6",
  inside: "M5 18a8.6 8.6 0 1 1 14 0M12 13.6l3.4-4.4M12 5.6v1.6M5.2 12h1.6M17.2 12h1.6",
  left: "M10.5 5.5 4 12l6.5 6.5v-4H20v-5h-9.5z",
  right: "M13.5 5.5 20 12l-6.5 6.5v-4H4v-5h9.5z",
  hazard: "M12 4.5 3.5 19h17zM12 10l-3.4 5.8h6.8z",
};
// What each error says about the two: the lamps lit and the cluster did not, the lamps failed, or nothing was tried.
const LAMPS_FAILED = ["no_dongle", "lamps_failed"];

function obdState(obd, loaded) {
  if (!obd) return loaded ? "unavailable" : "loading";
  if (!obd.registered) return "unregistered";
  if (!obd.enabled) return "off";
  // with the ignition off the comma leaves the dongle alone, and it may be asleep: nothing is known to be ready yet.
  // With it on the dongle connects on demand: a link that is down now is no reason to wait.
  return obd.started ? "ready" : "waiting";
}

function boardState(board, loaded) {
  if (!board) return loaded ? "unavailable" : "loading";
  if (!board.registered) return "unregistered";
  return { connected: "ready", searching: "searching", starting: "searching", old_firmware: "old" }[board.state] || "unavailable";
}

/** The card from what the two panels above know and how the last press went: a state for each device, the line under the
 * buttons ({key, tone}) and whether the buttons can be pressed. */
export function signalTestView({ obd = null, board = null, obdLoaded = false, boardLoaded = false, running = false, result = "", remote = false } = {}) {
  let outside = obdState(obd, obdLoaded), inside = boardState(board, boardLoaded);
  const idle = (key) => ({ outside, inside, line: { key, tone: "" }, enabled: false, linked: false });
  if (remote) return { ...idle("local"), outside: "", inside: "" };
  if (running) return { outside: "running", inside: "running", line: { key: "testing", tone: "busy" }, enabled: false, linked: false };
  if ((obd && !obd.supported) || (board && !board.supported)) return { ...idle("car"), outside: "", inside: "" };
  let need = "";
  if (outside === "loading" || inside === "loading") need = "needWait";
  else if (outside === "unregistered" && inside === "unregistered") need = "needBoth";
  else if (outside === "unregistered" || outside === "unavailable") need = "needObd";
  else if (outside === "off") need = "needControl";
  else if (inside !== "ready") need = "needBoard";
  else if (!board.started || outside === "waiting") need = "needIgnition";
  const enabled = !need;
  if (!result) return { ...idle(need || "hint"), enabled };
  const linked = result === "linked";
  if (linked) outside = inside = "ok";
  else if (result.startsWith("cluster_")) [outside, inside] = ["ok", "failed"];
  else if (LAMPS_FAILED.includes(result)) [outside, inside] = ["failed", "skipped"];
  return { outside, inside, line: { key: result, tone: linked ? "good" : "bad" }, enabled, linked };
}

async function request(side) {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 95000);
  try {
    const response = await fetch("/api/lowcan/board/signal", {
      method: "POST", cache: "no-store", signal: controller.signal,
      headers: { "Content-Type": "application/json" }, body: JSON.stringify({ side }),
    });
    if (response.status === 403) return "local";
    const data = await response.json();
    return response.ok && data.ok ? "linked" : data.error || "error";
  } catch {
    return "error";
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

function icon(name) {
  const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
  svg.setAttribute("viewBox", "0 0 24 24");
  svg.setAttribute("aria-hidden", "true");
  svg.classList.add("signal-test__icon");
  const path = document.createElementNS("http://www.w3.org/2000/svg", "path");
  path.setAttribute("d", ICONS[name]);
  svg.append(path);
  return svg;
}

export function mountSignalTest(parent, language) {
  const t = text[language] || text.en;
  const root = node("section", "obd-device signal-test");
  root.setAttribute("aria-label", t.title);

  const pair = node("div", "signal-test__pair");
  const tile = (name) => {
    const el = node("div", "signal-test__tile");
    const state = node("span", "signal-test__state");
    el.append(icon(name), node("strong", "signal-test__name", t[name]), node("span", "signal-test__by", t[name + "By"]), state);
    return { el, state };
  };
  const outside = tile("outside"), inside = tile("inside");
  pair.append(outside.el, node("span", "signal-test__link"), inside.el);

  const sides = node("div", "signal-test__sides");
  const buttons = SIDES.map((side) => {
    const el = node("button", "signal-test__button");
    el.type = "button";
    el.append(icon(side), node("span", "", t[side]));
    el.onclick = () => press(side);
    sides.append(el);
    return el;
  });
  const line = node("p", "signal-test__line");
  line.setAttribute("role", "status");
  root.append(pair, sides, line);
  parent.append(root);

  const now = { remote: Boolean(globalThis.__CARROT_BOOTSTRAP__?.remoteAccess), running: false, result: "" };

  function render() {
    const view = signalTestView(now);
    for (const [part, state] of [[outside, view.outside], [inside, view.inside]]) {
      part.el.dataset.state = state;
      part.state.textContent = t[state] || "";
    }
    pair.classList.toggle("is-linked", view.linked);
    buttons.forEach((el) => { el.disabled = !view.enabled; });
    const said = t[view.line.key] || t.error;
    if (line.textContent !== said) line.textContent = said;
    line.dataset.tone = view.line.tone;
  }

  async function press(side) {
    if (now.running || !signalTestView(now).enabled) return;
    now.running = true;
    now.result = "";
    render();
    root.scrollIntoView({ block: "nearest", behavior: "smooth" });   // the outcome is told under the buttons
    now.result = await request(side);
    now.running = false;
    render();
    root.scrollIntoView({ block: "nearest", behavior: "smooth" });
  }

  render();
  return {
    update(change) {
      const before = signalTestView({ ...now, result: "", running: false });
      Object.assign(now, change);
      const after = signalTestView({ ...now, result: "", running: false });
      // a device came or went, or the car was switched on or off: the last outcome is no longer about now
      if (before.line.key !== after.line.key) now.result = "";
      render();
    },
  };
}
