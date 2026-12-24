// Tools → Bluetooth: under every paired phone, the switch that makes it the phone of the proximity lock (server/features/
// phone_doors.py): the doors open when it is carried up to the car and lock when it leaves. There only on a car whose doors the
// comma can work: with the ESP32 board, or without one through the Multipack account in the phone's app. One phone at a time; switching another one on takes it over. The phone works like a car key, so the comma
// takes one only with the ignition on in P. Nothing here opens a door. The sensitivity is set in the phone app.
const WORDS = {
  ko: {
    title: "근접도어 폰으로 쓰기", about: "이 폰을 들고 걸어오면 문이 열리고, 멀어지면 잠겨요.",
    byPhone: "문은 이 폰의 멀티팩으로 여닫아요.",
    ignition: "시동을 켜고 P에 세워 두면 켤 수 있어요.", near: "폰이 보임", away: "폰이 안 보임",
    registering: "폰과 앱을 확인하고 있어요. 20초쯤 걸려요…",
    sure: "끄면 시동을 켜고 P에 세워야 다시 켤 수 있어요. 끄려면 한 번 더 누르세요.",
    unreachable: "폰이 답하지 않아요. 폰을 차 안에 두고 블루투스가 켜져 있는지 확인하세요.",
    insecure: "안전하게 연결되지 않아요. 이 폰을 등록 해제하고 다시 페어링하세요.",
    app: "폰 앱이 답하지 않아요. HLINK 앱을 연 채로 다시 켜세요.",
    oldApp: "HLINK 앱을 최신으로 업데이트한 뒤 다시 켜세요.",
    multipack: "이 차에는 ESP32 보드가 없어 멀티팩으로 여닫아요. HLINK 앱 설정에서 멀티팩에 로그인한 뒤 다시 켜세요.",
    key: "HLINK 앱에 들어 있는 키가 이 콤마의 키와 달라요. 앱에 이 콤마의 HLINK 키를 넣은 뒤 다시 켜세요.",
    expired: "페어링 정보가 없어요. 다시 페어링하세요.", changed: "그사이 바뀌었어요. 다시 확인하세요.",
    board: "ESP32 보드를 먼저 연결하세요.", unsupported: "GM 차에서만 쓸 수 있어요.", busy: "다른 블루투스 작업이 끝나면 다시 켜세요.",
    bluetooth: "블루투스를 켜고 다시 하세요.", storage: "저장하지 못했어요. 다시 하세요.", error: "콤마가 답하지 않아요. 다시 하세요.",
  },
  en: {
    title: "Use for the proximity lock", about: "The doors unlock when you walk up with this phone and lock when you leave.",
    byPhone: "This phone works the doors through Multipack.",
    ignition: "It can be switched on with the ignition on in P.", near: "Phone in range", away: "Phone out of range",
    registering: "Checking the phone and its app. This takes about 20 seconds…",
    sure: "Once off, it can only be switched on again with the ignition on in P. Tap once more to switch it off.",
    unreachable: "The phone did not answer. Keep it in the car with Bluetooth on.",
    insecure: "No secure connection. Forget this phone and pair it again.",
    app: "The phone app did not answer. Open HLINK and switch this on again.",
    oldApp: "Update the HLINK app and switch this on again.",
    multipack: "Without the ESP32 board the doors go through Multipack. Sign in to it in the HLINK app's settings and try again.",
    key: "The HLINK app holds the key of another comma. Enter this comma's HLINK key there and try again.",
    expired: "The pairing is gone. Pair the phone again.", changed: "It changed meanwhile. Check it again.",
    board: "Connect the ESP32 board first.", unsupported: "Only available on a GM car.", busy: "Bluetooth is busy. Try again shortly.",
    bluetooth: "Turn Bluetooth on and try again.", storage: "Could not save it. Try again.", error: "The comma did not answer. Try again.",
  },
};
const SURE_MS = 8000;

async function request(operation, address) {
  const controller = new AbortController(), timeout = setTimeout(() => controller.abort(), operation ? 45000 : 8000);
  try {
    const response = await fetch(`/api/phone-doors${operation ? `/${operation}` : ""}`, { cache: "no-store", signal: controller.signal,
      ...(operation ? { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ address }) } : {}) });
    const data = await response.json();
    if (!response.ok || !data.ok) throw new Error(data.error);
    return data;
  } finally { clearTimeout(timeout); }
}

// element, run: the sheet's own. run(action) holds the sheet's other buttons while the action goes on, then reads everything again.
export function createPhoneDoor({ language, element, run, render }) {
  const t = (key) => WORDS[language][key] || WORDS[language].error;
  let status = null, note = null;   // note: { address, key, until } what the last tap came to, under that phone
  const same = (a, b) => String(a || "").toUpperCase() === String(b || "").toUpperCase();
  function told(address) {
    if (!note || !same(note.address, address) || note.until < Date.now()) return null;
    return status.parked && ["needsIgnition", "sure"].includes(note.key) ? null : note.key;   // in P now: nothing left to say
  }

  async function refresh() {
    try { status = await request(); } catch { /* the sheet itself says that the comma does not answer */ }
  }

  async function tap(address) {
    const on = same(status.address, address), sure = told(address) === "sure";
    if (on && !status.parked && !sure) { note = { address, key: "sure", until: Date.now() + SURE_MS }; return render(); }
    if (!on && !status.parked) { note = { address, key: "needsIgnition" }; return render(); }
    note = on ? null : { address, key: "registering" };
    await run(async () => {
      render();
      try {
        await request(on ? "forget" : "register", address);
        note = null;
        status = { ...status, address: on ? null : address, state: null };
      } catch (error) { note = { address, key: error.message || "error" }; }
    });
  }

  function row(device) {
    if (!status?.supported || !status.doors || !device.paired || !device.phone || device.bonded === false) return null;
    const on = same(status.address, device.address), key = told(device.address);
    const line = element("button", null, "bt-row bt-row--switch bt-row--of"), main = element("div", null, "bt-row__main");
    line.type = "button"; line.dataset.state = on ? "on" : "off";
    line.setAttribute("role", "switch"); line.setAttribute("aria-checked", String(on));
    line.dataset.mutation = line.dataset.windsDown = "true";   // held while the sheet is busy; what it needs of the car it says itself
    main.append(element("span", t("title"), "bt-row__label"));
    const plain = !key || key === "registering", needs = key === "needsIgnition";
    const text = key === "registering" ? t(key) : needs ? t("ignition") : key ? t(key)
      : [on && ["near", "away"].includes(status.state) && `${t(status.state)} ·`, t("about"), status.doors === "phone" && t("byPhone"), !on && !status.parked && t("ignition")].filter(Boolean).join(" ");
    main.append(element("span", text, `bt-row__note${plain ? "" : " is-warn"}`));
    line.append(main); line.onclick = () => tap(device.address);
    return line;
  }

  // Whatever row() shows, for the sheet to tell whether to draw its lists again.
  const signature = () => [status?.supported, status?.doors, status?.parked, status?.address, status?.state, note && told(note.address)];
  return { refresh, row, signature };
}
