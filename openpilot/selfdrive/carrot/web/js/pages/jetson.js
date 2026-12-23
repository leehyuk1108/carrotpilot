"use strict";

let jetsonPanelState = null;
let jetsonPanelTimer = null;
let jetsonPanelLoading = false;
let jetsonPanelDirty = false;
let jetsonChoiceBusy = false;
let jetsonChoiceDirty = false;
let jetsonChoiceRevision = 0;

function renderJetsonPanel() {
  return `<section id="jetsonPanel" class="remote-support" aria-label="Jetson 상태 및 설정">
    <div class="remote-support__heading"><h4>젯슨 주행 모델</h4><span id="jetsonBadge" role="status">확인 중</span></div>
    <p id="jetsonError" class="remote-support__error" role="alert"></p>
    <p id="jetsonLegacy" hidden>기존 젯슨은 현재 주행 모델을 유지합니다. 모델 예약은 USB V3 젯슨에서 지원합니다.</p>
    <form id="jetsonPicker" class="remote-support__form">
      <select id="jetsonChoice" aria-label="젯슨 주행 모델" class="input-text device-select" disabled></select>
      <div id="jetsonChoiceInfo"></div>
      <div class="remote-support__actions">
        <button type="submit" class="smallBtn btn--filled" id="jetsonSchedule" disabled>선택 예약</button>
        <button type="button" class="smallBtn" id="jetsonCancel" hidden>예약 취소</button>
      </div>
      <dl class="remote-support__details">
        <div><dt>예약 모델</dt><dd id="jetsonPending">-</dd></div>
        <div><dt>준비 완료</dt><dd id="jetsonReady">-</dd></div>
        <div><dt>실제 추론</dt><dd id="jetsonActive">-</dd></div>
      </dl>
      <progress id="jetsonProgress" max="1" aria-label="모델 준비 진행률" hidden></progress>
      <div id="jetsonChoiceStatus" role="status"></div>
      <div id="jetsonChoiceError" class="remote-support__error" role="alert"></div>
    </form>
    <details class="jetson-details">
      <summary>연결 정보 및 설정</summary>
      <dl class="remote-support__details">
        <div><dt>주행 추론</dt><dd id="jetsonInference">-</dd></div>
        <div><dt>연결 모델</dt><dd id="jetsonModel">-</dd></div>
        <div><dt>기기</dt><dd id="jetsonDevice">-</dd></div>
        <div><dt>TensorRT</dt><dd id="jetsonRuntime">-</dd></div>
        <div><dt>온도</dt><dd id="jetsonTemp">-</dd></div>
        <div><dt>IP</dt><dd id="jetsonIps">-</dd></div>
        <div><dt>모델 통신</dt><dd id="jetsonTransport">-</dd></div>
        <div><dt>외장 HUD</dt><dd id="jetsonHud">-</dd></div>
        <div><dt>USB 관리</dt><dd id="jetsonUsb">-</dd></div>
        <div><dt>SSH</dt><dd id="jetsonSsh">-</dd></div>
      </dl>
      <p id="jetsonDetail" class="remote-support__message" role="status"></p>
      <div class="remote-support__actions"><button type="button" class="smallBtn" id="jetsonCheck" disabled>SSH 연결 확인</button></div>
      <div class="remote-support__heading"><h4>설정</h4></div>
      <form id="jetsonSettings" class="remote-support__form">
        <label for="jetsonDisplay">외장 계기판</label>
        <select id="jetsonDisplay" class="input-text device-select"><option value="0">끄기</option><option value="1">TURZX 9.2인치</option><option value="2">TURZX 12.3인치</option></select>
        <label for="jetsonTheme">계기판 테마</label>
        <select id="jetsonTheme" class="input-text device-select"><option value="0">자동</option><option value="1">다크</option><option value="2">라이트</option></select>
        <label class="remote-support__checkbox"><input type="checkbox" id="jetsonUsbEnabled">기존 젯슨 USB 관리 · 다음 재부팅 적용</label>
        <div class="remote-support__actions"><button type="submit" class="smallBtn btn--filled" id="jetsonApply" disabled>설정 적용</button></div>
      </form>
      <p id="jetsonOperation" class="remote-support__message" role="status" aria-live="polite"></p>
    </details>
  </section>`;
}

function jetsonPanelActive() {
  return CURRENT_PAGE === "tools" && !document.hidden && document.getElementById("jetsonModelPanel")?.hidden === false
    && Boolean(document.getElementById("jetsonPanel"));
}

// Called by the Tools status poll and by tab changes. Keep unsaved choices across refreshes.
function syncJetsonPanel(visible, compatible) {
  const host = document.getElementById("jetsonModelPanel");
  if (!visible || CURRENT_PAGE !== "tools" || document.hidden) {
    clearTimeout(jetsonPanelTimer);
    jetsonPanelTimer = null;
    return;
  }
  if (!host.querySelector("#jetsonPanel")) {
    host.innerHTML = renderJetsonPanel();
    bindJetsonPanel(host);
  }
  document.getElementById("jetsonPicker").hidden = !compatible;
  document.getElementById("jetsonLegacy").hidden = compatible;
  if (!jetsonPanelLoading && !jetsonPanelTimer) refreshJetsonPanel();
}

function updateJetsonPanel(value) {
  jetsonPanelState = value;
  if (!jetsonPanelActive()) return;
  const link = value.jetlink || {};
  const health = link.health || {};
  const busy = value.operation?.state === "running";
  updateJetsonChoice(value);
  const choice = value.selection;
  const connected = choice?.compatible && link.fresh && ["usb", "host"].includes(link.transport);
  const waiting = connected && choice.stage === "waiting" && !choice.pending && !choice.approved && !choice.failed;
  remoteText("jetsonBadge", connected && link.style !== "error" && health.severity !== "warning" && !/DATA\?$/.test(link.badge || "")
    ? (link.transport === "host" ? "USB V3 연결됨 · 콤마 호스트" : "USB V3 연결됨") : link.badge || (link.fresh ? "연결 대기" : "현재 데이터 없음"));
  const active = value.selection?.compatible ? value.selection.active : link.active;
  remoteText("jetsonInference", active ? "Jetson 추론 사용 중" : "Jetson 추론 미사용");
  remoteText("jetsonModel", choice?.compatible ? (jetsonName(choice, choice.ready)
    || (choice.loaded && jetsonName(choice, choice.loaded) + " · 로드됨") || "선택 대기") : link.model);
  remoteText("jetsonDevice", link.device);
  remoteText("jetsonRuntime", link.runtime);
  remoteText("jetsonTemp", health.fresh && Number.isFinite(health.temp_c) ? `${health.temp_c.toFixed(1)} °C` : "현재 데이터 없음");
  const ips = health.fresh ? (health.addresses || []).join(", ") : "";
  remoteText("jetsonIps", connected && value.usb_internet && value.usb_peer ? value.usb_peer + " · USB 관리"
    : ips || (connected ? "USB 직접 연결" : "현재 데이터 없음"));
  remoteText("jetsonTransport", link.transport ? `${link.transport === "host" ? "USB (콤마 호스트)" : link.transport.toUpperCase()} · 프로토콜 ${link.protocol ?? "-"}` : "-");
  remoteText("jetsonHud", link.hud_connected === true ? "연결됨" : link.hud_connected === false ? "미연결" : "미확인");
  const originalUsb = value.usb?.state === "configured" ? `${value.usb.address} → ${value.usb.peer}` : value.usb?.state || "미설정";
  remoteText("jetsonUsb", value.v3_paired && (value.selection?.compatible || !link.fresh || !link.device)
    ? (value.usb_internet ? "V3 · 인터넷 공유 중" : "V3 등록됨 · 인터넷 공유 미확인") : originalUsb);
  remoteText("jetsonSsh", value.ssh?.connected ? `마지막 확인: ${value.ssh.transport} · ${value.ssh.hostname}` : value.ssh ? "연결 실패" : value.paired ? "등록됨 · 미확인" : "최초 등록 필요");
  remoteText("jetsonDetail", waiting && link.style !== "error" ? "젯슨이 연결되어 주행 모델 선택을 기다리고 있습니다." : link.detail || health.reason || " ");
  document.getElementById("jetsonError").textContent = value.operation?.state === "error" ? value.operation.error : "";
  if (!jetsonPanelDirty && !busy) {
    document.getElementById("jetsonDisplay").value = String(value.settings?.ClusterHud ?? 0);
    document.getElementById("jetsonTheme").value = String(value.settings?.ClusterHudTheme ?? 0);
    document.getElementById("jetsonUsbEnabled").checked = Boolean(value.settings?.usb_management);
  }
  document.getElementById("jetsonCheck").disabled = busy || !value.paired;
  document.getElementById("jetsonApply").disabled = busy || !value.supported || !jetsonPanelDirty;
  for (const id of ["jetsonDisplay", "jetsonTheme", "jetsonUsbEnabled"]) document.getElementById(id).disabled = busy || !value.supported;
  const op = value.operation || {};
  remoteText("jetsonOperation", busy ? "처리 중…" : op.state === "done" && op.action === "jetson-settings"
    ? op.result?.usb_restart_required ? "저장됨 · USB 변경은 주차 후 콤마 재부팅 시 적용됩니다." : "저장됨" : " ");
}

async function refreshJetsonPanel() {
  if (jetsonPanelTimer) clearTimeout(jetsonPanelTimer);
  jetsonPanelTimer = null;
  if (!jetsonPanelActive() || jetsonPanelLoading) return;
  jetsonPanelLoading = true;
  const revision = jetsonChoiceRevision;
  try {
    const value = await getJson("/api/jetson");
    if (revision === jetsonChoiceRevision) updateJetsonPanel(value);
  } catch (error) {
    if (!jetsonPanelActive() || revision !== jetsonChoiceRevision) return;
    remoteText("jetsonError", error.message);
    remoteText("jetsonBadge", "상태 조회 실패");
    for (const id of ["jetsonTemp", "jetsonIps", "jetsonInference", "jetsonHud", "jetsonModel", "jetsonActive",
      "jetsonReady", "jetsonPending", "jetsonChoiceStatus"]) remoteText(id, "현재 데이터 없음");
    document.getElementById("jetsonProgress").hidden = true;
    document.querySelectorAll("#jetsonPanel button, #jetsonPanel select, #jetsonPanel input").forEach((el) => { el.disabled = true; });
  } finally {
    jetsonPanelLoading = false;
    if (jetsonPanelActive()) jetsonPanelTimer = setTimeout(refreshJetsonPanel, 2000);
  }
}

async function jetsonAction(action, body = {}) {
  try {
    const result = await requestJson("/api/remote_support", {
      method: "POST", headers: { "Content-Type": "application/json", "X-HL-CSRF": jetsonPanelState.csrf },
      body: JSON.stringify({ action, confirmed: true, ...body }),
    });
    updateJetsonPanel({ ...jetsonPanelState, operation: result.operation });
    await refreshJetsonPanel();
    return true;
  } catch (error) { remoteText("jetsonError", error.message); return false; }
}

function bindJetsonPanel(container) {
  jetsonPanelDirty = false;
  jetsonChoiceDirty = false;
  container.querySelector("#jetsonChoice").onchange = () => {
    jetsonChoiceDirty = true;
    updateJetsonChoice(jetsonPanelState);
  };
  container.querySelector("#jetsonPicker").onsubmit = (event) => {
    event.preventDefault();
    submitJetsonChoice(container.querySelector("#jetsonChoice").value);
  };
  container.querySelector("#jetsonCancel").onclick = () => submitJetsonChoice(null);
  container.querySelector("#jetsonSettings").onchange = () => {
    jetsonPanelDirty = true;
    if (jetsonPanelState) updateJetsonPanel(jetsonPanelState);
  };
  container.querySelector("#jetsonSettings").onsubmit = async (event) => {
    event.preventDefault();
    const values = { ClusterHud: Number(document.getElementById("jetsonDisplay").value), ClusterHudTheme: Number(document.getElementById("jetsonTheme").value), usb_management: document.getElementById("jetsonUsbEnabled").checked };
    const settings = Object.fromEntries(Object.entries(values).filter(([key, value]) => value !== jetsonPanelState.settings?.[key]));
    if (!Object.keys(settings).length) return;
    if (Object.hasOwn(settings, "usb_management") && !await appConfirm("USB 관리 설정은 다음 콤마 재부팅 때 적용됩니다. 지금 USB 연결이나 Jetlink를 재시작하지 않습니다. 저장할까요?", { title: "USB 관리 설정" })) return;
    if (await jetsonAction("jetson-settings", { settings })) jetsonPanelDirty = false;
  };
  container.querySelector("#jetsonCheck").onclick = () => jetsonAction("jetson-check");
  refreshJetsonPanel();
}

document.addEventListener("visibilitychange", () => { if (jetsonPanelActive()) refreshJetsonPanel(); });

function jetsonName(selection, sha) {
  return selection.models.find((m) => m.sha === sha)?.name || "";
}

function jetsonSourceGone(selection, model) {
  return Boolean(model?.unavailable) && !(selection.cached || []).includes(model.sha);
}

function updateJetsonChoice(value) {
  const s = value.selection;
  const picker = document.getElementById("jetsonChoice");
  const submit = document.getElementById("jetsonSchedule");
  const cancel = document.getElementById("jetsonCancel");
  if (!s?.models?.length) {
    picker.disabled = submit.disabled = true;
    cancel.hidden = true;
    remoteText("jetsonChoiceStatus", "웹설정 서버를 업데이트한 후 다시 열어 주세요.");
    return;
  }
  if (!picker.options.length) {
    picker.add(new Option("모델을 선택하세요", ""));
    for (const nav of [true, false]) {
      const group = document.createElement("optgroup");
      group.label = nav ? "내비 경로 입력 지원" : "일반 주행";
      for (const row of s.models.filter((m) => m.nav === nav)) group.append(new Option(row.name, row.sha));
      picker.append(group);
    }
  }
  // Engines already on the Jetson switch in seconds. Others need a download and
  // a build, and an upstream file that is gone can only come from the Jetson.
  const cached = new Set(s.cached || []);
  const gone = (m) => jetsonSourceGone(s, m);
  for (const option of picker.options) {
    const model = s.models.find((m) => m.sha === option.value);
    if (!model) continue;
    const label = model.name + (cached.has(model.sha) ? " · 바로 전환" : gone(model) ? " · 받을 수 없음" : "");
    if (option.textContent !== label) option.textContent = label;
    if (option.disabled !== gone(model)) option.disabled = gone(model);
  }
  if (!jetsonChoiceDirty) picker.value = s.pending || s.failed || s.approved || "";
  const row = s.models.find((m) => m.sha === picker.value);
  const busy = jetsonChoiceBusy || value.operation?.state === "running" || !value.supported || !s.compatible;
  picker.disabled = busy;
  submit.disabled = busy || !row || gone(row) || picker.value === s.pending;
  submit.textContent = row && s.failed === row.sha ? "다시 시도" : s.pending ? "예약 변경" : "선택 예약";
  cancel.hidden = !(s.pending || s.failed);
  cancel.textContent = s.failed ? "실패 기록 지우기" : "예약 취소";
  cancel.disabled = busy;
  const size = row ? (row.size / 1e6).toFixed(0) + " MB" : "";
  const delivery = !row || !s.compatible ? "" : cached.has(row.sha) ? "젯슨에 있어 바로 전환"
    : gone(row) ? "이 콤마에서 받을 수 있는 서버가 없음" : "처음 한 번 내려받고 변환";
  remoteText("jetsonChoiceInfo", row ? [row.nav ? "내비 경로 입력 지원" : "일반 주행", size, delivery].filter(Boolean).join(" · ")
    : "모델을 고르면 내비 지원 여부와 다운로드 크기를 볼 수 있습니다.");
  remoteText("jetsonPending", jetsonName(s, s.pending));
  remoteText("jetsonReady", jetsonName(s, s.ready));
  const link = value.jetlink || {};
  const gpu = Number.isFinite(s.gpu_ms) ? " · GPU " + s.gpu_ms.toFixed(1) + " ms" : "";
  remoteText("jetsonActive", s.active ? jetsonName(s, s.active) + gpu : !s.compatible && link.active ? link.model : "사용 안 함");
  const phases = { mirror: "서버컴에서 모델 준비", download: "다운로드", verify: "파일 검증", upload: "USB 전송", patch: "변환", parse: "모델 분석",
    build: "TensorRT 엔진 생성", load: "모델 불러오기", warmup: "예열 검사" };
  const progress = document.getElementById("jetsonProgress");
  progress.hidden = !phases[s.stage];
  if (Number.isFinite(s.fraction)) progress.value = s.fraction;
  else progress.removeAttribute("value");
  const percent = Number.isFinite(s.fraction) ? " " + Math.round(s.fraction * 100) + "%" : "";
  let status = "시동을 끄거나 P단에서 제어를 해제하고 5초 이상 정차하면 준비합니다.";
  if (!s.compatible) status = "기존 젯슨은 현재 설정을 유지합니다. 예약은 씩씩 JetLink V3 호환 젯슨 연결 시에만 적용됩니다.";
  else if (s.stage === "waiting" && !s.pending && !s.approved) {
    const resident = jetsonName(s, s.loaded);
    status = (resident ? resident + " 엔진이 젯슨에 로드돼 있습니다. " : "") + "주행에 사용할 모델을 고르고 ‘선택 예약’을 누르세요.";
  }
  else if (phases[s.stage]) status = phases[s.stage] + " 중" + percent + " · 전원과 USB 연결을 유지하세요.";
  else if (s.ready && !s.pending && !s.active) status = "준비 완료 · 실제 추론을 시작하면 위에 모델 이름이 표시됩니다.";
  else if (s.active && !s.pending) status = "현재 " + jetsonName(s, s.active) + " 모델로 추론하고 있습니다.";
  if (s.failed && gone(s.models.find((m) => m.sha === s.failed))) {
    status = jetsonName(s, s.failed) + " 준비 실패 · 이 콤마에서 받을 수 있는 서버가 없는 모델입니다. 다른 모델을 골라 주세요.";
  }
  else if (s.failed) status = jetsonName(s, s.failed) + " 준비 실패 · " + (phases[s.failure] || "연결") + " 단계에서 중단했습니다. 연결과 저장 공간을 확인해 주세요.";
  remoteText("jetsonChoiceStatus", status);
}

async function submitJetsonChoice(sha) {
  if (jetsonChoiceBusy || !jetsonPanelState?.supported || !jetsonPanelState.selection?.compatible || !jetsonPanelActive()) return;
  const s = jetsonPanelState.selection;
  const name = jetsonName(s, sha);
  if (sha !== null && !name) return;
  const message = sha === null
    ? "저장된 요청을 지울까요? 이미 젯슨에서 시작한 엔진 생성은 계속될 수 있습니다."
    : name + " 모델을 예약할까요? 호환 V3 젯슨에서 정차 조건을 확인한 뒤 준비합니다. 모델이 없으면 젯슨이나 콤마의 인터넷 데이터를 사용합니다.";
  jetsonChoiceBusy = true;
  updateJetsonChoice(jetsonPanelState);
  try {
    if (!await appConfirm(message, { title: "젯슨 주행 모델" }) || !jetsonPanelActive()) return;
    // Polling goes on behind the dialog.
    const now = jetsonPanelState.selection;
    if (sha !== null && jetsonSourceGone(now, now?.models.find((m) => m.sha === sha))) return;
    const result = await requestJson("/api/remote_support", {
      method: "POST", headers: { "Content-Type": "application/json", "X-HL-CSRF": jetsonPanelState.csrf },
      body: JSON.stringify({ action: "jetson-model", confirmed: true, sha }),
    });
    jetsonChoiceRevision++;
    jetsonChoiceDirty = false;
    if (jetsonPanelActive()) {
      document.getElementById("jetsonChoiceError").textContent = "";
      updateJetsonPanel({ ...jetsonPanelState, selection: result.selection });
    }
  } catch (error) {
    if (jetsonPanelActive()) remoteText("jetsonChoiceError", error.message);
  } finally {
    jetsonChoiceBusy = false;
    if (jetsonPanelActive()) updateJetsonChoice(jetsonPanelState);
  }
}
