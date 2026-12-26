"use strict";

// Remote access (https://<dongle_id>.hyuklee.cc). A page opened through the tunnel can manage it too: a new password and
// logging out everywhere lead it back to the login, and after turning it off the address no longer answers. See
// docs/carrot_remote_access_20261129.md.

const REMOTE_ACCESS_POLL_MS = 2000;
let remoteAccessTimer = null;
let remoteAccessGeneration = 0;

const REMOTE_ACCESS_ERRORS = {
  password_required: "먼저 원격 비밀번호를 정하세요.",
  no_dongle_id: "이 기기의 동글아이디를 읽지 못했습니다.",
  dongle_taken: "이 동글아이디는 다른 기기로 이미 등록돼 있습니다. hyuklee.cc 관리자에게 초기화를 요청하세요.",
  device_banned: "이 기기는 hyuklee.cc 관리자가 서버 사용을 막았습니다. 관리자에게 문의하세요.",
  busy_today: "오늘 새로 등록할 수 있는 기기 수를 넘었습니다. 내일 다시 켜 보세요.",
  busy_ip: "이 인터넷 주소에서 오늘 등록한 기기가 너무 많습니다. 내일 다시 켜 보세요.",
  full: "등록할 수 있는 기기 수가 다 찼습니다. hyuklee.cc 관리자에게 알려 주세요.",
  provision_failed: "등록 서버에서 주소를 만들지 못했습니다. 잠시 뒤 다시 켜 보세요.",
  network: "등록 서버에 연결하지 못했습니다. 인터넷 연결을 확인하세요.",
  download_failed: "연결 프로그램(cloudflared)을 내려받지 못했습니다. 인터넷 연결을 확인하세요.",
  download_checksum_mismatch: "내려받은 연결 프로그램이 올바르지 않아 지웠습니다. 다시 켜 보세요.",
  unsupported_arch: "이 기기에서는 원격 접속을 쓸 수 없습니다.",
  bad_reply: "등록 서버의 응답이 올바르지 않습니다.",
};

function renderRemoteAccessPanel() {
  return `<section id="remoteAccessPanel" class="remote-support" aria-label="원격 접속">
    <div class="remote-support__heading"><h3>원격 접속</h3><span id="remoteAccessState" role="status">확인 중</span></div>
    <p class="remote-support__message">켜 두면 테일스케일이나 핫스팟 없이 어디서든 아래 주소로 이 기기의 웹설정을 열 수 있습니다. 원격으로 열면 원격 비밀번호를 물어보고, 그 뒤에는 주행 탭의 비전·3D 뷰·이쁘니 모드만 빼고 터미널·업데이트·재부팅까지 모두 됩니다. 비밀번호를 아는 사람은 누구나 그렇게 할 수 있으니 남이 짐작하기 어려운 것으로 정하세요. 설정은 주행 중에도 바뀌니 운전자가 모르는 변경이 없게 조심하세요.</p>
    <dl class="remote-support__details">
      <div><dt>주소</dt><dd id="remoteAccessShortUrl">-</dd></div>
      <div><dt>로그인 중</dt><dd id="remoteAccessSessions">-</dd></div>
    </dl>
    <div id="remoteAccessManage">
      <label class="remote-support__field" for="remoteAccessPassword">원격 비밀번호 (8자 이상)</label>
      <input id="remoteAccessPassword" type="password" autocomplete="new-password" minlength="8" maxlength="128">
      <label class="remote-support__field" for="remoteAccessPassword2">한 번 더</label>
      <input id="remoteAccessPassword2" type="password" autocomplete="new-password" minlength="8" maxlength="128">
      <div class="remote-support__actions">
        <button type="button" class="smallBtn" id="remoteAccessSetPassword">비밀번호 정하기</button>
        <button type="button" class="smallBtn btn--filled" id="remoteAccessToggle" disabled>원격 접속 켜기</button>
        <button type="button" class="smallBtn" id="remoteAccessLogoutAll" disabled>원격 로그인 모두 끊기</button>
      </div>
    </div>
    <p id="remoteAccessMessage" class="remote-support__message" role="status" aria-live="polite"></p>
    <p id="remoteAccessError" class="remote-support__error" role="alert"></p>
    <div class="remote-support__heading"><h3>공지 알림</h3></div>
    <p class="remote-support__message">운영자가 올리는 공지를 폰 알림으로 받습니다. 업데이트 알림은 오지 않습니다. 아이폰은 열린 페이지를 Safari에서 홈 화면에 추가한 뒤 그 아이콘으로 열어서 켜세요.</p>
    <div class="remote-support__actions">
      <a class="smallBtn" id="remoteAccessNotify" href="https://hyuklee.cc/notify" target="_blank" rel="noopener noreferrer">공지 알림 받기</a>
    </div>
    <p class="remote-support__message">처음 켤 때 연결 프로그램(약 38 MB)을 내려받습니다. LTE만 연결돼 있으면 오래 걸리니 와이파이에서 켜세요. 원격 접속은 hyuklee.cc를 운영하는 사람의 클라우드플레어 계정을 거치므로, 그 사람을 믿을 때만 켜세요.</p>
  </section>`;
}

function remoteAccessSetText(id, value) {
  const element = document.getElementById(id);
  if (element) element.textContent = value || "-";
}

// Nothing here can be changed from this page any more: say why instead of leaving a form that only fails.
function remoteAccessCloseForm(state, text) {
  const form = document.getElementById("remoteAccessManage");
  if (form) form.hidden = true;
  remoteAccessSetText("remoteAccessState", state);
  remoteAccessSetText("remoteAccessMessage", text);
  remoteAccessSetText("remoteAccessError", " ");
}

function remoteAccessSetLink(id, url) {
  const element = document.getElementById(id);
  if (!element) return;
  element.textContent = "";
  if (!url) {
    element.textContent = "-";
    return;
  }
  const link = document.createElement("a");
  link.href = url;
  link.target = "_blank";
  link.rel = "noopener noreferrer";
  link.textContent = url;
  element.appendChild(link);
}

function remoteAccessErrorText(code) {
  if (!code) return "";
  return REMOTE_ACCESS_ERRORS[code] || `원격 접속을 켜지 못했습니다 (${code}).`;
}

function updateRemoteAccessPanel(status) {
  const panel = document.getElementById("remoteAccessPanel");
  if (!panel) return;
  let state = "꺼짐";
  if (status.busy) state = "켜는 중";
  else if (status.enabled) state = "켜짐";
  else if (!status.has_password) state = "비밀번호 필요";
  remoteAccessSetText("remoteAccessState", state);
  remoteAccessSetLink("remoteAccessShortUrl", status.short_url);
  remoteAccessSetText("remoteAccessSessions", `${status.sessions || 0}개`);
  const notify = document.getElementById("remoteAccessNotify");
  if (notify && typeof status.notify_url === "string" && status.notify_url.startsWith("https://hyuklee.cc/notify")) {
    notify.href = status.notify_url;
  }
  const toggle = document.getElementById("remoteAccessToggle");
  if (toggle) {
    toggle.disabled = Boolean(status.busy) || !status.has_password;
    toggle.textContent = status.enabled ? "원격 접속 끄기" : "원격 접속 켜기";
    toggle.dataset.enabled = status.enabled ? "1" : "0";
  }
  const logout = document.getElementById("remoteAccessLogoutAll");
  if (logout) logout.disabled = !status.sessions;
  const setPw = document.getElementById("remoteAccessSetPassword");
  if (setPw) setPw.textContent = status.has_password ? "비밀번호 바꾸기" : "비밀번호 정하기";
  remoteAccessSetText("remoteAccessError", status.busy ? " " : remoteAccessErrorText(status.error) || " ");
}

function scheduleRemoteAccessRefresh(generation, delay) {
  clearTimeout(remoteAccessTimer);
  remoteAccessTimer = setTimeout(() => refreshRemoteAccess(generation), delay);
}

async function refreshRemoteAccess(generation = remoteAccessGeneration) {
  if (generation !== remoteAccessGeneration || !document.getElementById("remoteAccessPanel")) return;
  try {
    const status = await getJson("/api/remote_access/status");
    if (generation !== remoteAccessGeneration) return;
    updateRemoteAccessPanel(status);
    if (status.busy) scheduleRemoteAccessRefresh(generation, REMOTE_ACCESS_POLL_MS);
  } catch (error) {
    if (generation !== remoteAccessGeneration) return;
    if (error?.payload?.error === "local_only") {
      remoteAccessCloseForm("여기서는 바꿀 수 없음", "원격 비밀번호와 켜고 끄기는 콤마의 IP 주소로 연 웹설정이나, 원격 접속으로 로그인한 웹설정에서 바꿀 수 있습니다.");
      return;
    }
    remoteAccessSetText("remoteAccessState", "확인 실패");
    remoteAccessSetText("remoteAccessError", error && error.message);
  }
}

async function remoteAccessPost(url, body) {
  const result = await requestJson(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body || {}),
  });
  updateRemoteAccessPanel(result);
  return result;
}

function remoteAccessLoginAgain() {
  if (CARROT_REMOTE_ACCESS) setTimeout(() => window.location.replace("/remote/login"), 1500);
}

function bindRemoteAccessPanel(container) {
  const panel = container.querySelector("#remoteAccessPanel");
  if (!panel || panel.dataset.bound === "1") return;
  panel.dataset.bound = "1";
  const generation = ++remoteAccessGeneration;
  const message = (text) => remoteAccessSetText("remoteAccessMessage", text || " ");
  const fail = (error) => remoteAccessSetText("remoteAccessError", remoteAccessErrorText(error?.payload?.error) || error?.message || "실패했습니다.");

  panel.querySelector("#remoteAccessSetPassword")?.addEventListener("click", async () => {
    const pw = panel.querySelector("#remoteAccessPassword");
    const pw2 = panel.querySelector("#remoteAccessPassword2");
    remoteAccessSetText("remoteAccessError", " ");
    if (!pw.value || pw.value.length < 8) return fail(new Error("비밀번호는 8자 이상이어야 합니다."));
    if (pw.value !== pw2.value) return fail(new Error("두 칸의 비밀번호가 다릅니다."));
    try {
      await remoteAccessPost("/api/remote_access/password", { password: pw.value });
      pw.value = "";
      pw2.value = "";
      message("원격 비밀번호를 저장했습니다. 원격으로 로그인해 있던 곳은 모두 끊겼습니다.");
      remoteAccessLoginAgain();
    } catch (error) {
      fail(error);
    }
  });

  panel.querySelector("#remoteAccessToggle")?.addEventListener("click", async (event) => {
    remoteAccessSetText("remoteAccessError", " ");
    const turningOff = event.currentTarget.dataset.enabled === "1";
    try {
      if (turningOff) {
        if (CARROT_REMOTE_ACCESS && !await appConfirm("지금 이 화면도 원격 접속이라 바로 끊깁니다. 다시 켜려면 콤마와 같은 와이파이나 테일스케일에서 웹설정을 열어야 합니다. 끌까요?", { title: "원격 접속 끄기", confirmLabel: "끄기" })) return;
        await remoteAccessPost("/api/remote_access/disable");
        if (CARROT_REMOTE_ACCESS) remoteAccessCloseForm("꺼짐", "원격 접속을 껐습니다. 다시 켜려면 콤마와 같은 와이파이나 테일스케일에서 웹설정을 여세요.");
        else message("원격 접속을 껐습니다.");
      } else {
        await remoteAccessPost("/api/remote_access/enable");
        message("등록하고 연결 프로그램을 준비하는 중입니다. 처음에는 몇 분 걸릴 수 있습니다.");
        scheduleRemoteAccessRefresh(generation, REMOTE_ACCESS_POLL_MS);
      }
    } catch (error) {
      fail(error);
    }
  });

  panel.querySelector("#remoteAccessLogoutAll")?.addEventListener("click", async () => {
    remoteAccessSetText("remoteAccessError", " ");
    try {
      await remoteAccessPost("/api/remote_access/logout_all");
      message("원격 로그인을 모두 끊었습니다.");
      remoteAccessLoginAgain();
    } catch (error) {
      fail(error);
    }
  });

  refreshRemoteAccess(generation);
}
