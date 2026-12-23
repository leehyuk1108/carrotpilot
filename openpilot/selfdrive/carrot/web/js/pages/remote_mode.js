"use strict";

// Pages opened through remote access (https://<dongle_id>.hyuklee.cc). Live Carrot Vision (WebRTC) and drive replay
// (raw logs carry Params values) are not offered there, so say so where they would appear instead of failing
// silently. The server sets bootstrap.remoteAccess only for the remote listener. See
// docs/carrot_remote_access_20261129.md.

const CARROT_REMOTE_ACCESS = Boolean(window.__CARROT_BOOTSTRAP__ && window.__CARROT_BOOTSTRAP__.remoteAccess);
const CARROT_REMOTE_VISION_TEXT = "원격 접속에서는 비전 실시간 화면을 볼 수 없습니다. 기기와 같은 망(와이파이·테일스케일)에서 열어 주세요.";
const CARROT_REMOTE_REPLAY_TEXT = "원격 접속에서는 주행 리플레이를 볼 수 없습니다. 기기와 같은 망(와이파이·테일스케일)에서 열어 주세요.";

function carrotRemoteVisionBlocked() {
  return CARROT_REMOTE_ACCESS;
}

function carrotRemoteMountNotices() {
  if (!CARROT_REMOTE_ACCESS) return;
  document.documentElement.classList.add("carrot-remote-access");

  const stage = document.getElementById("carrotStage");
  if (stage && !stage.querySelector(".carrot-remote-notice")) {
    const note = document.createElement("div");
    note.className = "carrot-remote-notice";
    note.setAttribute("role", "status");
    note.textContent = CARROT_REMOTE_VISION_TEXT;
    note.style.cssText = [
      "position:absolute", "left:50%", "top:50%", "transform:translate(-50%,-50%)", "z-index:5",
      "max-width:min(28rem,86%)", "padding:12px 16px", "border-radius:12px", "text-align:center",
      "font-size:14px", "line-height:1.5", "color:#fff", "background:rgba(20,18,16,.78)", "pointer-events:none",
    ].join(";");
    if (getComputedStyle(stage).position === "static") stage.style.position = "relative";
    stage.appendChild(note);
  }

  if (!document.getElementById("carrotRemoteBanner")) {
    const bar = document.createElement("div");
    bar.id = "carrotRemoteBanner";
    bar.setAttribute("role", "note");
    bar.style.cssText = [
      "position:fixed", "left:16px", "right:16px", "margin:0 auto", "bottom:calc(12px + env(safe-area-inset-bottom, 0px))",
      "z-index:9999", "max-width:34rem", "display:flex", "gap:10px", "align-items:center", "justify-content:space-between",
      "padding:10px 12px 10px 14px", "border-radius:12px", "font-size:13px", "line-height:1.45", "color:#fff",
      "background:rgba(20,18,16,.9)", "box-shadow:0 6px 24px rgba(0,0,0,.25)",
    ].join(";");
    const text = document.createElement("span");
    text.textContent = "비전 실시간 화면과 주행 리플레이만 원격에서 볼 수 없습니다.";
    const close = document.createElement("button");
    close.type = "button";
    close.textContent = "닫기";
    close.style.cssText = "flex:none;font:inherit;color:#fff;background:transparent;border:1px solid rgba(255,255,255,.4);border-radius:8px;padding:4px 10px";
    close.addEventListener("click", () => bar.remove());
    bar.append(text, close);
    document.body.appendChild(bar);
  }
}

if (document.readyState === "loading") {
  document.addEventListener("DOMContentLoaded", carrotRemoteMountNotices, { once: true });
} else {
  carrotRemoteMountNotices();
}
