"use strict";

// Pages opened through remote access (https://<dongle_id>.hyuklee.cc). Everything works there except Carrot Vision, the drive
// tab's camera video (server/remote_gate.py REMOTE_BLOCKED). The start screen says so in place of its button
// (css/pages/drive.css). The server sets bootstrap.remoteAccess only for the remote listener. See
// docs/carrot_remote_access_20261129.md.

const CARROT_REMOTE_ACCESS = Boolean(window.__CARROT_BOOTSTRAP__ && window.__CARROT_BOOTSTRAP__.remoteAccess);

function carrotRemoteVisionBlocked() {
  return CARROT_REMOTE_ACCESS;
}

function carrotRemoteMountNotice() {
  const overlay = document.getElementById("visionStartOverlay");
  if (!CARROT_REMOTE_ACCESS || !overlay) return;
  document.documentElement.classList.add("carrot-remote-access");
  const note = document.createElement("p");
  note.className = "vision-start-overlay__remote";
  const label = () => {
    note.textContent = getUIText("remote_access_no_vision",
      "Drive vision, the camera video, is not shown over remote access. Open this page on the comma's own Wi-Fi or over Tailscale for it.");
  };
  label();
  window.addEventListener("carrot:languagechange", label);
  overlay.appendChild(note);
}

if (document.readyState === "loading") {
  document.addEventListener("DOMContentLoaded", carrotRemoteMountNotice, { once: true });
} else {
  carrotRemoteMountNotice();
}
