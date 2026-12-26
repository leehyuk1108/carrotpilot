"use strict";

// Pages opened through remote access (https://<dongle_id>.hyuklee.cc). Everything works there except the drive tab's live
// views: Carrot Vision, the 3D view and the pretty mode (server/remote_gate.py REMOTE_BLOCKED). The start screen says so
// instead of its buttons (css/pages/drive.css). The server sets bootstrap.remoteAccess only for the remote listener. See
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
    note.textContent = getUIText("remote_access_drive_views",
      "Drive vision, the 3D view and pretty mode are not shown over remote access. Open this page on the comma's own Wi-Fi or over Tailscale.");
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
