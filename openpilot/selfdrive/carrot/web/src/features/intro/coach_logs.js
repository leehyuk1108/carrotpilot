"use strict";

/* 로그 보내기 따라 하기 (2026-12-21, 사용자: "로그 보내기도 진짜로 한 단계 한 단계 해 볼 수 있게")
 *
 * 그림 대신 실제 로그 화면 위에 말풍선과 동그라미를 띄워, 지금 누를 곳 하나만 가리킨다.
 * 사용자가 직접 누르고, 진짜로 보낸다(연습이면 사유에 "연습"이라고 적으라고 안내한다).
 *
 *   1 아래 Logs   2 대시캠 탭   3 ≡ 로그 메뉴   4 최근 2개 전송   5 기본: qcamera + rlog
 *   6 무엇이 문제였나요? + 전송   7 보내는 중   8 전송 결과 › 닫기   → 끝
 *
 * 단계는 기억하지 않고 매번 화면에서 읽는다(coachStep). 창을 취소하거나 다른 곳을 눌러도
 * 그 자리에 맞는 단계로 돌아간다. 기억하는 것은 "결과 창을 봤다"(끝)와 "보내는 중을 봤다"(실패 안내)뿐.
 *
 * 언제 시작하나
 *   - 첫 안내 로그 단계에서 "같이 해 보기"를 고르면 안내를 마친 직후(shell.js finish).
 *     "저장하고 재부팅"이면 다시 열릴 때(queue → bootstrapWebStartPage 끝의 resumePending).
 *   - 언제든 로그 › ≡ 메뉴 › 로그 보내기 따라 하기(features/logs/runtime.js).
 * 미리보기(터미널의 인트로 미리보기)에서는 마지막 "전송"을 가로채 취소한다 — 아무것도 보내지 않는다.
 *
 * 레이어는 --z-modal(170)·토스트(200) 위, 인트로(220) 아래. 말풍선만 누를 수 있고 나머지는 그대로 통과한다. */

globalThis.CarrotLogsCoach = (() => {
  const TICK_MS = 250;
  const PENDING_KEY = "carrot.logsCoach.pending";
  const PENDING_MAX_MS = 24 * 3600 * 1000;
  const ORDER = ["nav", "tab", "menu", "recent", "scope", "confirm", "progress", "result"];

  const ui = (key, fallback, vars) => (typeof getUIText === "function" ? getUIText(key, fallback, vars) : fallback);

  /* 지금 화면 → 단계. 순수 함수(시험: tests/intro_flow.test.mjs). */
  function coachStep(snap, memo = {}) {
    switch (snap.dialog) {
      case "result": return "result";
      case "progress": return "progress";
      case "confirm": return "confirm";
      case "scope": return "scope";
      case "menu": return "recent";
      case "other": return "other";
      default:
    }
    if (memo.sawResult) return "done";
    if (snap.page !== "logs") return "nav";
    if (snap.tab !== "dashcam") return "tab";
    return "menu";
  }

  /* 열린 창의 종류. 범위 고르기와 확인 창은 제목이 같아서(log_upload) 선택지가 보이는지로 가른다. */
  function dialogKind({ open, title, choices, progress }, labels) {
    if (!open) return "";
    if (progress) return "progress";
    if (title === labels.menu) return "menu";
    if (title === labels.result) return "result";
    if (title === labels.upload) return choices ? "scope" : "confirm";
    return "other";
  }

  function labels() {
    return {
      menu: ui("logs_menu", "Log menu"),
      upload: ui("log_upload", "Upload Logs"),
      result: ui("log_upload_result", "Upload Result"),
      recent2: ui("upload_recent_logs", "Upload recent {count}", { count: 2 }),
      scopeDefault: ui("upload_scope_default", "Default: qcamera + rlog"),
      logs: ui("logs", "Logs"),
      dashcam: ui("logs_dashcam", "Dashcam"),
      send: ui("upload_send", "Send"),
      close: ui("close", "Close"),
      reason: String(ui("upload_reason_title", "What went wrong? (optional)")).replace(/\s*\(.*\)\s*$/, ""),
    };
  }

  /* 안내 글의 {logs} {dashcam} {label} 같은 자리에 지금 화면에 실제로 쓰인 이름을 넣는다. */
  const esc = (v) => String(v ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
  const fill = (text, names) => String(text).replace(/\{(\w+)\}/g, (all, key) => (key in names ? esc(names[key]) : all));

  function readSnapshot(names) {
    const dialog = document.getElementById("appDialog");
    const open = !!dialog && !dialog.hidden;
    const title = open ? String(document.getElementById("appDialogTitle")?.textContent || "").trim() : "";
    const choices = open && document.getElementById("appDialogChoices")?.hidden === false;
    const progress = open && dialog.classList.contains("app-dialog--progress");
    return {
      page: document.documentElement.dataset.page || globalThis.CURRENT_PAGE || "",
      tab: document.querySelector("[data-logs-tab].is-active")?.dataset.logsTab || "",
      dialog: dialogKind({ open, title, choices, progress }, names),
    };
  }

  const choiceByText = (text) => [...document.querySelectorAll("#appDialogChoices .app-dialog__choiceBtn")]
    .find((button) => button.textContent.trim() === text) || null;
  const visible = (node) => node && node.getClientRects().length > 0 ? node : null;

  function targetsFor(step, names) {
    switch (step) {
      case "nav": return [document.getElementById("btnLogs")];
      case "tab": return [document.querySelector('[data-logs-tab="dashcam"]')];
      case "menu": return [document.getElementById("logsMenuButton")];
      case "recent": return [choiceByText(names.recent2)];
      case "scope": return [choiceByText(names.scopeDefault)];
      case "confirm": return [document.querySelector("#appDialogBody [data-upload-reason]"), document.getElementById("appDialogConfirm")];
      case "result": return [document.getElementById("appDialogCancel")];
      default: return [];
    }
  }

  async function recentCount() {
    const r = await fetch("/api/dashcam/recent?limit=2", { cache: "no-store" });
    if (!r.ok) throw new Error(`HTTP ${r.status}`);
    const j = await r.json();
    return Array.isArray(j?.segments) ? j.segments.length : 0;
  }

  let run = null;

  function stop() {
    if (!run) return;
    const current = run;
    run = null;
    clearInterval(current.timer);
    cancelAnimationFrame(current.frame);
    document.removeEventListener("click", current.guard, true);
    window.removeEventListener("resize", current.place);
    current.layer.remove();
    delete document.body.dataset.logsCoach;
  }

  function start({ preview = false } = {}) {
    stop();
    const t = (key) => CarrotIntro.t(key);
    const layer = document.createElement("div");
    layer.className = "intro-coach";
    layer.setAttribute("role", "dialog");
    layer.setAttribute("aria-live", "polite");
    layer.innerHTML = `
      <div class="intro-coach__rings" data-coach-rings></div>
      <div class="intro-coach__bubble" data-coach-bubble>
        <div class="intro-coach__head">
          <span class="intro-coach__count" data-coach-count></span>
          <span class="intro-coach__title">${t("coachTitle")}</span>
          <button class="intro-coach__stop" type="button" data-coach-stop>${t("coachStop")}</button>
        </div>
        <p class="intro-coach__text" data-coach-text></p>
        <div class="intro-coach__actions" data-coach-actions></div>
      </div>`;
    document.body.appendChild(layer);
    document.body.dataset.logsCoach = "1";

    const memo = { sawResult: false, sawProgress: false, previewStopped: false, ended: "" };
    const state = { layer, timer: 0, frame: 0, step: "", targets: [], guard: null, place: null };
    run = state;

    const bubble = layer.querySelector("[data-coach-bubble]");
    const rings = layer.querySelector("[data-coach-rings]");
    layer.querySelector("[data-coach-stop]").addEventListener("click", stop);

    function setText(step, html, actions = "") {
      const index = ORDER.indexOf(step);
      layer.querySelector("[data-coach-count]").textContent = index >= 0 ? `${index + 1}/${ORDER.length}` : "";
      layer.querySelector("[data-coach-text]").innerHTML = html;
      const box = layer.querySelector("[data-coach-actions]");
      box.innerHTML = actions;
      box.querySelector("[data-coach-end]")?.addEventListener("click", stop);
      layer.dataset.step = step;
    }

    /* 동그라미를 대상 위에, 말풍선은 대상과 먼 쪽(위·아래)에. 매 프레임 — 스크롤·창 크기 변화를 따라간다. */
    function place() {
      if (run !== state) return;
      const shown = state.targets.map(visible).filter(Boolean);
      while (rings.children.length < shown.length) rings.appendChild(document.createElement("span"));
      [...rings.children].forEach((ring, i) => {
        const node = shown[i];
        if (!node) { ring.hidden = true; return; }
        const r = node.getBoundingClientRect();
        ring.hidden = false;
        ring.className = `intro-coach__ring${i === 0 ? " is-dim" : ""}`;
        ring.style.cssText = `left:${r.left - 6}px;top:${r.top - 6}px;width:${r.width + 12}px;height:${r.height + 12}px`;
      });
      const first = shown[0]?.getBoundingClientRect();
      const low = first ? (first.top + first.bottom) / 2 > window.innerHeight * 0.5 : true;
      bubble.classList.toggle("is-top", low);
      state.frame = requestAnimationFrame(place);
    }
    state.place = place;
    window.addEventListener("resize", place);

    /* 미리보기는 마지막 "전송"을 가로채 취소한다. */
    state.guard = (event) => {
      if (!preview || state.step !== "confirm") return;
      if (!event.target.closest?.("#appDialogConfirm")) return;
      event.preventDefault();
      event.stopImmediatePropagation();
      memo.previewStopped = true;
      document.getElementById("appDialogCancel")?.click();
    };
    document.addEventListener("click", state.guard, true);

    function tick() {
      if (run !== state) return;
      if (memo.ended) return;
      const names = labels();
      const snap = readSnapshot(names);
      let step = coachStep(snap, memo);
      if (memo.previewStopped) step = "previewDone";
      if (step === "result") memo.sawResult = true;
      if (step === "progress") memo.sawProgress = true;
      const retry = step === "menu" && memo.sawProgress && !memo.sawResult;
      const key = `${step}:${retry}`;
      if (key !== state.step + ":" + state.retry) {
        state.step = step;
        state.retry = retry;
        state.targets = targetsFor(step, names);
        /* 낮은 화면에서 창 안 선택지가 가려져 있으면 보이게 한다(창이 열리는 동안 기다렸다가). */
        setTimeout(() => {
          if (run === state && state.step === step) state.targets[0]?.scrollIntoView?.({ block: "nearest", behavior: "smooth" });
        }, 320);
        const end = `<button class="intro-coach__btn" type="button" data-coach-end>${t("coachEnd")}</button>`;
        const say = (name) => fill(t(name), { ...names, label: step === "scope" ? names.scopeDefault : names.recent2 });
        switch (step) {
          case "done": setText(step, say("coachDone"), end); memo.ended = "done"; break;
          case "previewDone": setText(step, say("coachPreviewDone"), end); memo.ended = "preview"; break;
          case "menu": setText(step, retry ? `${say("coachRetry")}<br>${say("coachMenu")}` : say("coachMenu")); break;
          case "confirm":
            setText(step, preview ? `${say("coachConfirm")}<br><small>${say("coachPreviewNote")}</small>` : say("coachConfirm"));
            break;
          default: setText(step, say(`coach${step[0].toUpperCase()}${step.slice(1)}`));
        }
        if (memo.ended) state.targets = [];
      }
    }

    setText("nav", `<span class="intro-lead--wait">${t("coachChecking")}</span>`);
    place();
    const begin = () => { if (run === state) { tick(); state.timer = setInterval(tick, TICK_MS); } };
    recentCount()
      .then((count) => {
        if (run !== state) return;
        if (count > 0) { begin(); return; }
        memo.ended = "empty";
        state.step = "empty";
        setText("empty", fill(t("coachEmpty"), labels()), `<button class="intro-coach__btn" type="button" data-coach-end>${t("coachEnd")}</button>`);
      })
      .catch(() => begin());   // 목록을 못 읽어도 화면 안내는 할 수 있다 — 비었으면 앱이 "전송할 완료 로그가 없습니다"를 띄운다
    return true;
  }

  /* 재부팅 뒤에 이어서. 하루 지난 예약은 버린다. */
  function queue() {
    try { localStorage.setItem(PENDING_KEY, String(Date.now())); } catch { /* 저장 못 하면 메뉴에서 다시 시작하면 된다 */ }
  }

  function resumePending() {
    let at = 0;
    try {
      at = Number(localStorage.getItem(PENDING_KEY) || 0);
      if (at) localStorage.removeItem(PENDING_KEY);
    } catch { return false; }
    if (!at || Date.now() - at > PENDING_MAX_MS) return false;
    return start();
  }

  return { start, stop, queue, resumePending, coachStep, dialogKind, get active() { return !!run; } };
})();
