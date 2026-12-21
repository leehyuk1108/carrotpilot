"use strict";

/* 블루투스 따라 하기 (2026-12-21, 사용자: "한 파트 한 파트씩 같이 해 가면서 진짜로 연결해 보게끔")
 *
 * 내비 안내의 3·4장. 그림이 아니라 콤마의 실제 상태(GET /api/bluetooth, 도구 › 블루투스와 같은 API)를
 * 1초마다 읽어 지금 할 일 하나만 보여 준다.
 *
 *   앱 받기 1장. 앱서랍의 "HL파일럿 내비 · 블루투스" 칸(APPS_URL)을 QR·링크 열기·링크 복사로 준다
 *           (같은 날 사용자: "링크 통해서 설치할 수 있게, QR로 띄우던가 링크 복사할 수 있게").
 *           QR 은 index.html 이 이미 싣는 qrcode-generator(전역 qrcode)로 그린다. 당근웹은 http 라
 *           navigator.clipboard 가 없을 때가 많아 textarea 복사로 넘어간다.
 *   짝짓기  블루투스 켜기 → 찾기 허용(2분) → 폰에 뜬 6자리 확인 → 새 폰이 짝지어진 목록에 생기면 성공.
 *           이미 짝지은 폰이 있으면 바로 성공이고, "다른 폰 추가"로 하나 더 할 수 있다.
 *           장을 떠나면 우리가 켠 찾기 허용을 끈다(도구 › 블루투스 창을 닫을 때와 같다).
 *   연결    내비 입력을 그 자리에서 블루투스(CarrotNaviSource 2)로 바꾼다 — 나브디 브리지는 늘 돌고 있어서
 *           바로 폰에 붙는다(navdy/policy.py link_policy). navdy.phoneLink.connected 가 되면 성공.
 *           길안내는 carrot_serv 가 다시 떠야 들어오므로(restartPending) 마무리의 "저장하고 재부팅"이 맡는다.
 *
 * 판단(pairView·linkView)은 순수 함수로 두고 시험한다(tests/intro_flow.test.mjs). 그리기는 바뀔 때만 다시 그린다
 * — 1초마다 innerHTML 을 바꾸면 PIN 입력칸이 초기화되고 화면이 깜빡인다.
 * 미리보기는 읽기만 하고 버튼을 잠근다(아무것도 바꾸지 않는다는 약속). */

globalThis.CarrotIntroBt = (() => {
  const POLL_MS = 1000;
  const SLOW_LINK_S = 40;
  const APPS_URL = "https://apps.hyuklee.cc/#carrot-navi-bt";   // 앱서랍 카테고리 id (navdy/share/apps-site/catalog.json)
  const NAVDY_PHONE_UUID = "1992b7d7-c9b9-4f4f-aa7f-9fe33d95851e";   // features/tools/bluetooth.js 와 같은 값

  const isPhone = (d) => d.phone ?? d.icon === "phone";
  const hasBridge = (d) => (d.uuids || []).some((u) => String(u).toLowerCase() === NAVDY_PHONE_UUID);
  const pairedPhones = (state) => (state?.devices || []).filter((d) => d.paired && isPhone(d) && d.bonded !== false);
  const esc = (v) => String(v ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
  const clock = (s) => `${Math.floor(s / 60)}:${String(Math.max(0, s % 60)).padStart(2, "0")}`;

  function failure(error) {
    if (!error) return null;
    if (error.status === 403 || /not_available_remotely/.test(String(error.message))) return { kind: "remote" };
    return { kind: "error", message: String(error.message || error).slice(0, 160) };
  }

  /* 짝짓기 장이 지금 보여 줄 것. adding: "찾기 허용"을 누를 때 이미 있던 폰 주소들(아니면 null). */
  function pairView(state, { error = null, adding = null } = {}) {
    const failed = failure(error);
    if (failed) return failed;
    if (!state) return { kind: "loading" };
    if (state.available === false) return { kind: "unavailable" };
    const moving = state.runtime?.stationary === false;
    const phones = pairedPhones(state);
    const adapter = state.adapters?.[0]?.name || "comma";
    if (state.prompt) return { kind: "prompt", prompt: state.prompt, moving };
    if (state.pair?.state === "pairing") return { kind: "pairing", moving };
    if (!state.radioEnabled) return { kind: "radioOff", moving };
    const unbonded = (state.devices || []).some((d) => d.paired && isPhone(d) && d.bonded === false);
    if (adding) {
      const fresh = phones.find((p) => !adding.has(p.address));
      if (fresh) return { kind: "success", phone: fresh, phones, moving };
      const left = Number(state.visible || 0);
      if (left > 0) return { kind: "visible", left, adapter, moving };
      if (state.pair?.state === "error") return { kind: "failed", unbonded: state.pair.unbonded === true, moving };
      return { kind: "ready", moving, unbonded };
    }
    if (phones.length) return { kind: "paired", phones, moving };
    const left = Number(state.visible || 0);
    if (left > 0) return { kind: "visible", left, adapter, moving };
    return { kind: "ready", moving, unbonded };
  }

  /* 연결 장이 지금 보여 줄 것. waited: 기다린 초. */
  function linkView(state, { error = null, waited = 0, writeError = "" } = {}) {
    const failed = failure(error);
    if (failed) return failed;
    if (!state) return { kind: "loading" };
    const phones = pairedPhones(state);
    if (!phones.length) return { kind: "noPhone" };
    const navdy = state.navdy || {};
    const link = navdy.phoneLink || null;
    const peer = String(link?.peer || "").toUpperCase();
    const phone = phones.find((p) => String(p.address).toUpperCase() === peer);
    if (link?.connected) {
      return { kind: "connected", name: phone?.name || link.peer || "", restartPending: navdy.restartPending === true };
    }
    const reason = String(link?.reason || "");
    const hint = /not advertised|sdp_/i.test(reason) ? "lnkNotAdvertised"
      : /ambiguous/i.test(reason) ? "lnkAmbiguous"
        : /phone_link_(silent|closed|down|write_timeout)/.test(reason) ? "lnkDropped"
          : "";
    const bridged = phones.filter(hasBridge);
    return { kind: "waiting", name: (bridged[0] || phones[0]).name || "", hint, slow: waited >= SLOW_LINK_S, waited,
      writeError, direct: navdy.phoneDirect === true };
  }

  /* 1초 폴링. 장을 떠나면(돌려준 함수) 멈춘다. */
  function poller(onState) {
    let alive = true;
    let timer = null;
    const tick = async () => {
      if (!alive) return;
      let state = null;
      let error = null;
      try { state = await CarrotIntroApi.bluetooth(); } catch (err) { error = err; }
      if (!alive) return;
      onState(state, error);
      timer = setTimeout(tick, POLL_MS);
    };
    tick();
    return {
      now() { clearTimeout(timer); tick(); },
      stop() { alive = false; clearTimeout(timer); },
    };
  }

  function messageFor(view, t, br) {
    switch (view.kind) {
      case "remote": return `<p class="intro-live__msg is-warn">${br(t("btRemote"))}</p>`;
      case "error": return `<p class="intro-live__msg is-warn">${esc(t("btError").replace("{msg}", view.message))}</p>`;
      case "loading": return `<p class="intro-live__msg intro-lead--wait">${t("btLoading")}</p>`;
      case "unavailable": return `<p class="intro-live__msg is-warn">${br(t("btUnavailable"))}</p>`;
      default: return "";
    }
  }

  /* ── 3장: 짝짓기 ── */
  function pairing(slot, ctl) {
    const { t, br, ctx } = CarrotIntro;
    const preview = ctx.preview === true;
    let state = null;
    let error = null;
    let adding = null;
    let busy = false;
    let actionError = "";
    let weOpened = false;
    let justPaired = null;   // 이 장에서 방금 짝지은 폰 — 다음 폴링부터는 "짝지은 폰 있음"으로 바뀌어도 완료 문구를 남긴다
    let drawnSig = "";

    async function act(operation, data, after) {
      if (busy || preview) return;
      busy = true;
      actionError = "";
      draw();
      try {
        await CarrotIntroApi.bluetoothAction(operation, data);
        after?.();
      } catch (err) {
        actionError = String(err.message || err).slice(0, 160);
      } finally {
        busy = false;
        poll.now();
      }
    }

    /* 우리가 연 찾기 허용만 닫는다. 이미 저절로 닫혔어도 한 번 더 닫는 것은 무해하다. */
    function closeWindow() {
      if (!weOpened) return;
      weOpened = false;
      CarrotIntroApi.bluetoothAction("visible", { enabled: false }).catch(() => {});
    }

    function draw() {
      let view = pairView(state, { error, adding });
      if (view.kind === "success") {
        closeWindow();
        adding = null;
        justPaired = view.phone;
      } else if (view.kind === "paired" && justPaired) {
        view = { ...view, kind: "success", phone: justPaired };
      }
      const done = view.kind === "success" || view.kind === "paired";
      ctl.ready(done);
      const lock = busy || preview || view.moving;
      const sig = JSON.stringify([view.kind, view.prompt?.id, view.phones?.map((p) => p.address), view.phone?.address,
        view.moving, view.unbonded, busy, actionError]);
      if (sig === drawnSig && view.kind === "visible") {
        const left = slot.querySelector("[data-bt-left]");
        if (left) left.textContent = t("btVisibleLeft").replace("{time}", clock(view.left));
        return;
      }
      if (sig === drawnSig) return;
      drawnSig = sig;

      const notes = [
        view.moving ? `<p class="intro-live__msg is-warn">${t("btMoving")}</p>` : "",
        preview ? `<p class="intro-live__msg">${t("btPreview")}</p>` : "",
        actionError ? `<p class="intro-live__msg is-warn">${esc(actionError)}</p>` : "",
      ].join("");
      const disabled = lock ? "disabled" : "";
      let body = messageFor(view, t, br);
      switch (view.kind) {
        case "radioOff":
          body = `<p class="intro-live__msg">${t("btRadioOff")}</p>
            <button class="intro-live__btn" type="button" data-bt-act="radio" ${disabled}>${t("btRadioOn")}</button>`;
          break;
        case "ready":
          body = `${view.unbonded ? `<p class="intro-live__msg is-warn">${t("btUnbonded")}</p>` : ""}
            <p class="intro-live__msg">${t("btReady")}</p>
            <button class="intro-live__btn" type="button" data-bt-act="allow" ${disabled}>${t("btAllow")}</button>`;
          break;
        case "visible":
          body = `<div class="intro-live__find">
              <span class="intro-live__pulse" aria-hidden="true"></span>
              <p class="intro-live__big">${br(t("btVisible").replace("{name}", esc(view.adapter)))}</p>
              <p class="intro-live__sub" data-bt-left>${t("btVisibleLeft").replace("{time}", clock(view.left))}</p>
            </div>
            <p class="intro-live__hint">${t("btNotSeen")}</p>
            <button class="intro-ghost" type="button" data-bt-act="stop" ${busy || preview ? "disabled" : ""}>${t("btStopFind")}</button>`;
          break;
        case "prompt": {
          const p = view.prompt;
          const pin = ["RequestPinCode", "RequestPasskey"].includes(p.kind);
          body = `<p class="intro-live__msg">${br(t(pin ? "btPin" : "btPrompt"))}</p>
            <p class="intro-live__hint">${t("btSamePhone")}</p>
            ${p.name ? `<p class="intro-live__sub">${esc(p.name)}</p>` : ""}
            ${p.value ? `<div class="intro-live__code">${esc(p.value)}</div>` : ""}
            ${pin ? `<input class="intro-live__input" data-bt-pin inputmode="${p.kind === "RequestPasskey" ? "numeric" : "text"}"
                maxlength="${p.kind === "RequestPasskey" ? 6 : 16}" aria-label="PIN">` : ""}
            <div class="intro-live__row">
              ${p.kind.startsWith("Display") ? "" : `<button class="intro-live__btn" type="button" data-bt-act="confirm" ${busy || preview ? "disabled" : ""}>${t("btConfirm")}</button>`}
              <button class="intro-ghost" type="button" data-bt-act="cancel" ${busy || preview ? "disabled" : ""}>${t("btCancel")}</button>
            </div>`;
          break;
        }
        case "pairing":
          body = `<p class="intro-live__msg intro-lead--wait">${t("btPairing")}</p>`;
          break;
        case "failed":
          body = `<p class="intro-live__msg is-warn">${t(view.unbonded ? "btUnbonded" : "btFailed")}</p>
            <button class="intro-live__btn" type="button" data-bt-act="allow" ${disabled}>${t("btTryAgain")}</button>`;
          break;
        case "success":
        case "paired": {
          const head = view.kind === "success"
            ? `<p class="intro-live__ok">${esc(t("btSuccess").replace("{name}", view.phone.name || view.phone.address))}</p>`
            : `<p class="intro-live__sub">${t("btPaired")}</p>`;
          body = `${head}
            <ul class="intro-live__list">${view.phones.map((p) => `<li class="is-ok">${esc(p.name || p.address)}</li>`).join("")}</ul>
            <button class="intro-ghost" type="button" data-bt-act="allow" ${disabled}>${t("btAddAnother")}</button>`;
          break;
        }
        default:
      }
      slot.innerHTML = notes + body;
      slot.querySelectorAll("[data-bt-act]").forEach((button) => {
        button.addEventListener("click", () => {
          const action = button.dataset.btAct;
          if (action === "radio") act("radio", { enabled: true });
          else if (action === "allow") {
            const known = new Set(pairedPhones(state).map((p) => p.address));
            act("visible", { enabled: true }, () => { adding = known; weOpened = true; justPaired = null; });
          } else if (action === "stop") act("visible", { enabled: false }, () => { adding = null; weOpened = false; });
          else if (action === "confirm") {
            const input = slot.querySelector("[data-bt-pin]");
            act("answer", { id: state.prompt.id, value: input ? input.value : true });
          } else if (action === "cancel") act("cancel");
        });
      });
    }

    const poll = poller((next, err) => { state = next; error = err; draw(); });
    return () => { poll.stop(); closeWindow(); };
  }

  /* ── 4장: 실제로 붙는지 ── */
  function link(slot, ctl) {
    const { t, br, ctx } = CarrotIntro;
    const preview = ctx.preview === true;
    const startedAt = Date.now();
    let state = null;
    let error = null;
    let writeError = "";
    let drawnSig = "";

    /* 내비 입력을 블루투스로. 원래 값을 먼저 읽어 두어 "지금은 안 할게요"로 돌아서면 되돌린다(navi.js). */
    if (!preview && !ctx.naviWritten) {
      CarrotIntroApi.readNaviSource()
        .then((before) => {
          ctx.naviSourceBefore = before;
          return before === 2 ? null : CarrotIntroApi.setNaviSource(2);
        })
        .then(() => { ctx.naviWritten = true; })
        .catch((err) => { writeError = String(err.message || err).slice(0, 160); draw(); });
    }

    function draw() {
      const waited = Math.floor((Date.now() - startedAt) / 1000);
      const view = linkView(state, { error, waited, writeError });
      ctl.ready(view.kind === "connected");
      const sig = JSON.stringify([view.kind, view.name, view.hint, view.slow, view.writeError, view.restartPending]);
      if (sig === drawnSig) {
        const counter = slot.querySelector("[data-link-waited]");
        if (counter) counter.textContent = t("lnkWaitedFor").replace("{s}", view.waited);
        return;
      }
      drawnSig = sig;
      let body = messageFor(view, t, br);
      if (view.kind === "noPhone") body = `<p class="intro-live__msg is-warn">${t("lnkNoPhone")}</p>`;
      else if (view.kind === "connected") {
        body = `<p class="intro-live__ok">${esc(t("lnkConnected").replace("{name}", view.name))}</p>
          <p class="intro-live__msg">${t("lnkRestart")}</p>`;
      } else if (view.kind === "waiting") {
        body = `${preview ? `<p class="intro-live__msg">${t("lnkPreview")}</p>` : ""}
          ${view.writeError ? `<p class="intro-live__msg is-warn">${esc(t("lnkWriteFailed").replace("{msg}", view.writeError))}</p>` : ""}
          <div class="intro-live__find">
            <span class="intro-live__pulse" aria-hidden="true"></span>
            <p class="intro-live__big">${esc(t("lnkWaiting").replace("{name}", view.name))}</p>
            <p class="intro-live__sub" data-link-waited>${t("lnkWaitedFor").replace("{s}", view.waited)}</p>
          </div>
          <p class="intro-live__msg">${t("lnkHowTo")}</p>
          ${view.hint ? `<p class="intro-live__msg is-warn">${t(view.hint)}</p>` : ""}
          ${view.slow ? `<p class="intro-live__sub">${t("lnkSlow")}</p>
            <ul class="intro-live__list intro-live__list--tips">${t("lnkTips").map((tip) => `<li>${tip}</li>`).join("")}</ul>` : ""}`;
      }
      slot.innerHTML = body;
    }

    const poll = poller((next, err) => { state = next; error = err; draw(); });
    return () => poll.stop();
  }

  function qrSvg(text) {
    if (typeof qrcode !== "function") return "";
    try {
      const qr = qrcode(0, "M");
      qr.addData(text, "Byte");
      qr.make();
      return qr.createSvgTag({ cellSize: 4, margin: 2, scalable: true });
    } catch (err) {
      console.error("[intro] QR failed", err);
      return "";
    }
  }

  /* 복사됐는지 돌려준다 — 보안 연결이 아니면 clipboard API 가 없어 textarea 로 한다. */
  async function copyText(text) {
    if (navigator.clipboard && globalThis.isSecureContext) {
      try { await navigator.clipboard.writeText(text); return true; } catch { /* 아래로 */ }
    }
    const ta = document.createElement("textarea");
    ta.value = text;
    ta.setAttribute("readonly", "");
    ta.style.cssText = "position:fixed;top:-9999px;opacity:0";
    document.body.appendChild(ta);
    ta.select();
    let ok = false;
    try { ok = document.execCommand("copy"); } catch { ok = false; }
    ta.remove();
    return ok;
  }

  /* 앱 받기 장: QR 과 링크. 아무것도 쓰지 않으니 미리보기에서도 그대로 쓴다. */
  function install(slot) {
    const { t } = CarrotIntro;
    const qr = qrSvg(APPS_URL);
    slot.innerHTML = `
      <div class="intro-get${qr ? "" : " is-noqr"}">
        ${qr ? `<div class="intro-get__qr" role="img" aria-label="${esc(t("getQrAlt"))}">${qr}</div>` : ""}
        <div class="intro-get__side">
          <p class="intro-live__msg">${t(qr ? "getScan" : "getNoQr")}</p>
          <code class="intro-get__url">${esc(APPS_URL.split("/")[2])}</code>
          <div class="intro-live__row">
            <a class="intro-live__btn" href="${APPS_URL}" target="_blank" rel="noopener" data-get-open>${t("getOpen")}</a>
            <button class="intro-live__btn intro-live__btn--ghost" type="button" data-get-copy>${t("getCopy")}</button>
          </div>
          <p class="intro-live__hint" data-get-note>${t("getOnPhone")}</p>
        </div>
      </div>`;
    const copy = slot.querySelector("[data-get-copy]");
    const note = slot.querySelector("[data-get-note]");
    let timer = null;
    copy?.addEventListener("click", async () => {
      const ok = await copyText(APPS_URL);
      copy.textContent = t(ok ? "getCopied" : "getCopy");
      if (note) note.innerHTML = ok ? t("getCopiedNote") : CarrotIntro.br(t("getCopyFailed").replace("{url}", esc(APPS_URL)));
      clearTimeout(timer);
      if (ok) timer = setTimeout(() => { copy.textContent = t("getCopy"); }, 2500);
    });
    return () => clearTimeout(timer);
  }

  return { pairView, linkView, pairing, link, install, copyText, APPS_URL, SLOW_LINK_S };
})();
