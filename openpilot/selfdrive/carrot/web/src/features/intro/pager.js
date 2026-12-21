"use strict";

/* 여러 장짜리 안내 (2026-12-21) — 로그 보내는 법, 블루투스 내비 연결, 콤마 화면 보는 법.
 *
 * 한 장에 그림 하나와 짧은 글 하나. 처음 보는 사람이 한 번에 한 가지만 따라 하게 한다.
 * 셸의 "이전"은 앞 장부터 되짚고, 첫 장에서 누르면 앞 단계로 간다(반환한 onBack).
 *
 *   CarrotIntroPager.mount(host, {
 *     pages: [{ title, body, visual, after,   HTML (문구는 i18n, 그림은 step 이 그린다). after 는 글 아래(범례 등)
 *               nextLabel,                    이 장의 버튼 글(없으면 "다음 n/N", 마지막 장은 doneLabel)
 *               live(slot, ctl) {},           실제로 해 보는 장: slot 에 진짜 상태를 그리고, 정리 함수를 돌려준다
 *               gate,                         ctl.ready() 전까지 아래 버튼을 잠근다
 *               skipLabel, skip() {},         아래에 옅은 버튼을 하나 더 둔다. skip 이 없으면 다음 장으로, 있으면 그걸 부른다
 *                                             (블루투스의 "나중에 할게요"는 안내 자체를 빠져나간다). gate 장에서 해내면 숨긴다
 *               noCta }],                     아래 버튼 없이 live 가 고르기를 직접 그린다
 *     doneLabel: "알겠어요",              마지막 장의 버튼
 *     onDone() {},                         마지막 장에서 누르면
 *   }) -> { onBack, index, destroy }
 *
 *   ctl = { ready(on = true), next() }    ready: 이 장을 해냈다(버튼을 연다) · next: 다음 장으로
 *
 * host 만 다시 그린다. 셸이 단계 끝에 붙이는 "기본 설정 건너뛰기"는 host 밖이라 그대로 남는다.
 * 장을 떠나거나 단계를 떠나면(destroy) live 의 정리 함수를 부른다 — 폴링·찾기 허용을 남기지 않는다. */

globalThis.CarrotIntroPager = {
  mount(host, { pages, doneLabel, onDone, startAt = 0 }) {
    const { t } = CarrotIntro;
    let at = Math.max(0, Math.min(pages.length - 1, startAt));
    let liveCleanup = null;
    let alive = true;

    function stopLive() {
      const fn = liveCleanup;
      liveCleanup = null;
      if (typeof fn === "function") {
        try { fn(); } catch (err) { console.error("[intro] page cleanup failed", err); }
      }
    }

    function advance() {
      if (!alive) return;
      if (at === pages.length - 1) { onDone(); return; }
      at += 1;
      draw(1);
    }

    function draw(direction = 0) {
      stopLive();
      const page = pages[at];
      const last = at === pages.length - 1;
      const label = page.nextLabel || (last ? doneLabel
        : `${t("pagerNext")} <span class="intro-page__count">${at + 1}/${pages.length}</span>`);
      host.innerHTML = `
        <div class="intro-page${direction ? ` is-${direction > 0 ? "fwd" : "back"}` : ""}${page.live ? " is-live" : ""}">
          ${page.visual ? `<div class="intro-page__visual">${page.visual}</div>` : ""}
          <h3 class="intro-page__title"><span class="intro-page__num">${at + 1}</span>${page.title}</h3>
          <p class="intro-page__body">${page.body}</p>
          ${page.live ? `<div class="intro-live" data-pager-live aria-live="polite"></div>` : ""}
          ${page.after ? `<div class="intro-page__after">${page.after}</div>` : ""}
        </div>
        <div class="intro-page__dots" aria-hidden="true">${
          pages.map((_, i) => `<i class="${i === at ? "is-on" : ""}"></i>`).join("")}</div>
        ${page.noCta ? "" : `<button class="intro-cta" type="button" data-pager-next ${page.gate ? "disabled" : ""}>${label}</button>`}
        ${page.skipLabel ? `<button class="intro-ghost" type="button" data-pager-skip>${page.skipLabel}</button>` : ""}`;
      const cta = host.querySelector("[data-pager-next]");
      cta?.addEventListener("click", advance);
      const skip = host.querySelector("[data-pager-skip]");
      skip?.addEventListener("click", () => {
        if (!alive) return;
        if (typeof page.skip === "function") page.skip(); else advance();
      });
      if (page.live) {
        const drawnAt = at;
        const ctl = {
          ready(on = true) {
            if (!alive || at !== drawnAt) return;
            if (cta) cta.disabled = !on;
            if (skip) skip.hidden = on;   // 해냈으면 "나중에"는 필요 없다
          },
          next() { if (alive && at === drawnAt) advance(); },
        };
        liveCleanup = page.live(host.querySelector("[data-pager-live]"), ctl) || null;
      }
    }

    draw();
    return {
      onBack() {
        if (at === 0) return false;
        at -= 1;
        draw(-1);
        return true;
      },
      get index() { return at; },
      destroy() { alive = false; stopLive(); },
    };
  },
};
