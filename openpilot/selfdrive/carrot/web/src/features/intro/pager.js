"use strict";

/* 여러 장짜리 안내 (2026-12-21) — 로그 보내는 법, 블루투스 내비 연결, 콤마 화면 보는 법.
 *
 * 한 장에 그림 하나와 짧은 글 하나. 처음 보는 사람이 한 번에 한 가지만 따라 하게 한다.
 * 셸의 "이전"은 앞 장부터 되짚고, 첫 장에서 누르면 앞 단계로 간다(반환한 onBack).
 *
 *   CarrotIntroPager.mount(host, {
 *     pages: [{ title, body, visual, after }],  HTML (문구는 i18n, 그림은 step 이 그린다). after 는 글 아래(범례 등)
 *     doneLabel: "알겠어요",              마지막 장의 버튼
 *     onDone() {},                         마지막 장에서 누르면
 *   }) -> { onBack }
 *
 * host 만 다시 그린다. 셸이 단계 끝에 붙이는 "기본 설정 건너뛰기"는 host 밖이라 그대로 남는다. */

globalThis.CarrotIntroPager = {
  mount(host, { pages, doneLabel, onDone, startAt = 0 }) {
    const { t } = CarrotIntro;
    let at = Math.max(0, Math.min(pages.length - 1, startAt));

    function draw(direction = 0) {
      const page = pages[at];
      const last = at === pages.length - 1;
      host.innerHTML = `
        <div class="intro-page${direction ? ` is-${direction > 0 ? "fwd" : "back"}` : ""}">
          ${page.visual ? `<div class="intro-page__visual">${page.visual}</div>` : ""}
          <h3 class="intro-page__title"><span class="intro-page__num">${at + 1}</span>${page.title}</h3>
          <p class="intro-page__body">${page.body}</p>
          ${page.after ? `<div class="intro-page__after">${page.after}</div>` : ""}
        </div>
        <div class="intro-page__dots" aria-hidden="true">${
          pages.map((_, i) => `<i class="${i === at ? "is-on" : ""}"></i>`).join("")}</div>
        <button class="intro-cta" type="button" data-pager-next>${
          last ? doneLabel : `${t("pagerNext")} <span class="intro-page__count">${at + 1}/${pages.length}</span>`}</button>`;
      host.querySelector("[data-pager-next]").addEventListener("click", () => {
        if (last) { onDone(); return; }
        at += 1;
        draw(1);
      });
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
    };
  },
};
