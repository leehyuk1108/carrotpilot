"use strict";

/* 로그 보내는 법 (2026-12-18, 2026-12-21 자세히 — 사용자: "디테일하게 아무나 보고 알 수 있도록",
 * 같은 날 "로그 보내기도 진짜로 한 단계 한 단계 해 볼 수 있게")
 *
 * 문제가 생겼을 때 가장 쓸모 있는 건 그 구간의 로그다. 처음 쓰는 사람은 어디서 보내는지 모르고,
 * 주행 중에 찾으려다 위험해진다.
 *   1. 주행 중엔 시각·장소·증상만 기억   2. 세우고 인터넷(와이파이·핫스팟) 확인
 *   3. 같이 해 보기 — 콤마에 주행 기록이 있는지 실제로 읽고(/api/dashcam/recent, 읽기만),
 *      "같이 해 보기"면 첫 안내를 마친 직후 실제 로그 화면 위에서 한 단계씩 안내한다(coach_logs.js).
 *      기록이 아직 없거나 그림으로 보고 싶으면 예전 그림 장(로그 › 대시캠 … 전송 완료 N/N)을 보여 준다.
 * 메뉴 이름은 실제 화면과 같아야 한다(mocks.js 머리 주석). 자세한 설명은 docs/user/ko/dashcam-log-sharing.md.
 * 차와 관계없이 모두 거친다(복원 경로 포함). */

CarrotIntro.register({
  id: "logs",
  file: "step_logs.js",
  flow: true,

  render(el) {
    const { t, br, ctx } = CarrotIntro;
    el.innerHTML = `
      <h2 class="intro-title intro-title--guide">${t("logsTitle")}</h2>
      <div data-logs-pages></div>`;
    const host = el.querySelector("[data-logs-pages]");
    const next = () => CarrotIntro.nextAfter("logs") || "outro";
    const text = t("logsPages");
    let pager = null;

    function choose(slot) {
      const draw = (count) => {
        const known = Number.isFinite(count);
        const has = !known || count > 0;
        const lead = !known ? t("logsTryUnknown") : count > 0
          ? t("logsTryHas").replace("{n}", count) : t("logsTryNone");
        const options = has
          ? [["together", "logsTogether", "logsTogetherD"], ["pictures", "logsPictures", "logsPicturesD"]]
          : [["pictures", "logsPictures", "logsPicturesNoneD"], ["skip", "logsSkip", "logsSkipD"]];
        slot.innerHTML = `
          <p class="intro-live__msg">${br(lead)}</p>
          <div class="intro-opts">
            ${options.map(([value, tk, dk]) => `
              <button class="intro-opt intro-opt--desc ${value === "together" && ctx.logsCoach ? "is-picked" : ""}"
                      type="button" data-logs-try="${value}">
                ${t(tk)}<span class="intro-opt__d">${br(t(dk))}</span>
              </button>`).join("")}
          </div>`;
        slot.querySelectorAll("[data-logs-try]").forEach((opt) => {
          opt.addEventListener("click", () => {
            const value = opt.dataset.logsTry;
            ctx.logsCoach = value === "together";
            if (value === "pictures") pictures();
            else CarrotIntroShell.pick(opt, next());
          });
        });
      };
      slot.innerHTML = `<p class="intro-live__msg intro-lead--wait">${t("logsTryChecking")}</p>`;
      let alive = true;
      fetch("/api/dashcam/recent?limit=2", { cache: "no-store" })
        .then((r) => (r.ok ? r.json() : Promise.reject(new Error(`HTTP ${r.status}`))))
        .then((j) => { if (alive) draw(Array.isArray(j?.segments) ? j.segments.length : NaN); })
        .catch(() => { if (alive) draw(NaN); });
      return () => { alive = false; };
    }

    function first(startAt = 0) {
      pager?.destroy();
      pager = CarrotIntroPager.mount(host, {
        startAt,
        pages: [
          { ...text[0], visual: CarrotIntroMocks.logs(0) },
          { ...text[1], visual: CarrotIntroMocks.logs(1) },
          { title: t("logsTryTitle"), body: t("logsTryBody"), live: choose, noCta: true },
        ],
        doneLabel: t("logsNext"),
        onDone: () => CarrotIntroShell.goTo(next()),
      });
    }

    /* 그림으로 보기 — 실제 화면 그대로 그린 장(mocks.js 2~6). 첫 장에서 "이전"이면 고르기로 돌아간다. */
    function pictures() {
      pager?.destroy();
      const inner = CarrotIntroPager.mount(host, {
        pages: text.slice(2).map((page, index) => ({ ...page, visual: CarrotIntroMocks.logs(index + 2) })),
        doneLabel: t("logsNext"),
        onDone: () => CarrotIntroShell.goTo(next()),
      });
      pager = {
        onBack: () => inner.onBack() || (first(2), true),
        destroy: () => inner.destroy(),
      };
    }

    first();
    return { cleanup: () => pager?.destroy(), onBack: () => pager.onBack() };
  },
});
