"use strict";

/* 법적 고지 다음 — 로그 보내는 법 (2026-12-18)
 *
 * 문제가 생겼을 때 가장 쓸모 있는 건 그 구간의 로그다. 처음 쓰는 사람은
 * 어디서 보내는지 모르고, 주행 중에 찾으려다 위험해진다. 그래서 처음에
 * 한 번 길을 보여 준다. 차와 관계없이 모두 거친다(복원 경로 포함).
 *
 * 문구의 메뉴 이름은 실제 화면과 같아야 한다:
 *   로그 › 대시캠          translations logs / logs_dashcam
 *   최근 5개 전송          upload_recent_logs (features/logs/runtime.js 의 로그 메뉴)
 *   무엇이 문제였나요?     upload_reason_title (WIP-FR 기본 수신기일 때 전송 창에 나옴)
 * 자세한 설명은 docs/user/ko/dashcam-log-sharing.md.
 *
 * 고를 것이 없는 단계라 법적 고지·마무리처럼 진행 액션 하나를 둔다. */

CarrotIntro.register({
  id: "logs",
  file: "step_logs.js",
  flow: true,

  render(el) {
    const { t } = CarrotIntro;
    const steps = t("logsSteps");

    el.innerHTML = `
      ${CarrotIntroIcons.logs}
      <h2 class="intro-title">${t("logsTitle")}</h2>
      <ol class="intro-howto">
        ${steps.map((s) => `<li class="intro-lead intro-howto__item">${s}</li>`).join("")}
      </ol>
      <button class="intro-cta" type="button" data-next>${t("logsNext")}</button>`;

    el.querySelector("[data-next]").addEventListener("click", () => {
      CarrotIntroShell.goTo(CarrotIntro.nextAfter("logs") || "outro");
    });
  },
});
