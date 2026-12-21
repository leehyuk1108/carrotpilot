"use strict";

/* 로그 보내는 법 (2026-12-18, 2026-12-21 자세히 — 사용자: "디테일하게 아무나 보고 알 수 있도록")
 *
 * 문제가 생겼을 때 가장 쓸모 있는 건 그 구간의 로그다. 처음 쓰는 사람은 어디서 보내는지 모르고,
 * 주행 중에 찾으려다 위험해진다. 그래서 처음에 한 장씩 길을 보여 준다(그림은 mocks.js):
 *   1. 주행 중엔 시각·장소·증상만 기억   2. 세우고 인터넷(와이파이·핫스팟) 확인
 *   3. 아래 메뉴 로그 › 대시캠            4. 오른쪽 위 ≡ › 최근 5개 전송
 *   5. 시각을 알면 그 구간+앞뒤 체크 › 선택 전송   6. 무엇이 문제였나요? 종류·한 줄 › 전송
 *   7. 전송 완료 N/N 확인
 * 메뉴 이름은 실제 화면과 같아야 한다(mocks.js 머리 주석). 자세한 설명은 docs/user/ko/dashcam-log-sharing.md.
 * 차와 관계없이 모두 거친다(복원 경로 포함). */

CarrotIntro.register({
  id: "logs",
  file: "step_logs.js",
  flow: true,

  render(el) {
    const { t } = CarrotIntro;
    el.innerHTML = `
      <h2 class="intro-title intro-title--guide">${t("logsTitle")}</h2>
      <div data-logs-pages></div>`;
    const pages = t("logsPages").map((page, index) => ({ ...page, visual: CarrotIntroMocks.logs(index) }));
    const pager = CarrotIntroPager.mount(el.querySelector("[data-logs-pages]"), {
      pages,
      doneLabel: t("logsNext"),
      onDone: () => CarrotIntroShell.goTo(CarrotIntro.nextAfter("logs") || "outro"),
    });
    return { onBack: () => pager.onBack() };
  },
});
