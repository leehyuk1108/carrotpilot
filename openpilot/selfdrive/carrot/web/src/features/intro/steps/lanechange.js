"use strict";

/* 깜빡이 차로 변경  (모든 차, 2026-12-21)
 *
 * LaneChangeNeedTorque (carrot_settings.json):
 *   0  옆 차로가 비어 있으면 바로 시작 (기본값)
 *   1  운전자가 그쪽으로 핸들을 살짝 밀어야 시작
 *  -1  깜빡이로 하는 차로 변경과 회전 보조를 끔 (내비 자동 턴은 그대로)
 * 처음 타는 사람이 깜빡이만 켰는데 차가 넘어가 놀라는 일이 가장 흔해서 처음에 한 번 고르게 한다.
 * 초보자 설정 화면에도 같은 선택이 있다. 쓰기는 마무리 단계에서. */

CarrotIntro.register({
  id: "lanechange",
  file: "step_lanechange.js",
  flow: true,
  essential: true,
  skippable: true,

  render(el) {
    const { t, ctx } = CarrotIntro;

    const OPTIONS = [
      [0, "lcNow", "lcNowD"],
      [1, "lcNudge", "lcNudgeD"],
      [-1, "lcOff", "lcOffD"],
    ];

    el.innerHTML = `
      ${CarrotIntroIcons.lane}
      <h2 class="intro-title">${t("lcTitle")}</h2>
      <p class="intro-lead">${t("lcSub")}</p>
      <div class="intro-opts">
        ${OPTIONS.map(([value, tk, dk]) => `
          <button class="intro-opt intro-opt--desc ${ctx.laneChange === value ? "is-picked" : ""}"
                  type="button" data-lc="${value}" aria-pressed="${ctx.laneChange === value}">
            ${t(tk)}
            <span class="intro-opt__d">${t(dk)}</span>
          </button>`).join("")}
      </div>`;

    el.querySelectorAll("[data-lc]").forEach((opt) => {
      opt.addEventListener("click", () => {
        ctx.laneChange = Number(opt.dataset.lc);
        CarrotIntroShell.pick(opt, CarrotIntro.nextAfter("lanechange") || "legal");
      });
    });
  },
});
