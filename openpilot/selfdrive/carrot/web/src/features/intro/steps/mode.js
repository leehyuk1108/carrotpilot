"use strict";

/* 설정 화면 — 초보자 / 고급자  (모든 차, 2026-12-21)
 *
 * 웹 설정 settings_mode (server/services/web_settings.py). 기본은 초보자:
 * 설정 탭이 꼭 필요한 값만 한 장에 보여 준다(js/pages/setting_beginner.js).
 * 다른 기기에서 옮겨 오는 사람은 여기서 바로 고급자(모든 설정)를 고를 수 있다.
 * 설정 탭 위의 스위치로 언제든 바꿀 수 있다. 쓰기는 마무리 단계에서. */

CarrotIntro.register({
  id: "mode",
  file: "step_mode.js",
  flow: true,
  skippable: true,

  render(el) {
    const { t, ctx } = CarrotIntro;

    const OPTIONS = [
      ["beginner", "modeBeginner", "modeBeginnerD"],
      ["expert", "modeExpert", "modeExpertD"],
    ];

    el.innerHTML = `
      ${CarrotIntroIcons.mode}
      <h2 class="intro-title">${t("modeTitle")}</h2>
      <p class="intro-lead">${t("modeSub")}</p>
      <div class="intro-opts">
        ${OPTIONS.map(([value, tk, dk]) => `
          <button class="intro-opt intro-opt--desc ${ctx.settingsMode === value ? "is-picked" : ""}"
                  type="button" data-mode="${value}" aria-pressed="${ctx.settingsMode === value}">
            ${t(tk)}
            <span class="intro-opt__d">${t(dk)}</span>
          </button>`).join("")}
      </div>`;

    el.querySelectorAll("[data-mode]").forEach((opt) => {
      opt.addEventListener("click", () => {
        ctx.settingsMode = opt.dataset.mode;
        CarrotIntroShell.pick(opt, CarrotIntro.nextAfter("mode") || "legal");
      });
    });
  },
});
