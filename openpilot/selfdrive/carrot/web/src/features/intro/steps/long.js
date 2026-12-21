"use strict";

/* 차량 선택 다음 — 롱컨(가감속) 켜기  (현대·기아·제네시스가 아닌 차, 2026-12-21)
 *
 * AlphaLongitudinalEnabled 를 정한다. card.py 가 시동 때 읽어 get_car(alpha_long) 로 넘기고,
 * 차·배선이 지원하면(CarParams.alphaLongitudinalAvailable) 오픈파일럿이 가감속까지 맡는다.
 * 지원하지 않는 차는 selfdrived 가 시동 때 이 값을 지운다(selfdrived.py: cleanup old params) —
 * 그래서 잘못 골라도 순정 크루즈로 돌아갈 뿐이다.
 *   GM: 트래버스(SDGM)·볼트 카메라 롱컨·말리부 SASCM 이 이 값으로 켠다. ASCM 차는 늘 롱컨.
 *   토요타: 레이더 ACC 차만.
 * 현대·기아·제네시스는 주행제어 프리셋(HyundaiCameraSCC 등)이 롱컨을 정하므로 이 단계가 없다.
 *
 * 쓰기는 마무리 단계에서 한 번에 한다(프리셋과 같은 이유 — 돌아가서 바꾸면 앞 값이 남는다).
 * 디바이스 탭의 같은 토글이 경고(alpha_longitudinal_confirm)를 띄우듯, 켜기 설명에도
 * 순정 자동 긴급제동(AEB)이 꺼질 수 있다고 적는다. */

CarrotIntro.register({
  id: "long",
  file: "step_long.js",
  flow: true,
  essential: true,
  nonHkg: true,
  skippable: true,

  render(el) {
    const { t, ctx, br } = CarrotIntro;

    const OPTIONS = [
      [true, "longOn", "longOnD"],
      [false, "longOff", "longOffD"],
    ];

    el.innerHTML = `
      ${CarrotIntroIcons.ctrl}
      <h2 class="intro-title">${t("longTitle")}</h2>
      <p class="intro-lead">${br(t("longSub"))}</p>
      <div class="intro-opts">
        ${OPTIONS.map(([on, tk, dk]) => `
          <button class="intro-opt intro-opt--desc ${ctx.long === on ? "is-picked" : ""}"
                  type="button" data-long="${on ? 1 : 0}" aria-pressed="${ctx.long === on}">
            ${t(tk)}
            <span class="intro-opt__d">${br(t(dk))}</span>
          </button>`).join("")}
      </div>`;

    el.querySelectorAll("[data-long]").forEach((opt) => {
      opt.addEventListener("click", () => {
        ctx.long = opt.dataset.long === "1";
        CarrotIntroShell.pick(opt, CarrotIntro.nextAfter("long") || "legal");
      });
    });
  },
});
