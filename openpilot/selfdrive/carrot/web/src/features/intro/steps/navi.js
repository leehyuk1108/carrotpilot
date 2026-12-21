"use strict";

/* 기본 설정 — 폰 내비를 블루투스로 (2026-12-21 사용자 요청: "블루투스로 내비 연결하는 법")
 *
 * 내비 입력 블루투스(CarrotNaviSource 2): Navdy 없이 콤마가 폰의 브리지 앱(com.wayon.navdybridge)에
 * 블루투스로 붙어 티맵·네이버 안내를 받는다. 필요한 것:
 *   1. 폰 앱 — 앱서랍(apps.hyuklee.cc) "당근파일럿 내비 · 블루투스": Wayon Navdy Bridge(필수) + 블루투스판 티맵/네이버
 *   2. 브리지 앱 권한 "근처 기기" 허용(안 하면 콤마에 못 붙음), 삼성은 배터리 제한 없음
 *   3. 폰과 콤마 페어링 한 번 — 당근웹 도구 › 블루투스 › 휴대폰 추가 › 찾기 허용(features/tools/bluetooth.js)
 *   4. 내비 입력을 블루투스로 — 네트워크에서 바꾸면 재부팅해야 적용(carrot_settings.json CarrotNaviSource)
 * 4번만 여기서 쓸 수 있고(마무리 단계), 1~3은 폰과 도구 화면에서 할 일이라 장마다 그림으로 보여 준다.
 *
 * "블루투스로 받기"를 고르면 안내 장으로 넘어가고, 마지막 장에서 다음 단계로 간다.
 * "지금은 안 할게요"는 아무것도 쓰지 않는다. */

CarrotIntro.register({
  id: "navi",
  file: "step_navi.js",
  flow: true,
  skippable: true,

  render(el) {
    const { t, ctx, br } = CarrotIntro;
    el.innerHTML = `<div class="intro-host" data-navi-host></div>`;
    const host = el.querySelector("[data-navi-host]");
    let pager = null;
    const next = () => CarrotIntro.nextAfter("navi") || "legal";

    function choose() {
      pager = null;
      const OPTIONS = [["bt", "naviBt", "naviBtD"], ["later", "naviLater", "naviLaterD"]];
      host.innerHTML = `
        ${CarrotIntroIcons.navi}
        <h2 class="intro-title">${t("naviTitle")}</h2>
        <p class="intro-lead">${br(t("naviSub"))}</p>
        <div class="intro-opts">
          ${OPTIONS.map(([value, tk, dk]) => `
            <button class="intro-opt intro-opt--desc ${value === "bt" && ctx.navi === "bt" ? "is-picked" : ""}"
                    type="button" data-navi="${value}">
              ${t(tk)}
              <span class="intro-opt__d">${br(t(dk))}</span>
            </button>`).join("")}
        </div>`;
      host.querySelectorAll("[data-navi]").forEach((opt) => {
        opt.addEventListener("click", () => {
          if (opt.dataset.navi === "bt") {
            ctx.navi = "bt";
            guide();
          } else {
            ctx.navi = null;
            CarrotIntroShell.pick(opt, next());
          }
        });
      });
    }

    function guide() {
      host.innerHTML = `<h2 class="intro-title intro-title--guide">${t("naviGuideTitle")}</h2><div data-navi-pages></div>`;
      const pages = t("naviPages").map((page, index) => ({ ...page, visual: CarrotIntroMocks.navi(index) }));
      pager = CarrotIntroPager.mount(host.querySelector("[data-navi-pages]"), {
        pages,
        doneLabel: t("naviDone"),
        onDone: () => CarrotIntroShell.goTo(next()),
      });
    }

    if (ctx.navi === "bt") guide(); else choose();
    return {
      /* 안내 장 안에서는 앞 장으로, 첫 장이면 고르기 화면으로 돌아간다. */
      onBack() {
        if (!pager) return false;
        if (pager.onBack()) return true;
        choose();
        return true;
      },
    };
  },
});
