"use strict";

/* 기본 설정 — 폰 내비를 블루투스로 (2026-12-21 사용자 요청: "블루투스로 내비 연결하는 법",
 * 같은 날 "한 파트 한 파트씩 같이 해 가면서 진짜로 연결해 보게끔")
 *
 * 내비 입력 블루투스(CarrotNaviSource 2): Navdy 없이 콤마가 폰의 브리지 앱(com.wayon.navdybridge)에
 * 블루투스로 붙어 티맵·네이버 안내를 받는다. 다섯 장을 같이 한다:
 *   1. 폰 앱 — 앱서랍(apps.hyuklee.cc) "HL파일럿 내비 · 블루투스": Wayon Navdy Bridge(필수) + 블루투스판 티맵/네이버.
 *      QR·링크 열기·링크 복사로 그 칸에 바로 보낸다(bt_live.js install)
 *   2. 브리지 앱 권한 "근처 기기" 허용(안 하면 콤마에 못 붙음), 삼성은 배터리 제한 없음
 *   3. 진짜 짝짓기 — 이 화면에서 찾기 허용을 열고, 폰에 뜬 6자리를 여기서 확인한다(bt_live.js pairing)
 *   4. 진짜 연결 — 내비 입력을 그 자리에서 블루투스로 바꾸고, 브리지가 폰에 붙는 것을 본다(bt_live.js link)
 *   5. 길안내는 재부팅 뒤 — 마무리의 "저장하고 재부팅"(carrot_serv 가 다시 떠야 안내를 받는다)
 * 3·4장은 해내야 "다음"이 열린다.
 *
 * 1~4장 아래의 "나중에 할게요"(같은 날 사용자: "나중에 버튼 만들어줘. 블루투스 스킵할 수 있게")와 고르기 화면의
 * "지금은 안 할게요"는 같다 — 블루투스 안내를 빠져나가 다음 단계로 가고, 아무것도 쓰지 않는다. 4장이 이미 내비 입력을
 * 바꿨다면 원래 값으로 되돌린다. 마무리 화면이 나중에 하는 법을 한 줄 알려 준다(outNaviLaterNote). */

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

    function closePager() {
      pager?.destroy();
      pager = null;
    }

    /* 연결 확인 장이 바꾼 내비 입력을 되돌린다. 실패해도 막지 않는다 — 고급자 설정에서 바꿀 수 있다. */
    function undoNaviWrite() {
      if (!ctx.naviWritten) return;
      const before = ctx.naviSourceBefore;
      ctx.naviWritten = false;
      if (before === null || before === 2) return;
      CarrotIntroApi.setNaviSource(before).catch((err) => console.error("[intro] navi source restore failed", err));
    }

    /* 블루투스는 나중에: 안 고른 것으로 하고, 이미 바꾼 내비 입력은 되돌린다. */
    function skipBluetooth() {
      ctx.navi = null;
      ctx.naviLater = true;
      undoNaviWrite();
    }

    function later() {
      skipBluetooth();
      closePager();
      CarrotIntroShell.goTo(next());
    }

    function choose() {
      closePager();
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
            ctx.naviLater = false;
            guide();
          } else {
            skipBluetooth();
            CarrotIntroShell.pick(opt, next());
          }
        });
      });
    }

    function guide() {
      closePager();
      host.innerHTML = `<h2 class="intro-title intro-title--guide">${t("naviGuideTitle")}</h2><div data-navi-pages></div>`;
      const text = t("naviPages");
      const laterBtn = { skipLabel: t("naviLaterBtn"), skip: later };
      const pages = [
        { ...text[0], live: CarrotIntroBt.install, nextLabel: t("naviInstalled"), ...laterBtn },
        { ...text[1], visual: CarrotIntroMocks.navi(0), nextLabel: t("naviAllowed"), ...laterBtn },
        { ...text[2], live: CarrotIntroBt.pairing, gate: true, ...laterBtn },
        { ...text[3], live: CarrotIntroBt.link, gate: true, ...laterBtn },
        { ...text[4], visual: CarrotIntroMocks.navi(1) },
      ];
      pager = CarrotIntroPager.mount(host.querySelector("[data-navi-pages]"), {
        pages,
        doneLabel: t("naviDone"),
        onDone: () => CarrotIntroShell.goTo(next()),
      });
    }

    if (ctx.navi === "bt") guide(); else choose();
    return {
      cleanup: closePager,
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
