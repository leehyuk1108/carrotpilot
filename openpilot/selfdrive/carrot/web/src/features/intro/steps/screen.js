"use strict";

/* 콤마 4 화면 보는 법 (2026-12-21 사용자 요청: "c4 화면에 뜨는 요소의 의미")
 *
 * 기본 화면(new ui 1, Wayon 모양 — selfdrive/ui/mici/onroad/wayon_hud.py)의 요소를 실제 화면 위에 번호로 짚는다.
 * 그림은 docs/readme/c4-nui.gif 의 두 장면(12/17 실제 주행 기록을 C4 GPU 로 그린 것, 536×240)이다.
 *   1장  운전자 감시(driver_state.py) · 핸들(초록=조향 중) · 감속 이유 배지(deceleration_badge.py) ·
 *        토크 바(torque_bar.py) · 주행 경로(model_renderer.py, 초록=오픈파일럿이 운전 중)
 *   2장  사각지대 차(blind_spot_indicators.py, 그동안 핸들 그림은 숨음) · 배지 색과 글자
 *   3장  그림에 없는 것: 설정 속도 MAX(바꾼 뒤 2.5초) · 앞차 막대(lead_bar.py 레이더 초록/카메라 파랑)와
 *        상대 속도·거리(lead_info.py 멀어지면 초록, 다가오면 주황→빨강) · 주황 핸들 !(wayon_hud.py critical) · 주차·오토홀드 시간
 * 핀 좌표는 그 그림에서 잰 비율(%)이다. 그림을 바꾸면 같이 고친다.
 * C3 는 화면이 달라 건너뛴다(c4Only, 기기는 /api/intro/hardware). */

(() => {
const C4_SHOTS = [
  {
    src: "/assets/intro/c4-screen.jpg",
    pins: [["1", 15.5, 13], ["2", 14.5, 70], ["3", 41, 62], ["4", 63.5, 87], ["5", 57, 47]],
  },
  {
    src: "/assets/intro/c4-screen-bsm.jpg",
    pins: [["A", 26, 58], ["B", 41, 62]],
  },
];

function c4Shot(shot, alt) {
  return `<figure class="intro-shot">
    <img src="${shot.src}" alt="${alt}" width="536" height="240" loading="eager" decoding="async">
    ${shot.pins.map(([label, x, y]) => `<i class="intro-pin" style="left:${x}%;top:${y}%">${label}</i>`).join("")}
  </figure>`;
}

function legend(rows, marks) {
  return `<dl class="intro-legend">${rows.map(([title, text], i) => `
    <div class="intro-legend__row">
      <dt>${marks ? `<i class="intro-pin intro-pin--inline">${marks[i]}</i>` : ""}${title}</dt>
      <dd>${text}</dd>
    </div>`).join("")}</dl>`;
}

function c4Extras(rows) {
  const icons = [
    `<span class="intro-ico intro-ico--max">88<small>MAX</small></span>`,
    `<span class="intro-ico intro-ico--lead"><i class="is-radar"></i><i class="is-vision"></i></span>`,
    `<span class="intro-ico intro-ico--crit"><img src="/shared-assets/icons_mici/wheel_critical.png" alt="" width="26" height="26"><img
      class="is-bang" src="/shared-assets/icons_mici/exclamation_point.png" alt="" width="4" height="20"></span>`,
    `<img class="intro-ico" src="/shared-assets/icons/autohold.png" alt="" width="40" height="40">`,
    `<span class="intro-ico intro-ico--ui">UI</span>`,
  ];
  return `<dl class="intro-legend intro-legend--icons">${rows.map(([title, text], i) => `
    <div class="intro-legend__row">
      <dt>${icons[i] || ""}${title}</dt>
      <dd>${text}</dd>
    </div>`).join("")}</dl>`;
}

CarrotIntro.register({
  id: "screen",
  file: "step_screen.js",
  flow: true,
  c4Only: true,

  render(el) {
    const { t } = CarrotIntro;
    el.innerHTML = `
      <h2 class="intro-title intro-title--guide">${t("scrTitle")}</h2>
      <div data-screen-pages></div>`;
    const [p1, p2, p3] = t("scrPages");
    const pages = [
      { ...p1, visual: c4Shot(C4_SHOTS[0], t("scrAlt1")), after: legend(t("scrLegend1"), ["1", "2", "3", "4", "5"]) },
      { ...p2, visual: c4Shot(C4_SHOTS[1], t("scrAlt2")), after: legend(t("scrLegend2"), ["A", "B"]) },
      { ...p3, after: c4Extras(t("scrLegend3")) },
    ];
    const pager = CarrotIntroPager.mount(el.querySelector("[data-screen-pages]"), {
      pages,
      doneLabel: t("scrDone"),
      onDone: () => CarrotIntroShell.goTo(CarrotIntro.nextAfter("screen") || "outro"),
    });
    return { onBack: () => pager.onBack() };
  },
});
})();
