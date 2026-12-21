"use strict";

/* 기본 설정 — 외장 모니터 (2026-12-21 사용자 요청)
 *
 * 콤마 USB 에 TURZX 9.2 모니터가 꽂혀 있는지 서버가 sysfs USB id 로 본다(features/intro/hardware.py,
 * 장치를 열지 않으므로 돌고 있는 HUD 를 건드리지 않는다). 있으면 커스텀 클러스터로 켜기를 권한다:
 *   ClusterHud 1, ClusterHudDisplayMode 3(커스텀 클러스터), ClusterHudBrightness 0(자동), ClusterHudFps 20.
 * 값은 서버에만 있고(hardware.py CLUSTER_MONITOR_VALUES), 마무리 단계가 /api/intro/apply_cluster 로 한 번에 쓴다.
 *
 * 못 찾으면 다시 찾기와 넘어가기만 둔다 — 없는 모니터를 켜 둘 이유가 없고, 나중에 달면 설정에서 켠다.
 * 12.3 인치는 USB 에 보여도 HUD 모드가 없어(cluster_usb_display.py HUD_MODE_PRODUCT_IDS) 지원 안 함으로 알린다. */

CarrotIntro.register({
  id: "monitor",
  file: "step_monitor.js",
  flow: true,
  skippable: true,

  render(el) {
    const { t, ctx, br } = CarrotIntro;
    el.innerHTML = `
      ${CarrotIntroIcons.monitor}
      <h2 class="intro-title">${t("monTitle")}</h2>
      <div class="intro-host" data-mon-host>
        <p class="intro-lead intro-lead--wait">${t("monLooking")}</p>
      </div>`;
    const host = el.querySelector("[data-mon-host]");
    let alive = true;

    const next = () => CarrotIntro.nextAfter("monitor") || "legal";

    function show(hw) {
      if (!alive) return;
      const monitor = hw?.monitor || {};
      if (monitor.found && monitor.supported) {
        const OPTIONS = [[true, "monOn", "monOnD"], [false, "monOff", "monOffD"]];
        host.innerHTML = `
          <p class="intro-lead">${br(t("monFound").replace("{model}", monitor.model))}</p>
          <div class="intro-opts">
            ${OPTIONS.map(([on, tk, dk]) => `
              <button class="intro-opt intro-opt--desc ${ctx.monitor === on ? "is-picked" : ""}"
                      type="button" data-mon="${on ? 1 : 0}" aria-pressed="${ctx.monitor === on}">
                ${t(tk)}
                <span class="intro-opt__d">${br(t(dk))}</span>
              </button>`).join("")}
          </div>`;
        host.querySelectorAll("[data-mon]").forEach((opt) => {
          opt.addEventListener("click", () => {
            ctx.monitor = opt.dataset.mon === "1";
            CarrotIntroShell.pick(opt, next());
          });
        });
        return;
      }
      /* 못 찾음 · 지원 안 함 · 확인 실패: 켤 것이 없으니 값은 쓰지 않는다. */
      ctx.monitor = null;
      const text = monitor.found ? t("monUnsupported").replace("{model}", monitor.model)
        : hw?.error ? t("monError") : t("monNone");
      host.innerHTML = `
        <p class="intro-lead">${br(text)}</p>
        <button class="intro-ghost" type="button" data-mon-retry>${t("monRetry")}</button>
        <button class="intro-cta" type="button" data-mon-next>${t("monNext")}</button>`;
      host.querySelector("[data-mon-next]").addEventListener("click", () => CarrotIntroShell.goTo(next()));
      host.querySelector("[data-mon-retry]").addEventListener("click", (event) => {
        event.currentTarget.disabled = true;
        host.querySelector(".intro-lead").textContent = t("monLooking");
        CarrotIntro.hardware(true).then(show);
      });
    }

    CarrotIntro.hardware().then(show);
    return () => { alive = false; };
  },
});
