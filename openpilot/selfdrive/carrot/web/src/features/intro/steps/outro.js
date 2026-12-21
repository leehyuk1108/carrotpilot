"use strict";

/* 6단계 — 마무리 (마지막)
 *
 * 여기서 실제 쓰기가 일어난다:
 *   1. apply_preset  — 서버가 param 7개 일괄 적용 (복원 경로·현대가 아닌 차에서는 건너뜀)
 *   2. 기본 설정 단계 값 — 롱컨 켜기(현대가 아닌 차), 깜빡이 차로 변경, 외장 모니터(커스텀 클러스터),
 *                       내비 입력 블루투스, 설정 화면 모드. 고르지 않았거나 건너뛴 값은 쓰지 않는다.
 *   3. complete      — /data/carrot/state/intro.json 에 완료 기록
 *
 * 복원으로 온 경우(ctx.restored)에는 프리셋을 적용하지 않는다.
 * 백업이 이미 담고 있는 값을 프리셋으로 덮어쓰면 안 된다.
 *
 * 선택할 게 없는 단계라 진행 액션이 하나 있다. 내비 입력을 블루투스로 바꿨으면 재부팅해야 적용되므로
 * (네트워크→블루투스) "저장하고 재부팅"을 하나 더 둔다 — /api/reboot 는 DoReboot 로 manager 가 정리하고 재부팅한다. */

CarrotIntro.register({
  id: "outro",
  file: "step6_outro.js",
  flow: true,
  essential: true,

  render(el) {
    const { t, br, ctx, isHkg } = CarrotIntro;
    const notes = [];
    if (!ctx.restored) {
      if (ctx.long !== null && !isHkg()) notes.push(t("outLongNote"));
      if (ctx.monitor === true) notes.push(t("outMonitorNote"));
      if (ctx.navi === "bt") notes.push(t(ctx.naviWritten ? "outNaviLinkedNote" : "outNaviNote"));
      else if (ctx.naviLater) notes.push(t("outNaviLaterNote"));
    }
    if (ctx.logsCoach) notes.push(t("outLogsNote"));
    if (ctx.essential) notes.push(t("outEssentialNote"));
    /* 미리보기는 아무것도 저장하지 않으니 "저장하고 재부팅"을 보여 주지 않는다. */
    const rebootOffer = !ctx.preview && !ctx.restored && ctx.navi === "bt";

    el.innerHTML = `
      ${CarrotIntroIcons.chill}
      <h2 class="intro-title">${t("outTitle")}</h2>
      <p class="intro-lead">${ctx.restored ? t("rsDone") + "<br>" : ""}${br(t("outSub"))}</p>
      ${notes.length ? `<ul class="intro-notes">${notes.map((n) => `<li>${br(n)}</li>`).join("")}</ul>` : ""}
      <button class="intro-cta" type="button" data-done>${t(ctx.preview ? "previewDone" : "start")}</button>
      ${rebootOffer ? `<button class="intro-ghost" type="button" data-done-reboot>${t("outReboot")}</button>` : ""}`;

    const cta = el.querySelector("[data-done]");
    const rebootButton = rebootOffer ? el.querySelector("[data-done-reboot]") : null;

    const run = async (reboot) => {
      cta.disabled = true;
      if (rebootButton) rebootButton.disabled = true;

      try {
        if (!ctx.restored) {
          if (ctx.preset && isHkg()) await CarrotIntroApi.applyPreset(ctx.preset);
          /* 현대를 골랐다가 돌아와 다른 차로 바꾼 경우처럼 남은 값은 그 차에 맞을 때만 쓴다. */
          if (ctx.long !== null && !isHkg()) await CarrotIntroApi.setLong(ctx.long);
          if (ctx.laneChange !== null) await CarrotIntroApi.setLaneChange(ctx.laneChange);
          if (ctx.monitor === true) await CarrotIntroApi.applyCluster();
          if (ctx.navi === "bt") await CarrotIntroApi.setNaviBluetooth();
        }
        if (ctx.settingsMode) await CarrotIntroApi.setSettingsMode(ctx.settingsMode);
        await CarrotIntroApi.complete(ctx.restored ? "restored_file" : "user_finished");
      } catch (err) {
        /* 완료 기록에 실패하면 다음 접속에 인트로가 또 뜬다.
           그래도 앱 진입은 막지 않는다 — 사용자를 가두는 게 더 나쁘다.
           여기서는 재시도할 수 있게 되돌린다. */
        cta.disabled = false;
        if (rebootButton) rebootButton.disabled = false;
        CarrotIntroShell.error(`${t("outFailed")}: ${err.message}`);
        return;
      }

      if (reboot) {
        try {
          await CarrotIntroApi.reboot();
          ctx.rebooting = true;   // 로그 따라 하기는 다시 열릴 때로 미룬다(shell.js finish)
        } catch (err) {
          /* 설정과 완료 기록은 이미 썼다. 재부팅만 거절됐으면(인게이지 중 등) 알리고 재부팅 버튼을 거둔다.
             "시작하기"로 들어가 나중에 재부팅하면 된다. */
          console.error("[intro] reboot failed", err);
          rebootButton.remove();
          cta.disabled = false;
          CarrotIntroShell.error(t("outRebootFailed"));
          return;
        }
      }
      CarrotIntroShell.finish();
    };

    cta.addEventListener("click", () => run(false));
    rebootButton?.addEventListener("click", () => run(true));
  },
});
