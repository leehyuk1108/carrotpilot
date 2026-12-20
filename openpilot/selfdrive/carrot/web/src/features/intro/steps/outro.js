"use strict";

/* 6단계 — 마무리 (마지막)
 *
 * 여기서 실제 쓰기가 일어난다:
 *   1. apply_preset  — 서버가 param 7개 일괄 적용 (복원 경로·현대가 아닌 차에서는 건너뜀)
 *   2. 기본 설정 단계 값 — 롱컨 켜기(현대가 아닌 차), 깜빡이 차로 변경, 설정 화면 모드.
 *                       고르지 않았거나 건너뛴 값은 쓰지 않는다.
 *   3. complete      — /data/carrot/state/intro.json 에 완료 기록
 *
 * 복원으로 온 경우(ctx.restored)에는 프리셋을 적용하지 않는다.
 * 백업이 이미 담고 있는 값을 프리셋으로 덮어쓰면 안 된다.
 *
 * 선택할 게 없는 단계라 진행 액션이 하나 있다. */

CarrotIntro.register({
  id: "outro",
  file: "step6_outro.js",
  flow: true,

  render(el) {
    const { t, br, ctx, isHkg } = CarrotIntro;

    el.innerHTML = `
      ${CarrotIntroIcons.chill}
      <h2 class="intro-title">${t("outTitle")}</h2>
      <p class="intro-lead">${ctx.restored ? t("rsDone") + "<br>" : ""}${br(t("outSub"))}${
        ctx.long !== null && !ctx.restored && !isHkg() ? "<br>" + t("outLongNote") : ""}</p>
      <button class="intro-cta" type="button" data-done>${t(ctx.preview ? "previewDone" : "start")}</button>`;

    const cta = el.querySelector("[data-done]");

    cta.addEventListener("click", async () => {
      cta.disabled = true;

      try {
        if (!ctx.restored) {
          if (ctx.preset && isHkg()) await CarrotIntroApi.applyPreset(ctx.preset);
          /* 현대를 골랐다가 돌아와 다른 차로 바꾼 경우처럼 남은 값은 그 차에 맞을 때만 쓴다. */
          if (ctx.long !== null && !isHkg()) await CarrotIntroApi.setLong(ctx.long);
          if (ctx.laneChange !== null) await CarrotIntroApi.setLaneChange(ctx.laneChange);
        }
        if (ctx.settingsMode) await CarrotIntroApi.setSettingsMode(ctx.settingsMode);
        await CarrotIntroApi.complete(ctx.restored ? "restored_file" : "user_finished");
      } catch (err) {
        /* 완료 기록에 실패하면 다음 접속에 인트로가 또 뜬다.
           그래도 앱 진입은 막지 않는다 — 사용자를 가두는 게 더 나쁘다.
           여기서는 재시도할 수 있게 되돌린다. */
        cta.disabled = false;
        CarrotIntroShell.error(`설정 적용 실패: ${err.message}`);
        return;
      }

      CarrotIntroShell.finish();
    });
  },
});
