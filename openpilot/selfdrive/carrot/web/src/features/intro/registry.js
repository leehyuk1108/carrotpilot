"use strict";

/* 인트로 레지스트리
 *
 * step 파일들이 여기에 자기를 등록한다. 셸(intro.js)이 마지막에 로드되어
 * 등록된 것들을 굴린다. app.js 가 마지막에 도는 기존 패턴과 같다.
 *
 * step 계약:
 *   {
 *     id:      "car",                 고유 id. 이동은 전부 이 id 로 한다.
 *     file:    "step2_car.js",        (개발 표시용)
 *     flow:    true,                  본 흐름에 속하는가 (restore 는 false)
 *     hkgOnly: true,                  현대·기아·제네시스일 때만 (선택). HDA·주행제어(하네스 프리셋)가
 *                                     그렇다. 다른 브랜드에는 뜻이 없는 질문이고, 프리셋은 그 차의
 *                                     AutoEngage·AutoCruiseControl·SpeedFromPCM 까지 바꾼다.
 *     nonHkg:  true,                  현대·기아·제네시스가 아닐 때만 (선택). 롱컨 켜기(AlphaLongitudinalEnabled)
 *                                     가 그렇다 — 현대 쪽은 주행제어 프리셋이 롱컨을 정한다.
 *     c4Only:  true,                  콤마 4 화면 안내 (선택). 기기가 C3 로 확인되면 건너뛴다. 기기를 모르면
 *                                     (맥 미리보기 등) 보여 준다 — 기본 기기가 C4 다.
 *     essential: true,                주행에 꼭 필요한 단계 (선택). 처음 설치한 기기가 설정을 기다릴 때(ctx.essential,
 *                                     system/manager/hlpilot_setup.py)는 이 단계만 거친다. 블루투스 내비·외장 모니터·
 *                                     설정 화면 모드·C4 화면·로그 안내는 나중에 설정에서 한다(2026-12-21 사용자 요청).
 *     skippable: true,                기본 설정 단계 (선택). 셸이 아래에 "기본 설정 건너뛰기"를 붙이고,
 *                                     누르면 법적 고지(SKIP_TARGET)로 간다. 건너뛴 단계의 값은 쓰지 않는다
 *                                     (2026-12-21 사용자 요청).
 *     render(el) -> cleanup?          el 은 .intro-col. 정리 함수를 반환할 수 있다.
 *   }
 *
 * 일관성은 각 step 이 아니라 셸이 강제한다: 카드/전환/타이포/버튼은
 * 전부 셸과 intro.css 소유. step 은 컨텐츠만 그린다.
 */

globalThis.CarrotIntro = (() => {
  const steps = [];

  /* 마법사가 모으는 값. 마지막에 서버로 넘어간다.
     lang 기본값은 브라우저 언어 감지 결과 — 못 알아보면 영어.
     (detectCarrotIntroLang — intro_i18n.js) */
  const ctx = {
    lang: detectCarrotIntroLang(),
    preview: false, // 터미널에서 연 실제 흐름의 dry-run. 장치/브라우저 상태를 쓰지 않는다.
    tour: false,    // 업데이트 뒤 한 번 보여 주는 안내(state.py TOUR_VERSION). 미리보기와 같이 아무것도 쓰지 않는다.
    essential: false, // 처음 설치한 기기가 이 설정을 기다린다(주행 막힘) — 주행에 꼭 필요한 단계만 거친다
    car: "",
    maker: "",
    hda: null,     // 0 = HDA1, 1 = HDA2, null = 미선택/비HKG
    preset: null,  // "radar_long" | "camera_long" | "stock"
    long: null,    // 롱컨 켜기 true/false, null = 안 고름 (현대가 아닌 차)
    laneChange: null, // LaneChangeNeedTorque 0 | 1 | -1, null = 안 고름
    settingsMode: null, // 설정 화면 "beginner" | "expert", null = 안 고름(기본 초보자 그대로)
    monitor: null, // 외장 모니터를 커스텀 클러스터로 켤까 true/false, null = 안 고름·못 찾음
    navi: null,    // "bt" = 내비 입력을 블루투스로, null = 그대로
    naviWritten: false,     // 연결 확인 장이 내비 입력을 이미 블루투스로 바꿨나 (미리보기는 안 바꾼다)
    naviSourceBefore: null, // 바꾸기 전 내비 입력 — "지금은 안 할게요"로 돌아서면 되돌린다
    naviLater: false,       // 블루투스를 "나중에"로 넘겼다 — 마무리에서 나중에 하는 법을 알려 준다
    logsCoach: false, // 로그 단계에서 "같이 해 보기" — 안내를 마친 뒤 실제 로그 화면에서 따라 하기(coach_logs.js)
    rebooting: false, // 마무리에서 "저장하고 재부팅"을 눌렀다 — 따라 하기를 다시 열릴 때로 미룬다
    device: "",    // "c4" | "c3" | "" (모름) — /api/intro/hardware
    hw: null,      // 마지막 하드웨어 확인 결과 { device, monitor: { found, model, supported } }
    restored: false, // 백업 복원으로 들어왔나 (프리셋 적용을 건너뛴다)
  };

  function reset() {
    Object.assign(ctx, {
      lang: detectCarrotIntroLang(),
      preview: false,
      tour: false,
      essential: false,
      car: "", maker: "", hda: null, preset: null, long: null, laneChange: null, settingsMode: null,
      monitor: null, navi: null, naviWritten: false, naviSourceBefore: null, naviLater: false, logsCoach: false, rebooting: false, device: "", hw: null, restored: false,
    });
    hardwareRun = null;
  }

  /* 하드웨어 확인 — 인트로를 열 때 한 번 시작해 두고, 외장 모니터 단계가 기다린다.
     refresh 면 다시 읽는다(모니터를 방금 꽂은 경우). 읽기만 하므로 미리보기에서도 부른다.
     실패하면 기기를 모르는 것으로 둔다(C4 안내를 보여 주고 모니터는 "못 찾음"). */
  let hardwareRun = null;
  function hardware(refresh = false) {
    if (hardwareRun && !refresh) return hardwareRun;
    hardwareRun = Promise.resolve()
      .then(() => CarrotIntroApi.hardware())
      .then((r) => {
        ctx.hw = { device: String(r?.device || ""), monitor: r?.monitor || { found: false, model: "", supported: false } };
        ctx.device = ctx.hw.device;
        return ctx.hw;
      })
      .catch(() => {
        ctx.hw = { device: ctx.device, monitor: { found: false, model: "", supported: false }, error: true };
        return ctx.hw;
      });
    return hardwareRun;
  }

  /* 현대·기아·제네시스 판정.
     /api/cars 의 makers 키는 car_docs 이름의 첫 토큰이다
     (features/cars.py + utils.js:7 주석 참조).
     ⚠ 디바이스에서 GET /api/cars 응답으로 실제 키를 확인해야 확정된다. */
  const HKG_MAKERS = new Set(["Hyundai", "Kia", "Genesis"]);
  const isHkg = () => HKG_MAKERS.has(ctx.maker);

  /* 프리셋 값은 여기 없다. server/features/intro/presets.py 가 단일 진실이고
     클라이언트는 이름("radar_long" | "camera_long" | "stock")만 보낸다.
     값을 두 곳에 두면 캐시된 구버전 JS 가 낡은 값을 쓰게 된다. */
  const PRESET_NAMES = ["radar_long", "camera_long", "stock"];

  function register(step) {
    if (!step || !step.id) throw new TypeError("CarrotIntro.register: id 필요");
    if (typeof step.render !== "function") throw new TypeError(`CarrotIntro.register: ${step.id}.render 필요`);
    if (steps.some((s) => s.id === step.id)) throw new Error(`CarrotIntro.register: id 중복 — ${step.id}`);
    steps.push(step);
  }

  const get = (id) => steps.find((s) => s.id === id) || null;

  /* 진행 표시용 — 현재 조건에서 실제로 거치게 될 단계들 */
  const flow = () => steps.filter((s) => s.flow && (!s.hkgOnly || isHkg()) && (!s.nonHkg || !isHkg())
    && (!s.c4Only || ctx.device !== "c3") && (!ctx.essential || s.essential));

  /* "기본 설정 건너뛰기"가 가는 곳. 법적 고지·로그 안내·마무리는 누구나 거친다. */
  const SKIP_TARGET = "legal";

  /* 지금 조건에서 id 다음에 올 단계. 차를 고른 뒤 어디로 갈지를 단계마다
     따로 적지 않고 flow() 하나로 정한다 — 현대가 아니면 HDA·주행제어를 건너뛴다. */
  const nextAfter = (id) => {
    const order = flow();
    const at = order.findIndex((s) => s.id === id);
    return at >= 0 && at + 1 < order.length ? order[at + 1].id : null;
  };

  /* 문구 */
  const t = (key) => {
    const pack = CarrotIntroI18n[ctx.lang] || CarrotIntroI18n.ko;
    /* 업데이트 안내에서는 "미리보기" 문구 대신 같은 이름 + Tour 문구가 있으면 그것을 쓴다. */
    if (ctx.tour) {
      const tourKey = `${key}Tour`;
      if (pack[tourKey] != null) return pack[tourKey];
      if (CarrotIntroI18n.ko[tourKey] != null) return CarrotIntroI18n.ko[tourKey];
    }
    return pack[key] != null ? pack[key] : (CarrotIntroI18n.ko[key] || key);
  };
  const br = (s) => String(s).replace(/\n/g, "<br>");

  /* 로고는 selfdrive/assets/img_hlpilot_wordmark.png 다(부팅 스피너의
     img_spinner_comma.png 와 같은 HLPilot 글자).
     config.SOUND_ASSETS_DIR 가 그 디렉터리를 가리키고 static.py 가
     /sound-assets/ 로 서빙하므로 신규 라우트가 필요 없다. */
  const assetUrl = (name) => `/sound-assets/${name}`;

  /* 선택한 언어를 문서에 반영한다. 안 하면 <html lang> 이 index.html 의
     값으로 고정되어, 영어를 골라도 보조기술이 한국어 발음 규칙으로 읽는다. */
  function applyLang() {
    try {
      document.documentElement.lang = ctx.lang;
    } catch (_) {}
  }

  return { steps, register, get, flow, nextAfter, ctx, reset, hardware, isHkg, PRESET_NAMES, SKIP_TARGET, t, br, assetUrl, applyLang };
})();

/* ═══════════════════════════════════════════════════════════
   아이콘 — SVG 신규 제작.
   레포에 자동차 일러스트가 없어 새로 그렸다. 로고만 원본 PNG 를 쓴다
   (손그림 캐릭터라 SVG 재현 불가, 이미 /sound-assets/ 로 서빙 중).

   ── 공통 규칙 (일관성의 근거) ──
   · viewBox 0 0 120 120, 모든 선은 stroke-width 5 / round cap·join
   · 내용은 x·y 20~100 안에 두고, 광학 중심을 (60, 60~63) 에 맞춘다
   · .stroke = currentColor(--md-primary), .soft = --md-outline-var(맥락)
   · 채우기(fill) 금지 — 선 도형과 면 도형을 섞으면 무게가 안 맞는다
   · 떠 있는 조각 금지 — 모든 선은 다른 선에 닿거나 명확한 의미를 갖는다

   ── 2026-07-17 전면 재작업. 이전 버전의 실제 결함 ──
   car     바퀴(x42·78)와 다른 위치(x30·90)에 다리가 매달려 다리가 4개였고,
           차대선이 바퀴를 관통했다.
   hda     화살표 위에 아무데도 안 붙은 사각형이 떠 있었다.
   ctrl    스포크가 림에도 허브에도 닿지 않고 공중에 떠 있었다
           (34,78 은 림 안쪽 / 48,70 은 허브 바깥).
   chill   6px 짜리 눈이 stroke 5 라 뭉개졌고, 주행 앱에 스마일은 톤이 안 맞았다.
   restore 채운 삼각형과 선 도형을 섞어 무게가 어긋났고,
           undo 와 history 아이콘을 섞어놓아 뜻이 흐렸다.
   ═══════════════════════════════════════════════════════════ */
globalThis.CarrotIntroIcons = {
  /* 차량 선택 — 측면 실루엣.
     차대선은 바퀴 자리(34~50, 70~86)를 비워 바퀴가 그 틈을 메운다. */
  car: `<svg class="intro-icon" viewBox="0 0 120 120" aria-hidden="true">
    <path class="stroke" d="M22 72V60l10-3 9-13h38l9 13 10 3v12"/>
    <path class="stroke" d="M22 72h12M50 72h20M86 72h12"/>
    <circle class="stroke" cx="42" cy="72" r="8"/>
    <circle class="stroke" cx="78" cy="72" r="8"/>
    <path class="soft" d="M32 57h56"/></svg>`,

  /* HDA — 원근으로 좁아지는 차로 + 차로 한가운데로 나아가는 진행선.
     차로유지보조가 하는 일 그대로. */
  hda: `<svg class="intro-icon" viewBox="0 0 120 120" aria-hidden="true">
    <path class="soft" d="M30 104L44 26"/>
    <path class="soft" d="M90 104L76 26"/>
    <path class="stroke" d="M60 98V50"/>
    <path class="stroke" d="M48 62l12-12 12 12"/></svg>`,

  /* 주행제어 — 내 차(아래)가 앞차(위)를 감지해 차간거리를 잡는 모습.
     이 단계는 가감속(롱컨) 방식을 고르는 자리이므로 조향(핸들)이 아니라
     차간거리로 그린다. */
  ctrl: `<svg class="intro-icon" viewBox="0 0 120 120" aria-hidden="true">
    <rect class="soft" x="46" y="20" width="28" height="20" rx="5"/>
    <path class="stroke" d="M46 80A14 14 0 0 1 74 80"/>
    <path class="stroke" d="M36 80A24 24 0 0 1 84 80"/>
    <rect class="stroke" x="44" y="82" width="32" height="24" rx="6"/></svg>`,

  /* 차로 변경 — 원근으로 좁아지는 두 차로와, 왼쪽 차로에서 오른쪽 차로로 옮겨 가는 진행선.
     가운데 점선(soft)은 끊어 그려 차로 경계로 읽힌다. */
  lane: `<svg class="intro-icon" viewBox="0 0 120 120" aria-hidden="true">
    <path class="soft" d="M24 100L36 24M96 100L84 24"/>
    <path class="soft" d="M60 100v-14M60 74V60M60 48V34"/>
    <path class="stroke" d="M42 98V82c0-12 34-14 34-28V34"/>
    <path class="stroke" d="M64 46l12-12 12 12"/></svg>`,

  /* 설정 화면 — 세 줄 슬라이더. 손잡이(원)는 선을 끊은 자리에 놓는다. */
  mode: `<svg class="intro-icon" viewBox="0 0 120 120" aria-hidden="true">
    <path class="soft" d="M26 38h12M54 38h40M26 60h36M78 60h16M26 82h20M62 82h32"/>
    <circle class="stroke" cx="46" cy="38" r="8"/>
    <circle class="stroke" cx="70" cy="60" r="8"/>
    <circle class="stroke" cx="54" cy="82" r="8"/></svg>`,

  /* 외장 모니터 — 받침 위의 가로로 긴 화면. 화면 안 두 줄은 계기판 글자(soft). */
  monitor: `<svg class="intro-icon" viewBox="0 0 120 120" aria-hidden="true">
    <rect class="stroke" x="18" y="36" width="84" height="40" rx="6"/>
    <path class="soft" d="M32 50h20M32 62h12M70 56h18"/>
    <path class="stroke" d="M60 76v12M44 92h32"/></svg>`,

  /* 블루투스 내비 — 폰(왼쪽)에서 콤마(오른쪽)로 가는 전파 두 줄. */
  navi: `<svg class="intro-icon" viewBox="0 0 120 120" aria-hidden="true">
    <rect class="stroke" x="22" y="30" width="30" height="56" rx="6"/>
    <path class="soft" d="M32 76h10"/>
    <path class="stroke" d="M66 48a16 16 0 0 1 0 24M76 40a28 28 0 0 1 0 40"/>
    <path class="stroke" d="M92 52v16"/></svg>`,

  /* 마무리 — 확인. 스마일 대신 체크. */
  chill: `<svg class="intro-icon" viewBox="0 0 120 120" aria-hidden="true">
    <circle class="stroke" cx="60" cy="60" r="34"/>
    <path class="stroke" d="M45 61l11 11 21-25"/></svg>`,

  /* 설정 불러오기 — 백업에서 받아 담는다. 선 도형만. */
  restore: `<svg class="intro-icon" viewBox="0 0 120 120" aria-hidden="true">
    <path class="stroke" d="M60 24v42"/>
    <path class="stroke" d="M43 50l17 16 17-16"/>
    <path class="stroke" d="M26 80v10c0 3 3 6 6 6h56c3 0 6-3 6-6V80"/></svg>`,

  /* 로그 보내기 — 받아 담는 "설정 불러오기" 와 반대 방향. 화살표가 올라가고
     받침은 맥락(soft)이라 두 아이콘이 나란히 봐도 구분된다. */
  logs: `<svg class="intro-icon" viewBox="0 0 120 120" aria-hidden="true">
    <path class="stroke" d="M60 70V26"/>
    <path class="stroke" d="M43 42l17-16 17 16"/>
    <path class="soft" d="M26 80v10c0 3 3 6 6 6h56c3 0 6-3 6-6V80"/></svg>`,

  /* 법적 고지 — 문서 + 느낌표. 모서리 접힘은 문서 외곽선과 맞물린다.
     경고 삼각형을 쓰지 않은 이유: 삼각형은 "위험"이고 이건 "고지"다. */
  legal: `<svg class="intro-icon" viewBox="0 0 120 120" aria-hidden="true">
    <path class="stroke" d="M34 22h32l24 24v52a4 4 0 0 1-4 4H34a4 4 0 0 1-4-4V26a4 4 0 0 1 4-4z"/>
    <path class="soft" d="M66 22v24h24"/>
    <path class="stroke" d="M60 58v18"/>
    <path class="stroke" d="M60 88v.01"/></svg>`,
};
