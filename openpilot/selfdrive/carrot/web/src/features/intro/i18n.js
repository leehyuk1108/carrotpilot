"use strict";

/* 인트로 문구
 *
 * 웹 UI 언어는 ko/en/zh 3종 (web_settings.py: WEB_LANGUAGES).
 * 줄바꿈(\n)은 언어마다 자연스러운 지점에 직접 넣는다.
 * 한 문장을 3개 언어에 기계적으로 맞추지 않는다.
 *
 * 설명은 한 줄로 끝낸다. 선택 화면에서 문단을 읽게 하지 않는다 —
 * 각 선택지가 답해야 하는 건 두 가지뿐이다: 하네스가 어디에 붙었나,
 * 가감속은 누가 하나.
 *
 * 예외는 legalBody 하나다. 이건 훑는 글이 아니라 읽는 글이라
 * 문단 배열로 둔다 (한 문자열에 \n\n 을 넣지 않는다 — 구조가 곧 문단). */

globalThis.CarrotIntroI18n = {
  ko: {
    restore: "기존 설정 불러오기",
    back: "이전",
    preview: "미리보기 · 저장되지 않음",
    previewClose: "닫기",

    carTitle: "차량을 선택하세요",
    carBackToList: "목록으로",
    carEmpty: "지원 차량 목록을 불러오지 못했어요.",
    carAuto: "목록에 없어요 · 자동 인식으로 둘게요",

    hdaTitle: "HDA 종류",
    hda1: "HDA1",
    hda1d: "대부분의 CAN 차량",
    hda2: "HDA2",
    hda2d: "CAN-FD 차량",

    ctrlTitle: "주행제어 방식",
    ctrlSub: "하네스를 어디에 연결하셨나요?",

    /* ① 하네스가 ADAS/레이더에 있으면 코너레이더까지 쓴다 */
    p1: "ADAS · 레이더 롱컨",
    p1d: "ADAS·레이더에 연결 · 코너레이더까지",

    /* ② 당근파일럿 전용.
       근거 — opendbc/car/hyundai/interface.py:179 의 `# carrot` 분기:
       순정 openpilot 은 alpha_long 이 켜져야만 롱컨을 하는데,
       당근파일럿은 CAMERA_SCC 가 켜지면 그 게이트를 무시하고
       openpilotLongitudinalControl 을 강제로 True 로 만든다.
       SCC 메시지는 카메라 버스에서 읽는다 (carstate.py:228). */
    p2: "카메라 롱컨",
    p2d: "SCC 신호가 카메라로 가는 차량",

    /* ③ HyundaiCameraSCC=0 이라 롱컨 강제가 없고,
       SpeedFromPCM=2 로 커브/카메라 감속만 버튼으로 넣는다. */
    p3: "순정",
    p3d: "가감속은 순정 SCC · 조향만",

    /* 기본 설정 단계 (2026-12-21) — 건너뛰기, 롱컨 켜기(현대가 아닌 차), 깜빡이 차로 변경, 설정 화면 */
    skipSetup: "기본 설정 건너뛰기",

    longTitle: "가감속도 맡길까요?",
    longSub: "차와 배선이 지원할 때만 켜져요.\n다음 시동부터 적용돼요.",
    longOn: "켜기 · 롱컨",
    longOnD: "오픈파일럿이 가감속까지 해요\n차에 따라 순정 긴급제동(AEB)이 꺼질 수 있어요",
    longOff: "끄기 · 순정 크루즈",
    longOffD: "가감속은 순정 크루즈 · 조향만",

    lcTitle: "깜빡이를 켜면",
    lcSub: "차로를 어떻게 바꿀까요?",
    lcNow: "바로 넘어가기",
    lcNowD: "옆 차로가 비어 있으면 바로",
    lcNudge: "핸들을 밀면 넘어가기",
    lcNudgeD: "그쪽으로 핸들을 살짝 밀어야 시작",
    lcOff: "넘어가지 않기",
    lcOffD: "차로는 직접 바꿔요",

    modeTitle: "설정 화면",
    modeSub: "설정 탭 위에서 언제든 바꿀 수 있어요.",
    modeBeginner: "초보자 (추천)",
    modeBeginnerD: "꼭 필요한 설정만 한 장에",
    modeExpert: "고급자",
    modeExpertD: "모든 설정을 그룹별로",

    legalTitle: "법적 고지",
    legalBody: [
      "대한민국 자동차관리법 개정안에 따라, 본 소프트웨어를 실제 차량에 장착하거나 주행에 사용하는 것은 법률에 위배될 수 있습니다.",
      "이 저장소에 있는 모든 소프트웨어는 연구, 실험, 시뮬레이션 목적으로만 제공됩니다.",
      "개발자는 본 소프트웨어의 실제 사용으로 인해 발생하는 모든 법적 책임을 지지 않습니다.",
    ],
    legalAck: "확인했습니다",

    /* 로그 보내는 법 — 메뉴 이름은 실제 화면 문구(translations)와 같게 */
    /* 기본 설정·안내 장 (2026-12-21) — 외장 모니터, 블루투스 내비, 콤마 화면, 장 넘기기, 안내 그림 글자(mk*) */
    pagerNext: "다음",
    monTitle: "외장 모니터",
    monLooking: "콤마에 꽂힌 모니터를 찾고 있어요…",
    monFound: "{model} 모니터를 찾았어요.\n계기판으로 쓸까요?",
    monOn: "켜기 · 커스텀 클러스터",
    monOnD: "속도·설정 속도·안전 표지판·시계·음악을 보여 줘요\n밝기 자동 · 초당 20장",
    monOff: "쓰지 않기",
    monOffD: "나중에 고급자 설정의 외부 HUD에서 켤 수 있어요",
    monUnsupported: "{model} 모니터는 아직 지원하지 않아요.\nTURZX 9.2인치만 계기판으로 쓸 수 있어요.",
    monNone: "콤마에 꽂힌 외장 모니터가 없어요.\n방금 꽂았다면 몇 초 뒤 다시 찾아보세요.",
    monError: "모니터를 확인하지 못했어요.\n잠시 뒤 다시 찾아보세요.",
    monRetry: "다시 찾기",
    monNext: "없어요 · 다음",
    naviTitle: "폰 내비 연결",
    naviSub: "티맵·네이버지도 길안내를 콤마가 받으면\n단속 카메라 감속과 회전 안내를 써요.",
    naviBt: "블루투스로 받기 (추천)",
    naviBtD: "나브디 없이 폰과 콤마를 블루투스로 바로 이어요\n연결하는 법을 한 장씩 보여 드릴게요",
    naviLater: "지금은 안 할게요",
    naviLaterD: "나중에 고급자 설정의 내비 입력에서 바꿀 수 있어요",
    naviGuideTitle: "블루투스 내비 연결하기",
    naviPages: [
      { title: "폰에 앱을 깔아요", body: "폰 브라우저로 <a href='https://apps.hyuklee.cc' target='_blank' rel='noopener'>apps.hyuklee.cc</a>를 열고 <b>당근파일럿 내비 · 블루투스</b>에서 <b>Wayon Navdy Bridge</b>(꼭 필요)와 <b>티맵</b>이나 <b>네이버지도</b>를 받아 설치하세요. 플레이 스토어에서 받은 같은 앱이 있으면 먼저 지워야 깔려요. 안드로이드 12 이상 폰만 돼요." },
      { title: "브리지 앱 권한을 켜요", body: "폰 <b>설정 › 애플리케이션 › Wayon Navdy Bridge › 권한</b>에서 <b>근처 기기</b>를 <b>허용</b>하세요. 이걸 안 하면 콤마에 못 붙어요. 삼성 폰은 같은 앱 정보의 <b>배터리</b>를 <b>제한 없음</b>으로 두고, 티맵·네이버지도도 똑같이 해 두세요." },
      { title: "폰과 콤마를 한 번 짝지어요", body: "이 안내를 마친 뒤 차를 세우고 당근웹 <b>도구 › 블루투스</b>를 여세요. <b>휴대폰 추가</b>의 <b>찾기 허용</b>을 누르고, 폰 블루투스 설정의 <b>새 기기 연결</b>에서 <b>comma-</b>로 시작하는 이름을 누르세요. 양쪽에 같은 6자리 숫자가 뜨면 30초 안에 폰은 <b>페어링</b>, 당근웹은 <b>확인</b>을 누르면 돼요." },
      { title: "재부팅하고 내비를 켜요", body: "마지막 화면에서 <b>저장하고 재부팅</b>을 누르면 내비 입력이 블루투스로 바뀌어요. 그다음 티맵이나 네이버지도로 길안내를 시작하면 몇 초 뒤부터 콤마에 안내가 들어와요." },
    ],
    naviDone: "알겠어요",
    scrTitle: "콤마 화면 보는 법",
    scrPages: [
      { title: "주행 중 기본 화면", body: "화면의 번호와 아래 설명을 맞춰 보세요." },
      { title: "옆 차로에 차가 있을 때", body: "사각지대에 차가 있으면 그쪽에 주황 차 그림이 떠요. 그동안 핸들 그림은 잠깐 숨어요." },
      { title: "가끔 나오는 것들", body: "필요할 때만 잠깐 나타나요." },
    ],
    scrAlt1: "콤마 4 주행 화면: 운전자 감시, 핸들, 감속 이유 CAM, 토크 바, 주행 경로",
    scrAlt2: "사각지대에 차가 있을 때의 콤마 4 화면",
    scrLegend1: [
      ["운전자 감시", "얼굴 둘레의 초록 선이 보고 있는 방향이에요. 앞을 덜 보면 주황으로 바뀌고, 휴대폰을 보면 폰 그림이 떠요."],
      ["핸들", "초록이면 오픈파일럿이 핸들을 돌리는 중, 흰색이면 크루즈는 켜져 있지만 조향은 쉬는 중이에요. 실제 핸들 각도만큼 같이 돌아요."],
      ["감속 이유", "왜 속도를 줄이는지 보여 줘요. 흰색은 앞에 있음, 주황 깜빡임은 줄이는 중, 초록은 목표 속도에 도달했다는 뜻이에요."],
      ["토크 바", "오픈파일럿이 핸들을 돌리는 힘이에요. 가운데에서 길게 늘어날수록 세게 돌리고, 노랑·주황이 되면 힘이 한계에 가까워요."],
      ["주행 경로", "오픈파일럿이 가려는 길이에요. 초록이면 오픈파일럿이 운전 중, 흰색·회색이면 쉬는 중이거나 운전자가 조작하는 중이에요."],
    ],
    scrLegend2: [
      ["사각지대 차", "옆 차로 뒤쪽에 차가 있다는 뜻이에요. 이때는 차로를 바꾸지 마세요."],
      [
        "감속 이유 글자",
        "CAM 단속 카메라 · SECTION 구간단속 · BUMP 과속방지턱 · SCHOOL 어린이보호구역 · TURN 내비 회전·커브 · ROUTE 경로의 커브 · VTURN 카메라가 본 커브 · ROAD 도로 제한속도 · MODEL 주행 모델",
      ],
    ],
    scrLegend3: [
      ["설정 속도", "크루즈 속도를 바꾸면 왼쪽 위에 큰 숫자와 MAX가 2.5초 동안 떠요."],
      [
        "앞차 막대",
        "앞차 밑 짧은 막대가 초록이면 레이더, 파랑이면 카메라로 찾은 앞차예요. 옆 숫자는 앞차와의 속도 차이와 거리이고, 멀어지면 초록, 가까워지면 주황에서 빨강이에요.",
      ],
      ["주황 핸들 !", "바로 핸들을 잡으라는 경고예요. 화면 알림과 소리도 같이 나요."],
      ["정차 시간", "멈춰 있으면 주차(P)나 오토홀드 그림과 함께 멈춘 시간이 떠요."],
      ["다른 화면 모양", "고급자 설정의 <b>new ui</b>에서 시계(2)나 로봇 얼굴(3)로 바꿀 수 있어요."],
    ],
    scrDone: "알겠어요",
    mkMemo: ["14:32쯤", "고속도로 합류 구간 · 80km/h", "갑자기 감속해서 브레이크를 밟음"],
    mkWifi: "와이파이",
    mkOr: "또는",
    mkHotspot: "폰 핫스팟",
    mkComma: "콤마",
    mkTabs: ["주행", "설정", "도구", "로그", "터미널"],
    mkDashcam: "대시캠",
    mkScreenRec: "화면녹화",
    mkMenu: "로그 메뉴",
    mkSort: "정렬",
    mkSortAsc: "정렬: 오름차순",
    mkRecent: "최근 로그 전송",
    mkRecentN: "최근 {n}개 전송",
    mkRoute: "12월 21일 14:20 주행",
    mkUploadSelected: "선택 전송",
    mkTags: ["조향", "감속·제동", "가속", "해제·경고", "나브디", "화면", "기타"],
    mkReasonTitle: "무엇이 문제였나요? (선택)",
    mkReasonExample: "14:32 합류 구간 80km/h에서 갑자기 감속, 브레이크로 풀었어요",
    mkSend: "전송",
    mkDone: "전송 완료 5/5",
    mkAppsCat: "당근파일럿 내비 · 블루투스",
    mkRequired: "필수",
    mkTmap: "티맵",
    mkNaver: "네이버지도",
    mkNearby: "근처 기기",
    mkAllow: "허용",
    mkBattery: "배터리",
    mkUnrestricted: "제한 없음",
    mkWebBt: "당근웹 · 블루투스",
    mkAddPhone: "휴대폰 추가",
    mkAllowFind: "찾기 허용",
    mkPhoneBt: "폰 · 새 기기 연결",
    mkConfirm: "확인",
    mkPair: "페어링",
    mkTurn: "300m 앞 우회전",

    logsTitle: "문제가 생기면 로그를 보내 주세요",
    logsPages: [
      { title: "운전 중에는 기억만 해요", body: "언제(몇 시 몇 분), 어디서, 무슨 일이 있었는지만 기억해 두세요. 운전 중에는 당근웹을 만지지 마세요." },
      { title: "차를 세우고 인터넷을 확인해요", body: "안전한 곳에 세운 뒤, 콤마가 와이파이나 폰 핫스팟에 연결돼 있는지 확인하세요. 인터넷이 있어야 보낼 수 있어요." },
      { title: "로그 › 대시캠을 열어요", body: "당근웹 아래쪽 메뉴에서 <b>로그</b>를 누르고, 위쪽에서 <b>대시캠</b>을 고르세요. 넓은 화면에서는 메뉴가 왼쪽에 있어요." },
      { title: "≡ 메뉴에서 최근 5개 전송", body: "오른쪽 위 <b>≡</b>(로그 메뉴)를 누르고 <b>최근 5개 전송</b>을 고르세요. 방금 있었던 일이면 이것 하나로 충분해요. 방금 끝난 구간은 1분쯤 지나야 목록에 나와요." },
      { title: "시각을 알면 그 구간만 골라도 돼요", body: "주행 카드를 펼치면 1분짜리 구간이 시각과 함께 나와요. 그 시각 구간과 바로 앞뒤 구간을 체크하고 <b>선택 전송</b>을 누르세요." },
      { title: "무엇이 문제였는지 적어요", body: "전송 창의 <b>무엇이 문제였나요?</b>에서 종류를 누르고, 언제·어디서·무슨 일이었는지 한 줄로 적은 뒤 <b>전송</b>을 누르세요. 적은 내용은 로그와 함께 브랜치 관리자에게 가요." },
      { title: "끝까지 기다려요", body: "<b>전송 완료 5/5</b>처럼 앞뒤 숫자가 같으면 끝이에요. 다 갈 때까지 콤마 전원과 인터넷을 유지하세요. 실패한 게 있으면 같은 방법으로 다시 보내면 돼요." },
    ],
    logsNext: "알겠어요",

    outTitle: "준비됐어요",
    outSub: "이 차에서 효과 없는 설정은\n설정 화면에서 회색으로 접혀 있어요.\n궁금한 점은 언제든 브랜치 관리자에게 물어보세요.",
    outLongNote: "롱컨 설정은 다음 시동부터 적용돼요.",
    outMonitorNote: "외장 모니터는 커스텀 클러스터로 켜져요(밝기 자동, 초당 20장).",
    outNaviNote: "내비 입력은 블루투스로 바뀌고, 재부팅하면 적용돼요.\n폰은 도구 › 블루투스에서 한 번 짝지어 주세요.",
    outReboot: "저장하고 재부팅",
    outFailed: "설정 적용 실패",
    outRebootFailed: "설정은 저장했지만 재부팅하지 못했어요. 차가 주행 중이면 세운 뒤 도구에서 재부팅하세요.",
    start: "시작하기",
    previewDone: "미리보기 닫기",

    rsTitle: "설정 불러오기",
    rsSub: "이전 기기의 백업에서 그대로.",
    rsFile: "백업 파일 선택",
    rsFiled: "params_backup.json",
    rsDone: "설정을 가져왔어요.",
  },

  en: {
    restore: "Restore my settings",
    back: "Back",
    preview: "Preview · Not saved",
    previewClose: "Close",

    carTitle: "Choose your car",
    carBackToList: "Back to list",
    carAuto: "Not listed · let it detect the car",
    carEmpty: "Could not load the supported car list.",

    hdaTitle: "HDA generation",
    hda1: "HDA1",
    hda1d: "Most CAN cars",
    hda2: "HDA2",
    hda2d: "CAN-FD cars",

    ctrlTitle: "Driving control",
    ctrlSub: "Where is your harness connected?",

    p1: "ADAS · radar long",
    p1d: "On ADAS or radar · corner radar too",

    p2: "Camera long",
    p2d: "On the camera only · CarrotPilot drives accel",

    p3: "Stock",
    p3d: "Stock SCC drives accel · steering only",

    skipSetup: "Skip basic setup",

    longTitle: "Let it handle speed too?",
    longSub: "Turns on only if the car and wiring support it.\nTakes effect from the next start.",
    longOn: "On · openpilot long",
    longOnD: "openpilot drives accel and braking\nOn some cars the stock AEB turns off",
    longOff: "Off · stock cruise",
    longOffD: "Stock cruise drives speed · steering only",

    lcTitle: "With the turn signal on",
    lcSub: "How should it change lanes?",
    lcNow: "Change right away",
    lcNowD: "As soon as the next lane is clear",
    lcNudge: "Change on a nudge",
    lcNudgeD: "Nudge the wheel that way to start",
    lcOff: "Don't change lanes",
    lcOffD: "You change lanes yourself",

    modeTitle: "Settings view",
    modeSub: "Switch any time at the top of Settings.",
    modeBeginner: "Beginner (recommended)",
    modeBeginnerD: "Just what you need, on one page",
    modeExpert: "Expert",
    modeExpertD: "Every setting, by group",

    legalTitle: "Legal notice",
    legalBody: [
      "Under the amended Motor Vehicle Management Act of the Republic of Korea, installing this software in an actual vehicle or using it while driving may violate the law.",
      "All software in this repository is provided for research, experimentation, and simulation purposes only.",
      "The developers accept no legal liability whatsoever arising from actual use of this software.",
    ],
    legalAck: "I understand",

    /* 기본 설정·안내 장 (2026-12-21) — 외장 모니터, 블루투스 내비, 콤마 화면, 장 넘기기, 안내 그림 글자(mk*) */
    pagerNext: "Next",
    monTitle: "Outside monitor",
    monLooking: "Looking for a monitor on the comma…",
    monFound: "Found a {model} monitor.\nUse it as the cluster?",
    monOn: "On · custom cluster",
    monOnD: "Speed, set speed, safety signs, clock and music\nAutomatic brightness · 20 frames a second",
    monOff: "Don't use it",
    monOffD: "Turn it on later under External HUD in expert settings",
    monUnsupported: "The {model} monitor is not supported yet.\nOnly the TURZX 9.2-inch works as the cluster.",
    monNone: "No outside monitor is plugged into the comma.\nIf you just plugged one in, look again in a few seconds.",
    monError: "Couldn't check for a monitor.\nTry again in a moment.",
    monRetry: "Look again",
    monNext: "None · next",
    naviTitle: "Phone navigation",
    naviSub: "With Tmap or Naver Map guidance on the comma,\nit slows for speed cameras and shows turns.",
    naviBt: "Over Bluetooth (recommended)",
    naviBtD: "Phone to comma directly, no Navdy\nThe next pages show how, one at a time",
    naviLater: "Not now",
    naviLaterD: "Change it later under Navigation Input in expert settings",
    naviGuideTitle: "Connect navigation over Bluetooth",
    naviPages: [
      { title: "Install the apps on the phone", body: "Open <a href='https://apps.hyuklee.cc' target='_blank' rel='noopener'>apps.hyuklee.cc</a> in the phone's browser and, under <b>CarrotPilot navigation · Bluetooth</b>, install <b>Wayon Navdy Bridge</b> (required) and <b>Tmap</b> or <b>Naver Map</b>. If the same app came from the Play Store, remove it first. The phone needs Android 12 or later." },
      { title: "Allow the bridge app's permission", body: "In the phone's <b>Settings › Apps › Wayon Navdy Bridge › Permissions</b>, set <b>Nearby devices</b> to <b>Allow</b>; without it the bridge cannot reach the comma. On a Samsung phone also set <b>Battery</b> to <b>Unrestricted</b> for it and for Tmap or Naver Map." },
      { title: "Pair the phone with the comma once", body: "After this guide, park and open <b>Tools › Bluetooth</b> in Carrot Web. Tap <b>Allow</b> on <b>Add a phone</b>, then on the phone tap the name starting with <b>comma-</b> under <b>Pair new device</b>. When both show the same six digits, tap <b>Pair</b> on the phone and <b>Confirm</b> in Carrot Web within 30 seconds." },
      { title: "Reboot and start navigating", body: "<b>Save and reboot</b> on the last screen switches the navigation input to Bluetooth. After that, start guidance in Tmap or Naver Map and it reaches the comma in a few seconds." },
    ],
    naviDone: "Got it",
    scrTitle: "Reading the comma screen",
    scrPages: [
      { title: "The driving screen", body: "Match the numbers on the screen with the list below." },
      { title: "A car beside you", body: "A car in your blind spot shows as an orange car on that side; the wheel icon hides meanwhile." },
      { title: "Now and then", body: "These show only when needed." },
    ],
    scrAlt1: "comma 4 driving screen: driver monitoring, wheel, CAM slow-down reason, torque bar, path",
    scrAlt2: "comma 4 screen with a car in the blind spot",
    scrLegend1: [
      [
        "Driver monitoring",
        "The green arc around the face shows where you look. It turns orange when your attention drops, and a phone appears when you use one.",
      ],
      [
        "Wheel",
        "Green: openpilot is steering. White: cruise is on but steering rests. It turns with the real wheel.",
      ],
      [
        "Slow-down reason",
        "Why it is slowing. White: coming up. Blinking orange: slowing now. Green: reached the target speed.",
      ],
      [
        "Torque bar",
        "How hard openpilot turns the wheel: the longer from the middle, the harder; yellow or orange means close to the limit.",
      ],
      [
        "Path",
        "Where openpilot is heading. Green: openpilot is driving. White or grey: resting, or you are in control.",
      ],
    ],
    scrLegend2: [
      ["Blind-spot car", "A car is behind you in the next lane. Don't change lanes now."],
      [
        "Reason words",
        "CAM speed camera · SECTION section control · BUMP speed bump · SCHOOL school zone · TURN navigation turn or curve · ROUTE curve on the route · VTURN curve seen by the camera · ROAD road speed limit · MODEL driving model",
      ],
    ],
    scrLegend3: [
      [
        "Set speed",
        "Change the cruise speed and a big number with MAX shows at the top left for 2.5 seconds.",
      ],
      [
        "Lead bar",
        "A short bar under the car ahead: green when radar found it, blue for the camera. Next to it are the speed difference and distance: green pulling away, orange to red closing in.",
      ],
      ["Orange wheel !", "Take the wheel now. An alert and a sound come with it."],
      ["Stop timer", "While stopped, a parking (P) or auto hold icon shows how long."],
      [
        "Other screens",
        "<b>new ui</b> in expert settings switches to a clock (2) or a robot face (3).",
      ],
    ],
    scrDone: "Got it",
    mkMemo: ["About 14:32", "Highway merge · 80 km/h", "Slowed suddenly, I braked"],
    mkWifi: "Wi-Fi",
    mkOr: "or",
    mkHotspot: "Phone hotspot",
    mkComma: "comma",
    mkTabs: ["Drive", "Setting", "Tools", "Logs", "Terminal"],
    mkDashcam: "Dashcam",
    mkScreenRec: "Screen Record",
    mkMenu: "Log menu",
    mkSort: "Sort",
    mkSortAsc: "Sort: ascending",
    mkRecent: "Upload recent logs",
    mkRecentN: "Upload recent {n}",
    mkRoute: "Dec 21, 14:20 drive",
    mkUploadSelected: "Upload selected",
    mkTags: ["Steering", "Braking", "Acceleration", "Disengage / alert", "Navdy", "Screen", "Other"],
    mkReasonTitle: "What went wrong? (optional)",
    mkReasonExample: "14:32 highway merge at 80 km/h: slowed suddenly, I braked",
    mkSend: "Send",
    mkDone: "Upload complete 5/5",
    mkAppsCat: "CarrotPilot navigation · Bluetooth",
    mkRequired: "Required",
    mkTmap: "Tmap",
    mkNaver: "Naver Map",
    mkNearby: "Nearby devices",
    mkAllow: "Allow",
    mkBattery: "Battery",
    mkUnrestricted: "Unrestricted",
    mkWebBt: "Carrot Web · Bluetooth",
    mkAddPhone: "Add a phone",
    mkAllowFind: "Allow",
    mkPhoneBt: "Phone · Pair new device",
    mkConfirm: "Confirm",
    mkPair: "Pair",
    mkTurn: "Right turn in 300 m",

    logsTitle: "Something went wrong? Send the logs",
    logsPages: [
      { title: "While driving, just remember", body: "Remember when (to the minute), where and what happened. Don't touch Carrot Web while driving." },
      { title: "Park and check the internet", body: "Stop somewhere safe and make sure the comma is on Wi-Fi or a phone hotspot. Logs need the internet to go out." },
      { title: "Open Logs › Dashcam", body: "Tap <b>Logs</b> in Carrot Web's bottom bar, then <b>Dashcam</b> at the top. On a wide screen the bar is on the left." },
      { title: "Upload recent 5 from the ≡ menu", body: "Tap <b>≡</b> (Log menu) at the top right and pick <b>Upload recent 5</b>. For something that just happened, that is all you need. A segment that just ended shows up after about a minute." },
      { title: "Know the time? Pick just those", body: "Open the drive card to see its one-minute segments with their times. Tick the one at that time and the ones right before and after it, then tap <b>Upload selected</b>." },
      { title: "Say what went wrong", body: "In the upload window's <b>What went wrong?</b>, tap the kind and write one line on when, where and what happened, then tap <b>Send</b>. What you write goes with the logs to the branch maintainer." },
      { title: "Wait until it finishes", body: "When both numbers match, as in <b>Upload complete 5/5</b>, it's done. Keep the comma powered and online until then. If any failed, send them again the same way." },
    ],
    logsNext: "Got it",

    outTitle: "You're all set",
    outSub: "Settings with no effect on this car\nare greyed out and folded in Settings.\nQuestions? Just ask the branch maintainer.",
    outLongNote: "The long control choice applies from the next start.",
    outMonitorNote: "The outside monitor turns on as the custom cluster (automatic brightness, 20 frames a second).",
    outNaviNote: "The navigation input moves to Bluetooth and applies after a reboot.\nPair the phone once under Tools › Bluetooth.",
    outReboot: "Save and reboot",
    outFailed: "Could not apply the settings",
    outRebootFailed: "The settings are saved, but the comma could not reboot. If the car is driving, stop and reboot from Tools.",
    start: "Start",
    previewDone: "Close preview",

    rsTitle: "Restore settings",
    rsSub: "Straight from a previous device.",
    rsFile: "Choose backup file",
    rsFiled: "params_backup.json",
    rsDone: "Settings restored.",
  },

  zh: {
    restore: "导入已有设置",
    back: "返回",
    preview: "预览 · 不保存",
    previewClose: "关闭",

    carTitle: "请选择车辆",
    carBackToList: "返回列表",
    carEmpty: "无法加载支持的车辆列表。",
    carAuto: "列表里没有 · 交给自动识别",

    hdaTitle: "HDA 代次",
    hda1: "HDA1",
    hda1d: "多数 CAN 车型",
    hda2: "HDA2",
    hda2d: "CAN-FD 车型",

    ctrlTitle: "驾驶控制方式",
    ctrlSub: "线束连接在哪里？",

    p1: "ADAS · 雷达纵向",
    p1d: "接至 ADAS 或雷达 · 含角雷达",

    p2: "摄像头纵向",
    p2d: "仅接至摄像头 · 当根领航负责加减速",

    p3: "原厂",
    p3d: "加减速交给原厂 SCC · 仅转向",

    skipSetup: "跳过基本设置",

    longTitle: "也交给它加减速吗？",
    longSub: "仅在车辆和线束支持时开启。\n下次启动起生效。",
    longOn: "开启 · 纵向控制",
    longOnD: "openpilot 负责加减速\n部分车型会关闭原厂紧急制动(AEB)",
    longOff: "关闭 · 原厂巡航",
    longOffD: "加减速交给原厂巡航 · 仅转向",

    lcTitle: "打开转向灯时",
    lcSub: "要怎样变道？",
    lcNow: "立即变道",
    lcNowD: "旁边车道空出就开始",
    lcNudge: "推方向盘才变道",
    lcNudgeD: "朝该方向轻推方向盘才开始",
    lcOff: "不变道",
    lcOffD: "自己变道",

    modeTitle: "设置页面",
    modeSub: "随时可在设置顶部切换。",
    modeBeginner: "新手（推荐）",
    modeBeginnerD: "只放必要的设置，一页看完",
    modeExpert: "高级",
    modeExpertD: "按分组显示全部设置",

    legalTitle: "法律声明",
    legalBody: [
      "根据大韩民国《汽车管理法》修正案，将本软件安装于实际车辆或用于行驶可能违反法律。",
      "本仓库中的所有软件仅供研究、实验与仿真用途。",
      "开发者对因实际使用本软件而产生的一切法律责任概不负责。",
    ],
    legalAck: "我已知悉",

    /* 기본 설정·안내 장 (2026-12-21) — 외장 모니터, 블루투스 내비, 콤마 화면, 장 넘기기, 안내 그림 글자(mk*) */
    pagerNext: "下一步",
    monTitle: "外接显示器",
    monLooking: "正在查找接在 comma 上的显示器…",
    monFound: "找到了 {model} 显示器。\n要用作仪表盘吗？",
    monOn: "开启 · 自定义仪表盘",
    monOnD: "显示车速、设定速度、安全标志、时钟和音乐\n亮度自动 · 每秒 20 帧",
    monOff: "不使用",
    monOffD: "之后可在高级设置的“外部 HUD”中开启",
    monUnsupported: "暂不支持 {model} 显示器。\n只有 TURZX 9.2 英寸可以用作仪表盘。",
    monNone: "comma 上没有接外接显示器。\n如果刚刚接上，请过几秒再找一次。",
    monError: "无法检查显示器。\n请稍后再试。",
    monRetry: "再找一次",
    monNext: "没有 · 下一步",
    naviTitle: "连接手机导航",
    naviSub: "comma 收到 TMAP 或 Naver 地图的导航后，\n可以在测速摄像头前减速并显示转弯提示。",
    naviBt: "通过蓝牙接收（推荐）",
    naviBtD: "不用 Navdy，手机直接用蓝牙连 comma\n接下来一页一页说明连接方法",
    naviLater: "暂时不用",
    naviLaterD: "之后可在高级设置的“导航输入”中更改",
    naviGuideTitle: "用蓝牙连接导航",
    naviPages: [
      { title: "在手机上安装应用", body: "用手机浏览器打开 <a href='https://apps.hyuklee.cc' target='_blank' rel='noopener'>apps.hyuklee.cc</a>，在 <b>당근파일럿 내비 · 블루투스</b>（蓝牙导航）里下载并安装 <b>Wayon Navdy Bridge</b>（必需）以及 <b>TMAP</b> 或 <b>Naver 地图</b>。如果装着从 Play 商店下载的同一应用，要先卸载。手机需要 Android 12 或更高版本。" },
      { title: "打开桥接应用的权限", body: "在手机 <b>设置 › 应用 › Wayon Navdy Bridge › 权限</b> 中把 <b>附近的设备</b> 设为 <b>允许</b>，否则连不上 comma。三星手机还要把它和 TMAP、Naver 地图的 <b>电池</b> 设为 <b>不受限制</b>。" },
      { title: "把手机和 comma 配对一次", body: "看完本说明后，停好车，在 Carrot Web 打开 <b>工具 › Bluetooth</b>。点 <b>Add a phone</b> 一栏的 <b>Allow</b>，再在手机蓝牙设置的 <b>配对新设备</b> 中点以 <b>comma-</b> 开头的名称。两边显示相同的 6 位数字后，30 秒内在手机点 <b>配对</b>，在 Carrot Web 点 <b>Confirm</b>。" },
      { title: "重启后打开导航", body: "在最后一页点 <b>保存并重启</b>，导航输入就会改为蓝牙。之后在 TMAP 或 Naver 地图开始导航，几秒后 comma 就会收到提示。" },
    ],
    naviDone: "知道了",
    scrTitle: "看懂 comma 屏幕",
    scrPages: [
      { title: "行驶时的基本画面", body: "对照屏幕上的编号和下面的说明。" },
      { title: "旁边车道有车时", body: "盲区有车时，那一侧会出现橙色的车。这期间方向盘图标会暂时隐藏。" },
      { title: "偶尔出现的内容", body: "只在需要时短暂出现。" },
    ],
    scrAlt1: "comma 4 行驶画面：驾驶员监控、方向盘、减速原因 CAM、扭矩条、行驶路径",
    scrAlt2: "盲区有车时的 comma 4 画面",
    scrLegend1: [
      ["驾驶员监控", "脸部周围的绿线是你看的方向。注意力下降时变为橙色，看手机时会出现手机图标。"],
      ["方向盘", "绿色表示 openpilot 正在转向，白色表示巡航开着但转向在休息。它会随实际方向盘角度一起转。"],
      ["减速原因", "显示为什么减速。白色表示前方有，橙色闪烁表示正在减速，绿色表示已达到目标速度。"],
      ["扭矩条", "openpilot 转动方向盘的力度。从中间伸得越长力越大，变成黄色或橙色表示接近上限。"],
      ["行驶路径", "openpilot 要走的路线。绿色表示 openpilot 正在驾驶，白色或灰色表示在休息或由驾驶员操作。"],
    ],
    scrLegend2: [
      ["盲区车辆", "表示旁边车道后方有车。此时不要变道。"],
      [
        "减速原因文字",
        "CAM 测速摄像头 · SECTION 区间测速 · BUMP 减速带 · SCHOOL 学校区域 · TURN 导航转弯或弯道 · ROUTE 路线上的弯道 · VTURN 摄像头看到的弯道 · ROAD 道路限速 · MODEL 驾驶模型",
      ],
    ],
    scrLegend3: [
      ["设定速度", "改变巡航速度后，左上角会显示大号数字和 MAX，持续 2.5 秒。"],
      ["前车条", "前车下方的短条为绿色表示由雷达发现，蓝色表示由摄像头发现。旁边的数字是速度差和距离：远离为绿色，靠近时由橙变红。"],
      ["橙色方向盘 !", "表示请立即握住方向盘。同时会有提示和声音。"],
      ["停车时间", "停住时会显示驻车（P）或自动驻车图标和停了多久。"],
      ["其他屏幕样式", "在高级设置的 <b>new ui</b> 中可以换成时钟（2）或机器人脸（3）。"],
    ],
    scrDone: "知道了",
    mkMemo: ["约 14:32", "高速公路汇入处 · 80km/h", "突然减速，踩了刹车"],
    mkWifi: "Wi-Fi",
    mkOr: "或",
    mkHotspot: "手机热点",
    mkComma: "comma",
    mkTabs: ["驾驶", "设置", "工具", "日志", "终端"],
    mkDashcam: "行车记录",
    mkScreenRec: "屏幕录制",
    mkMenu: "日志菜单",
    mkSort: "排序",
    mkSortAsc: "排序：升序",
    mkRecent: "发送最近日志",
    mkRecentN: "发送最近 {n} 个",
    mkRoute: "12月21日 14:20 行程",
    mkUploadSelected: "发送所选",
    mkTags: ["转向", "减速·制动", "加速", "退出·警告", "Navdy", "屏幕", "其他"],
    mkReasonTitle: "出了什么问题？（可选）",
    mkReasonExample: "14:32 高速汇入处 80km/h 突然减速，踩刹车解除",
    mkSend: "发送",
    mkDone: "发送完成 5/5",
    mkAppsCat: "당근파일럿 내비 · 블루투스",
    mkRequired: "必需",
    mkTmap: "TMAP",
    mkNaver: "Naver 地图",
    mkNearby: "附近的设备",
    mkAllow: "允许",
    mkBattery: "电池",
    mkUnrestricted: "不受限制",
    mkWebBt: "Carrot Web · Bluetooth",
    mkAddPhone: "Add a phone",
    mkAllowFind: "Allow",
    mkPhoneBt: "手机 · 配对新设备",
    mkConfirm: "Confirm",
    mkPair: "配对",
    mkTurn: "300 米后右转",

    logsTitle: "遇到问题时请发送日志",
    logsPages: [
      { title: "开车时只要记住", body: "记住什么时候（几点几分）、在哪里、发生了什么。开车时不要操作 Carrot Web。" },
      { title: "停车并确认网络", body: "停到安全的地方，确认 comma 已连上 Wi-Fi 或手机热点。没有网络就无法发送。" },
      { title: "打开 日志 › 行车记录", body: "在 Carrot Web 底部菜单点 <b>日志</b>，再在上方选 <b>行车记录</b>。宽屏时菜单在左侧。" },
      { title: "在 ≡ 菜单中发送最近 5 个", body: "点右上角的 <b>≡</b>（日志菜单），选择 <b>发送最近 5 个</b>。刚刚发生的问题，这样就够了。刚结束的片段大约一分钟后才会出现在列表中。" },
      { title: "知道时间就只选那几段", body: "展开行程卡片，会按时间列出每段一分钟的片段。勾选那个时间的片段和它前后各一段，然后点 <b>发送所选</b>。" },
      { title: "写下出了什么问题", body: "在发送窗口的 <b>出了什么问题？</b> 中点选类型，用一句话写下时间、地点和发生了什么，然后点 <b>发送</b>。写的内容会和日志一起发给分支维护者。" },
      { title: "等到发送完成", body: "像 <b>发送完成 5/5</b> 这样前后数字相同就完成了。在此之前请保持 comma 通电并联网。如有失败，用同样的方法再发一次。" },
    ],
    logsNext: "知道了",

    outTitle: "准备就绪",
    outSub: "对这辆车无效的设置\n在设置页面中显示为灰色并折叠。\n有任何疑问欢迎随时询问分支维护者。",
    outLongNote: "纵向控制设置将在下次启动时生效。",
    outMonitorNote: "外接显示器将作为自定义仪表盘开启（亮度自动，每秒 20 帧）。",
    outNaviNote: "导航输入将改为蓝牙，重启后生效。\n请在 工具 › Bluetooth 中把手机配对一次。",
    outReboot: "保存并重启",
    outFailed: "设置应用失败",
    outRebootFailed: "设置已保存，但无法重启。如果车辆正在行驶，请停车后在工具中重启。",
    start: "开始",
    previewDone: "关闭预览",

    rsTitle: "导入设置",
    rsSub: "直接从旧设备的备份导入。",
    rsFile: "选择备份文件",
    rsFiled: "params_backup.json",
    rsDone: "设置已导入。",
  },
};

/* 0단계에서 순환하며 보여주고, 그대로 선택지가 되는 목록 */
globalThis.CarrotIntroLangs = [
  ["en", "English", "Welcome!"],
  ["ko", "한국어",  "오셨군요!"],
  ["zh", "中文",    "欢迎!"],
];

/* 브라우저 언어 감지 → 기본값. 못 알아보면 영어.
 * navigator.languages 를 순서대로 훑어 처음 맞는 것을 쓴다.
 *   ko, ko-KR        → ko
 *   zh, zh-CN, zh-TW → zh
 *   그 외             → en  */
globalThis.detectCarrotIntroLang = function detectCarrotIntroLang() {
  const supported = new Set(CarrotIntroLangs.map(([code]) => code));
  const tags = [
    ...(Array.isArray(navigator.languages) ? navigator.languages : []),
    navigator.language || "",
  ];
  for (const tag of tags) {
    const base = String(tag).toLowerCase().split("-")[0];
    if (supported.has(base)) return base;
  }
  return "en";
};
