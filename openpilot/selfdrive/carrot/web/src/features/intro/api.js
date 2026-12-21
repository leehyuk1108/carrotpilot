"use strict";

/* 인트로 API
 *
 * 인트로가 백엔드를 부르는 유일한 자리. step 파일은 fetch 를 직접 하지 않는다.
 *
 *   POST /api/web_settings          features/web_settings.py   (언어)
 *   POST /api/param_set             features/params.py:56      (HDA, 롱컨 켜기, 깜빡이 차로 변경)
 *   POST /api/params_restore        features/params.py:107     (백업 복원, multipart)
 *   POST /api/intro/apply_preset    features/intro/routes.py   (프리셋 일괄 적용)
 *   POST /api/intro/complete        features/intro/routes.py   (완료 기록)
 *   POST /api/intro/tour_seen       features/intro/routes.py   (업데이트 안내를 닫음 — 미리보기여도 쓴다)
 *   GET  /api/intro/hardware        features/intro/hardware.py (C4/C3, 외장 모니터 찾기 — 읽기만)
 *   POST /api/intro/apply_cluster   features/intro/hardware.py (외장 모니터를 커스텀 클러스터로)
 *   GET  /api/bluetooth             features/bluetooth.py      (폰 짝짓기·내비 연결 상태 — 읽기만)
 *   POST /api/bluetooth/{op}        features/bluetooth.py      (radio·visible·answer·cancel — 블루투스 따라 하기)
 *   GET  /api/params_bulk           features/params.py         (내비 입력의 원래 값)
 *
 * 차량 목록과 차량 선택은 여기 없다. step2_car.js 가 기존 웹의
 * ensureCarsLoaded() / setParam() / applyCurrentCarLabel() 을 그대로 쓴다 —
 * 같은 CARS 캐시와 같은 라벨 상태를 공유해야 하므로 인트로가 따로
 * /api/cars 를 부르면 안 된다.
 */

globalThis.CarrotIntroApi = (() => {
  const isPreview = () => CarrotIntro.ctx.preview === true;
  const previewResult = (action) => Promise.resolve({ ok: true, preview: true, action });

  async function postJson(url, body) {
    const r = await fetch(url, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body || {}),
    });
    const j = await r.json().catch(() => ({}));
    if (!r.ok || j.ok === false) throw new Error(j.error || `HTTP ${r.status}`);
    return j;
  }

  /* 웹 UI 언어. web_settings 는 /data/carrot/state/web_settings.json 에 저장되어
     git reset 에도 살아남는다. */
  const setLanguage = (lang) => isPreview()
    ? previewResult("set_language")
    : postJson("/api/web_settings", { web_language: lang });

  /* 차량 선택 단계도 이 파사드를 통과시킨다. 프리뷰에서는 Params와
     localStorage/설정 화면 라벨을 모두 그대로 둔다. */
  async function setCar(fullName, label) {
    if (isPreview()) return previewResult("set_car");
    const write = setParam("CarSelected3", fullName);
    applyCurrentCarLabel(label);
    await write;
    return { ok: true };
  }

  /* HDA1/HDA2 → CanfdHDA2. HKG 가 아니면 아예 부르지 않는다(기존값 유지). */
  const setHda = (v) => isPreview()
    ? previewResult("set_hda")
    : postJson("/api/param_set", { name: "CanfdHDA2", value: v });

  /* 프리셋 적용. 값은 서버(features/intro/presets.py)가 갖고 있고 우리는
     이름만 보낸다. param_set 을 7번 부르지 않는 이유: 중간에 실패하면
     차량 제어 설정이 부분 적용된 채 남는다. */
  const applyPreset = (preset) => isPreview()
    ? previewResult("apply_preset")
    : postJson("/api/intro/apply_preset", { preset });

  /* 기본 설정 단계(2026-12-21)에서 고른 값. 마무리 단계가 한 번에 쓴다.
     변경 기록에는 출처 "intro" 로 남는다(services/param_changes.py). */
  const setParamValue = (name, value) => postJson("/api/param_set", { name, value, source: "intro" });

  /* 롱컨 켜기 — 현대·기아·제네시스가 아닌 차만. 원격 화면은 이 값을 못 쓰지만
     (remote_gate REMOTE_DENY_WRITE_PARAMS) 인트로 자체가 원격에서는 끝나지 않는다. */
  const setLong = (on) => isPreview()
    ? previewResult("set_long")
    : setParamValue("AlphaLongitudinalEnabled", on ? 1 : 0);

  const setLaneChange = (value) => isPreview()
    ? previewResult("set_lane_change")
    : setParamValue("LaneChangeNeedTorque", value);

  /* 설정 화면 모드. tools.js 의 setWebSettingsByKeys 가 있으면 그걸 써서 열린 설정 탭도
     같은 상태를 보게 한다(인트로는 tools.js 보다 먼저 로드되지만 부르는 건 마지막 단계다). */
  function setSettingsMode(mode) {
    if (isPreview()) return previewResult("set_settings_mode");
    if (typeof setWebSettingsByKeys === "function") return setWebSettingsByKeys({ settings_mode: mode });
    return postJson("/api/web_settings", { settings_mode: mode });
  }

  /* 기기 종류와 외장 모니터. 읽기만 하므로 미리보기에서도 진짜로 묻는다. */
  async function hardware() {
    const r = await fetch("/api/intro/hardware", { cache: "no-store" });
    const j = await r.json().catch(() => ({}));
    if (!r.ok || j.ok === false) throw new Error(j.error || `HTTP ${r.status}`);
    return j;
  }

  /* 외장 모니터 — ClusterHud 1, 표시 모드 3(커스텀 클러스터), 밝기 자동, 20 FPS. 값은 서버(hardware.py)에만 둔다. */
  const applyCluster = () => isPreview()
    ? previewResult("apply_cluster")
    : postJson("/api/intro/apply_cluster", {});

  /* 내비 입력 블루투스(CarrotNaviSource 2). 네트워크에서 바꾸면 재부팅해야 적용된다(서버가 그 값을 거부하지 않는다). */
  const setNaviBluetooth = () => isPreview()
    ? previewResult("set_navi_bluetooth")
    : setParamValue("CarrotNaviSource", 2);

  /* 블루투스 따라 하기(2026-12-21, 사용자: "진짜로 연결해보게끔"). 상태는 도구 › 블루투스와 같은 API 를 읽는다.
     읽기는 미리보기에서도 진짜로 하고, 바꾸는 요청(켜기·찾기 허용·확인)은 미리보기에서 보내지 않는다. */
  async function bluetooth() {
    const r = await fetch("/api/bluetooth", { cache: "no-store" });
    if (!r.ok) {
      const text = await r.text().catch(() => "");
      const error = new Error(text || `HTTP ${r.status}`);
      error.status = r.status;
      throw error;
    }
    return r.json();
  }

  async function bluetoothAction(operation, data) {
    if (isPreview()) return { ok: true, preview: true, action: `bluetooth_${operation}` };
    const r = await fetch(`/api/bluetooth/${operation}`, {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(data || {}),
    });
    if (!r.ok) {
      const text = await r.text().catch(() => "");
      const error = new Error(text || `HTTP ${r.status}`);
      error.status = r.status;
      throw error;
    }
    return r.json().catch(() => ({}));
  }

  /* 연결 확인 단계는 내비 입력을 그 자리에서 블루투스로 바꾼다 — 브리지가 바로 폰에 붙어 진짜 연결을 볼 수 있다
     (길안내는 재부팅 뒤, navdy/policy.py restartPending). 나중에 "지금은 안 할게요"로 돌아서면 원래 값으로 되돌린다. */
  async function readNaviSource() {
    const r = await fetch("/api/params_bulk?names=CarrotNaviSource", { cache: "no-store" });
    const j = await r.json().catch(() => ({}));
    if (!r.ok || j.ok === false) throw new Error(j.error || `HTTP ${r.status}`);
    const raw = (j.values || j)?.CarrotNaviSource;
    const value = Number(raw);
    return Number.isFinite(value) ? value : 0;
  }

  const setNaviSource = (value) => isPreview()
    ? previewResult("set_navi_source")
    : setParamValue("CarrotNaviSource", value);

  /* 마무리의 "저장하고 재부팅". 서버가 인게이지 중이면 거절하고, DoReboot 로 manager 가 정리한 뒤 재부팅한다. */
  const reboot = () => isPreview()
    ? previewResult("reboot")
    : postJson("/api/reboot", {});

  const complete = (reason) => isPreview()
    ? previewResult("complete")
    : postJson("/api/intro/complete", { reason: reason || "user_finished" });

  /* 업데이트 안내(미리보기 흐름)를 닫았다. 설정은 안 건드리고 "봤다"만 남기므로
     미리보기여도 실제로 보낸다. 실패하면 다음에 한 번 더 뜰 뿐이다. */
  const markTourSeen = () => postJson("/api/intro/tour_seen", {});

  /* 백업 파일 복원: multipart.
     QR 경로(/api/params_restore_preview + _json)는 인트로에서 쓰지 않는다 —
     파일 하나로 충분하고 카메라 권한·스캔 UI 는 인트로 첫 화면이 감당할
     무게가 아니다. 두 API 는 서버에 그대로 있으니 Tools 의 QR 복원은 영향 없다. */
  async function restoreFile(file) {
    if (isPreview()) return previewResult("restore_file");
    const fd = new FormData();
    fd.append("file", file, file.name || "params_backup.json");
    const r = await fetch("/api/params_restore", { method: "POST", body: fd });
    const j = await r.json().catch(() => ({}));
    if (!r.ok || j.ok === false) throw new Error(j.error || `HTTP ${r.status}`);
    return j;
  }

  return { isPreview, setLanguage, setCar, setHda, applyPreset, setLong, setLaneChange, setSettingsMode,
    hardware, applyCluster, setNaviBluetooth, bluetooth, bluetoothAction, readNaviSource, setNaviSource, reboot, complete,
    markTourSeen, restoreFile };
})();
