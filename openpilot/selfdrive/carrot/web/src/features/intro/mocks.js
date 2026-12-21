"use strict";

/* 안내 장 그림 (2026-12-21) — 실제 화면을 작게 줄여 그린 모형.
 *
 * 처음 보는 사람이 "어디를 누르라는 건지"를 글이 아니라 그림으로 찾게 한다. 누를 곳은 .im-hot(주황 테두리).
 * 글자는 실제 화면 문구와 같아야 한다 — 로그 화면은 translations 의 logs·logs_dashcam·logs_menu·
 * recent_log_upload·upload_recent_logs·upload_selected·upload_reason_*·upload_send·upload_complete_count,
 * 블루투스는 features/tools/bluetooth.js 의 addPhone·allow. 문구는 i18n.js 의 mk* 에 언어별로 둔다.
 * 색은 앱 토큰만 쓴다(style.css .im*). */

globalThis.CarrotIntroMocks = (() => {
  const t = (key) => CarrotIntro.t(key);
  const esc = (value) => String(value).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);

  const MENU_ICON = `<span class="im-burger" aria-hidden="true"><i></i><i></i><i></i></span>`;
  const CHECK = `<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M5 12.5l4.5 4.5L19 7.5"/></svg>`;
  const WIFI = `<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M3 9.5a13 13 0 0 1 18 0M6.5 13a8 8 0 0 1 11 0M10 16.5a3 3 0 0 1 4 0"/><circle cx="12" cy="19.5" r="1"/></svg>`;
  const BT = `<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M7 7l10 10-5 4V3l5 4L7 17"/></svg>`;

  /* ── 로그 보내는 법 ── */
  function memo() {
    const [when, where, what] = t("mkMemo");
    return `<div class="im im-memo">
      <b class="im-memo__when">${esc(when)}</b>
      <span>${esc(where)}</span>
      <span>${esc(what)}</span>
    </div>`;
  }

  function internet() {
    return `<div class="im im-net">
      <span class="im-net__src">
        <span class="im-net__chip">${WIFI}${esc(t("mkWifi"))}</span>
        <span class="im-net__or">${esc(t("mkOr"))}</span>
        <span class="im-net__chip">${WIFI}${esc(t("mkHotspot"))}</span>
      </span>
      <span class="im-net__arrow" aria-hidden="true"></span>
      <span class="im-net__dev">${esc(t("mkComma"))}</span>
    </div>`;
  }

  function tabs() {
    const names = t("mkTabs");
    return `<div class="im im-phone">
      <div class="im-seg"><span class="im-hot">${esc(t("mkDashcam"))}</span><span>${esc(t("mkScreenRec"))}</span></div>
      <div class="im-rows">${[0, 1, 2].map(() => `<i class="im-row-ghost"></i>`).join("")}</div>
      <div class="im-tabbar">${names.map((name, i) => `<span class="${i === 3 ? "im-hot" : ""}">${esc(name)}</span>`).join("")}</div>
    </div>`;
  }

  function menu() {
    const counts = [2, 5, 10];
    return `<div class="im im-phone im-phone--menu">
      <div class="im-head"><span>${esc(t("mkDashcam"))}</span><span class="im-hot im-head__btn">${MENU_ICON}</span></div>
      <div class="im-sheet">
        <b class="im-sheet__title">${esc(t("mkMenu"))}</b>
        <small>${esc(t("mkSort"))}</small>
        <span>${esc(t("mkSortAsc"))}</span>
        <small>${esc(t("mkRecent"))}</small>
        ${counts.map((n) => `<span class="${n === 5 ? "im-hot" : ""}">${esc(t("mkRecentN").replace("{n}", n))}</span>`).join("")}
      </div>
    </div>`;
  }

  function segments() {
    const rows = ["14:30", "14:31", "14:32", "14:33", "14:34"];
    return `<div class="im im-phone">
      <div class="im-card-head">${esc(t("mkRoute"))}</div>
      <div class="im-segs">${rows.map((time, i) => {
        const on = i >= 1 && i <= 3;
        return `<span class="im-seg-row${i === 2 ? " is-target" : ""}"><i class="im-box${on ? " is-on" : ""}">${on ? CHECK : ""}</i>${time}</span>`;
      }).join("")}</div>
      <span class="im-button im-hot">${esc(t("mkUploadSelected"))}</span>
    </div>`;
  }

  function reason() {
    const tags = t("mkTags");
    return `<div class="im im-dialog">
      <b>${esc(t("mkReasonTitle"))}</b>
      <div class="im-tags">${tags.map((tag, i) => `<span class="${i === 1 ? "is-on" : ""}">${esc(tag)}</span>`).join("")}</div>
      <span class="im-input">${esc(t("mkReasonExample"))}</span>
      <span class="im-button im-hot">${esc(t("mkSend"))}</span>
    </div>`;
  }

  function done() {
    return `<div class="im im-done">
      <span class="im-done__icon">${CHECK}</span>
      <b>${esc(t("mkDone"))}</b>
      <span class="im-progress"><i></i></span>
    </div>`;
  }

  const LOGS = [memo, internet, tabs, menu, segments, reason, done];

  /* ── 블루투스 내비 ── */
  function apps() {
    return `<div class="im im-phone">
      <div class="im-card-head">${esc(t("mkAppsCat"))}</div>
      <span class="im-app im-hot"><i class="im-app__icon is-bt">${BT}</i><b>Wayon Navdy Bridge</b><em>${esc(t("mkRequired"))}</em></span>
      <span class="im-app"><i class="im-app__icon is-nav"></i><b>${esc(t("mkTmap"))}</b></span>
      <span class="im-app"><i class="im-app__icon is-nav"></i><b>${esc(t("mkNaver"))}</b></span>
    </div>`;
  }

  function permission() {
    return `<div class="im im-phone">
      <div class="im-card-head">Wayon Navdy Bridge</div>
      <span class="im-set im-hot"><b>${esc(t("mkNearby"))}</b><em>${esc(t("mkAllow"))}</em></span>
      <span class="im-set"><b>${esc(t("mkBattery"))}</b><em>${esc(t("mkUnrestricted"))}</em></span>
    </div>`;
  }

  function pairing() {
    return `<div class="im-pair">
      <div class="im im-phone im-phone--half">
        <div class="im-card-head">${esc(t("mkWebBt"))}</div>
        <span class="im-set"><b>${esc(t("mkAddPhone"))}</b><em class="im-hot">${esc(t("mkAllowFind"))}</em></span>
        <span class="im-code">482 913</span>
        <span class="im-button im-hot">${esc(t("mkConfirm"))}</span>
      </div>
      <div class="im im-phone im-phone--half">
        <div class="im-card-head">${esc(t("mkPhoneBt"))}</div>
        <span class="im-set im-hot"><b>comma-1a2b3c</b></span>
        <span class="im-code">482 913</span>
        <span class="im-button im-hot">${esc(t("mkPair"))}</span>
      </div>
    </div>`;
  }

  function guidance() {
    return `<div class="im im-turn">
      <span class="im-turn__arrow" aria-hidden="true"><svg viewBox="0 0 24 24"><path d="M6 20v-7a4 4 0 0 1 4-4h8M14 5l4 4-4 4"/></svg></span>
      <b>${esc(t("mkTurn"))}</b>
      <span class="im-turn__bt">${BT}</span>
    </div>`;
  }

  const NAVI = [apps, permission, pairing, guidance];

  return {
    logs: (index) => (LOGS[index] ? LOGS[index]() : ""),
    navi: (index) => (NAVI[index] ? NAVI[index]() : ""),
    count: { logs: LOGS.length, navi: NAVI.length },
  };
})();
