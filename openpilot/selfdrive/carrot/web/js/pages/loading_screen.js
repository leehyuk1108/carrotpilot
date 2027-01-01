// Only mounted on the display settings panel. No polling, even during a preview.
(() => {
  "use strict";
  const url = "/api/loading-screen";
  const rate = {slow: .7, normal: 1, fast: 1.45};
  const intro = (prefs, style) => prefs.welcome ? (style === "sequence" ? 2.28 : 1.72) / rate[prefs.speed] : 0;
  const smooth = value => {
    const x = Math.max(0, Math.min(1, value));
    return x * x * (3 - 2 * x);
  };
  const quint = value => {
    const x = Math.max(0, Math.min(1, value));
    return x * x * x * (10 - 15 * x + 6 * x * x);
  };
  const glyphs = [
    [4, 96, -152.02, -24.66], [108, 84, -95.96, -15.57], [200, 96, -41.13, -5.93],
    [108, 84, 15.72, 3.28], [304, 80, 66.94, 11.60], [392, 40, 109.68, 18.09], [304, 80, 155.64, 25.16],
  ];

  function sequence(ctx, image, prefs, t, progress, complete) {
    const quad = (sx, sy, sw, sh, dx, dy, dw, dh, opacity = 1) => {
      if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 || opacity < .004) return;
      ctx.globalAlpha = opacity;
      ctx.drawImage(image, sx, sy, sw, sh, dx, dy, dw, dh);
      ctx.globalAlpha = 1;
    };
    ctx.fillStyle = "#000";
    ctx.fillRect(0, 0, 536, 240);
    if (complete || !prefs.welcome) {
      quad(0, 0, 800, 168, 68, 58, 400, 84, 1);
      quad(448, 348, 340, 16, 98, 190, 340, 8, .16);
      quad(448, 348, 340, 16, 98, 190, 340, 8, .96);
      return;
    }
    const full = smooth((t - 1.60) / .24);
    if (full < 1) {
      const lock = smooth((t - .90) / .26);
      const wordOp = (1 - full) * (1 - lock);
      if (wordOp >= .004) {
        const c = quint((t - .22) / .92);
        const sc = .4032 + (.1160 - .4032) * c, cy = 100 + (90.5 - 100) * c, dh = 108 * sc;
        for (const [sx, sw, dx0, dx1] of glyphs) {
          const dw = sw * sc, cx = 268 + dx0 + (dx1 - dx0) * c;
          quad(sx, 344, sw, 108, cx - dw * .5, cy - dh * .5, dw, dh, wordOp);
        }
      }
      if (lock >= .004) quad(448, 376, 144, 36, 232, 81, 72, 18, lock * (1 - full));
      if (t > .98) {
        const wave = (t - .98) / .72, wingFade = 1 - full;
        for (let i = 0; i < 28; i++) {
          const v = i / 27, op = smooth((wave * 1.45 - v * .65) / .55) * wingFade;
          if (op >= .004) quad(0, 172 + i * 6, 800, 6, 68, 58 + i * 3, 400, 3, op);
        }
      }
    }
    if (full >= .004) quad(0, 0, 800, 168, 68, 58, 400, 84, full);
    const barIn = smooth((t - 1.50) / .34);
    if (barIn < .004) return;
    quad(448, 348, 340, 16, 98, 190, 340, 8, .16 * barIn);
    if (!prefs.progress || t < 2.28) {
      const cycle = (Math.max(0, t - 1.54) / 1.80) % 1;
      const split = .78 / 1.80;
      const head = cycle < split ? quint(cycle / split) : 1;
      const tail = cycle < split ? 0 : quint((cycle - split) / (1 - split));
      const w = 340 * Math.max(0, head - tail);
      if (w >= .4) quad(448, 348, 340, 16, 98 + 340 * tail, 190, w, 8, .96 * barIn);
      return;
    }
    let intensity = .96;
    if (t < 2.70) {
      const mix = smooth((t - 2.28) / .42);
      quad(448, 348, 340, 16, 98, 190, 340, 8, .96 * (1 - mix));
      intensity *= mix;
    }
    const w = 340 * progress;
    if (w >= .4) quad(448, 348, 340, 16, 98, 190, w, 8, intensity);
  }

  // Same coordinates and timing as loading/art.py, using the bundled atlas.
  function lights(ctx, image, prefs, t, progress, complete) {
    const blit = (sx, sy, w, h, x, y, opacity = 1, flip = false) => {
      if (w <= 0 || opacity < .004) return;
      ctx.save();
      ctx.globalAlpha = opacity;
      if (flip) {
        ctx.translate(x + w, y);
        ctx.scale(-1, 1);
        x = y = 0;
      }
      ctx.drawImage(image, sx, sy, w, h, x, y, w, h);
      ctx.restore();
    };
    const lens = (a, b, opacity) => {
      blit(a, 240, b - a, 96, 268 + a, 96, opacity);
      blit(a, 240, b - a, 96, 268 - b, 96, opacity, true);
    };
    const ends = (height, opacity) => {
      blit(196, 240, 72, height, 24, 88, opacity, true);
      blit(196, 240, 72, height, 440, 88, opacity);
    };
    blit(0, 0, 268, 240, 0, 0, 1, true);
    blit(0, 0, 268, 240, 268, 0);
    blit(0, 369, 212, 50, 162, 63);
    lens(0, 196, .22);
    ends(128, .22);
    let p = 1, intensity = .96, edge = 1, length = 1;
    if (prefs.welcome && !complete) {
      if (t < 1.72 || !prefs.progress) {
        p = smooth((t - .08) / 1.14);
        intensity = (.87 + .11 * Math.sin(2 * Math.PI * (t - 1) / 3.4)) * smooth(t / .25);
        edge = smooth((t - .85) / .34);
        length = smooth((t - 1) / .54);
      } else {
        p = progress;
        const mix = smooth((t - 1.72) / .41);
        edge = 1 - mix * (1 - smooth((p - .86) / .115));
        length = 1 - mix * (1 - smooth((p - .91) / .09));
        lens(0, 196, 1 - mix);
        intensity *= mix;
      }
    }
    const n = Math.round(p * 196), r = n === 196 ? 0 : Math.min(8, n);
    lens(0, n - r, intensity);
    if (r) {
      lens(n - r, n, 1);
      lens(n, Math.min(196, n + 3), .49 * intensity);
      lens(n + 3, Math.min(196, n + 7), .17 * intensity);
    }
    ends(Math.round(49 + 79 * length), edge);
  }

  function paint(ctx, image, style, prefs, elapsed, tr) {
    const delay = style === "stock" ? 0 : intro(prefs, style);
    const progress = Math.min(1, Math.max(0, (elapsed - delay) / 3));
    const complete = progress >= 1;
    ctx.clearRect(0, 0, 536, 240);
    if (style === "lights") {
      lights(ctx, image, prefs, elapsed * rate[prefs.speed], progress, complete);
    } else if (style === "sequence") {
      sequence(ctx, image, prefs, elapsed * rate[prefs.speed], progress, complete);
    } else {
      ctx.globalAlpha = delay ? smooth(elapsed / delay) : 1;
      ctx.drawImage(image, 0, -14, 536, 268);
      ctx.globalAlpha = 1;
    }
    if (!prefs.progress || complete) return;
    if (style === "stock") {
      ctx.fillStyle = "#fff";
      ctx.fillRect(143, 168, 250 * progress, 4);
    } else {
      ctx.textAlign = "center";
      ctx.fillStyle = "#ddd";
      ctx.font = style === "sequence" ? "500 17px sans-serif" : "500 19px sans-serif";
      ctx.fillText(elapsed < delay ? tr("시스템 시작 중", "Starting", "系统启动中") : Math.round(progress * 100) + "%", 268, style === "sequence" ? 222 : 194);
    }
  }

  // During a live update the previous server may still be answering until reboot.
  // All new themes come exclusively from the server's manifest list.
  function themeList(data) {
    return data.themes ?? [
      {id: "stock", style: "stock", preview: "/stock"},
      {id: "white", style: "lights", name: "HLPilot K8", preview: "/lights"},
    ];
  }

  function mount({root, lifecycle}) {
    const lang = typeof LANG === "string" ? LANG : (document.documentElement.lang || "ko").split("-")[0];
    const tr = (ko, en, zh) => lang === "ko" ? ko : (lang === "zh" ? zh : en);
    const play = tr("▶ 미리보기", "▶ Preview", "▶ 预览");
    const toggle = [[false, tr("끄기", "Off", "关闭")], [true, tr("켜기", "On", "开启")]];
    const fields = {
      design: [tr("로딩 화면 디자인", "Design", "画面设计"), []],
      welcome: [tr("웰컴라이트", "Welcome lights", "迎宾灯"), toggle],
      speed: [tr("애니메이션 속도", "Animation speed", "动画速度"), [
        ["slow", tr("느리게", "Slow", "慢")], ["normal", tr("보통", "Normal", "正常")], ["fast", tr("빠르게", "Fast", "快")],
      ]],
      minimum: [tr("최소 재생 시간", "Minimum time", "最短播放时间"), [
        [0, tr("자동", "Auto", "自动")], ...[3, 5, 10].map(n => [n, n + tr("초", "s", "秒")]),
      ]],
      progress: [tr("빌드 진행률 표시", "Show build progress", "显示构建进度"), toggle],
    };
    const section = document.createElement("section");
    section.className = "setting-section-block hl-load";
    section.hidden = true;
    section.innerHTML =
      '<h3 class="setting-group-card__title"></h3>' +
      '<div class="setting-group-card hl-body"><div class="hl-view"><canvas width="536" height="240"></canvas>' +
      '<button class="hl-preview" type="button" disabled></button></div>' +
      '<div class="hl-controls"></div><p class="hl-help"></p>' +
      '<div class="hl-actions"><button class="hl-default" type="button" disabled></button>' +
      '<button class="hl-apply" type="button" disabled></button></div>' +
      '<div class="hl-msg" role="status" aria-live="polite"></div></div>';
    root.append(section);
    const get = q => section.querySelector(q);
    const ctx = get("canvas").getContext("2d");
    const apply = get(".hl-apply"), reset = get(".hl-default"), preview = get(".hl-preview");
    const hint = get(".hl-help"), message = get(".hl-msg");
    get("h3").textContent = tr("로딩 화면", "Loading screen", "启动画面");
    get("canvas").setAttribute("aria-label", tr("로딩 화면 미리보기", "Loading screen preview", "启动画面预览"));
    reset.textContent = tr("기본값", "Defaults", "默认值");
    apply.textContent = tr("변경 사항 저장", "Save changes", "保存更改");
    let model, defaults, saved, frame = 0, generation = 0, busy = false;
    const controls = {}, images = new Map(), designs = new Map();

    function stop() {
      generation++;
      cancelAnimationFrame(frame);
      preview.textContent = play;
    }

    function refresh(animate = false) {
      stop();
      const current = generation;
      const design = designs.get(model.design);
      const stock = design.style === "stock";
      for (const [key, [, choices]] of Object.entries(fields)) {
        const line = controls[key];
        line.hidden = stock && !["design", "progress"].includes(key);
        line.querySelectorAll("button").forEach((btn, i) => {
          btn.disabled = busy || line.hidden || (key === "speed" && !model.welcome);
          btn.setAttribute("aria-pressed", String(model[key] === choices[i][0]));
        });
      }
      const welcome = design.style === "fade" ? tr("서서히 켜기", "Fade in", "渐显") :
        design.style === "sequence" ? tr("시작 애니메이션", "Intro animation", "启动动画") : fields.welcome[0];
      controls.welcome.firstChild.textContent = welcome;
      controls.welcome.setAttribute("aria-label", welcome);
      hint.textContent = stock ?
        tr("기존 HLPilot 로고와 진행 막대를 표시합니다.", "Show the original HLPilot logo and progress bar.", "显示原版 HLPilot 标志和进度条。") :
        tr("자동은 시작 효과가 끝날 때까지 보여 줍니다. 시간을 고르면 남은 시간 동안 마지막 화면을 유지합니다. 주행 화면이나 경고가 뜨면 바로 전환됩니다.",
           "Auto finishes the intro. A minimum time holds the last frame. Driving and alerts take priority.",
           "自动模式播放完整动画。设置最短时间后将保留最后一帧。行驶画面和警报优先。");
      apply.disabled = busy || Object.keys(fields).every(k => model[k] === saved[k]);
      reset.disabled = preview.disabled = busy;
      if (!images.has(design.id)) {
        const image = new Image();
        image.src = url + (design.preview ?? "/preview/" + encodeURIComponent(design.id));
        images.set(design.id, image);
      }
      const image = images.get(design.id);
      image.decode().then(() => {
        if (current !== generation || !section.isConnected) return;
        const start = performance.now(), total = stock ? 3.7 : Math.max(intro(model, design.style) + 3.7, model.minimum);
        function draw(now) {
          if (current !== generation || !section.isConnected) return;
          const t = animate ? (now - start) / 1000 : total;
          paint(ctx, image, design.style, model, t, tr);
          if (t < total && section.getClientRects().length && !document.hidden) {
            preview.textContent = tr("↻ 다시 보기", "↻ Replay", "↻ 重播");
            frame = requestAnimationFrame(draw);
          } else preview.textContent = play;
        }
        draw(start);
      }).catch(() => {
        if (current !== generation) return;
        images.delete(design.id);
        ctx.clearRect(0, 0, 536, 240);
        message.textContent = tr("미리보기를 불러오지 못했습니다.", "Preview unavailable.", "预览加载失败。");
      });
    }

    function buildControls(themes) {
      for (const theme of themes) {
        designs.set(theme.id, theme);
        const label = theme.style === "stock" ? tr("기존 HLPilot", "Original HLPilot", "原版 HLPilot") : theme.name;
        fields.design[1].push([theme.id, label]);
      }
      for (const [key, [label, choices]] of Object.entries(fields)) {
        const line = document.createElement("div");
        line.className = "hl-row";
        line.setAttribute("role", "group");
        line.setAttribute("aria-label", label);
        const title = document.createElement("span");
        title.textContent = label;
        line.append(title);
        const buttons = document.createElement("div");
        buttons.className = "hl-segment";
        line.append(buttons);
        for (const [value, text] of choices) {
          const button = document.createElement("button");
          button.type = "button";
          button.textContent = text;
          button.onclick = () => {
            if (busy) return;
            model[key] = value;
            refresh();
            message.textContent = apply.disabled ? tr("저장된 설정입니다.", "Saved settings.", "已保存。") :
              tr("미리보기 후 저장해 주세요.", "Preview, then save.", "请预览后保存。");
          };
          buttons.append(button);
        }
        get(".hl-controls").append(line);
        controls[key] = line;
      }
    }

    preview.onclick = () => {
      refresh(true);
      message.textContent = tr("예시 진행률입니다. 실제 빌드 시간은 달라질 수 있습니다.", "Preview only. Build times vary.", "此进度仅供预览。");
    };
    reset.onclick = () => {
      model = {...defaults};
      refresh();
      message.textContent = tr("저장하면 기본 설정으로 돌아갑니다.", "Save to restore defaults.", "保存后恢复默认设置。");
    };
    async function request(save) {
      busy = true;
      if (save) {
        refresh();
        message.textContent = tr("저장 중…", "Saving…", "保存中…");
      }
      try {
        const res = await fetch(url, {cache: "no-store", signal: lifecycle.signal, ...(save ? {
          method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(model),
        } : {})});
        if (!save && (res.status === 404 || res.headers.get("Content-Type")?.includes("text/html"))) return;
        if (!res.ok) throw Error(String(res.status));
        const data = await res.json();
        if (lifecycle.destroyed) return;
        if (!save) buildControls(themeList(data));
        model = {...data.settings};
        saved = data.settings;
        defaults = data.defaults;
        section.hidden = false;
        message.textContent = save ? tr("저장했습니다. 다음 부팅부터 적용됩니다.", "Saved for the next boot.", "已保存，下次启动生效。") :
          tr("정차 중에 저장하면 다음 부팅부터 적용됩니다.", "Save while parked to apply on next boot.", "请停车后保存，下次启动生效。");
      } catch (error) {
        if (lifecycle.destroyed) return;
        section.hidden = false;
        message.textContent = error.message === "409" ? tr("정차한 뒤 다시 저장해 주세요.", "Park before saving.", "请停车后保存。") :
          tr("설정을 처리하지 못했습니다. 새로고침 후 다시 시도해 주세요.", "Refresh the page and try again.", "请刷新页面后重试。");
      } finally {
        busy = false;
        if (model && !lifecycle.destroyed) refresh();
      }
    }
    apply.onclick = () => request(true);
    request(false);
    return {root: section, destroy() {stop(); section.remove();}};
  }

  window.CarrotSettingsExtensions?.register({
    id: "loading-screen",
    matches: ({group, detailMode, root}) => group === "DISP_BRIGHT" && !detailMode && root.id === "items",
    mount,
  });
})();
