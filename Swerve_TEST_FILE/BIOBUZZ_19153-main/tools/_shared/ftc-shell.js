/* ==========================================================================
   FTC Engineering Toolbox — shadcn/ui Navigation Shell, Theme & Sonner Toast
   Classic script (non-module) for 100% file:// compatibility
   ========================================================================== */
(function () {
  const THEME_KEY = "ftc_suite_theme_v1";
  const FX_KEY = "ftc_suite_fx_v1";

  const NAV_CATEGORIES = [
    {
      label: "底盤與操控",
      items: [
        { id: "swerve-setup",  label: "01-03 底盤校正",        desc: "方向、電壓、零點與 Pinpoint", path: "swerve-setup-tuner/index.html" },
        { id: "swerve-manual", label: "04 Swerve 手動 PIDF",   desc: "即時波形與手動微調",         path: "swerve-pidf-manual/index.html" },
        { id: "foresight",     label: "08 Foresight 即時調參", desc: "即時修改 ForesightConfig 與測試", path: "foresight-tuner/index.html" },
        { id: "teleop",        label: "09 TeleOp 手感調校",    desc: "死區、指數曲線與 Heading Hold", path: "teleop-tuner/index.html" }
      ]
    },
    {
      label: "上層與視覺",
      items: [
        { id: "turret",    label: "05 砲台 Turret",        desc: "Servo / CR 雙模式調校",       path: "turret-tuner/index.html" },
        { id: "pidf",      label: "06 飛輪 PIDF",          desc: "Velocity PIDF 自動調參",      path: "pidf-autotuner/index.html" },
        { id: "shooter",   label: "06 射球查表 & 掉速",    desc: "Test_6b 距離-RPM 與掉速偵測", path: "shooter-lookup-tuner/index.html" },
        { id: "intake",    label: "07 Intake 測試",        desc: "馬達方向與四模式切換",        path: "intake-tuner/index.html" },
        { id: "limelight", label: "10 Limelight 視覺瞄準", desc: "AprilTag 準星與座標補償",     path: "limelight-tuner/index.html" }
      ]
    },
    {
      label: "自動與診斷",
      items: [
        { id: "auto-planner",   label: "自動路徑規劃",        desc: "To / 控制點 / 同步動作 / LogicSwitch", path: "auto-planner/index.html" },
        { id: "auto-telemetry", label: "自動軌跡回放與耗時",  desc: "實測軌跡誤差與各階段耗時",             path: "auto-telemetry/index.html" },
        { id: "prematch",       label: "賽前整機一鍵點檢",    desc: "上場前硬體與實體檢核表",               path: "prematch-check/index.html" },
        { id: "power",          label: "電池壓降與電流監控",  desc: "即時電壓曲線與馬達電流負載",           path: "power-monitor/index.html" }
      ]
    },
    {
      label: "駕駛與開發",
      items: [
        { id: "ds",         label: "Web Driver Station", desc: "備援駕駛站（手把 / 鍵盤）", path: "driver-station/index.html" },
        { id: "code-sync",  label: "程式碼自動更新",     desc: "貼上輸出碼一鍵寫入專案",   path: "code-sync/index.html" },
        { id: "opmode-mgr", label: "比賽選單管理",       desc: "一鍵隱藏/顯示測試 OpMode", path: "opmode-manager/index.html" },
        { divider: true },
        { external: true, label: "Panels :8001 ↗",         desc: "Control Hub 網頁儀表板",     href: "http://192.168.43.1:8001",  color: "#38bdf8" },
        { external: true, label: "Pedro AutoTune :10158 ↗", desc: "Pinpoint / Foresight 調參", href: "http://192.168.43.1:10158", color: "#a78bfa" }
      ]
    }
  ];

  const TOOL_COLORS = {
    home:             { hex: "#38bdf8", rgb: "56, 189, 248",  lightRgb: "2, 132, 199" },
    ds:               { hex: "#34d399", rgb: "52, 211, 153",  lightRgb: "5, 150, 105" },
    "swerve-setup":   { hex: "#38bdf8", rgb: "56, 189, 248",  lightRgb: "2, 132, 199" },
    "swerve-manual":  { hex: "#fb7185", rgb: "251, 113, 133", lightRgb: "225, 29, 72" },
    foresight:        { hex: "#818cf8", rgb: "129, 140, 248", lightRgb: "99, 102, 241" },
    teleop:           { hex: "#f59e0b", rgb: "245, 158, 11",  lightRgb: "217, 119, 6" },
    turret:           { hex: "#f59e0b", rgb: "245, 158, 11",  lightRgb: "217, 119, 6" },
    pidf:             { hex: "#34d399", rgb: "52, 211, 153",  lightRgb: "5, 150, 105" },
    shooter:          { hex: "#f59e0b", rgb: "245, 158, 11",  lightRgb: "217, 119, 6" },
    intake:           { hex: "#34d399", rgb: "52, 211, 153",  lightRgb: "5, 150, 105" },
    limelight:        { hex: "#38bdf8", rgb: "56, 189, 248",  lightRgb: "2, 132, 199" },
    "auto-planner":   { hex: "#38bdf8", rgb: "56, 189, 248",  lightRgb: "2, 132, 199" },
    "auto-telemetry": { hex: "#818cf8", rgb: "129, 140, 248", lightRgb: "99, 102, 241" },
    prematch:         { hex: "#34d399", rgb: "52, 211, 153",  lightRgb: "5, 150, 105" },
    power:            { hex: "#fb7185", rgb: "251, 113, 133", lightRgb: "225, 29, 72" },
    "code-sync":      { hex: "#7fb2d1", rgb: "127, 178, 209", lightRgb: "40, 68, 89" }
  };

  function applyTheme(theme) {
    if (theme === "light") {
      document.documentElement.setAttribute("data-theme", "light");
    } else {
      document.documentElement.removeAttribute("data-theme");
    }
    try { localStorage.setItem(THEME_KEY, theme); } catch {}
    const btn = document.getElementById("ftcThemeBtn");
    if (btn) btn.textContent = theme === "light" ? "☾ Dark" : "☀ Light";
    window.dispatchEvent(new CustomEvent("ftc-theme-change", { detail: { theme } }));
  }

  let savedTheme = "dark";
  try { savedTheme = localStorage.getItem(THEME_KEY) || "dark"; } catch {}
  if (savedTheme === "light") document.documentElement.setAttribute("data-theme", "light");

  let fxEnabled = true;
  try {
    const savedFx = localStorage.getItem(FX_KEY);
    if (savedFx === "off") fxEnabled = false;
  } catch {}
  document.documentElement.setAttribute("data-fx", fxEnabled ? "on" : "off");

  function updateFxButton() {
    const btn = document.getElementById("ftcFxBtn");
    if (!btn) return;
    btn.classList.toggle("fx-on", fxEnabled);
    btn.innerHTML = `<span class="fx-dot"></span><span>${fxEnabled ? "FX 開" : "FX 關"}</span>`;
    btn.title = fxEnabled ? "點擊關閉動態背景與互動特效" : "點擊開啟動態背景與互動特效";
  }

  function setFxEnabled(next, notify = false) {
    fxEnabled = !!next;
    document.documentElement.setAttribute("data-fx", fxEnabled ? "on" : "off");
    try { localStorage.setItem(FX_KEY, fxEnabled ? "on" : "off"); } catch {}
    updateFxButton();
    if (window.FTCFX && window.FTCFX._syncLoop) window.FTCFX._syncLoop();
    if (notify && window.FTCToast) {
      window.FTCToast.show(fxEnabled ? "已開啟視覺特效" : "已關閉視覺特效（省電模式）", "ok");
    }
  }

  function ensureToastStack() {
    let stack = document.getElementById("toastStack");
    if (!stack) {
      stack = document.createElement("div");
      stack.id = "toastStack";
      stack.className = "toast-stack";
      document.body.appendChild(stack);
    }
    return stack;
  }

  window.FTCToast = {
    show(msg, type = "ok") {
      const stack = ensureToastStack();
      const el = document.createElement("div");
      el.className = `toast ${type}`;
      const icon = type === "err" ? "✕" : (type === "warn" ? "!" : "✓");
      const iconColor = type === "err" ? "var(--red)" : (type === "warn" ? "var(--amber)" : "var(--green)");
      el.innerHTML = `<span style="color:${iconColor}; font-weight:700">${icon}</span><span></span>`;
      el.lastChild.textContent = msg;
      stack.appendChild(el);
      setTimeout(() => {
        el.style.opacity = "0";
        el.style.transition = "opacity 0.2s";
        setTimeout(() => el.remove(), 220);
      }, 2600);
    }
  };

  window.FTCClipboard = {
    async copy(text, okMsg = "已複製到剪貼簿！") {
      try {
        await navigator.clipboard.writeText(text);
        window.FTCToast.show(okMsg, "ok");
      } catch {
        const ta = document.createElement("textarea");
        ta.value = text;
        ta.style.position = "fixed";
        ta.style.opacity = "0";
        document.body.appendChild(ta);
        ta.select();
        document.execCommand("copy");
        ta.remove();
        window.FTCToast.show(okMsg, "ok");
      }
    }
  };

  function mountSuiteNav() {
    const body = document.body;
    if (!body || document.getElementById("ftcSuiteNav")) return;

    const currentTool = body.getAttribute("data-tool") || "home";
    const root = body.getAttribute("data-root") || "./";
    const toolColor = TOOL_COLORS[currentTool] || TOOL_COLORS.home;
    document.documentElement.style.setProperty("--tool-accent", toolColor.hex);
    document.documentElement.style.setProperty("--tool-accent-rgb", toolColor.rgb);

    const nav = document.createElement("nav");
    nav.id = "ftcSuiteNav";
    nav.className = "ftc-suite-nav";

    const homeLinkHtml = `<a class="ftc-nav-link${currentTool === "home" ? " active" : ""}" href="${root}index.html">總覽</a>`;

    const groupsHtml = NAV_CATEGORIES.map(cat => {
      const hasActive = cat.items.some(it => it.id && it.id === currentTool);
      const itemsHtml = cat.items.map(it => {
        if (it.divider) return `<div class="ftc-nav-divider"></div>`;
        const isActive = !it.external && it.id === currentTool;
        const dotColor = it.color || (TOOL_COLORS[it.id] ? TOOL_COLORS[it.id].hex : "#38bdf8");
        const href = it.external ? it.href : `${root}${it.path}`;
        const extAttrs = it.external ? ` target="_blank" rel="noopener"` : "";
        return `
          <a class="ftc-nav-item${isActive ? " active" : ""}" href="${href}"${extAttrs}>
            <span class="ftc-nav-item-dot" style="background:${dotColor}; margin-top:5px;"></span>
            <span class="ftc-nav-item-title">${it.label}</span>
          </a>`;
      }).join("");

      return `
        <div class="ftc-nav-group">
          <button type="button" class="ftc-nav-link ftc-nav-trigger${hasActive ? " active" : ""}">
            <span>${cat.label}</span>
            <span class="ftc-nav-caret">▾</span>
          </button>
          <div class="ftc-nav-dropdown">
            <div class="ftc-nav-menu">${itemsHtml}</div>
          </div>
        </div>`;
    }).join("");

    nav.innerHTML = `
      <div class="ftc-nav-left">
        <a class="ftc-suite-logo" href="${root}index.html" title="返回 FTC #19153 工具箱首頁">
          <span class="ftc-logo-mark">19</span>
          <span>FTC #19153</span>
        </a>
        <div class="ftc-nav-links">${homeLinkHtml}${groupsHtml}</div>
      </div>
      <div class="ftc-nav-right">
        <button id="ftcFxBtn" type="button" class="ftc-nav-pill${fxEnabled ? " fx-on" : ""}">
          <span class="fx-dot"></span><span>${fxEnabled ? "FX 開" : "FX 關"}</span>
        </button>
        <button id="ftcThemeBtn" type="button" class="ftc-nav-pill">
          ${savedTheme === "light" ? "☾ Dark" : "☀ Light"}
        </button>
        <button id="ftcBindBtn" type="button" class="ftc-nav-pill ftc-bind-pill" title="啟動本機程式碼自動更新服務（啟動程式碼自動更新.bat）以綁定專案">
          <span class="bind-dot"></span><span id="ftcBindBtnText">🔗 綁定程式碼</span>
        </button>
      </div>
    `;

    body.insertBefore(nav, body.firstChild);

    // Click toggle support for touch / tablet devices while keeping pure CSS hover on desktop
    nav.querySelectorAll(".ftc-nav-trigger").forEach(btn => {
      btn.addEventListener("click", (e) => {
        e.stopPropagation();
        const grp = btn.closest(".ftc-nav-group");
        const wasOpen = grp.classList.contains("open");
        nav.querySelectorAll(".ftc-nav-group.open").forEach(g => g.classList.remove("open"));
        if (!wasOpen) grp.classList.add("open");
      });
    });
    document.addEventListener("click", () => {
      nav.querySelectorAll(".ftc-nav-group.open").forEach(g => g.classList.remove("open"));
    });

    document.getElementById("ftcThemeBtn").addEventListener("click", () => {
      const isLight = document.documentElement.getAttribute("data-theme") === "light";
      applyTheme(isLight ? "dark" : "light");
    });

    document.getElementById("ftcFxBtn").addEventListener("click", () => {
      setFxEnabled(!fxEnabled, true);
    });

    updateFxButton();
    initBindCodeUi();
    initEffectsEngine(toolColor);
  }

  /* ==================== ONE-CLICK BIND CODE SERVICE ==================== */
  function initBindCodeUi() {
    const SERVER_BASE = "http://127.0.0.1:8765";
    const BAT_PATH = "C:\\Users\\yaoqi\\Desktop\\SingleSwerveMain\\tools\\code-sync\\啟動程式碼自動更新.bat";
    const btn = document.getElementById("ftcBindBtn");
    const btnText = document.getElementById("ftcBindBtnText");
    if (!btn || !btnText) return;

    let isBound = false;
    let boundProject = "";
    let waitTimer = null;

    function setBtnState(state, projPath) {
      btn.classList.remove("bound", "starting");
      if (state === "bound") {
        isBound = true;
        boundProject = projPath || boundProject;
        btn.classList.add("bound");
        btnText.textContent = "✓ 已綁定程式碼";
        btn.title = boundProject ? `已綁定專案：${boundProject}（:8765）` : "已連線本機程式碼自動更新服務 (:8765)";
      } else if (state === "starting") {
        btn.classList.add("starting");
        btnText.textContent = "⏳ 綁定中...";
        btn.title = `正在啟動 ${BAT_PATH}`;
      } else {
        isBound = false;
        btnText.textContent = "🔗 綁定程式碼";
        btn.title = `點擊啟動 ${BAT_PATH} 並綁定本機程式碼專案`;
      }
    }

    async function pingService() {
      try {
        const res = await fetch(`${SERVER_BASE}/api/ping`, { cache: "no-store" });
        const data = await res.json();
        if (data && data.ok) {
          const wasBound = isBound;
          setBtnState("bound", data.defaultProject || "");
          if (!wasBound) {
            window.dispatchEvent(new CustomEvent("ftc-codesync-connected", { detail: data }));
          }
          return data;
        }
      } catch {}
      setBtnState("offline");
      return null;
    }

    function launchCodeSyncBat() {
      const a = document.createElement("a");
      a.href = "ftc-codesync://start";
      a.style.display = "none";
      document.body.appendChild(a);
      a.click();
      a.remove();
    }

    async function triggerBind() {
      const existing = await pingService();
      if (existing) {
        const projName = existing.defaultProject || "SingleSwerve";
        window.FTCToast.show(`已綁定專案：${projName}`, "ok");
        return;
      }

      setBtnState("starting");
      launchCodeSyncBat();
      window.FTCToast.show("正在開啟 啟動程式碼自動更新.bat...", "ok");

      clearInterval(waitTimer);
      let tries = 0;
      waitTimer = setInterval(async () => {
        tries++;
        const ok = await pingService();
        if (ok) {
          clearInterval(waitTimer);
          window.FTCToast.show(`✓ 已綁定程式碼專案：${ok.defaultProject || "SingleSwerve"}`, "ok");
        } else if (tries >= 14) {
          clearInterval(waitTimer);
          setBtnState("offline");
          window.FTCToast.show("若未自動開啟，請手動執行 tools/code-sync/啟動程式碼自動更新.bat", "warn");
        }
      }, 600);
    }

    btn.addEventListener("click", triggerBind);
    window.FTCBindCode = { trigger: triggerBind, ping: pingService };

    pingService();
  }

  /* ==================== INTERACTIVE FX ENGINE ==================== */
  function initEffectsEngine(toolColor) {
    if (document.getElementById("ftcFxBg")) return;

    // 1. Inject Ambient Background (Grid + Aurora + Cursor Glow + Particle Canvas)
    const bg = document.createElement("div");
    bg.id = "ftcFxBg";
    bg.className = "ftc-fx-bg";
    bg.innerHTML = `<div class="ftc-fx-grid"></div><div class="ftc-fx-aurora"></div><div class="ftc-fx-scanline"></div>`;

    const cursorGlow = document.createElement("div");
    cursorGlow.className = "ftc-fx-cursor-glow";

    const canvas = document.createElement("canvas");
    canvas.id = "ftcFxCanvas";

    document.body.prepend(canvas);
    document.body.prepend(cursorGlow);
    document.body.prepend(bg);

    // 1.5 Optical Mechanical Aperture & Laser Lock Entrance (first visit to Overview only)
    const isHome = document.body.getAttribute("data-tool") === "home";
    let bootSeen = false;
    try { bootSeen = !!sessionStorage.getItem("ftc_boot_seen_v1"); } catch {}
    if (isHome && !bootSeen && fxEnabled && !window.matchMedia("(prefers-reduced-motion: reduce)").matches) {
      try { sessionStorage.setItem("ftc_boot_seen_v1", "1"); } catch {}
      const boot = document.createElement("div");
      boot.className = "ftc-boot-overlay";
      boot.innerHTML = `
        <div class="ftc-boot-laser"></div>
        <div class="ftc-boot-rig">
          <svg class="ftc-boot-svg" viewBox="0 0 260 260" fill="none">
            <g class="ftc-ring-outer">
              <circle cx="130" cy="130" r="114" stroke="#38bdf8" stroke-width="1.5" stroke-dasharray="6 10" opacity="0.65"/>
              <circle cx="130" cy="130" r="102" stroke="#38bdf8" stroke-width="2.5" stroke-dasharray="48 24 14 24" opacity="0.9"/>
            </g>
            <g class="ftc-ring-mid">
              <circle cx="130" cy="130" r="82" stroke="#f59e0b" stroke-width="3" stroke-dasharray="32 18 8 18" opacity="0.95"/>
              <circle cx="130" cy="130" r="70" stroke="#fbbf24" stroke-width="1" stroke-dasharray="3 6" opacity="0.7"/>
            </g>
            <g class="ftc-ring-inner">
              <polygon points="130,78 175,104 175,156 130,182 85,156 85,104" stroke="#38bdf8" stroke-width="1.8" opacity="0.85"/>
            </g>
          </svg>
          <span class="ftc-boot-core">19153</span>
        </div>
      `;
      document.body.appendChild(boot);
      requestAnimationFrame(() => {
        setTimeout(() => boot.classList.add("open"), 1100);
        setTimeout(() => boot.remove(), 1900);
      });
    }

    // 2. Staggered Entrance Reveal
    const revealTargets = document.querySelectorAll(".hero, .section-head, .tool-card, .hud-box, main.workspace .card");
    revealTargets.forEach((el, idx) => {
      el.classList.add("ftc-reveal");
      el.style.setProperty("--reveal-delay", `${160 + Math.min(idx * 35, 280)}ms`);
    });

    // 3. rAF-Throttled Cursor Tracking (Zero Layout Thrash + Smooth 3D Tilt on .tool-card)
    const mouse = { x: -9999, y: -9999, active: false, target: null, dirty: false };
    let activeTiltCard = null;
    let pointerRaf = null;

    function flushPointerFx() {
      pointerRaf = null;
      if (!fxEnabled || !mouse.dirty) return;
      mouse.dirty = false;

      document.documentElement.style.setProperty("--mx", `${mouse.x}px`);
      document.documentElement.style.setProperty("--my", `${mouse.y}px`);

      const card = mouse.target && mouse.target.closest ? mouse.target.closest(".tool-card, .card, .hud-box") : null;
      if (card) {
        const rect = card.getBoundingClientRect();
        const cx = mouse.x - rect.left;
        const cy = mouse.y - rect.top;
        card.style.setProperty("--card-x", `${cx}px`);
        card.style.setProperty("--card-y", `${cy}px`);

        if (card.classList.contains("tool-card")) {
          const rx = ((cy / rect.height) - 0.5) * -6.0;
          const ry = ((cx / rect.width) - 0.5) * 6.0;
          card.style.transform = `perspective(900px) rotateX(${rx.toFixed(2)}deg) rotateY(${ry.toFixed(2)}deg) translate3d(0, -3px, 0)`;
          activeTiltCard = card;
        } else if (activeTiltCard) {
          activeTiltCard.style.transform = "";
          activeTiltCard = null;
        }
      } else if (activeTiltCard) {
        activeTiltCard.style.transform = "";
        activeTiltCard = null;
      }
    }

    window.addEventListener("pointermove", (e) => {
      mouse.x = e.clientX;
      mouse.y = e.clientY;
      mouse.target = e.target;
      mouse.active = true;
      mouse.dirty = true;
      if (fxEnabled && !pointerRaf) {
        pointerRaf = requestAnimationFrame(flushPointerFx);
      }
    }, { passive: true });

    window.addEventListener("pointerleave", () => {
      mouse.active = false;
      mouse.dirty = false;
      if (activeTiltCard) {
        activeTiltCard.style.transform = "";
        activeTiltCard = null;
      }
    });

    // 4. Tactile Click Ripple on Buttons & Links + Shockwave Ring + Spark Burst
    document.addEventListener("pointerdown", (e) => {
      if (!fxEnabled) return;
      const btn = e.target && e.target.closest ? e.target.closest("button, .btn-link") : null;
      if (btn && !btn.disabled) {
        const rect = btn.getBoundingClientRect();
        const size = Math.max(rect.width, rect.height) * 0.9;
        const ripple = document.createElement("span");
        ripple.className = "ftc-ripple";
        ripple.style.width = ripple.style.height = `${size}px`;
        ripple.style.left = `${e.clientX - rect.left - size / 2}px`;
        ripple.style.top = `${e.clientY - rect.top - size / 2}px`;
        btn.appendChild(ripple);
        setTimeout(() => ripple.remove(), 550);
      }
      if (window.FTCFX) {
        window.FTCFX.burst(e.clientX, e.clientY, null, btn ? 11 : 6);
      }
    }, { passive: true });

    // 5. Smooth Page Transition on Internal Suite Navigation (including hover dropdown items)
    document.addEventListener("click", (e) => {
      if (!fxEnabled || e.metaKey || e.ctrlKey || e.shiftKey || e.altKey || e.button !== 0) return;
      const link = e.target && e.target.closest ? e.target.closest("a.ftc-nav-link, a.ftc-nav-item, a.ftc-suite-logo, a.btn-link") : null;
      if (!link) return;
      const href = link.getAttribute("href");
      if (!href || link.hasAttribute("download") || link.target === "_blank" || /^https?:|^mailto:|^#/.test(href)) return;
      e.preventDefault();
      document.body.classList.add("ftc-fx-leaving");
      setTimeout(() => { window.location.href = href; }, 140);
    });

    // 6. Optimized 60fps Constellation + Magnetic Cursor + Shockwave Canvas
    const ctx = canvas.getContext("2d");
    let width = 0, height = 0, dpr = 1;
    const nodes = [];
    const sparks = [];
    const rings = [];
    let rafId = null;

    function resizeCanvas() {
      dpr = Math.min(window.devicePixelRatio || 1, 1.5);
      width = window.innerWidth;
      height = window.innerHeight;
      canvas.width = Math.floor(width * dpr);
      canvas.height = Math.floor(height * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

      const targetCount = Math.max(20, Math.min(44, Math.floor((width * height) / 34000)));
      while (nodes.length < targetCount) {
        nodes.push({
          x: Math.random() * width,
          y: Math.random() * height,
          vx: (Math.random() - 0.5) * 0.34,
          vy: (Math.random() - 0.5) * 0.34,
          r: 1.15 + Math.random() * 1.35
        });
      }
      if (nodes.length > targetCount) nodes.length = targetCount;
    }

    function spawnBurst(x, y, customRgb, count = 12) {
      if (!fxEnabled) return;
      const isLight = document.documentElement.getAttribute("data-theme") === "light";
      const rgb = customRgb || (isLight ? (toolColor.lightRgb || toolColor.rgb) : toolColor.rgb);
      rings.push({ x, y, r: 4, maxR: count > 8 ? 38 : 26, life: 1, rgb });
      for (let i = 0; i < count; i++) {
        const angle = (Math.PI * 2 * i) / count + (Math.random() - 0.5) * 0.45;
        const speed = 1.4 + Math.random() * 3.0;
        sparks.push({
          x, y,
          vx: Math.cos(angle) * speed,
          vy: Math.sin(angle) * speed,
          life: 1,
          decay: 0.026 + Math.random() * 0.02,
          r: 1.4 + Math.random() * 1.7,
          rgb
        });
      }
    }

    function drawFrame() {
      rafId = null;
      if (!fxEnabled || document.hidden) return;

      ctx.clearRect(0, 0, width, height);
      const isLight = document.documentElement.getAttribute("data-theme") === "light";
      const nodeAlpha = isLight ? 0.35 : 0.38;
      const lineAlpha = 0.15;
      const rgb = isLight ? (toolColor.lightRgb || toolColor.rgb) : toolColor.rgb;
      const linkDist = 136;
      const linkDistSq = linkDist * linkDist;
      const mouseDist = 165;
      const mouseDistSq = mouseDist * mouseDist;

      // Update positions & draw links (distance-squared early reject skips ~85% of sqrts)
      ctx.lineWidth = 0.8;
      for (let i = 0; i < nodes.length; i++) {
        const n = nodes[i];
        n.x += n.vx;
        n.y += n.vy;

        if (n.x < -10) n.x = width + 10;
        else if (n.x > width + 10) n.x = -10;
        if (n.y < -10) n.y = height + 10;
        else if (n.y > height + 10) n.y = -10;

        if (mouse.active) {
          const dx = mouse.x - n.x;
          const dy = mouse.y - n.y;
          const d2 = dx * dx + dy * dy;
          if (d2 > 4 && d2 < mouseDistSq) {
            const dist = Math.sqrt(d2);
            const t = 1 - dist / mouseDist;
            // Subtle magnetic drift toward cursor
            n.x += (dx / dist) * t * 0.22;
            n.y += (dy / dist) * t * 0.22;
            ctx.beginPath();
            ctx.moveTo(n.x, n.y);
            ctx.lineTo(mouse.x, mouse.y);
            ctx.strokeStyle = `rgba(${rgb}, ${(t * (isLight ? 0.26 : 0.34)).toFixed(3)})`;
            ctx.stroke();
          }
        }

        for (let j = i + 1; j < nodes.length; j++) {
          const m = nodes[j];
          const dx = n.x - m.x;
          const dy = n.y - m.y;
          const d2 = dx * dx + dy * dy;
          if (d2 < linkDistSq) {
            const alpha = (1 - Math.sqrt(d2) / linkDist) * lineAlpha;
            ctx.beginPath();
            ctx.moveTo(n.x, n.y);
            ctx.lineTo(m.x, m.y);
            ctx.strokeStyle = `rgba(${rgb}, ${alpha.toFixed(3)})`;
            ctx.stroke();
          }
        }
      }

      // Single batched fill pass for all constellation nodes
      ctx.beginPath();
      for (let i = 0; i < nodes.length; i++) {
        const n = nodes[i];
        ctx.moveTo(n.x + n.r, n.y);
        ctx.arc(n.x, n.y, n.r, 0, Math.PI * 2);
      }
      ctx.fillStyle = `rgba(${rgb}, ${nodeAlpha})`;
      ctx.fill();

      // Click shockwave rings
      for (let i = rings.length - 1; i >= 0; i--) {
        const rg = rings[i];
        rg.r += (rg.maxR - rg.r) * 0.18;
        rg.life -= 0.055;
        if (rg.life <= 0) { rings.splice(i, 1); continue; }
        ctx.beginPath();
        ctx.arc(rg.x, rg.y, rg.r, 0, Math.PI * 2);
        ctx.strokeStyle = `rgba(${rg.rgb}, ${(rg.life * 0.45).toFixed(3)})`;
        ctx.lineWidth = 1.4;
        ctx.stroke();
      }

      // Click spark particles (mechanical welding sparks with gravity & trails)
      for (let i = sparks.length - 1; i >= 0; i--) {
        const s = sparks[i];
        const prevX = s.x;
        const prevY = s.y;
        s.x += s.vx;
        s.y += s.vy;
        s.vx *= 0.94;
        s.vy = s.vy * 0.94 + 0.08;
        s.life -= s.decay;
        if (s.life <= 0) { sparks.splice(i, 1); continue; }
        ctx.beginPath();
        ctx.moveTo(prevX, prevY);
        ctx.lineTo(s.x, s.y);
        ctx.strokeStyle = `rgba(251, 191, 36, ${(s.life * 0.9).toFixed(3)})`;
        ctx.lineWidth = Math.max(1, s.r * s.life);
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(s.x, s.y, s.r * s.life * 0.85, 0, Math.PI * 2);
        ctx.fillStyle = `rgba(${s.rgb}, ${(s.life * 0.85).toFixed(3)})`;
        ctx.fill();
      }

      // Precision CNC cursor crosshair reticle
      if (mouse.active) {
        const cx = mouse.x, cy = mouse.y;
        const retColor = isLight ? "rgba(2, 132, 199, 0.35)" : "rgba(56, 189, 248, 0.36)";
        const tickColor = isLight ? "rgba(217, 119, 6, 0.45)" : "rgba(251, 191, 36, 0.48)";
        ctx.save();
        ctx.strokeStyle = retColor;
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.arc(cx, cy, 14, 0, Math.PI * 2);
        ctx.stroke();
        ctx.strokeStyle = tickColor;
        ctx.beginPath();
        ctx.moveTo(cx - 20, cy); ctx.lineTo(cx - 10, cy);
        ctx.moveTo(cx + 10, cy); ctx.lineTo(cx + 20, cy);
        ctx.moveTo(cx, cy - 20); ctx.lineTo(cx, cy - 10);
        ctx.moveTo(cx, cy + 10); ctx.lineTo(cx, cy + 20);
        ctx.stroke();
        ctx.restore();
      }

      rafId = requestAnimationFrame(drawFrame);
    }

    function syncLoop() {
      if (fxEnabled && !document.hidden) {
        if (!rafId) rafId = requestAnimationFrame(drawFrame);
      } else {
        if (rafId) {
          cancelAnimationFrame(rafId);
          rafId = null;
        }
        ctx.clearRect(0, 0, width, height);
      }
    }

    window.addEventListener("resize", resizeCanvas);
    document.addEventListener("visibilitychange", syncLoop);
    resizeCanvas();
    syncLoop();

    // Magnetic button micro-pull for primary CTAs & nav pills
    document.querySelectorAll(".btn-link.primary, .ftc-nav-pill").forEach(el => {
      el.addEventListener("mousemove", (e) => {
        if (!fxEnabled) return;
        const r = el.getBoundingClientRect();
        const dx = ((e.clientX - r.left) / r.width - 0.5) * 6;
        const dy = ((e.clientY - r.top) / r.height - 0.5) * 4;
        el.style.transform = `translate3d(${dx.toFixed(1)}px, ${(dy - 1).toFixed(1)}px, 0)`;
      });
      el.addEventListener("mouseleave", () => {
        el.style.transform = "";
      });
    });

    window.FTCFX = {
      burst: spawnBurst,
      setEnabled: setFxEnabled,
      isEnabled: () => fxEnabled,
      _syncLoop: syncLoop
    };
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", mountSuiteNav);
  } else {
    mountSuiteNav();
  }
})();
