/* CS625 Unified Dual-Mode Industrial SCADA Console Frontend */
(() => {
  const $ = (sel) => document.querySelector(sel);
  const $$ = (sel) => Array.from(document.querySelectorAll(sel));

  const JOINT_META = [
    { key: "shoulder_pan_joint", short: "J1 基座", limitNm: 730, focus: false },
    { key: "shoulder_lift_joint", short: "J2 大臂", limitNm: 730, focus: false },
    { key: "elbow_joint", short: "J3 小臂", limitNm: 430, focus: false },
    { key: "wrist_1_joint", short: "★ J4 腕1", limitNm: 100, focus: true },
    { key: "wrist_2_joint", short: "J5 腕2", limitNm: 100, focus: false },
    { key: "wrist_3_joint", short: "J6 腕3", limitNm: 100, focus: false },
  ];
  const FT_NAMES = ["Fx (N)", "Fy (N)", "Fz (N)", "Mx (N·m)", "My (N·m)", "Mz (N·m)"];
  const NBV_LABELS = {
    fixed_station: "固定观测表",
    visible_area_nbv: "可见面积启发式",
    global_nbv_reachable: "全局可达信息增益",
    station_local_nbv: "候选站位局部优化",
    dual_cam_free_nbv: "双相机闭环主动规划",
  };
  const INS_LABELS = {
    A1: "A1 纯视觉位置控制",
    A2: "A2 纯视觉绕枢轴插入",
    B: "B 解析分段导纳控制",
    B_klat0: "B_klat0 无横向回弹导纳",
    C_RL: "C_RL 多轴无源变阻尼 RL",
  };

  const state = {
    source: "sim",
    activePane: "mission",
    scope: "load",
    controllerMode: "B",
    world: "sim",
    action: "plan-only",
    cam: "overview",
    jogStepMm: 1.0,
    ftPaused: false,
    ftBaselineOn: false,
    ftRecording: false,
    carrying: false,
    gripperSpanMm: 240.0,
    phases: [],
    effortHist: Array.from({ length: 6 }, () => []),
    ftHist: [],
    gripperHist: [],
    plotWindowSec: Number(localStorage.getItem("cs625_plot_win_sec") || "60") || 60,
    deadmanTimer: null,
    lastTelemetry: null,
    imgBusy: {},
    fullscreen: false,
    recordedPoses: [],
    lastProcSeq: 0,
  };

  async function apiJson(url, opts = {}) {
    const res = await fetch(url, {
      headers: { "Content-Type": "application/json", ...(opts.headers || {}) },
      ...opts,
    });
    const data = await res.json().catch(() => ({}));
    return { status: res.status, ok: res.ok, data };
  }

  function setFeedback(el, msg, isErr = false) {
    if (!el) return;
    el.textContent = msg || "";
    el.className = "feedback-bar " + (msg ? (isErr ? "err" : "ok") : "");
  }

  /* ==================== Theme (Dark Slate Default) ==================== */
  function applyTheme(theme) {
    const t = theme === "light" ? "light" : "dark";
    document.documentElement.setAttribute("data-theme", t);
    localStorage.setItem("cs625_theme_v2", t);
    $("#btnTheme").textContent = t === "dark" ? "浅色" : "深色";
  }
  applyTheme(localStorage.getItem("cs625_theme_v2") || "dark");
  $("#btnTheme").addEventListener("click", () => {
    const cur = document.documentElement.getAttribute("data-theme");
    applyTheme(cur === "dark" ? "light" : "dark");
  });

  /* ==================== Global Waveform Time Window (default 60s = 1 min) ==================== */
  const MAX_HIST_SEC = 310;
  function setPlotWindowSec(sec) {
    const v = [15, 30, 60, 120, 300].includes(Number(sec)) ? Number(sec) : 60;
    state.plotWindowSec = v;
    localStorage.setItem("cs625_plot_win_sec", String(v));
    $$(".plot-win-sel").forEach((sel) => { sel.value = String(v); });
    // Immediately redraw all waveforms on window switch
    for (let i = 0; i < 6; i++) {
      drawEffortMini(i, state.effortHist[i], JOINT_META[i].limitNm);
    }
    redrawFtOscilloscopes();
    drawGripperPlot(state.gripperHist);
  }
  $$(".plot-win-sel").forEach((sel) => {
    sel.value = String(state.plotWindowSec);
    sel.addEventListener("change", () => setPlotWindowSec(sel.value));
  });

  function fmtTimeTick(sec) {
    if (sec <= 0) return "0s";
    if (sec >= 60 && sec % 60 === 0) return `-${sec / 60}m`;
    if (sec >= 60) return `-${(sec / 60).toFixed(1)}m`;
    return `-${Math.round(sec)}s`;
  }

  function sliceTimeSeries(arr, nowSec, winSec) {
    const cutoff = nowSec - winSec;
    let lo = 0;
    while (lo < arr.length && arr[lo].t < cutoff) lo++;
    // Keep one anchor sample just before cutoff so lines extend cleanly to the left border
    if (lo > 0) lo -= 1;
    return arr.slice(lo);
  }

  /* ==================== Navigation Rail ==================== */
  $$(".rail-item").forEach((btn) => {
    btn.addEventListener("click", () => {
      $$(".rail-item").forEach((b) => b.classList.remove("active"));
      $$(".pane").forEach((p) => p.classList.remove("active"));
      btn.classList.add("active");
      state.activePane = btn.dataset.pane;
      const pane = $("#pane-" + btn.dataset.pane);
      if (pane) pane.classList.add("active");
      if (btn.dataset.pane === "vision") {
        loadBenchmarks();
      }
      refreshVisibleCameras(true);
    });
  });

  /* ==================== Build Static Skeletons ==================== */
  function buildEffortMiniGrid() {
    const grid = $("#effortMiniGrid");
    grid.innerHTML = JOINT_META.map(
      (m, i) => `
      <div class="effort-mini ${m.focus ? "focus" : ""}">
        <div class="effort-mini-head">
          <span>${m.short}</span>
          <span class="mono" id="effVal${i}">0.0 Nm (0%)</span>
        </div>
        <canvas id="effCanvas${i}" width="160" height="34"></canvas>
      </div>`
    ).join("");
  }

  function buildJointAngleList() {
    const list = $("#jointAngleList");
    list.innerHTML = JOINT_META.map(
      (m, i) => `
      <div class="joint-row">
        <span class="mono">${m.short.replace("★ ", "").slice(0, 4)}</span>
        <div class="joint-track"><div class="joint-marker" id="jMark${i}" style="left:50%;"></div></div>
        <span class="mono" style="text-align:right;" id="jDeg${i}">0.0°</span>
      </div>`
    ).join("");
  }

  buildEffortMiniGrid();
  buildJointAngleList();

  /* ==================== Dual-Mode Switch & Non-Blocking HD Camera Loop ==================== */
  function camUrl(cam) {
    if (state.source === "ros2" && (cam === "wrist" || cam === "overhead")) {
      return `/snapshot/ros/${cam}?t=${Date.now()}`;
    }
    return `/snapshot/sim/${cam}?t=${Date.now()}`;
  }

  function loadImgOnce(imgEl, key, url) {
    if (!imgEl || state.imgBusy[key]) return;
    state.imgBusy[key] = true;
    const pre = new Image();
    pre.onload = () => {
      imgEl.src = pre.src;
      state.imgBusy[key] = false;
    };
    pre.onerror = () => {
      state.imgBusy[key] = false;
    };
    pre.src = url;
  }

  function refreshVisibleCameras(force = false) {
    if (force) state.imgBusy = {};
    if (state.fullscreen) {
      loadImgOnce($("#fsMainImg"), "fsMain", camUrl(state.cam));
      loadImgOnce($("#fsWristImg"), "fsW", camUrl("wrist"));
      loadImgOnce($("#fsOverheadImg"), "fsO", camUrl("overhead"));
      return;
    }
    if (state.activePane === "mission") {
      loadImgOnce($("#liveViewportImg"), "main", camUrl(state.cam));
      loadImgOnce($("#miniWristImg"), "miniW", camUrl("wrist"));
      loadImgOnce($("#miniOverheadImg"), "miniO", camUrl("overhead"));
    } else if (state.activePane === "vision") {
      loadImgOnce($("#visionWristImg"), "visW", camUrl("wrist"));
      loadImgOnce($("#visionOverheadImg"), "visO", camUrl("overhead"));
    }
  }
  setInterval(() => refreshVisibleCameras(false), 120);

  function setViewportCamera(cam) {
    state.cam = cam;
    $$("#camGroup .seg-btn").forEach((b) => b.classList.toggle("active", b.dataset.cam === cam));
    $$("#fsCamGroup .seg-btn").forEach((b) => b.classList.toggle("active", b.dataset.cam === cam));
    updateViewportHud();
    refreshVisibleCameras(true);
  }

  function updateViewportHud() {
    const camNames = { overview: "全局 3D", wrist: "腕部相机", overhead: "顶置相机" };
    const t = state.lastTelemetry;
    const pr = t && t.plan_replay ? t.plan_replay : null;
    if (pr && pr.running && state.cam === "overview") {
      $("#viewportHud").textContent =
        pr.phase === "DONE_AUTO_RETURN"
          ? `3D 预演播完（${pr.verdict || "PASS"} · ${pr.collision_count || 0} 碰撞），即将切回实时数字孪生…`
          : `3D 预演动画 (${pr.speed_mult}×) · [${pr.phase_index}/${pr.phase_total}] ${pr.phase} · ${Number(pr.progress_pct || 0).toFixed(0)}% · 超限 ${pr.limit_violations || 0}`;
    } else {
      const phase = t ? t.mission_phase : "IDLE";
      const modeStr = state.source === "ros2" ? "ROS 2 真机" : "MuJoCo 仿真";
      const obsStr = t && t.obstacle_visible ? " · 障碍在位" : "";
      $("#viewportHud").textContent = `${modeStr} · ${phase} · ${camNames[state.cam] || state.cam}${obsStr}`;
    }
    const srcTag = state.source === "ros2" ? "真机 ROS 2" : "仿真";
    $("#miniWristTag").textContent = `腕部 PS800-E1 (${srcTag})`;
    $("#miniOverheadTag").textContent = `顶置 USB (${srcTag})`;
  }

  $$("#camGroup .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => setViewportCamera(btn.dataset.cam));
  });
  $$("#fsCamGroup .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => setViewportCamera(btn.dataset.cam));
  });
  $("#tileWristMini").addEventListener("click", () => setViewportCamera("wrist"));
  $("#tileOverheadMini").addEventListener("click", () => setViewportCamera("overhead"));
  $("#fsTileWrist").addEventListener("click", () => setViewportCamera("wrist"));
  $("#fsTileOverhead").addEventListener("click", () => setViewportCamera("overhead"));

  // Click-to-zoom full-screen lightbox for Tab 03 cameras & 6-DOF contour overlays
  const lb = $("#imgLightbox");
  const lbImg = $("#imgLightboxImg");
  const lbCap = $("#imgLightboxCap");
  let lbSourceImg = null;
  function openImgLightbox(imgEl, title) {
    if (!lb || !lbImg || !imgEl) return;
    lbSourceImg = imgEl;
    lbImg.src = imgEl.src;
    if (lbCap) lbCap.textContent = `${title} · 点击任意处或按 Esc 关闭`;
    lb.classList.remove("hidden");
  }
  function closeImgLightbox() {
    if (!lb) return;
    lb.classList.add("hidden");
    lbSourceImg = null;
  }
  if (lb) {
    lb.addEventListener("click", closeImgLightbox);
    document.addEventListener("keydown", (e) => { if (e.key === "Escape" && lbSourceImg) closeImgLightbox(); });
  }
  [
    ["#visionWristImg", "腕部 PS800-E1 实时画面"],
    ["#visionOverheadImg", "顶置 USB 30fps 实时画面"],
    ["#visionOverlayWorkpieceImg", "工件 6-DOF 青色轮廓复核"],
    ["#visionOverlaySlotImg", "插槽主体 6-DOF 青色轮廓复核"],
  ].forEach(([sel, title]) => {
    const el = $(sel);
    if (el && el.parentElement) {
      el.parentElement.addEventListener("click", () => openImgLightbox(el, title));
    }
  });
  setInterval(() => {
    if (lbSourceImg && lb && !lb.classList.contains("hidden") && lbImg) {
      if (lbSourceImg.id === "visionWristImg" || lbSourceImg.id === "visionOverheadImg") {
        lbImg.src = lbSourceImg.src;
      }
    }
  }, 220);

  function setFullscreen(on) {
    state.fullscreen = !!on;
    $("#fsOverlay").classList.toggle("hidden", !state.fullscreen);
    refreshVisibleCameras(true);
  }
  $("#btnFullscreen3d").addEventListener("click", () => setFullscreen(true));
  $("#btnFsExit").addEventListener("click", () => setFullscreen(false));
  $("#btnFsOpenStudio").addEventListener("click", () => launchStudio());

  function applyModeVisibility() {
    const isRos = state.source === "ros2";
    $$(".ros-only").forEach((el) => el.classList.toggle("hidden", !isRos));
    $$(".sim-only").forEach((el) => el.classList.toggle("hidden", isRos));
    if ($("#leftPanelTitle")) {
      $("#leftPanelTitle").textContent = isRos ? "真机主线与 3D 预演" : "MuJoCo 闭环仿真";
    }
    if ($("#yamlSourceTag")) {
      $("#yamlSourceTag").textContent = isRos ? `${state.scope}_efficient.yaml` : "sim_mujoco";
    }
    if ($("#cycleEtaPill")) {
      $("#cycleEtaPill").classList.toggle("hidden", !isRos);
    }
    if ($("#simPushBox")) $("#simPushBox").classList.toggle("hidden", isRos);
    const sel = $("#speedTierSel");
    if (isRos && sel && parseFloat(sel.value) > 0.30) {
      // 仿真专用档（>0.30）切回真机时落回默认 0.20；若用户已手动选 0.30 空载加速档则保留其选择
      sel.value = "0.20";
    }
    updateRunButtonLabel();
  }

  $$("#modeSwitch .seg-btn").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const src = btn.dataset.source;
      const r = await apiJson("/api/mode", { method: "POST", body: JSON.stringify({ source: src }) });
      if (r.ok && r.data.ok) {
        state.source = src;
        $$("#modeSwitch .seg-btn").forEach((b) => b.classList.toggle("active", b.dataset.source === src));
        state.world = src === "ros2" ? "real" : "sim";
        setFeedback($("#missionFeedback"), "");
        applyModeVisibility();
        updateViewportHud();
        refreshVisibleCameras(true);
      }
    });
  });

  /* ==================== Global E-Stop & Reset ==================== */
  async function triggerEstop() {
    await apiJson("/api/stop", { method: "POST" });
  }
  $("#btnEstop").addEventListener("click", triggerEstop);
  $("#btnResetEstop").addEventListener("click", async () => {
    const r = await apiJson("/api/reset_estop", { method: "POST" });
    setFeedback(
      $("#missionFeedback"),
      r.ok
        ? (state.source === "ros2" ? "已解除软件急停；真机续跑前请核对健康门或执行【重挂外部控制】" : "已解除软件急停（可点击【重新开始】或【复位场景】）")
        : "解除急停失败",
      !r.ok
    );
  });
  document.addEventListener("keydown", (ev) => {
    if (ev.key === "Escape") triggerEstop();
  });

  /* ==================== Catalog, Real YAML Phases & Live Timers ==================== */
  function fmtSecShort(sec) {
    const v = Number(sec || 0);
    return v >= 10 ? `${v.toFixed(0)}s` : `${v.toFixed(1)}s`;
  }

  function updatePhaseBudget() {
    const checks = $$("#phaseChecklist input[type='checkbox']");
    const selected = checks.filter((c) => c.checked);
    if ($("#phaseCountText")) {
      $("#phaseCountText").textContent = `${selected.length}/${checks.length}`;
    }
    const reuseSlot = Boolean($("#chkReuseSlotPose")?.checked);
    const t = state.lastTelemetry || {};
    const timings = t.phase_timings || {};
    const pr = t.plan_replay || {};
    const prRunning = Boolean(pr.running);
    const procRunning = Boolean(t.proc_running);
    const elapsed = Number(t.proc_elapsed_s || 0);

    let totalEst = 0.0;
    let remainingEst = 0.0;
    let doneCount = 0;

    $$("#phaseChecklist .phase-row").forEach((row) => {
      const key = row.dataset.phaseKey || "";
      const cb = row.querySelector("input[type='checkbox']");
      const timeEl = row.querySelector(".phase-time");
      const baseEst = Number(row.dataset.estSec || 0);
      const skippedSlot = reuseSlot && key === "observe:slot_fine";
      const effEst = skippedSlot ? 0.0 : baseEst;
      const checked = Boolean(cb && cb.checked);
      const pt = timings[key];
      const hasReal = Boolean(pt && !pt.plan_only);

      row.classList.remove("done", "failed", "running");
      if (prRunning && pr.phase === key) {
        row.classList.add("running");
      } else if (hasReal) {
        row.classList.add(pt.ok ? "done" : "failed");
      }

      if (checked) {
        totalEst += effEst;
        if (hasReal && pt.ok) {
          doneCount += 1;
        } else {
          remainingEst += effEst;
        }
      }

      if (timeEl) {
        if (skippedSlot) {
          timeEl.textContent = "复用 0s";
        } else if (prRunning && pr.phase === key) {
          timeEl.textContent = `预演 / ~${fmtSecShort(effEst)}`;
        } else if (hasReal) {
          timeEl.textContent = `${Number(pt.secs || 0).toFixed(1)}s / ~${fmtSecShort(effEst)}`;
        } else {
          timeEl.textContent = effEst > 0 ? `~${fmtSecShort(effEst)}` : "合并 0s";
        }
      }
    });

    const smoothRemain = procRunning
      ? (doneCount > 0 ? remainingEst : Math.max(0.0, totalEst - elapsed))
      : 0.0;
    const estStr = `~${totalEst.toFixed(0)} s`;
    const elStr = `${elapsed.toFixed(1)} s`;
    const remStr = procRunning ? `~${smoothRemain.toFixed(0)} s` : "--";

    if ($("#estTotalText")) $("#estTotalText").textContent = estStr;
    if ($("#elapsedTotalText")) $("#elapsedTotalText").textContent = elStr;
    if ($("#etaRemainText")) $("#etaRemainText").textContent = remStr;
    if ($("#cycleEtaPill")) {
      $("#cycleEtaPill").textContent = `预估 ${estStr} · 已用 ${elStr} · 剩余 ${remStr}`;
    }
  }

  function renderPhaseChecklist(phases) {
    state.phases = phases || [];
    const box = $("#phaseChecklist");
    box.innerHTML = state.phases
      .map((p) => {
        const est = Number(p.est_sec != null ? p.est_sec : 6.0);
        return `
      <label class="phase-row" title="YAML key: ${p.key}" data-phase-key="${p.key}" data-est-sec="${est}">
        <input type="checkbox" data-idx="${p.index}" data-key="${p.key}" data-grp="${p.group}" ${p.default_checked ? "checked" : ""} />
        <span class="phase-idx">${String(p.index + 1).padStart(2, "0")}</span>
        <span class="phase-label">${p.label}</span>
        <span class="phase-time">~${fmtSecShort(est)}</span>
        <span class="phase-grp">${p.group}</span>
      </label>`;
      })
      .join("");
    $$("#phaseChecklist input[type='checkbox']").forEach((c) => c.addEventListener("change", updatePhaseBudget));
    updatePhaseBudget();
  }
  if ($("#chkReuseSlotPose")) {
    $("#chkReuseSlotPose").addEventListener("change", updatePhaseBudget);
  }

  async function runMaintenanceAction(key, spec) {
    if (spec.confirm_needed) {
      const warn = spec.moves_robot ? "该动作会触发机械臂运动，请确认周边安全后再执行。" : "该动作会修改控制器状态，确认继续？";
      if (!window.confirm(`${spec.label}\n\n${spec.hint}\n\n${warn}`)) return;
    }
    const r = await apiJson("/api/maintenance/run", {
      method: "POST",
      body: JSON.stringify({ action: key, confirmed: true }),
    });
    const fb = $("#maintFeedback");
    setFeedback(fb, r.ok ? `已启动：${spec.label}` : (r.data.error || r.data.message || "启动失败"), !r.ok);
    setFeedback($("#missionFeedback"), r.ok ? `已启动：${spec.label}` : (r.data.error || r.data.message || "启动失败"), !r.ok);
  }

  function renderMaintenanceAndNodes(cat) {
    const quickBox = $("#quickActionBtns");
    const maintBox = $("#maintActionsGrid");
    quickBox.innerHTML = "";
    maintBox.innerHTML = "";
    const maintMap = cat.maintenance || {};
    Object.entries(maintMap).forEach(([key, spec]) => {
      const btn = document.createElement("button");
      btn.className = "btn btn-sm" + (spec.moves_robot ? " btn-danger-outline" : "");
      btn.textContent = spec.label;
      btn.title = spec.hint || "";
      btn.addEventListener("click", () => runMaintenanceAction(key, spec));
      if (spec.group === "quick") quickBox.appendChild(btn);
      else maintBox.appendChild(btn);
    });

    const wireDirectPark = (id, key) => {
      const el = $(id);
      const spec = maintMap[key];
      if (!el || !spec) return;
      el.title = spec.hint || "";
      el.onclick = () => runMaintenanceAction(key, spec);
    };
    wireDirectPark("#btnDirectStandby", "goto_standby_dual_table");
    wireDirectPark("#btnDirectParkTray", "goto_park_pose");

    const nodes = cat.cpp_nodes || [];
    $("#cppNodesBody").innerHTML = nodes
      .map(
        (n) => `
      <tr>
        <td class="nowrap">${n.label}</td>
        <td class="mono muted nowrap">${n.package}</td>
        <td class="mono muted">${n.interface}</td>
        <td class="nowrap"><span class="pill ${n.compiled ? "pill-ok" : "pill-warn"}">${n.compiled ? "已编译" : "未编译"}</span></td>
      </tr>`
      )
      .join("");

    renderVisionDataBox(cat.vision_measurements || {});
  }

  function updateRunButtonLabel() {
    const btn = $("#btnRunMission");
    const btnPause = $("#btnPauseResumeSim");
    const btnReset = $("#btnResetSimScene");
    const btnFsPause = $("#btnFsPauseDemo");
    const recBox = $("#missionRecoveryBox");
    if (!btn) return;
    const t = state.lastTelemetry || {};
    const simDemo = Boolean(t.demo_running);
    const simPaused = Boolean(t.demo_paused);
    // Decouple 3D replay animation from real-robot busy state: animation never blocks left controls or shows red Stop!
    const busy = state.source === "ros2" ? Boolean(t.proc_running) : Boolean(t.proc_running || simDemo);
    const estop = Boolean(t.estop_active);
    const carrying = Boolean(t.carrying_workpiece);
    const tcpZ = Array.isArray(t.tcp_xyz_m) && t.tcp_xyz_m.length >= 3 ? Number(t.tcp_xyz_m[2]) : null;
    const tcpY = Array.isArray(t.tcp_xyz_m) && t.tcp_xyz_m.length >= 3 ? Number(t.tcp_xyz_m[1]) : null;
    const onWoodenTable = Boolean(carrying && tcpZ !== null && tcpY !== null && tcpZ <= 0.35 && tcpY >= 0.45);
    const scopeZh = { load: "装入", unload: "取出", full: "全流程" }[state.scope] || "任务";

    // Sync full-screen Pause/Resume button
    if (btnFsPause) {
      btnFsPause.classList.toggle("hidden", state.source !== "sim" || !simDemo);
      btnFsPause.textContent = simPaused ? "继续" : "暂停";
      btnFsPause.className = "btn " + (simPaused ? "btn-primary" : "btn-warn-outline") + (state.source !== "sim" || !simDemo ? " hidden" : "");
    }

    // Primary mission button bar
    const primaryBar = $("#missionPrimaryBar");
    if (state.source === "sim") {
      if (primaryBar) primaryBar.classList.remove("hidden");
      if (simDemo) {
        if (btnPause) {
          btnPause.classList.remove("hidden");
          btnPause.textContent = simPaused ? "继续" : "暂停";
          btnPause.className = simPaused ? "btn btn-primary" : "btn btn-warn-outline";
          btnPause.style.flex = simPaused ? "1.5" : "1";
        }
        btn.textContent = "停止";
        btn.className = "btn btn-danger-outline";
        btn.style.flex = "1";
        btn.disabled = false;
        if (btnReset) btnReset.classList.toggle("hidden", !simPaused);
      } else {
        if (btnPause) btnPause.classList.add("hidden");
        if (btnReset) btnReset.classList.remove("hidden");
        const stoppedSim = Boolean(estop || t.mission_phase === "STOPPED" || t.demo_interrupted_phase);
        btn.className = "btn btn-primary";
        btn.style.flex = "2";
        btn.disabled = estop;
        btn.textContent = estop
          ? "已急停（请先解除或复位）"
          : stoppedSim
            ? `重新开始${scopeZh}仿真`
            : `运行 MuJoCo ${scopeZh}仿真`;
      }
    } else {
      if (btnPause) btnPause.classList.add("hidden");
      if (btnReset) btnReset.classList.add("hidden");
      btn.style.flex = "1";
      // In Real ROS 2 mode, avoid any conflicting bottom "run" button while idle:
      // all entry points live inside the explicit motion-labeled 3-action panel and advanced drawer;
      // show the bottom bar ONLY when running (as Stop) or E-stopped.
      if (busy) {
        if (primaryBar) primaryBar.classList.remove("hidden");
        btn.textContent = "中止当前任务";
        btn.className = "btn btn-danger-outline";
        btn.disabled = false;
      } else if (estop) {
        if (primaryBar) primaryBar.classList.remove("hidden");
        btn.textContent = "已急停（请先解除急停）";
        btn.className = "btn btn-danger-outline";
        btn.disabled = true;
      } else {
        if (primaryBar) primaryBar.classList.add("hidden");
      }
      // Sync explicit Real workflow buttons (Zero-Motion Offline Preview, ① Vision+Preview, ② Confirm Manip, Advanced)
      const gate = t.real_preview_gate || {};
      const btnP0 = $("#btnRealOfflinePreview");
      const btnP1 = $("#btnRealPerceivePreview");
      const btnP2 = $("#btnRealExecPreview");
      const btnAdvPrev = $("#btnRunSelectedPreview");
      const btnAdvExec = $("#btnRunSelectedConfirm");
      const vPill = $("#realPreviewVerdictPill");
      const mLine = $("#realPreviewMetrics");
      const gBox = $("#realPreviewGateBox");
      if (btnP0) btnP0.disabled = busy || estop;
      if (btnP1) btnP1.disabled = busy || estop;
      if (btnP2) btnP2.disabled = busy || estop || !gate.ready;
      if (btnAdvPrev) btnAdvPrev.disabled = busy || estop;
      if (btnAdvExec) btnAdvExec.disabled = busy || estop;
      if (vPill && gBox) {
        const vd = String(gate.verdict || "NONE");
        const mapTxt = {
          NONE: ["未预演", "pill", ""],
          RUNNING: ["预演中...", "pill pill-warn", "running"],
          PASS: ["PASS 放行", "pill pill-ok", "pass"],
          BLOCK: ["BLOCK 拦截", "pill pill-bad", "block"],
          STALE: ["已过期", "pill pill-warn", "block"],
          CONSUMED: ["已执行", "pill pill-info", ""],
        };
        const [txt, cls, boxCls] = mapTxt[vd] || [vd, "pill", ""];
        vPill.textContent = txt;
        vPill.className = cls;
        gBox.className = "preview-gate-box " + boxCls;
      }
      if (mLine) {
        const fmtMm = (v) => (v != null && Number(v) < 900 ? `${Number(v).toFixed(1)}mm` : "--");
        const ageTxt = gate.age_s != null && gate.verdict === "PASS" ? ` · ${Math.round(gate.age_s)}s前` : "";
        mLine.textContent = gate.collision_detail
          ? `拦截: ${gate.collision_detail}`
          : `自间隙 ${fmtMm(gate.min_self_clearance_mm)} · 护罩 ${fmtMm(gate.min_motor_guard_clearance_mm)} · 工件 ${fmtMm(gate.min_workpiece_slot_clearance_mm)}${ageTxt}`;
      }
    }

    // Update "仅选剩余" shortcut button in real-mode phase toolbar
    const timings = t.phase_timings || {};
    const doneKeys = Object.keys(timings).filter((k) => timings[k] && timings[k].ok);
    const hasPartialDone = doneKeys.length > 0 && doneKeys.length < state.phases.length;
    if ($("#btnPhaseRemain")) {
      $("#btnPhaseRemain").classList.toggle("hidden", state.source !== "ros2" || !hasPartialDone);
    }

    // Context-aware recovery strip (hidden when healthy & idle, auto-shown on pause / stop / E-stop / failure)
    if (!recBox) return;
    const hideAllRecBtns = () => {
      [
        "#btnRecReleaseOnTable",
        "#btnRecClearEstop",
        "#btnRecRehang",
        "#btnRecSelectRemain",
        "#btnRecRestart",
        "#btnRecResetScene",
        "#btnRecReturnTable",
        "#btnRecRetreatAndReturnExit",
        "#btnRecRetreatSlot",
        "#btnRecSwitchUnload",
        "#btnRecGoStandby",
      ].forEach((sel) => {
        const el = $(sel);
        if (el) el.classList.add("hidden");
      });
    };

    const loadPill = $("#recoveryLoadPill");
    if (loadPill) {
      loadPill.textContent = carrying ? "带件 9.85 kg" : "空载";
      loadPill.className = "pill " + (carrying ? "pill-bad" : "pill-ok");
    }

    if (state.source === "sim") {
      if (simPaused) {
        hideAllRecBtns();
        recBox.className = "recovery-box info";
        $("#recoveryTitle").textContent = `仿真已暂停（定格于 ${t.mission_phase || "--"}）`;
        $("#recoveryHint").textContent = "画面与力控状态已原地定格；点【继续】从当前帧续跑，或【重新开始】/【复位场景】。";
        $("#btnRecRestart").classList.remove("hidden");
        $("#btnRecRestart").textContent = "重新开始";
        return;
      }
      const simStopped = !simDemo && (estop || t.mission_phase === "STOPPED" || Boolean(t.demo_interrupted_phase));
      if (simStopped) {
        hideAllRecBtns();
        recBox.className = "recovery-box " + (estop ? "danger" : "");
        const atPh = t.demo_interrupted_phase ? `（中断于 ${t.demo_interrupted_phase}）` : "";
        $("#recoveryTitle").textContent = (estop ? "仿真已急停中止" : "仿真已手动停止") + atPh;
        $("#recoveryHint").textContent = estop
          ? "急停锁已激活：可点【解除急停】，或直接【复位场景】/【重新开始】回到可控状态。"
          : "机械臂当前停留在中断姿态：可【重新开始】从头演示，或【复位场景】退回初始待命态。";
        if (estop) $("#btnRecClearEstop").classList.remove("hidden");
        $("#btnRecRestart").classList.remove("hidden");
        $("#btnRecRestart").textContent = estop ? "解除并重跑" : "重新开始";
        $("#btnRecResetScene").classList.remove("hidden");
        return;
      }
      recBox.classList.add("hidden");
      return;
    }

    // Real ROS 2 mode recovery strip (stays visible after clearing E-stop so user can complete rehang -> return/resume!)
    // Keep recovery box visible whenever idle AND either interrupted OR still carrying 9.85 kg
    // (e.g. right after Stage 1 【① 沿插入轨迹安全退槽】 exits 0, operator immediately needs Stage 2 【② 沿原轨迹放回桌面】!)
    const rosInterrupted =
      !busy &&
      (carrying ||
        estop ||
        Boolean(t.proc_stopped_by_user) ||
        Boolean(t.ros_recovery_pending) ||
        (t.proc_last_exit != null && Number(t.proc_last_exit) !== 0));
    if (!rosInterrupted) {
      recBox.classList.add("hidden");
      return;
    }
    hideAllRecBtns();
    recBox.className = "recovery-box " + (carrying || estop ? "danger" : "");
    if (carrying) {
      $("#recoveryTitle").textContent = estop ? "带件急停中止（9.85 kg 在爪）" : "带件任务中断（9.85 kg 在爪）";
      $("#recoveryHint").textContent =
        "严禁从头重跑或初始化夹爪。核对安全并重挂后按工况恢复：⓪ 仍在木桌上未抬起（TCP Z≤0.35 m 且 Y≥0.45 m）点【⓪ 桌上未离桌脱困】松爪→+8.5 mm退把→+260 mm竖抬→回基准位；① 在插槽内点【① 沿插入轨迹安全退槽】；② 悬空或槽外点【② 沿原轨迹放回桌面】。";
    } else {
      $("#recoveryTitle").textContent = estop ? "真机已急停中止（空载）" : "真机任务已中断（空载）";
      $("#recoveryHint").textContent =
        "真机停止后须从当前实测关节角重新规划：按序解除急停 → 核对/重挂外部控制 → 选【选中剩余续跑】或【全选重跑】。";
    }
    if (estop) $("#btnRecClearEstop").classList.remove("hidden");
    $("#btnRecRehang").classList.remove("hidden");
    if (state.phases.length > 0) {
      $("#btnRecSelectRemain").classList.remove("hidden");
    }
    if (carrying) {
      const btnOnTab = $("#btnRecReleaseOnTable");
      if (btnOnTab) {
        btnOnTab.classList.remove("hidden");
        btnOnTab.className = "btn btn-sm " + (onWoodenTable ? "btn-primary" : "btn-ok-outline");
        btnOnTab.textContent = onWoodenTable
          ? "★ ⓪ 桌上未离桌脱困（推荐：松爪→退把→回基准位）"
          : "⓪ 桌上未离桌脱困（松爪→退把→回基准位）";
      }
      $("#btnRecReturnTable").classList.remove("hidden");
      if ($("#returnAutoExitRow")) $("#returnAutoExitRow").classList.remove("hidden");
      if ($("#btnRecRetreatAndReturnExit")) $("#btnRecRetreatAndReturnExit").classList.remove("hidden");
      $("#btnRecRetreatSlot").classList.remove("hidden");
      $("#btnRecSwitchUnload").classList.remove("hidden");
    } else {
      if ($("#returnAutoExitRow")) $("#returnAutoExitRow").classList.add("hidden");
      $("#btnRecRestart").classList.remove("hidden");
      $("#btnRecRestart").textContent = "重置全选重跑";
      $("#btnRecGoStandby").classList.remove("hidden");
    }
  }

  const SIM_STAGES_BY_SCOPE = {
    load: [
      ["nbv", "主动视角与精测", "感知"],
      ["grasp", "预抓取与进入", "抓取"],
      ["grip", "夹爪撑紧", "抓取"],
      ["transit", "跨桌搬运", "转运"],
      ["insert", "柔顺插入与转正", "插装"],
      ["unload", "释放撤离回基准位", "收尾"],
    ],
    unload: [
      ["grasp", "槽前就位与入槽", "入槽"],
      ["grip", "夹爪撑紧与拉拔", "抓取"],
      ["insert", "倾斜退槽与拔出", "退槽"],
      ["transit", "跨桌回运", "转运"],
      ["unload", "放回台面回基准位", "收尾"],
    ],
    full: [
      ["nbv", "主动视角与精测", "感知"],
      ["grasp", "预抓取与夹持", "抓取"],
      ["transit", "跨桌搬运", "转运"],
      ["insert", "柔顺插入与转正", "插装"],
      ["unload", "退槽取出与放回", "取出"],
    ],
  };

  function renderSimStageList(scope) {
    const el = $("#simStageList");
    if (!el) return;
    const rows = SIM_STAGES_BY_SCOPE[scope] || SIM_STAGES_BY_SCOPE.load;
    el.innerHTML = rows
      .map(
        ([k, lbl, grp], i) =>
          `<div class="sim-stage-row" data-sim-stage="${k}"><span class="phase-idx">${String(i + 1).padStart(2, "0")}</span><span>${lbl}</span><span class="phase-grp">${grp}</span></div>`
      )
      .join("");
  }

  function syncScopeUi(scope) {
    state.scope = scope;
    const labels = { load: "运行装入演示", unload: "运行取出演示", full: "运行全流程演示" };
    if ($("#btnFsStartDemo")) $("#btnFsStartDemo").textContent = labels[scope] || "运行仿真演示";
    $$("#scopeGroup .seg-btn").forEach((x) => x.classList.toggle("active", x.dataset.scope === scope));
    $$("#fsScopeGroup .seg-btn").forEach((x) => x.classList.toggle("active", x.dataset.scope === scope));
    renderSimStageList(scope);
    updateRunButtonLabel();
  }

  function populateRecordedPoses(poses) {
    if (!Array.isArray(poses)) return;
    state.recordedPoses = poses;
    const opts = ['<option value="default">默认离位 (+45/-35 mm, +18°)</option>']
      .concat(poses.map((p) => `<option value="${p.id}">${p.label}</option>`))
      .join("");
    const curVal = $("#recordedPoseSel").value || "default";
    $("#recordedPoseSel").innerHTML = opts;
    $("#fsPoseSel").innerHTML = opts;
    $("#recordedPoseSel").value = curVal;
    $("#fsPoseSel").value = curVal;
  }
  $("#recordedPoseSel").addEventListener("change", () => { $("#fsPoseSel").value = $("#recordedPoseSel").value; });
  $("#fsPoseSel").addEventListener("change", () => { $("#recordedPoseSel").value = $("#fsPoseSel").value; });

  async function loadCatalog(scope = state.scope) {
    syncScopeUi(scope);
    if ($("#yamlSourceTag")) {
      $("#yamlSourceTag").textContent = state.source === "ros2" ? `${scope}_efficient.yaml` : "sim_mujoco";
    }
    const r = await apiJson(`/api/catalog?scope=${encodeURIComponent(scope)}`);
    if (r.ok) {
      renderPhaseChecklist(r.data.phases);
      renderMaintenanceAndNodes(r.data);
      if (r.data.recorded_poses && !state.recordedPoses.length) {
        populateRecordedPoses(r.data.recorded_poses);
      }
    }
  }

  $$("#scopeGroup .seg-btn").forEach((b) => {
    b.addEventListener("click", () => loadCatalog(b.dataset.scope));
  });
  $$("#fsScopeGroup .seg-btn").forEach((b) => {
    b.addEventListener("click", () => loadCatalog(b.dataset.scope));
  });
  function selectRemainingPhases() {
    const t = state.lastTelemetry || {};
    const timings = t.phase_timings || {};
    const checks = $$("#phaseChecklist input");
    if (!checks.length) return;
    // Find first phase that has NOT passed ok=True in the current session
    let firstIncompleteIdx = checks.findIndex((c) => {
      const rec = timings[c.dataset.key];
      return !(rec && rec.ok);
    });
    if (firstIncompleteIdx < 0) firstIncompleteIdx = 0;
    checks.forEach((c, idx) => {
      c.checked = idx >= firstIncompleteIdx;
    });
    if ($("#rosAdvancedPhases")) $("#rosAdvancedPhases").open = true;
    updatePhaseBudget();
    const remainCnt = checks.length - firstIncompleteIdx;
    const startPhase = state.phases[firstIncompleteIdx];
    const startLbl = startPhase ? startPhase.label : checks[firstIncompleteIdx].dataset.key;
    setFeedback(
      $("#missionFeedback"),
      `已选中剩余 ${remainCnt}/${checks.length} 个阶段（从「${startLbl}」起续跑）；请点击展开区底部的【预演所选】或【确认执行所选】`,
      false
    );
  }

  $("#btnPhaseAll").addEventListener("click", () => {
    $$("#phaseChecklist input").forEach((c) => (c.checked = true));
    updatePhaseBudget();
  });
  $("#btnPhaseNone").addEventListener("click", () => {
    $$("#phaseChecklist input").forEach((c) => (c.checked = false));
    updatePhaseBudget();
  });
  $("#btnPhasePercept").addEventListener("click", () => {
    $$("#phaseChecklist input").forEach((c) => (c.checked = c.dataset.grp === "感知" || c.dataset.grp === "建模"));
    updatePhaseBudget();
  });
  $("#btnPhaseManip").addEventListener("click", () => {
    $$("#phaseChecklist input").forEach((c) => (c.checked = !["感知", "建模"].includes(c.dataset.grp)));
    updatePhaseBudget();
  });
  if ($("#btnPhaseRemain")) {
    $("#btnPhaseRemain").addEventListener("click", selectRemainingPhases);
  }

  async function pauseOrResumeSim() {
    const t = state.lastTelemetry || {};
    if (!t.demo_running) return;
    if (t.demo_paused) {
      const r = await apiJson("/api/sim/resume_demo", { method: "POST" });
      setFeedback($("#missionFeedback"), r.ok ? "已从暂停点原位继续仿真" : (r.data.error || "继续失败"), !r.ok);
    } else {
      const r = await apiJson("/api/sim/pause_demo", { method: "POST" });
      setFeedback($("#missionFeedback"), r.ok ? "已暂停仿真（可点击【继续】原位续跑）" : (r.data.error || "暂停失败"), !r.ok);
    }
  }

  async function resetSimSceneAction() {
    const poseId = $("#recordedPoseSel")?.value || "default";
    const r = await apiJson("/api/sim/reset_scene", {
      method: "POST",
      body: JSON.stringify({ pose_id: poseId }),
    });
    setFeedback($("#missionFeedback"), r.ok ? "仿真场景已复位至初始待命态" : (r.data.error || "场景复位失败"), !r.ok);
    refreshVisibleCameras(true);
  }

  async function restartSimDemoAction() {
    const speed = parseFloat($("#speedTierSel").value);
    const poseId = $("#recordedPoseSel").value || "default";
    const r = await apiJson("/api/sim/restart_demo", {
      method: "POST",
      body: JSON.stringify({
        scope: state.scope,
        speed_tier_rad_s: speed,
        inject_obstacle: true,
        pose_id: poseId,
        controller_mode: state.controllerMode,
        real_lag_mirror: Boolean($("#chkRealLagMirror")?.checked),
      }),
    });
    if (!r.ok) {
      setFeedback($("#missionFeedback"), r.data.error || "重新开始失败", true);
    } else {
      const mLbl = state.controllerMode === "C_RL" ? "RL 变阻尼 C" : "解析导纳 B";
      setFeedback($("#missionFeedback"), `已重新开始 ${state.scope} 仿真演示（${mLbl}）`, false);
    }
  }

  if ($("#btnPauseResumeSim")) $("#btnPauseResumeSim").addEventListener("click", pauseOrResumeSim);
  if ($("#btnFsPauseDemo")) $("#btnFsPauseDemo").addEventListener("click", pauseOrResumeSim);
  if ($("#btnResetSimScene")) $("#btnResetSimScene").addEventListener("click", resetSimSceneAction);
  if ($("#btnFsResetScene")) $("#btnFsResetScene").addEventListener("click", resetSimSceneAction);
  if ($("#btnRecResetScene")) $("#btnRecResetScene").addEventListener("click", resetSimSceneAction);
  if ($("#btnRecClearEstop")) {
    $("#btnRecClearEstop").addEventListener("click", async () => {
      const r = await apiJson("/api/reset_estop", { method: "POST" });
      setFeedback(
        $("#missionFeedback"),
        r.ok
          ? (state.source === "ros2" ? "已解除软件急停；请核对健康门或执行【重挂外部控制】后再续跑" : "已解除软件急停")
          : "解除急停失败",
        !r.ok
      );
    });
  }
  if ($("#btnRecSelectRemain")) $("#btnRecSelectRemain").addEventListener("click", selectRemainingPhases);
  if ($("#btnRecRestart")) {
    $("#btnRecRestart").addEventListener("click", async () => {
      if (state.source === "sim") {
        await restartSimDemoAction();
        return;
      }
      if (state.carrying) {
        setFeedback($("#missionFeedback"), "防坠落保护：携带 9.85 kg 工件时禁止重置全选从头重跑", true);
        return;
      }
      $$("#phaseChecklist input").forEach((c) => (c.checked = true));
      if ($("#rosAdvancedPhases")) $("#rosAdvancedPhases").open = true;
      updatePhaseBudget();
      setFeedback($("#missionFeedback"), "已恢复勾选全部阶段（准备从头运行，请在展开区选【预演所选】或【确认执行所选】）", false);
    });
  }
  if ($("#btnRecRehang")) {
    $("#btnRecRehang").addEventListener("click", () => {
      runMaintenanceAction("rehang_after_manual", {
        label: "重挂外部控制",
        hint: "示教器切本地或急停/保护停止后对齐控制器记忆并重新挂起 external_control",
        moves_robot: false,
        confirm_needed: true,
      });
    });
  }
  if ($("#btnRecReleaseOnTable")) {
    $("#btnRecReleaseOnTable").addEventListener("click", () => {
      runMaintenanceAction("release_on_table_and_exit", {
        label: "⓪ 桌上未离桌脱困（松爪→退把→回基准位）",
        hint: "【仅限确认 9.85 kg 工件已稳坐木桌未离桌（TCP Z≤0.35 m 且 Y≥0.45 m）】将执行：闭合松爪至 ≤242 mm → 切空载并卸附着 → 沿 +tool_X 水平退把 +8.5 mm → 纯竖直抬升 +260 mm → 回双桌基准位；若不在木桌区会自动拒止 REFUSED_NOT_ON_TABLE。",
        moves_robot: true,
        confirm_needed: true,
      });
    });
  }
  if ($("#btnRecReturnTable")) {
    $("#btnRecReturnTable").addEventListener("click", () => {
      const autoExit = Boolean($("#chkReturnAutoExit") && $("#chkReturnAutoExit").checked);
      if (autoExit) {
        runMaintenanceAction("return_workpiece_to_table_and_exit", {
          label: "② 沿原轨迹放回桌面并自动松爪撤出（含释放 9.85 kg 工件）",
          hint: "【安全警告：已勾选自动松爪释放 9.85 kg 工件】将执行：C++17 单条连续平滑放回桌面 → 校核落座偏差 ≤5 mm → 自动闭合松爪并切空载 → 单条平滑 L 型退把并回双桌基准位；若仍在槽内或未落座将自动拦截。",
          moves_robot: true,
          confirm_needed: true,
        });
      } else {
        runMaintenanceAction("return_workpiece_to_table", {
          label: "② 沿原轨迹放回桌面（仅放回保持撑爪）",
          hint: "【第 2 步·仅限带件在槽外】沿搬运轨迹 C++17 单条平滑落桌（落桌保持撑爪不松爪）；若仍在槽内自动拦截，须先点【① 沿插入轨迹安全退槽】",
          moves_robot: true,
          confirm_needed: true,
        });
      }
    });
  }
  if ($("#btnRecRetreatAndReturnExit")) {
    $("#btnRecRetreatAndReturnExit").addEventListener("click", () => {
      runMaintenanceAction("retreat_and_return_table_exit", {
        label: "一键退槽并放回桌面撤爪（无槽顶卡顿）",
        hint: "【单进程无缝串联·含释放 9.85 kg 工件】沿实录 6 轴关节轨迹退槽脱出滚轮 → 进程内切回 arm_controller → C++17 单条平滑放回木桌（确认落座 ≤5 mm）→ 松爪切空载 → L 型退把回双桌常驻位。",
        moves_robot: true,
        confirm_needed: true,
      });
    });
  }
  if ($("#btnRecRetreatSlot")) {
    $("#btnRecRetreatSlot").addEventListener("click", () => {
      runMaintenanceAction("retreat_from_insert_trace", {
        label: "① 沿插入轨迹安全退槽",
        hint: "【第 1 步·仅限带件在槽内】按实录 6 轴关节轨迹精确倒放退回 pre_insert 悬停（含 25.0 N·m / 60 N 保护与带件物理互锁）",
        moves_robot: true,
        confirm_needed: true,
      });
    });
  }
  if ($("#btnRecSwitchUnload")) {
    $("#btnRecSwitchUnload").addEventListener("click", async () => {
      await loadCatalog("unload");
      setFeedback($("#missionFeedback"), "提示：真机旧版开环 unload 已加安全锁禁跑；带件取出请直接使用【一键退槽并放回桌面撤爪】（仿真仍支持取出演示）", false);
    });
  }
  if ($("#btnRecGoStandby")) {
    $("#btnRecGoStandby").addEventListener("click", () => {
      if (state.carrying) {
        setFeedback($("#missionFeedback"), "携带工件时禁止直接回空载待命位", true);
        return;
      }
      runMaintenanceAction("goto_standby_dual_table", {
        label: "回双桌日常基准位",
        hint: "空载回到双桌日常待命基准位 standby_dual_table（不遮顶置 USB、距双桌最近）",
        moves_robot: true,
        confirm_needed: true,
      });
    });
  }

  if ($("#btnRealOfflinePreview")) {
    $("#btnRealOfflinePreview").addEventListener("click", async () => {
      if (state.source !== "ros2") return;
      setViewportCamera("overview");
      setFeedback($("#missionFeedback"), "正在执行纯离线 3D 预演规划（绝对不动真机）...", false);
      const r = await apiJson("/api/mission/plan_preview_only", {
        method: "POST",
        body: JSON.stringify({
          scope: state.scope,
          speed_tier_rad_s: parseFloat($("#speedTierSel").value),
          nbv_mode: $("#nbvModeSel")?.value || "fisher_active",
          max_depth_mm: parseFloat($("#insertDepthCapSel")?.value || "0"),
          reuse_slot_pose: Boolean($("#chkReuseSlotPose")?.checked),
          controller_mode: state.controllerMode,
          replay_speed_mult: parseFloat($("#planReplaySpeedSel")?.value || "4"),
        }),
      });
      if (r.ok && r.data.ok) {
        setFeedback($("#missionFeedback"), "纯离线 3D 预演已启动（不动真机）：MoveIt 规划完成后自动回放碰撞校核", false);
      } else {
        setFeedback($("#missionFeedback"), r.data.error || r.data.message || "纯离线 3D 预演启动失败", true);
      }
    });
  }

  if ($("#btnRealPerceivePreview")) {
    $("#btnRealPerceivePreview").addEventListener("click", async () => {
      if (state.source !== "ros2") return;
      if (state.scope !== "unload") {
        if (!window.confirm("【注意：将移动真机】步骤 ① 会先空载移动机械臂完成工件/插槽视觉拍照（不动夹爪、不抓不插），拍完后自动离线规划抓插轨迹并播放 3D 碰撞预演。确认周边安全后开始？")) return;
      }
      setViewportCamera("overview");
      setFeedback($("#missionFeedback"), "① 正在执行现场动臂拍照，拍完自动生成 3D 碰撞预演...", false);
      const r = await apiJson("/api/mission/perceive_and_preview", {
        method: "POST",
        body: JSON.stringify({
          scope: state.scope,
          speed_tier_rad_s: parseFloat($("#speedTierSel").value),
          nbv_mode: $("#nbvModeSel")?.value || "fisher_active",
          max_depth_mm: parseFloat($("#insertDepthCapSel")?.value || "0"),
          reuse_slot_pose: Boolean($("#chkReuseSlotPose")?.checked),
          controller_mode: state.controllerMode,
          replay_speed_mult: parseFloat($("#planReplaySpeedSel")?.value || "4"),
        }),
      });
      if (r.ok && r.data.ok) {
        setFeedback($("#missionFeedback"), "① 已启动：先空载动臂拍照采实测位姿，随后自动 3D 预演并校验 465 mm 包络净空", false);
      } else {
        setFeedback($("#missionFeedback"), r.data.error || r.data.message || "步骤 ① 启动失败", true);
      }
    });
  }

  if ($("#btnRealExecPreview")) {
    $("#btnRealExecPreview").addEventListener("click", async () => {
      if (state.source !== "ros2") return;
      const allowRelease = Boolean($("#chkStep2AllowRelease")?.checked);
      const confirmTxt = allowRelease
        ? "【注意：将移动真机抓插并自动松爪释放 9.85 kg 工件】步骤 ② 将复用 3D 预演通过的位姿执行抓取与插装，并在确认落座后自动松爪撤回（--allow-release）。确认周边安全？"
        : "【注意：将移动真机抓插】步骤 ② 将复用刚刚 3D 预演通过的实测位姿，直接执行真机抓取与插装（不重拍，落座后保持夹持不自动松爪），确认周边安全？";
      if (!window.confirm(confirmTxt)) return;
      setFeedback($("#missionFeedback"), "② 正在下发抓插执行...", false);
      const r = await apiJson("/api/mission/execute_after_preview", {
        method: "POST",
        body: JSON.stringify({
          confirmed: true,
          scope: state.scope,
          controller_mode: state.controllerMode,
          allow_release: allowRelease,
        }),
      });
      if (r.ok && r.data.ok) {
        setFeedback(
          $("#missionFeedback"),
          `② 已启动抓插执行（力控 ${state.controllerMode}${allowRelease ? " · 含自动松爪" : ""}），请持续监控`,
          false
        );
      } else {
        setFeedback($("#missionFeedback"), r.data.error || r.data.message || "步骤 ② 被拦截或启动失败", true);
      }
    });
  }

  async function runSelectedRealPhases(actionMode) {
    if (state.source !== "ros2") return;
    const selectedKeys = $$("#phaseChecklist input:checked").map((c) => c.dataset.key);
    if (!selectedKeys.length) {
      setFeedback($("#missionFeedback"), "请至少勾选 1 个阶段后再运行", true);
      return;
    }
    let confirmed = false;
    if (actionMode === "confirm") {
      if (!window.confirm(`【注意：将移动真机】即将在真机执行所选 ${selectedKeys.length} 个阶段，确认机械臂周围安全且已通过四项健康检查？`)) return;
      confirmed = true;
    } else {
      setViewportCamera("overview");
    }
    setFeedback(
      $("#missionFeedback"),
      actionMode === "plan-only" ? "正在 MoveIt 离线规划所选阶段（不动真机）..." : "正在提交真机执行任务...",
      false
    );
    const r = await apiJson("/api/mission/dry_run", {
      method: "POST",
      body: JSON.stringify({
        scope: state.scope,
        world: "real",
        action: actionMode,
        speed_tier_rad_s: parseFloat($("#speedTierSel").value),
        nbv_mode: $("#nbvModeSel")?.value || "fisher_active",
        max_depth_mm: parseFloat($("#insertDepthCapSel")?.value || "0"),
        reuse_slot_pose: Boolean($("#chkReuseSlotPose")?.checked),
        controller_mode: state.controllerMode,
        replay_speed_mult: parseFloat($("#planReplaySpeedSel")?.value || "4"),
        phases: selectedKeys.length < state.phases.length ? selectedKeys : [],
        confirmed,
      }),
    });
    if (r.ok && r.data.ok) {
      setFeedback(
        $("#missionFeedback"),
        actionMode === "plan-only"
          ? "MoveIt 规划中，完成后自动播放 3D 预演动画（不动真机）"
          : `已启动真机执行（力控 ${state.controllerMode}），请在终端与遥测区实时监测`,
        false
      );
    } else {
      setFeedback($("#missionFeedback"), r.data.error || r.data.message || "任务启动失败", true);
    }
  }

  if ($("#btnRunSelectedPreview")) {
    $("#btnRunSelectedPreview").addEventListener("click", () => runSelectedRealPhases("plan-only"));
  }
  if ($("#btnRunSelectedConfirm")) {
    $("#btnRunSelectedConfirm").addEventListener("click", () => runSelectedRealPhases("confirm"));
  }

  $("#btnRunMission").addEventListener("click", async () => {
    const tNow = state.lastTelemetry || {};
    if (tNow.proc_running || tNow.demo_running || (tNow.plan_replay && tNow.plan_replay.running)) {
      if (state.source === "sim" && tNow.demo_running && !tNow.proc_running) {
        await apiJson("/api/sim/stop_demo", { method: "POST" });
        setFeedback($("#missionFeedback"), "已停止 MuJoCo 仿真演示", false);
        return;
      }
      const rStop = await apiJson("/api/stop", { method: "POST" });
      const ms = Number((rStop.data && rStop.data.ros_stop && rStop.data.ros_stop.latency_ms) || 0);
      setFeedback($("#missionFeedback"), `已中止当前任务 (${ms.toFixed(1)} ms)`, true);
      return;
    }
    state.world = state.source === "ros2" ? "real" : "sim";
    if (state.source === "sim") {
      await startDemoAction();
      return;
    }
  });

  $("#btnClearConsole").addEventListener("click", async () => {
    await apiJson("/api/console/clear", { method: "POST" });
    $("#consoleOutput").textContent = "终端输出已清空";
  });

  function syncControllerModeUi(mode) {
    state.controllerMode = mode === "C_RL" ? "C_RL" : "B";
    ["#ctrlModeGroup", "#fcCtrlModeGroup", "#fsCtrlModeGroup"].forEach((sel) => {
      $$(sel + " .seg-btn").forEach((b) => b.classList.toggle("active", b.dataset.ctrl === state.controllerMode));
    });
  }
  ["#ctrlModeGroup", "#fcCtrlModeGroup", "#fsCtrlModeGroup"].forEach((sel) => {
    $$(sel + " .seg-btn").forEach((b) => b.addEventListener("click", () => syncControllerModeUi(b.dataset.ctrl)));
  });

  /* ==================== Live MuJoCo Demo (load/unload/full + recorded poses), Obstacle & Studio ==================== */
  async function startDemoAction() {
    const speed = parseFloat($("#speedTierSel").value);
    const poseId = $("#recordedPoseSel").value || "default";
    const r = await apiJson("/api/sim/run_demo", {
      method: "POST",
      body: JSON.stringify({
        scope: state.scope,
        speed_tier_rad_s: speed,
        inject_obstacle: true,
        pose_id: poseId,
        controller_mode: state.controllerMode,
        real_lag_mirror: Boolean($("#chkRealLagMirror")?.checked),
      }),
    });
    if (!r.ok) {
      setFeedback($("#missionFeedback"), r.data.error || "演示已在运行或急停激活", true);
    } else {
      const mLbl = state.controllerMode === "C_RL" ? "RL 变阻尼 C" : "解析导纳 B";
      setFeedback($("#missionFeedback"), `已启动 ${state.scope} 仿真演示（${mLbl}，:8766 独立窗同步 60 FPS）`);
    }
  }
  if ($("#btnFsStartDemo")) $("#btnFsStartDemo").addEventListener("click", startDemoAction);
  if ($("#btnFsStopDemo")) $("#btnFsStopDemo").addEventListener("click", () => apiJson("/api/sim/stop_demo", { method: "POST" }));
  if ($("#btnReplayPlan")) {
    $("#btnReplayPlan").addEventListener("click", async () => {
      const spd = parseFloat($("#planReplaySpeedSel")?.value || "4");
      const r = await apiJson("/api/plan/replay", { method: "POST", body: JSON.stringify({ speed_mult: spd }) });
      setFeedback($("#missionFeedback"), r.ok ? `开始重播 3D 预演动画 (${spd}×)` : (r.data.error || "无已保存的预演轨迹"), !r.ok);
    });
  }
  if ($("#btnStopPlanReplay")) {
    $("#btnStopPlanReplay").addEventListener("click", async () => {
      await apiJson("/api/plan/stop", { method: "POST" });
      setFeedback($("#missionFeedback"), "已停止预演动画，切回真机实时关节姿态");
    });
  }
  $("#btnHomeFtTare").addEventListener("click", async () => {
    const r = await apiJson("/api/ft/tare", { method: "POST" });
    setFeedback($("#missionFeedback"), r.ok ? "KWR75 已完成空载静止归零" : (r.data.error || "归零失败"), !r.ok);
  });

  $("#btnToggleObstacle").addEventListener("click", async () => {
    const cur = state.lastTelemetry ? !!state.lastTelemetry.obstacle_visible : false;
    await apiJson("/api/sim/obstacle", { method: "POST", body: JSON.stringify({ visible: !cur }) });
  });

  async function launchStudio() {
    $("#studioStatusPill").textContent = "Studio 启动中...";
    const r = await apiJson("/api/studio/start", { method: "POST" });
    if (r.ok && r.data.ok) {
      $("#studioStatusPill").textContent = "Studio 运行中 (:8766)";
      $("#studioStatusPill").className = "pill pill-ok";
      window.open(r.data.url || "http://127.0.0.1:8766/", "_blank", "noopener");
    } else {
      $("#studioStatusPill").textContent = "Studio 启动失败";
      $("#studioStatusPill").className = "pill pill-bad";
    }
  }
  $("#btnLaunchStudioTop").addEventListener("click", launchStudio);
  $("#btnStudioStart").addEventListener("click", launchStudio);
  $("#btnStudioStop").addEventListener("click", async () => {
    await apiJson("/api/studio/stop", { method: "POST" });
    $("#studioStatusPill").textContent = "Studio 已停止";
    $("#studioStatusPill").className = "pill";
  });

  /* ==================== Tab 02: Force Control & Hand Guiding ==================== */
  $("#btnFtTare").addEventListener("click", async () => {
    const r = await apiJson("/api/ft/tare", { method: "POST" });
    const msg = r.ok ? "KWR75 已完成空载静止归零" : (r.data.error || "归零失败");
    setFeedback($("#ftActionFeedback"), msg, !r.ok);
    setFeedback($("#hgFeedback"), msg, !r.ok);
  });

  $("#btnFtBaseline").addEventListener("click", async () => {
    const next = !state.ftBaselineOn;
    const r = await apiJson("/api/ft/baseline", { method: "POST", body: JSON.stringify({ enable: next }) });
    if (r.ok) {
      state.ftBaselineOn = next;
      $("#btnFtBaseline").textContent = `基线: ${next ? "开" : "关"}`;
      setFeedback($("#ftActionFeedback"), `显示自重基线扣除已${next ? "开启" : "关闭"}`, false);
    } else {
      setFeedback($("#ftActionFeedback"), r.data.error || "基线切换失败", true);
    }
  });

  $("#btnFtPause").addEventListener("click", () => {
    state.ftPaused = !state.ftPaused;
    $("#btnFtPause").textContent = state.ftPaused ? "继续" : "暂停";
  });

  $("#btnFtRecord").addEventListener("click", async () => {
    const act = state.ftRecording ? "stop" : "start";
    const r = await apiJson("/api/ft/record", { method: "POST", body: JSON.stringify({ action: act }) });
    if (r.ok) {
      state.ftRecording = !!r.data.recording;
      $("#btnFtRecord").textContent = state.ftRecording ? "停止录制" : "录制";
      setFeedback($("#ftActionFeedback"), state.ftRecording ? "正在录制 KWR75 CSV 波形..." : `录制已停止（${r.data.rows ?? 0} 帧）`, false);
    }
  });

  $("#btnHgArm").addEventListener("click", async () => {
    const r = await apiJson("/api/hand_guide/arm", {
      method: "POST",
      body: JSON.stringify({ mode: $("#hgModeSel").value }),
    });
    setFeedback($("#hgFeedback"), r.ok ? "柔顺拖拽已预备，按住下方死人开关开始拖动" : (r.data.error || "预备失败"), !r.ok);
  });

  $("#btnHgDisarm").addEventListener("click", async () => {
    await apiJson("/api/hand_guide/disarm", { method: "POST" });
    setFeedback($("#hgFeedback"), "已撤防");
  });

  function startDeadman() {
    $("#btnDeadman").classList.add("holding");
    const beat = () => apiJson("/api/hand_guide/heartbeat", { method: "POST" });
    beat();
    if (!state.deadmanTimer) state.deadmanTimer = setInterval(beat, 250);
  }
  function stopDeadman() {
    $("#btnDeadman").classList.remove("holding");
    if (state.deadmanTimer) {
      clearInterval(state.deadmanTimer);
      state.deadmanTimer = null;
    }
  }
  const dmBtn = $("#btnDeadman");
  dmBtn.addEventListener("mousedown", startDeadman);
  dmBtn.addEventListener("touchstart", (e) => { e.preventDefault(); startDeadman(); });
  window.addEventListener("mouseup", stopDeadman);
  window.addEventListener("touchend", stopDeadman);

  $("#btnSimPushY").addEventListener("click", async () => {
    const r = await apiJson("/api/hand_guide/push", { method: "POST", body: JSON.stringify({ fx: 0, fy: 15, fz: 0 }) });
    setFeedback($("#hgFeedback"), r.ok ? `导纳跟随位移完成 · TCP=${JSON.stringify(r.data.tcp_xyz_m)}` : (r.data.error || "推力测试失败"), !r.ok);
  });
  $("#btnSimPushWall").addEventListener("click", async () => {
    const r = await apiJson("/api/hand_guide/push", { method: "POST", body: JSON.stringify({ fx: 0, fy: 0, fz: -35 }) });
    setFeedback(
      $("#hgFeedback"),
      r.ok ? `虚拟墙拦截=${r.data.virtual_wall_clamped ? "已触发限位" : "安全区内"} · TCP=${JSON.stringify(r.data.tcp_xyz_m)}` : (r.data.error || "虚拟墙测试失败"),
      !r.ok
    );
  });

  /* ==================== Tab 03: Gripper & Interlock ==================== */
  $$("#jogStepGroup .seg-btn").forEach((b) => {
    b.addEventListener("click", () => {
      $$("#jogStepGroup .seg-btn").forEach((x) => x.classList.remove("active"));
      b.classList.add("active");
      state.jogStepMm = parseFloat(b.dataset.step);
    });
  });

  async function sendGripper(payload) {
    const body = {
      carrying_workpiece: $("#chkCarrying").checked,
      allow_release: $("#chkAllowRelease").checked,
      ...payload,
    };
    const r = await apiJson("/api/gripper/command", { method: "POST", body: JSON.stringify(body) });
    if (r.ok && r.data.ok) {
      setFeedback($("#gripperFeedback"), `夹爪到位：${r.data.gripper_span_mm.toFixed(1)} mm`);
    } else {
      setFeedback($("#gripperFeedback"), r.data.error || `夹爪指令被拦截 (HTTP ${r.status})`, true);
    }
  }

  $("#chkCarrying").addEventListener("change", () => sendGripper({ cmd: "pos", span_mm: state.gripperSpanMm }));
  $("#btnJogClose").addEventListener("click", () => sendGripper({ cmd: "pos", span_mm: Math.max(240, state.gripperSpanMm - state.jogStepMm) }));
  $("#btnJogOpen").addEventListener("click", () => sendGripper({ cmd: "pos", span_mm: Math.min(300, state.gripperSpanMm + state.jogStepMm) }));
  $("#btnGripMove").addEventListener("click", () => sendGripper({ cmd: "pos", span_mm: parseFloat($("#gripTargetInput").value) }));
  $("#btnGripExpand").addEventListener("click", () => sendGripper({ cmd: "pos", span_mm: 292.0 }));
  $("#btnGripRelease").addEventListener("click", () => sendGripper({ cmd: "pos", span_mm: 240.0 }));
  $("#btnGripInit").addEventListener("click", () => sendGripper({ cmd: "init", span_mm: 240.0 }));
  if ($("#btnGripRefresh")) {
    $("#btnGripRefresh").addEventListener("click", async () => {
      const r = await apiJson("/api/gripper/status");
      if (r.ok && r.data.ok) {
        state.gripperSpanMm = r.data.gripper_span_mm;
        $("#gripperSpanBig").textContent = `${r.data.gripper_span_mm.toFixed(1)} mm`;
        setFeedback($("#gripperFeedback"), `实测开度 (${r.data.source})：${r.data.gripper_span_mm.toFixed(1)} mm（电机 ${r.data.motor_mm} mm）`);
      } else {
        setFeedback($("#gripperFeedback"), r.data.error || "夹爪状态查询失败", true);
      }
    });
  }
  async function triggerCaptureOverheadBg() {
    if (state.source !== "ros2") {
      const msg = "当前为 MuJoCo 仿真模式，请先切至【真机 ROS 2】后再采空桌背景";
      setFeedback($("#missionFeedback"), msg, true);
      setFeedback($("#visionFeedback"), msg, true);
      return;
    }
    const okConfirm = window.confirm(
      "请先确保木桌空桌（无工件、无机械臂或人员遮挡），再采集顶置 USB 空桌背景？"
    );
    if (!okConfirm) return;
    setFeedback($("#missionFeedback"), "正在向顶置相机请求采集干净空桌背景...", false);
    setFeedback($("#visionFeedback"), "正在向顶置相机请求采集干净空桌背景...", false);
    const r = await apiJson("/api/vision/capture_overhead_bg", { method: "POST" });
    const msg = r.ok && r.data.ok ? (r.data.message || "已触发采空桌背景") : (r.data.error || "采空桌背景失败");
    setFeedback($("#missionFeedback"), msg, !(r.ok && r.data.ok));
    setFeedback($("#visionFeedback"), msg, !(r.ok && r.data.ok));
  }
  if ($("#btnCaptureOverheadBg")) $("#btnCaptureOverheadBg").addEventListener("click", triggerCaptureOverheadBg);
  if ($("#btnVisionCaptureOverheadBg")) $("#btnVisionCaptureOverheadBg").addEventListener("click", triggerCaptureOverheadBg);
  if ($("#chkCorridorObstacle")) {
    $("#chkCorridorObstacle").addEventListener("change", async (e) => {
      const enabled = Boolean(e.target.checked);
      const r = await apiJson("/api/vision/corridor_obstacle", {
        method: "POST",
        body: JSON.stringify({ enabled }),
      });
      const msg = r.ok
        ? `走廊动态障碍避让已${enabled ? "开启" : "关闭"}${r.data.ros_synced ? "（已同步顶置节点）" : "（已写入任务开关）"}`
        : (r.data.error || "走廊避障开关切换失败");
      setFeedback($("#missionFeedback"), msg, !r.ok);
    });
  }

  if ($("#btnCamHealth")) {
    $("#btnCamHealth").addEventListener("click", async () => {
      setFeedback($("#visionFeedback"), "正在执行腕部相机健康体检...", false);
      const r = await apiJson("/api/camera/action", { method: "POST", body: JSON.stringify({ action: "health" }) });
      const msg = r.ok && r.data.ok ? "腕部相机健康 (modeling 1280×960)" : `相机体检异常：${(r.data.output || r.data.error || "离线或未连接").slice(0, 120)}`;
      setFeedback($("#visionFeedback"), msg, !(r.ok && r.data.ok));
      setFeedback($("#missionFeedback"), msg, !(r.ok && r.data.ok));
    });
  }
  if ($("#btnCamStart")) {
    $("#btnCamStart").addEventListener("click", async () => {
      const r = await apiJson("/api/camera/action", { method: "POST", body: JSON.stringify({ action: "modeling" }) });
      const msg = r.ok && r.data.ok ? "正在独立启动腕部相机 modeling 档（详见运行终端）" : (r.data.error || r.data.message || "启动失败");
      setFeedback($("#visionFeedback"), msg, !(r.ok && r.data.ok));
      setFeedback($("#missionFeedback"), msg, !(r.ok && r.data.ok));
    });
  }

  /* ==================== Tab 04 & 05: Vision & Benchmarks ==================== */
  function fmtVal(v, suffix = "") {
    if (v === null || v === undefined || v === "") return "—";
    return `${v}${suffix}`;
  }

  function renderVisionDataBox(vm) {
    const wp = vm.workpiece || {};
    const sl = vm.slot || {};
    const fmtCov = (x) => (typeof x === "number" ? `${(x <= 1 ? x * 100 : x).toFixed(1)}%` : "—");
    const fmtGrp = (o) => (o.groups_trusted != null ? `${o.groups_trusted} 可信 / ${o.groups_degraded ?? 0} 退化` : "—");
    const fmtCtr = (c) => (Array.isArray(c) ? `[${c.join(", ")}] mm` : "—");
    const fmtMode = (o) => {
      const parts = [o.solver, o.placement_mode, o.solve_ms != null ? `${Math.round(o.solve_ms)} ms` : null].filter(Boolean);
      return parts.length ? parts.join(" · ") : "—";
    };
    const rows = [
      ["定位判定", fmtVal(wp.verdict), fmtVal(sl.verdict)],
      ["6-DOF 模式/耗时", fmtMode(wp), fmtMode(sl)],
      ["模板覆盖率", fmtCov(wp.coverage), fmtCov(sl.coverage)],
      ["RGB 轮廓残差", fmtVal(wp.edge_residual_px, " px"), fmtVal(sl.edge_residual_px, " px")],
      ["分组状态", fmtGrp(wp), fmtGrp(sl)],
      ["平移重复性", fmtVal(wp.trans_rep_mm, " mm"), fmtVal(sl.trans_rep_mm, " mm")],
      ["旋转重复性", fmtVal(wp.rot_rep_deg, "°"), fmtVal(sl.rot_rep_deg, "°")],
      ["目标中心", fmtCtr(wp.center_mm), fmtCtr(sl.center_mm)],
      ["更新时间", wp.updated_at ? `${wp.updated_at} (${wp.age_min} min 前)` : "未采集", sl.updated_at ? `${sl.updated_at} (${sl.age_min} min 前)` : "未采集"],
    ];
    $("#visionDataBoxBody").innerHTML = rows
      .map(([k, a, b]) => `<tr><td class="muted">${k}</td><td class="mono">${a}</td><td class="mono">${b}</td></tr>`)
      .join("");
    const ts = Date.now();
    if ($("#visionOverlayWorkpieceImg")) $("#visionOverlayWorkpieceImg").src = `/snapshot/vision/overlay/workpiece?t=${ts}`;
    if ($("#visionOverlaySlotImg")) $("#visionOverlaySlotImg").src = `/snapshot/vision/overlay/slot?t=${ts}`;
  }

  async function loadBenchmarks() {
    const r = await apiJson("/api/benchmarks");
    if (!r.ok) return;
    const d = r.data;
    if (d.vision_measurements) renderVisionDataBox(d.vision_measurements);

    // NBV Nominal & Free
    if (d.nbv && d.nbv.nominal_summary) {
      $("#nbvNominalBody").innerHTML = Object.entries(d.nbv.nominal_summary)
        .map(
          ([k, s]) => `
        <tr>
          <td>${NBV_LABELS[k] || k}</td>
          <td class="mono">${Number(s.mean_pos_err_mm).toFixed(3)}</td>
          <td class="mono">${Number(s.max_pos_err_mm).toFixed(3)}</td>
          <td class="mono">${Number(s.mean_yaw_err_deg).toFixed(3)}</td>
          <td class="mono">${Math.round(s.mean_lambda_min).toLocaleString()}</td>
          <td class="mono">${s.mean_views}</td>
          <td class="mono">${Number(s.mean_time_s).toFixed(2)}</td>
          <td class="mono">${(s.real_strict_pass_rate * 100).toFixed(0)}%</td>
        </tr>`
        )
        .join("");
    }
    if (d.nbv && d.nbv.free_placement_summary) {
      $("#nbvFreeBody").innerHTML = Object.entries(d.nbv.free_placement_summary)
        .map(
          ([k, s]) => `
        <tr>
          <td>${NBV_LABELS[k] || k}</td>
          <td class="mono">${s.n}</td>
          <td class="mono">${Number(s.mean_pos_err_mm).toFixed(2)}</td>
          <td class="mono">${Number(s.mean_yaw_err_deg).toFixed(3)}</td>
          <td class="mono">${Number(s.mean_time_s).toFixed(2)}</td>
          <td class="mono">${(s.real_strict_pass_rate * 100).toFixed(0)}%</td>
        </tr>`
        )
        .join("");
    }

    // Insertion Benchmark & Repaired Confusion Matrix
    if (d.insertion && d.insertion.summary) {
      $("#insertionBenchBody").innerHTML = Object.entries(d.insertion.summary)
        .map(
          ([k, s]) => `
        <tr>
          <td>${INS_LABELS[k] || k}</td>
          <td class="mono">${s.success}/${s.n} (${(s.success_rate * 100).toFixed(1)}%)</td>
          <td class="mono">[${s.wilson_95_ci[0].toFixed(2)}, ${s.wilson_95_ci[1].toFixed(2)}]</td>
          <td class="mono">${Number(s.mean_depth_mm).toFixed(1)}</td>
          <td class="mono">${Number(s.mean_peak_fz_n).toFixed(1)}</td>
          <td class="mono">${Number(s.mean_peak_my_nm).toFixed(2)}</td>
        </tr>`
        )
        .join("");

      const bSum = d.insertion.summary.B || {};
      const cm = bSum.confusion_matrix || {};
      const met = bSum.confusion_metrics || {};
      if (met.accuracy != null) {
        $("#cmSummaryPill").textContent = `准确率 ${(met.accuracy * 100).toFixed(1)}% · Macro-F1 ${Number(met.macro_f1).toFixed(3)}`;
      }
      const cls = ["FREE", "WALL_CONTACT", "BOTTOM_CONTACT"];
      const clsName = { FREE: "自由空间 FREE", WALL_CONTACT: "侧壁接触 WALL", BOTTOM_CONTACT: "底部触底 BOTTOM" };
      $("#confusionMatrixBody").innerHTML = cls
        .map((gt) => {
          const cells = cls.map((pr) => `<td class="mono">${cm[`gt:${gt}|pred:${pr}`] ?? 0}</td>`).join("");
          return `<tr><td>${clsName[gt]}</td>${cells}</tr>`;
        })
        .join("");
    }

    // RL Variable Damping Ablation (Standard Rigid-Al N=30 + Harsh OOD Unknown-Floor +-4 mm N=30)
    if (d.rl_ablation) {
      const rows = [];
      if (d.rl_ablation.standard_rigid_al_n30) {
        const s = d.rl_ablation.standard_rigid_al_n30;
        if (s.fixed_B) rows.push(["标准铝槽 · 解析导纳 B", s.fixed_B]);
        if (s.passive_mlp_C_RL) rows.push(["标准铝槽 · 无源 MLP RL C", s.passive_mlp_C_RL]);
      }
      if (d.rl_ablation.harsh_ood_unknown_floor_n30) {
        const h = d.rl_ablation.harsh_ood_unknown_floor_n30;
        if (h.fixed_B) rows.push(["未知底面 ±4mm + 高摩擦 · B", h.fixed_B]);
        if (h.passive_mlp_C_RL) rows.push(["未知底面 ±4mm + 高摩擦 · C_RL", h.passive_mlp_C_RL]);
      }
      if (d.rl_ablation.wide_calib_error_n30) {
        const w = d.rl_ablation.wide_calib_error_n30;
        if (w.fixed_B) rows.push(["宽标定偏差 ±5.5mm/±2.5° · B", w.fixed_B]);
        if (w.passive_mlp_C_RL) rows.push(["宽标定偏差 ±5.5mm/±2.5° · C_RL", w.passive_mlp_C_RL]);
      }
      if (d.rl_ablation.real_hardware_lag_n30) {
        const l = d.rl_ablation.real_hardware_lag_n30;
        if (l.fixed_B) rows.push(["真机滞后 0.25s/32-100Hz · B", l.fixed_B]);
        if (l.passive_mlp_C_RL) rows.push(["真机滞后 0.25s/32-100Hz · C_RL", l.passive_mlp_C_RL]);
      }
      if (d.rl_ablation.rim_collision_and_roll_n30) {
        const r = d.rl_ablation.rim_collision_and_roll_n30;
        if (r.legacy_B_no_rim_old_rx) rows.push(["顶面撞沿+滚转 ±7mm/±1.5° · 旧 B", r.legacy_B_no_rim_old_rx]);
        if (r.fixed_B) rows.push(["顶面撞沿+滚转 ±7mm/±1.5° · 新 B", r.fixed_B]);
        if (r.passive_mlp_C_RL) rows.push(["顶面撞沿+滚转 ±7mm/±1.5° · C_RL_v6", r.passive_mlp_C_RL]);
      }
      if (d.rl_ablation.eccentric_y_binding_n30) {
        const ey = d.rl_ablation.eccentric_y_binding_n30;
        if (ey.legacy_B_frozen_Y_By3200) rows.push(["槽内偏Y挤阻 1.3-1.8mm · 旧 B(锁Y)", ey.legacy_B_frozen_Y_By3200]);
        if (ey.fixed_B) rows.push(["槽内偏Y挤阻 1.3-1.8mm · 新 B_v6", ey.fixed_B]);
        if (ey.passive_mlp_C_RL) rows.push(["槽内偏Y挤阻 1.3-1.8mm · C_RL_v6", ey.passive_mlp_C_RL]);
      }
      if (d.stress_rim_roll) {
        const sr = d.stress_rim_roll;
        if (sr.B_upgraded) rows.push(["极限压力 ±8mm/±2.5°+220ms · 新 B", sr.B_upgraded]);
        if (sr.C_RL_v4) rows.push(["极限压力 ±8mm/±2.5°+220ms · C_RL_v4", sr.C_RL_v4]);
        if (sr.C_RL_v5) rows.push(["极限压力 ±8mm/±2.5°+220ms · C_RL_v5", sr.C_RL_v5]);
        if (sr.C_RL) rows.push(["极限压力 ±8mm/±2.5°+220ms · C_RL_v6", sr.C_RL]);
      }
      if (!rows.length && d.rl_ablation.fixed_damping_baseline && d.rl_ablation.variable_damping_rl) {
        rows.push(["固定导纳阻尼基线 B", d.rl_ablation.fixed_damping_baseline]);
        rows.push(["无源变阻尼 RL 策略 C", d.rl_ablation.variable_damping_rl]);
      }
      $("#rlAblationBody").innerHTML = rows
        .map(
          ([lbl, s]) => `
        <tr>
          <td>${lbl}</td>
          <td class="mono">${s.success}/${s.n} (${(s.success_rate * 100).toFixed(1)}%)</td>
          <td class="mono">${s.mean_bottom_err_mm != null ? Number(s.mean_bottom_err_mm).toFixed(2) : "--"}</td>
          <td class="mono">${Number(s.mean_peak_fz_n).toFixed(1)}</td>
          <td class="mono">${s.mean_peak_my_nm != null ? Number(s.mean_peak_my_nm).toFixed(2) : "--"}</td>
          <td class="mono">${s.mean_time_s != null ? Number(s.mean_time_s).toFixed(2) : "--"}</td>
        </tr>`
        )
        .join("");
    }

    // Real Recorded Workpiece Poses Batch Suite
    if (d.recorded_poses && Array.isArray(d.recorded_poses.results)) {
      const rp = d.recorded_poses;
      $("#recPosesSummaryPill").textContent = `通过 ${rp.passed_count}/${rp.total} (${(rp.pass_rate * 100).toFixed(1)}%) · 平均终态倾角 ${rp.mean_final_tilt_deg}°`;
      $("#recPosesSummaryPill").className = "pill " + (rp.passed_count === rp.total ? "pill-ok" : "pill-warn");
      $("#recPosesBenchBody").innerHTML = rp.results
        .map(
          (r) => `
        <tr>
          <td class="mono nowrap">${r.id}</td>
          <td class="mono nowrap">${r.dyaw_deg >= 0 ? "+" : ""}${r.dyaw_deg}°, (${r.dx_mm},${r.dy_mm}) mm</td>
          <td class="mono nowrap">${r.nbv_pos_err_mm} mm / ${r.nbv_yaw_err_deg}°</td>
          <td class="mono">${r.pick_lifted_mm}</td>
          <td class="mono">${r.insert_depth_mm}</td>
          <td class="mono">${r.final_tilt_deg}</td>
          <td class="mono">${r.total_sim_cycle_s}</td>
          <td><span class="pill ${r.passed ? "pill-ok" : "pill-bad"}">${r.passed ? "PASS" : "FAIL"}</span></td>
        </tr>`
        )
        .join("");
    }
  }

  $("#btnRefreshVision").addEventListener("click", async () => {
    const ts = Date.now();
    if ($("#visionOverlayWorkpieceImg")) $("#visionOverlayWorkpieceImg").src = `/snapshot/vision/overlay/workpiece?t=${ts}`;
    if ($("#visionOverlaySlotImg")) $("#visionOverlaySlotImg").src = `/snapshot/vision/overlay/slot?t=${ts}`;
    await loadBenchmarks();
    setFeedback($("#visionFeedback"), "已刷新视觉测量摘要、6-DOF 青色轮廓图与实拍批量验收数据", false);
  });

  $("#btnRunPreview").addEventListener("click", async () => {
    const qDeg = $("#previewPresetSel").value.split(",").map(Number);
    const vmax = parseFloat($("#speedTierSel").value);
    $("#previewOutput").textContent = "正在 MuJoCo 中执行连续插值轨迹与全碰撞预演...";
    const r = await apiJson("/api/twin/preview", {
      method: "POST",
      body: JSON.stringify({ target_joints_deg: qDeg, max_speed_rad_s: vmax }),
    });
    if (r.ok) {
      const p = r.data.preview;
      const s = r.data.snapshot;
      const violCount = Array.isArray(p.real_limit_violations) ? p.real_limit_violations.length : Number(p.real_limit_violations || 0);
      const limOk = violCount === 0;
      $("#previewOutput").textContent = [
        `预演结论: ${p.screen_passed ? "通过 (PASS)" : "拒绝 (REJECT)"}`,
        `规划耗时: ${p.duration_s} s | 最大关节角速度: ${p.max_joint_speed_rad_s} rad/s`,
        `真机关节限位: ${limOk ? "满足" : `超限 (${violCount})`} | 腕部翻转: ${p.wrist_flip_detected ? "触发翻转" : "无翻转"}`,
        `碰撞检测步数: ${p.collision_steps} | 末端 TCP: [${s.tcp_xyz_m.join(", ")}] m`,
      ].join("\n");
    } else {
      $("#previewOutput").textContent = `预演失败: ${r.data.error || r.status}`;
    }
  });

  /* ==================== HiDPI / 4K Canvas Renderers ==================== */
  function cssVar(name) {
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  }

  function prepHiDpiCanvas(c, defaultCssH) {
    // Fix 4K HiDPI runaway growth: NEVER feed back c.height*dpr into CSS height; lock CSS height explicitly!
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    const rect = c.getBoundingClientRect();
    const cssW = Math.max(120, Math.round(rect.width || c.clientWidth || 160));
    const cssH = Math.max(30, Math.round(defaultCssH || 135));
    if (c.style.height !== `${cssH}px`) {
      c.style.height = `${cssH}px`;
    }
    const needW = Math.round(cssW * dpr);
    const needH = Math.round(cssH * dpr);
    if (c.width !== needW || c.height !== needH) {
      c.width = needW;
      c.height = needH;
    }
    const ctx = c.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, cssW, cssH);
    return { ctx, w: cssW, h: cssH };
  }

  function drawEffortMini(idx, series, limitNm) {
    const c = $(`#effCanvas${idx}`);
    if (!c) return;
    const { ctx, w, h } = prepHiDpiCanvas(c, 34);

    // 70% yellow warning & 100% red trip dashed lines
    const y70 = h * (1 - 0.7);
    const y100 = 2;
    ctx.setLineDash([3, 3]);
    ctx.strokeStyle = cssVar("--warn");
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, y70);
    ctx.lineTo(w, y70);
    ctx.stroke();

    ctx.strokeStyle = cssVar("--danger");
    ctx.beginPath();
    ctx.moveTo(0, y100);
    ctx.lineTo(w, y100);
    ctx.stroke();
    ctx.setLineDash([]);

    if (!series || series.length < 2) return;
    const nowSec = series[series.length - 1].t;
    const winSec = state.plotWindowSec || 60;
    const vis = sliceTimeSeries(series, nowSec, winSec);
    if (vis.length < 2) return;
    const tStart = nowSec - winSec;
    const last = vis[vis.length - 1].v;
    const ratio = Math.abs(last) / limitNm;
    ctx.strokeStyle = ratio >= 0.9 ? cssVar("--danger") : ratio >= 0.7 ? cssVar("--warn") : (JOINT_META[idx].focus ? "#fbbf24" : cssVar("--accent"));
    ctx.lineWidth = 1.6;
    const stride = Math.max(1, Math.floor(vis.length / Math.max(80, Math.round(w))));
    ctx.beginPath();
    for (let k = 0; k < vis.length; k += stride) {
      const pt = vis[k];
      const x = Math.max(0, Math.min(w, ((pt.t - tStart) / winSec) * w));
      const y = h - Math.min(1.0, Math.abs(pt.v) / limitNm) * (h - 4) - 2;
      if (k === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    const lastPt = vis[vis.length - 1];
    ctx.lineTo(w, h - Math.min(1.0, Math.abs(lastPt.v) / limitNm) * (h - 4) - 2);
    ctx.stroke();
  }

  function niceAxisMax(rawMax, steps) {
    for (const s of steps) {
      if (rawMax <= s) return s;
    }
    return Math.ceil(rawMax / 50) * 50;
  }

  function redrawFtOscilloscopes(onlineOverride = null) {
    const isRos = state.source === "ros2";
    const t = state.lastTelemetry || {};
    const fg = t.four_gate || {};
    const ftOnline = onlineOverride !== null ? onlineOverride : (!isRos || Boolean(fg.ft_connected));
    const src = ftOnline ? state.ftHist : [];
    const fl = t.ft_limits || {};
    // Distinguish net contact wrench (tared or baseline-subtracted) vs raw wrench (includes 58-155 N gravity!)
    const netContact = Boolean(t.ft_baseline_on || t.ft_tared);
    const cvdColors = ["#38bdf8", "#fde047", "#e879f9"];
    const cvdDashes = [[], [9, 4], [3, 3]];
    const cvdMarks = ["━", "╍", "┄"];
    drawOscilloscope("#canvasForce", src, [0, 1, 2], cvdColors, 25, {
      unit: "N",
      decimals: 1,
      steps: [20, 30, 50, 80, 100, 150, 200],
      warnLimit: netContact ? Number(fl.contact_warn_f_n || 25) : null,
      warnLabel: netContact ? `位控预警 ±${Number(fl.contact_warn_f_n || 25).toFixed(0)}N` : "",
      hardLimit: netContact ? Number(fl.contact_hard_f_n || 55) : null,
      hardLabel: netContact ? `导纳硬停 ±${Number(fl.contact_hard_f_n || 55).toFixed(0)}N` : "",
      modeNotice: netContact ? "" : "原始力(含自重) · 归零/开基线显接触限值",
      dashes: cvdDashes,
      marks: cvdMarks,
      legendIds: ["#legFx", "#legFy", "#legFz"],
      labels: ["Fx", "Fy", "Fz"],
    });
    drawOscilloscope("#canvasTorque", src, [3, 4, 5], cvdColors, 5, {
      unit: "N·m",
      decimals: 2,
      steps: [3, 5, 10, 15, 20],
      warnLimit: netContact ? Number(fl.contact_warn_m_nm || 3.5) : Number(fl.raw_warn_m_nm || 16.0),
      warnLabel: netContact
        ? `软卸力 ±${Number(fl.contact_warn_m_nm || 3.5).toFixed(1)}`
        : `软卸力 ±${Number(fl.raw_warn_m_nm || 16.0).toFixed(0)}`,
      hardLimit: netContact ? Number(fl.contact_hard_m_nm || 13.5) : Number(fl.raw_hard_m_nm || 17.5),
      hardLabel: netContact
        ? `ΔM硬停 ±${Number(fl.contact_hard_m_nm || 13.5).toFixed(1)}`
        : `硬停 ±${Number(fl.raw_hard_m_nm || 17.5).toFixed(1)}`,
      dashes: cvdDashes,
      marks: cvdMarks,
      legendIds: ["#legMx", "#legMy", "#legMz"],
      labels: ["Mx", "My", "Mz"],
    });
  }

  function drawOscilloscope(canvasId, hist, idxs, colors, maxScale, opts = {}) {
    const c = $(canvasId);
    if (!c) return;
    const isWide4k = window.innerWidth >= 1800;
    const targetH = canvasId === "#canvasForce" ? (isWide4k ? 205 : 185) : (isWide4k ? 185 : 165);
    const { ctx, w, h } = prepHiDpiCanvas(c, targetH);
    const unit = opts.unit || "";
    const decimals = opts.decimals != null ? opts.decimals : 1;
    const steps = opts.steps || [5, 10, 20, 30, 50, 80, 100, 150, 200];
    const warnLimit = opts.warnLimit || null;
    const hardLimit = opts.hardLimit || null;
    const winSec = state.plotWindowSec || 60;
    const nowSec = hist.length ? hist[hist.length - 1].t : Date.now() / 1000;
    const vis = hist.length ? sliceTimeSeries(hist, nowSec, winSec) : [];
    const tStart = nowSec - winSec;

    let peak = maxScale;
    vis.forEach((pt) => idxs.forEach((i) => { peak = Math.max(peak, Math.abs(pt.w[i]) * 1.18); }));
    const dynMax = niceAxisMax(peak, steps);

    const padL = 48;
    const padR = 30;
    const padT = 10;
    const padB = 18;
    const pw = Math.max(40, w - padL - padR);
    const ph = Math.max(30, h - padT - padB);
    const midY = padT + ph * 0.5;
    const toY = (val) => midY - Math.max(-1, Math.min(1, val / dynMax)) * (ph * 0.46);

    const txtCol = cssVar("--text-muted") || "#94a3b8";
    const gridCol = cssVar("--grid-line") || "rgba(148,163,184,0.16)";
    ctx.font = '10px "JetBrains Mono", "Fira Code", monospace';
    ctx.textBaseline = "middle";

    // Horizontal grid lines & numeric Y-axis ticks (+Max, +Half, 0, -Half, -Max)
    const tickFracs = [1.0, 0.5, 0.0, -0.5, -1.0];
    tickFracs.forEach((frac) => {
      const val = frac * dynMax;
      const y = toY(val);
      ctx.strokeStyle = frac === 0 ? "rgba(148,163,184,0.38)" : gridCol;
      ctx.lineWidth = frac === 0 ? 1.1 : 0.8;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + pw, y);
      ctx.stroke();

      ctx.fillStyle = txtCol;
      ctx.textAlign = "right";
      const lbl = Math.abs(val) < 1e-6 ? "0" : (val > 0 ? `+${val.toFixed(decimals === 0 ? 0 : (dynMax >= 20 ? 0 : 1))}` : val.toFixed(decimals === 0 ? 0 : (dynMax >= 20 ? 0 : 1)));
      ctx.fillText(lbl, padL - 5, y);
    });

    // Vertical time-axis dividers & non-overlapping time-window labels (adaptive density for narrow panes)
    ctx.textBaseline = "top";
    const xTicks =
      pw < 230
        ? [
            [0.0, fmtTimeTick(winSec)],
            [0.5, fmtTimeTick(winSec * 0.5)],
            [1.0, "0s"],
          ]
        : [
            [0.0, fmtTimeTick(winSec)],
            [0.25, fmtTimeTick(winSec * 0.75)],
            [0.5, fmtTimeTick(winSec * 0.5)],
            [0.75, fmtTimeTick(winSec * 0.25)],
            [1.0, "0s"],
          ];
    xTicks.forEach(([f, lbl]) => {
      const x = padL + f * pw;
      if (f > 0 && f < 1) {
        ctx.strokeStyle = gridCol;
        ctx.lineWidth = 0.7;
        ctx.beginPath();
        ctx.moveTo(x, padT);
        ctx.lineTo(x, padT + ph);
        ctx.stroke();
      }
      ctx.fillStyle = txtCol;
      ctx.textAlign = f === 0 ? "left" : f === 1 ? "right" : "center";
      ctx.fillText(lbl, x, padT + ph + 4);
    });

    // Safety / warning reference dashed lines with automatic anti-overlap label placement
    const showWarn = Boolean(warnLimit && warnLimit <= dynMax * 0.99);
    const showHard = Boolean(hardLimit && hardLimit <= dynMax * 0.99);
    const labelsClose = showWarn && showHard && Math.abs(toY(hardLimit) - toY(warnLimit)) < 16;
    const drawGuide = (lim, col, tag, alignLeft = false) => {
      if (!lim || lim > dynMax * 0.99) return;
      ctx.save();
      ctx.setLineDash([4, 3]);
      ctx.strokeStyle = col;
      ctx.lineWidth = 1.0;
      [lim, -lim].forEach((v) => {
        const y = toY(v);
        ctx.beginPath();
        ctx.moveTo(padL, y);
        ctx.lineTo(padL + pw, y);
        ctx.stroke();
      });
      ctx.setLineDash([]);
      ctx.fillStyle = col;
      ctx.textAlign = alignLeft ? "left" : "right";
      ctx.textBaseline = "bottom";
      const lblY = Math.max(padT + 11, toY(lim) - 2);
      ctx.fillText(tag, alignLeft ? padL + 4 : padL + pw - 2, lblY);
      ctx.restore();
    };
    drawGuide(warnLimit, "rgba(245,158,11,0.72)", opts.warnLabel || `±${warnLimit}${unit}`, labelsClose);
    drawGuide(hardLimit, "rgba(239,68,68,0.82)", opts.hardLabel || `硬停±${hardLimit}${unit}`, false);
    if (opts.modeNotice) {
      ctx.save();
      ctx.fillStyle = txtCol;
      ctx.textAlign = "right";
      ctx.textBaseline = "top";
      ctx.fillText(opts.modeNotice, padL + pw - 3, padT + 2);
      ctx.restore();
    }

    // Plot border left/bottom axis lines
    ctx.strokeStyle = "rgba(148,163,184,0.32)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(padL, padT);
    ctx.lineTo(padL, padT + ph);
    ctx.lineTo(padL + pw, padT + ph);
    ctx.stroke();

    // Update live legend values with line-style glyph
    const lastPt = vis.length ? vis[vis.length - 1] : null;
    const marks = Array.isArray(opts.marks) ? opts.marks : ["━", "╍", "┄"];
    if (Array.isArray(opts.legendIds) && Array.isArray(opts.labels)) {
      idxs.forEach((ch, ci) => {
        const el = $(opts.legendIds[ci]);
        if (!el) return;
        const mk = marks[ci] || "";
        if (lastPt) {
          const v = Number(lastPt.w[ch] || 0);
          const sign = v >= 0 ? "+" : "";
          el.textContent = `${mk} ${opts.labels[ci]} ${sign}${v.toFixed(decimals)}${unit ? " " + unit : ""}`;
        } else {
          el.textContent = `${mk} ${opts.labels[ci]} --`;
        }
      });
    }

    if (vis.length < 2) return;

    // Draw CVD-safe curves (high-contrast color + distinct dash style) + live right-edge dot & channel tag
    const dashes = Array.isArray(opts.dashes) ? opts.dashes : [[], [9, 4], [3, 3]];
    const stride = Math.max(1, Math.floor(vis.length / Math.max(160, Math.round(pw))));
    const endTags = [];
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, pw, ph);
    ctx.clip();
    idxs.forEach((ch, ci) => {
      ctx.strokeStyle = colors[ci];
      ctx.lineWidth = 2.2;
      ctx.setLineDash(dashes[ci] || []);
      ctx.beginPath();
      for (let k = 0; k < vis.length; k += stride) {
        const pt = vis[k];
        const x = padL + ((pt.t - tStart) / winSec) * pw;
        const y = toY(pt.w[ch]);
        if (k === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      const fin = vis[vis.length - 1];
      const lastX = padL + pw;
      const lastY = toY(fin.w[ch]);
      ctx.lineTo(lastX, lastY);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = colors[ci];
      ctx.beginPath();
      ctx.arc(lastX, lastY, 3.2, 0, Math.PI * 2);
      ctx.fill();
      if (Array.isArray(opts.labels) && opts.labels[ci]) {
        endTags.push({ y: lastY, col: colors[ci], lbl: opts.labels[ci] });
      }
    });
    ctx.restore();

    // Draw non-overlapping inline channel tags (Fx/Fy/Fz, Mx/My/Mz) in the right margin
    endTags.sort((a, b) => a.y - b.y);
    for (let i = 1; i < endTags.length; i++) {
      if (endTags[i].y - endTags[i - 1].y < 11) {
        endTags[i].y = Math.min(padT + ph - 4, endTags[i - 1].y + 11);
      }
    }
    ctx.font = 'bold 10px "JetBrains Mono", "Fira Code", monospace';
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    endTags.forEach((tg) => {
      ctx.fillStyle = tg.col;
      ctx.fillText(tg.lbl, padL + pw + 4, tg.y);
    });
  }

  function drawGripperPlot(hist) {
    const c = $("#canvasGripper");
    if (!c) return;
    const isWide4k = window.innerWidth >= 1800;
    const { ctx, w, h } = prepHiDpiCanvas(c, isWide4k ? 120 : 110);
    const padL = 48;
    const padR = 30;
    const padT = 10;
    const padB = 18;
    const pw = Math.max(40, w - padL - padR);
    const ph = Math.max(30, h - padT - padB);
    const winSec = state.plotWindowSec || 60;
    const toY = (mm) => {
      const norm = Math.max(0, Math.min(1, (mm - 240.0) / 60.0));
      return padT + ph - norm * ph;
    };

    const txtCol = cssVar("--text-muted") || "#94a3b8";
    const gridCol = cssVar("--grid-line") || "rgba(148,163,184,0.16)";
    ctx.font = '10px "JetBrains Mono", "Fira Code", monospace';
    ctx.textBaseline = "middle";

    // Fixed Y-axis numeric ticks: 300, 280, 260, 240 mm
    [300, 280, 260, 240].forEach((mm) => {
      const y = toY(mm);
      ctx.strokeStyle = gridCol;
      ctx.lineWidth = 0.8;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + pw, y);
      ctx.stroke();
      ctx.fillStyle = txtCol;
      ctx.textAlign = "right";
      ctx.fillText(`${mm}mm`, padL - 5, y);
    });

    // Bottom time-window labels matching global selector
    ctx.textBaseline = "top";
    [
      [0.0, fmtTimeTick(winSec)],
      [0.5, fmtTimeTick(winSec * 0.5)],
      [1.0, "0s"],
    ].forEach(([f, lbl]) => {
      const x = padL + f * pw;
      if (f > 0 && f < 1) {
        ctx.strokeStyle = gridCol;
        ctx.lineWidth = 0.7;
        ctx.beginPath();
        ctx.moveTo(x, padT);
        ctx.lineTo(x, padT + ph);
        ctx.stroke();
      }
      ctx.fillStyle = txtCol;
      ctx.textAlign = f === 0 ? "left" : f === 1 ? "right" : "center";
      ctx.fillText(lbl, x, padT + ph + 4);
    });

    // Axis border
    ctx.strokeStyle = "rgba(148,163,184,0.32)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(padL, padT);
    ctx.lineTo(padL, padT + ph);
    ctx.lineTo(padL + pw, padT + ph);
    ctx.stroke();

    // 244 mm handle inner cavity dashed line
    const yCav = toY(244.0);
    ctx.save();
    ctx.setLineDash([4, 3]);
    ctx.strokeStyle = "rgba(148,163,184,0.65)";
    ctx.lineWidth = 1.0;
    ctx.beginPath();
    ctx.moveTo(padL, yCav);
    ctx.lineTo(padL + pw, yCav);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = "#94a3b8";
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText("内径 244", padL + 4, yCav - 2);
    ctx.restore();

    // Target span dashed line (amber)
    const tgtMm = Math.max(240, Math.min(300, parseFloat($("#gripTargetInput")?.value || "292.0")));
    const yTgt = toY(tgtMm);
    ctx.save();
    ctx.setLineDash([5, 3]);
    ctx.strokeStyle = "rgba(245,158,11,0.85)";
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(padL, yTgt);
    ctx.lineTo(padL + pw, yTgt);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = "#f59e0b";
    ctx.textAlign = "right";
    ctx.textBaseline = tgtMm > 290 ? "top" : "bottom";
    ctx.fillText(`目标 ${tgtMm.toFixed(1)}`, padL + pw - 3, tgtMm > 290 ? yTgt + 2 : yTgt - 2);
    ctx.restore();

    if ($("#legGripCur")) $("#legGripCur").textContent = `实测 ${state.gripperSpanMm.toFixed(1)} mm`;
    if ($("#legGripTgt")) $("#legGripTgt").textContent = `目标 ${tgtMm.toFixed(1)} mm`;

    if (!hist || hist.length < 2) return;
    const nowSec = hist[hist.length - 1].t;
    const vis = sliceTimeSeries(hist, nowSec, winSec);
    if (vis.length < 2) return;
    const tStart = nowSec - winSec;
    const stride = Math.max(1, Math.floor(vis.length / Math.max(120, Math.round(pw))));

    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, pw, ph);
    ctx.clip();
    ctx.strokeStyle = cssVar("--accent") || "#38bdf8";
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    let lastX = padL + pw;
    let lastY = toY(state.gripperSpanMm);
    for (let k = 0; k < vis.length; k += stride) {
      const pt = vis[k];
      const x = padL + ((pt.t - tStart) / winSec) * pw;
      const y = toY(pt.span);
      if (k === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    const fin = vis[vis.length - 1];
    lastX = padL + pw;
    lastY = toY(fin.span);
    ctx.lineTo(lastX, lastY);
    ctx.stroke();
    ctx.fillStyle = cssVar("--accent") || "#38bdf8";
    ctx.beginPath();
    ctx.arc(lastX, lastY, 3.0, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
  }
  if ($("#gripTargetInput")) {
    $("#gripTargetInput").addEventListener("input", () => drawGripperPlot(state.gripperHist));
  }

  /* ==================== Live Telemetry Update ==================== */
  function setLed(id, ok, warn = false) {
    const el = $(id);
    if (!el) return;
    el.className = "gate-led " + (ok ? (warn ? "warn" : "ok") : "bad");
  }

  function setLamp(id, valText, level) {
    const el = $(id);
    if (!el) return;
    el.className = "lamp-item " + level;
    el.querySelector(".lamp-val").textContent = valText;
  }

  function applyTelemetry(t) {
    const modeChanged = state.source !== t.source;
    state.lastTelemetry = t;
    state.source = t.source || "sim";
    state.carrying = !!t.carrying_workpiece;
    state.gripperSpanMm = Number(t.gripper_span_mm || 240);
    state.ftBaselineOn = !!t.ft_baseline_on;
    state.ftRecording = !!t.ft_recording;
    if ($("#btnFtBaseline")) $("#btnFtBaseline").textContent = `基线: ${state.ftBaselineOn ? "开" : "关"}`;
    if ($("#btnFtRecord")) $("#btnFtRecord").textContent = state.ftRecording ? "停止录制" : "录制";

    if (modeChanged) {
      state.world = state.source === "ros2" ? "real" : "sim";
      $$("#modeSwitch .seg-btn").forEach((b) => b.classList.toggle("active", b.dataset.source === state.source));
      applyModeVisibility();
      refreshVisibleCameras(true);
    }
    updateRunButtonLabel();

    // Auto-update feedback bar whenever a background real-mode command finishes (never stuck on stale green!)
    const pSeq = Number(t.proc_seq || 0);
    if (pSeq > state.lastProcSeq) {
      state.lastProcSeq = pSeq;
      if (t.proc_last_exit === 0) {
        setFeedback($("#missionFeedback"), `完成：${t.proc_last_label || "任务"}`, false);
      } else if (t.proc_last_exit != null) {
        const errTail = t.proc_last_err ? ` — ${t.proc_last_err}` : "";
        setFeedback($("#missionFeedback"), `失败 (exit=${t.proc_last_exit})${errTail}`, true);
      }
    }

    // Highlight active MuJoCo sim stage (and mark completed earlier stages) in left checklist
    if (state.source === "sim") {
      const phLow = String(t.mission_phase || "").toLowerCase();
      let activeSimKey = "";
      if (phLow === "done" || phLow === "idle" || phLow === "stopped") {
        activeSimKey = "";
      } else if (state.scope === "unload") {
        if (phLow.startsWith("d1_") || phLow.startsWith("d2")) activeSimKey = "grasp";
        else if (phLow.startsWith("d3b") || phLow.startsWith("d3c")) activeSimKey = "grip";
        else if (phLow.startsWith("d3e") || phLow.startsWith("d4") || phLow.startsWith("d5") || phLow.startsWith("d6a")) activeSimKey = "insert";
        else if (phLow.startsWith("d6b")) activeSimKey = "transit";
        else if (phLow.startsWith("d7") || phLow.startsWith("d8") || phLow.startsWith("d9") || phLow.includes("unload")) activeSimKey = "unload";
      } else if (state.scope === "full" && /^d\d/.test(phLow)) {
        activeSimKey = "unload";
      } else {
        if (phLow.includes("nbv") || phLow.includes("observe") || phLow.includes("measure") || phLow.includes("coarse")) activeSimKey = "nbv";
        else if (phLow.includes("pre_grasp") || phLow.includes("grasp")) activeSimKey = "grasp";
        else if (phLow.includes("grip")) activeSimKey = state.scope === "full" ? "grasp" : "grip";
        else if (phLow.includes("lift") || phLow.includes("transit") || phLow.includes("staging") || phLow.includes("pre_insert")) activeSimKey = "transit";
        else if (phLow.includes("insert") || phLow.includes("straighten") || phLow.includes("slide") || phLow.includes("bottom") || phLow.includes("entry")) activeSimKey = "insert";
        else if (phLow.includes("release") || phLow.includes("withdraw") || phLow.includes("standby") || phLow.includes("baseline") || phLow.includes("unload")) activeSimKey = "unload";
      }
      const rows = $$("#simStageList .sim-stage-row");
      const activeIdx = activeSimKey ? rows.findIndex((r) => r.dataset.simStage === activeSimKey) : -1;
      rows.forEach((row, idx) => {
        row.classList.toggle("active", idx === activeIdx);
        row.classList.toggle("done", phLow === "done" || (activeIdx > 0 && idx < activeIdx));
      });
    }
    const dwBanner = $("#dirtyWorktreeBanner");
    if (dwBanner) {
      const dirtyList = Array.isArray(t.dirty_safety_files) ? t.dirty_safety_files : [];
      dwBanner.classList.toggle("hidden", state.source !== "ros2" || dirtyList.length === 0);
      if (dirtyList.length > 0) {
        dwBanner.textContent = `真机提醒：${dirtyList.length} 处核心安全/控制文件存在未提交改动，建议离线回归提交后再跑真机`;
      }
    }

    // Top bar LEDs & explicit Sim vs Real ROS 2 labels
    const isRos = state.source === "ros2";
    const fg = t.four_gate || {};
    $("#txtSafety").textContent = isRos ? (fg.safety_normal ? `安全 S=${fg.safety_mode ?? 1}` : "安全 离线") : (fg.safety_normal ? "仿真安全" : "仿真急停");
    $("#txtRobot").textContent = isRos ? (fg.robot_running ? `运行 R=${fg.robot_mode ?? 7}` : "运行 离线") : (fg.robot_running ? "仿真运行" : "仿真停止");
    $("#txtCtrl").textContent = isRos ? (fg.arm_controller ? "ARM_CTRL" : "控制器 离线") : "仿真控制";
    $("#txtFt").textContent = isRos ? (fg.ft_connected ? "KWR75 在线" : "KWR75 离线") : "仿真六维力";
    setLed("#ledSafety", fg.safety_normal);
    setLed("#ledRobot", fg.robot_running);
    setLed("#ledCtrl", fg.arm_controller);
    setLed("#ledFt", fg.ft_connected);

    const dc = Number(t.drive_channels || 0);
    $("#driveChanBadge").textContent = `驱动 ${dc}/3`;
    $("#driveChanBadge").className = "pill " + (dc >= 3 ? "pill-ok" : dc > 0 ? "pill-warn" : "");

    const em = t.env_model || {};
    const envEl = $("#envModelBadge");
    if (em.present) {
      const pts = Number(em.points || 0);
      const ptsCompact = pts >= 1000 ? `${(pts / 1000).toFixed(1)}k` : `${pts}点`;
      const ageNum = Number(em.age_h);
      const ageCompact = Number.isFinite(ageNum) ? (ageNum >= 10 ? `${Math.round(ageNum)}h` : `${ageNum.toFixed(1)}h`) : "--h";
      envEl.textContent = `环境 ${ptsCompact}/${ageCompact}`;
      envEl.title = `环境模型 ${pts} 点 · 更新于 ${em.age_h ?? "--"} h 前`;
    } else {
      envEl.textContent = "环境 缺失";
      envEl.title = "环境模型点云缺失";
    }
    envEl.className = "pill " + (em.fresh_ok ? "pill-ok" : em.present ? "pill-warn" : "");

    $("#loadBadge").textContent = state.carrying ? "带件" : "空载";
    $("#loadBadge").className = "pill " + (state.carrying ? "pill-warn" : "pill-ok");

    // Left rail mini readouts
    $("#railTcpZ").textContent = `${Number(t.tcp_xyz_m[2]).toFixed(3)} m`;
    $("#railSumTau").textContent = `${Number(t.sum_tau_nm).toFixed(1)} N·m`;
    $("#railForceNorm").textContent = `${Number(t.force_norm_n).toFixed(1)} N`;
    $("#railGripper").textContent = `${state.gripperSpanMm.toFixed(1)} mm`;

    // Mission header, demo & 3D plan replay status
    const pr = t.plan_replay || {};
    const prRunning = !!pr.running;
    $("#missionPhasePill").textContent = t.estop_active
      ? "急停 STOPPED"
      : prRunning
        ? (pr.phase === "DONE_AUTO_RETURN" ? "3D 预演播完 · 即将切回实时" : `3D 预演 · ${pr.phase} (${Number(pr.progress_pct || 0).toFixed(0)}%)`)
        : t.demo_paused
          ? `已暂停 · ${t.mission_phase}`
          : t.demo_running
            ? `演示中 · ${t.mission_phase}`
            : t.mission_phase;
    $("#missionPhasePill").className =
      "pill " +
      (t.estop_active
        ? "pill-bad"
        : t.demo_paused
          ? "pill-warn"
          : t.demo_running || prRunning
            ? "pill-ok"
            : "pill-info");
    if ($("#btnStopPlanReplay")) $("#btnStopPlanReplay").classList.toggle("hidden", !prRunning);
    if ($("#btnReplayPlan")) $("#btnReplayPlan").disabled = !t.plan_available;
    const ovAlert = t.overhead_alert || {};
    const tintBadge = $("#overheadTintBadge");
    if (tintBadge) {
      const showTint = state.source === "ros2" && Boolean(ovAlert.bg_tinted);
      tintBadge.classList.toggle("hidden", !showTint);
    }
    const chkCorr = $("#chkCorridorObstacle");
    if (chkCorr && typeof t.corridor_obstacle_enabled === "boolean" && document.activeElement !== chkCorr) {
      chkCorr.checked = t.corridor_obstacle_enabled;
    }
    updatePhaseBudget();
    if (pr.summary && (prRunning || !t.demo_last_result)) {
      $("#demoSummaryLine").textContent = pr.summary;
    }
    if (t.proc_running) {
      $("#procRunningPill").classList.remove("hidden");
      $("#procRunningPill").textContent = `运行中: ${t.proc_label}`;
      $("#procRunningPill").className = "pill pill-warn";
      $("#btnEstop").classList.add("active-pulse");
    } else {
      $("#procRunningPill").classList.add("hidden");
      $("#btnEstop").classList.remove("active-pulse");
    }

    $("#btnToggleObstacle").textContent = t.obstacle_visible ? "移除障碍" : "注入障碍";
    updateViewportHud();

    if (state.source === "ros2") {
      if (pr.summary) {
        $("#demoSummaryLine").textContent = pr.summary;
      } else {
        $("#demoSummaryLine").textContent = "就绪 · 真机 ROS 2 模式：可点【纯离线 3D 预演（不动真机）】或【① 动臂拍照并预演（仅拍照）】。";
      }
    } else if (t.demo_last_result) {
      const dr = t.demo_last_result;
      if (dr.passed && dr.scope === "unload" && dr.unload) {
        $("#demoSummaryLine").textContent = `最近取出演示通过：耗时 ${dr.unload.unload_time_s} s | 放回台面偏差 ${dr.unload.place_xy_err_mm} mm | 竖直度 ${dr.unload.place_upright_deg}°`;
      } else if (dr.passed && dr.scope === "full" && dr.unload) {
        $("#demoSummaryLine").textContent = `最近全流程通过：总周期 ${dr.total_sim_cycle_s} s | 插深 ${dr.insert_depth_mm} mm | 倾角 ${dr.final_tilt_deg}° | 取出放回 ${dr.unload.place_xy_err_mm} mm`;
      } else if (dr.passed && dr.nbv) {
        const cm = dr.controller_mode === "C_RL" ? "RL C" : "导纳 B";
        const mg = dr.motor_guard_min_clearance_mm != null ? ` | 保护座间隙 ${dr.motor_guard_min_clearance_mm} mm` : "";
        $("#demoSummaryLine").textContent = `最近装入通过 (${cm})：周期 ${dr.total_sim_cycle_s} s | NBV ${dr.nbv.pos_err_mm} mm / ${dr.nbv.yaw_err_deg}° | 落深 ${dr.insert_depth_mm} mm | 倾角 ${dr.final_tilt_deg}° | 峰值 Fz ${dr.insert_peak_fz_n} N${mg}`;
      } else {
        $("#demoSummaryLine").textContent = `最近仿真已中止: ${dr.reason || dr.insert_state}`;
      }
    } else {
      $("#demoSummaryLine").textContent = "就绪 · 当前为 MuJoCo 实时物理仿真，点击左侧主按钮直接运行闭环演示。";
    }

    // Console tail + recent events
    const lines = [];
    (t.events || []).slice(-6).forEach((e) => lines.push(`[${e.ts}][${e.level}] ${e.msg}`));
    if ((t.console_tail || []).length) {
      lines.push("--- 命令输出 ---");
      lines.push(...t.console_tail.slice(-30));
    }
    const con = $("#consoleOutput");
    const nextText = lines.join("\n");
    if (con.textContent !== nextText) {
      const atBottom = con.scrollHeight - con.scrollTop - con.clientHeight < 30;
      con.textContent = nextText;
      if (atBottom) con.scrollTop = con.scrollHeight;
    }

    // 6-Axis Individual Joint Torque Mini-Charts + Payload-Aware Sum|Delta tau| Pre-E-Stop Bar
    const sumTau = Number(t.sum_tau_nm || 0);
    const sumLim = Number(t.sum_tau_limit_nm || 25);
    const pMass = Number(t.payload_mass_kg || (state.carrying ? 16.259 : 6.409));
    const sumPct = Math.min(100, (sumTau / sumLim) * 100);
    $("#sumTauLabel").textContent = `Σ|Δτ| 扰动力矩 · ${state.carrying ? "带件" : "空载"} ${pMass.toFixed(2)} kg`;
    $("#sumTauReadout").textContent = `${sumTau.toFixed(1)} / ${sumLim.toFixed(0)} N·m (${sumPct.toFixed(0)}%)`;
    const fill = $("#sumTauFill");
    fill.style.width = `${sumPct.toFixed(1)}%`;
    fill.className = "bar-fill " + (sumPct >= 90 ? "bad" : sumPct >= 70 ? "warn" : "ok");

    // Home Tab Compact KWR75 6D FT Key Indicators + Full-Screen HUD (strict offline grey-out in ROS 2 mode!)
    const ftOnline = !isRos || Boolean(fg.ft_connected);
    const wHome = t.wrench_n_nm || [0, 0, 0, 0, 0, 0];
    if (ftOnline) {
      $("#homeFtFx strong").textContent = Number(wHome[0]).toFixed(1);
      $("#homeFtFy strong").textContent = Number(wHome[1]).toFixed(1);
      $("#homeFtFz strong").textContent = Number(wHome[2]).toFixed(1);
      $("#homeFtMy strong").textContent = Number(wHome[4]).toFixed(2);
      $("#homeFtFnorm strong").textContent = Number(t.force_norm_n || 0).toFixed(1);
      $("#homeFtMnorm strong").textContent = Number(t.torque_norm_nm || 0).toFixed(2);
      $("#homeFtFx").className = "ft-mini";
      $("#homeFtFy").className = "ft-mini";
      $("#homeFtFz").className = "ft-mini " + (Math.abs(wHome[2]) > 40 ? "bad" : Math.abs(wHome[2]) > 25 ? "warn" : "");
      $("#homeFtMy").className = "ft-mini " + (Math.abs(wHome[4]) > 8 ? "bad" : Math.abs(wHome[4]) > 4 ? "warn" : "");
      $("#homeFtFnorm").className = "ft-mini";
      $("#homeFtMnorm").className = "ft-mini";
      $("#homeFtTarePill").textContent = t.ft_tared ? "已归零" : "未归零";
      $("#homeFtTarePill").className = "pill " + (t.ft_tared ? "pill-ok" : "pill-warn");
    } else {
      ["#homeFtFx", "#homeFtFy", "#homeFtFz", "#homeFtMy", "#homeFtFnorm", "#homeFtMnorm"].forEach((sel) => {
        const el = $(sel);
        if (el) {
          el.className = "ft-mini offline";
          const stEl = el.querySelector("strong");
          if (stEl) stEl.textContent = "--";
        }
      });
      $("#homeFtTarePill").textContent = "传感器离线";
      $("#homeFtTarePill").className = "pill pill-bad";
    }
    if ($("#railForceNorm")) {
      $("#railForceNorm").textContent = ftOnline ? `${Number(t.force_norm_n || 0).toFixed(1)} N` : "--";
    }
    if ($("#fsHudBottom")) {
      const ftHud = ftOnline ? `Fz=${Number(wHome[2]).toFixed(1)} N · My=${Number(wHome[4]).toFixed(2)} N·m` : "FT 离线";
      $("#fsHudBottom").textContent = `阶段 ${t.mission_phase} · ${state.carrying ? "带件" : "空载"} ${pMass.toFixed(2)} kg · Σ|Δτ|=${sumTau.toFixed(1)}/${sumLim.toFixed(0)} N·m · ${ftHud} · 夹爪=${state.gripperSpanMm.toFixed(1)} mm`;
    }

    const nowSec = Number(t.ts || Date.now() / 1000);
    const pruneBefore = nowSec - MAX_HIST_SEC;
    const effs = t.joint_efforts_nm || [0, 0, 0, 0, 0, 0];
    const effPcts = t.joint_effort_pcts || [0, 0, 0, 0, 0, 0];
    for (let i = 0; i < 6; i++) {
      state.effortHist[i].push({ t: nowSec, v: Number(effs[i] || 0) });
      while (state.effortHist[i].length > 10 && state.effortHist[i][0].t < pruneBefore) {
        state.effortHist[i].shift();
      }
      $(`#effVal${i}`).textContent = `${Number(effs[i]).toFixed(1)} Nm (${Math.round(effPcts[i])}%)`;
      drawEffortMini(i, state.effortHist[i], JOINT_META[i].limitNm);
    }

    // Joint Angle Limit Bars + Coords
    const lims = t.joint_limits_deg || {};
    (t.joints_deg || []).forEach((deg, i) => {
      const pair = lims[JOINT_META[i].key] || [-160, 160];
      const pct = Math.max(0, Math.min(100, ((deg - pair[0]) / Math.max(1e-3, pair[1] - pair[0])) * 100));
      $(`#jMark${i}`).style.left = `${pct.toFixed(1)}%`;
      $(`#jDeg${i}`).textContent = `${Number(deg).toFixed(1)}°`;
    });
    $("#tcpCoordText").textContent = (t.tcp_xyz_m || []).map((v) => Number(v).toFixed(3)).join(", ");
    $("#pivotCoordText").textContent = (t.pivot_xyz_m || []).map((v) => Number(v).toFixed(3)).join(", ");

    // Tab 02: Force 8-State Band & 8 Lamps & KWR75 KPIs
    const fc = t.force_state || {};
    const curSt = fc.state || "APPROACH";
    const dwell = fc.state_since ? Math.max(0, Date.now() / 1000 - fc.state_since) : 0;
    $("#fcDwellBadge").textContent = `${curSt} · ${dwell.toFixed(1)} s`;
    $("#fcContactClassBadge").textContent = `接触态 ${fc.contact_class || "FREE"}`;
    const fcMode = fc.controller_mode === "C_RL" ? "RL C" : "导纳 B";
    const fcScales = Array.isArray(fc.damping_scales) ? ` · α=[${fc.damping_scales.map((v) => Number(v).toFixed(2)).join(",")}] β=${Number(fc.feed_scale || 1).toFixed(2)}` : "";
    $("#fcRateText").textContent = `${fcMode} · 频率 ${Number(fc.rate_hz || 50).toFixed(0)} Hz · 延迟 ${Number(fc.latency_ms || 20).toFixed(1)} ms${fcScales}`;
    $$("#forceStateBand .state-chip").forEach((c) => {
      c.classList.toggle("active", c.dataset.st === curSt);
      c.classList.toggle("abort", curSt === "ABORT");
    });

    const w = t.wrench_n_nm || [0, 0, 0, 0, 0, 0];
    setLamp("#lampProtect", fc.protect_alive !== false ? "正常" : "断开", fc.protect_alive !== false ? "ok" : "bad");
    setLamp("#lampSumTau", `${sumTau.toFixed(1)}/${sumLim}`, sumPct >= 90 ? "bad" : sumPct >= 70 ? "warn" : "ok");
    setLamp("#lampFz", `${Number(w[2]).toFixed(1)} N`, Math.abs(w[2]) > 42 ? "bad" : Math.abs(w[2]) > 28 ? "warn" : "ok");
    const th = Number(fc.theta_deg || 0);
    const thMax = Number(fc.theta_max_deg || 10);
    setLamp("#lampTheta", `${th.toFixed(1)}° / ${thMax.toFixed(1)}°`, th > thMax ? "warn" : "ok");
    setLamp("#lampOffX", `${Number(fc.off_x_mm || 0).toFixed(1)} mm`, Math.abs(fc.off_x_mm || 0) > 6 ? "warn" : "ok");
    setLamp("#lampOffY", `${Number(fc.off_y_mm || 0).toFixed(1)} mm`, Math.abs(fc.off_y_mm || 0) > 6 ? "warn" : "ok");
    setLamp("#lampDepth", `${Number(fc.depth_mm || 0).toFixed(1)} mm`, "ok");
    setLamp("#lampJ4", `${effPcts[3] || 0}%`, (effPcts[3] || 0) >= 90 ? "bad" : (effPcts[3] || 0) >= 70 ? "warn" : "ok");

    const pcts = t.ft_pct_fs || [0, 0, 0, 0, 0, 0];
    const kgs = t.wrench_kg || [0, 0, 0];
    const ftBanner = $("#ftOfflineBanner");
    const ftGrid = $("#ftKpiGrid");
    if (ftBanner) ftBanner.classList.toggle("hidden", ftOnline);
    if (ftGrid) ftGrid.classList.toggle("offline", !ftOnline);
    ["Fx", "Fy", "Fz", "Mx", "My", "Mz"].forEach((k, i) => {
      if (ftOnline) {
        $(`#val${k}`).textContent = Number(w[i]).toFixed(i < 3 ? 2 : 3);
        $(`#pct${k}`).textContent = `${pcts[i]}%`;
        if (i < 3) $(`#kg${k}`).textContent = `${Number(kgs[i]).toFixed(2)} kg`;
      } else {
        $(`#val${k}`).textContent = "--";
        $(`#pct${k}`).textContent = "--";
        if (i < 3) $(`#kg${k}`).textContent = "离线";
      }
    });

    // Pause oscilloscope when offline so no fake flat-line waveform is drawn!
    if (!state.ftPaused && ftOnline) {
      state.ftHist.push({ t: nowSec, w: [w[0], w[1], w[2], w[3], w[4], w[5]] });
      while (state.ftHist.length > 10 && state.ftHist[0].t < pruneBefore) {
        state.ftHist.shift();
      }
      redrawFtOscilloscopes(true);
    } else if (!ftOnline) {
      redrawFtOscilloscopes(false);
    }

    const diag = t.ft_diag || {};
    $("#ftDiagLine").textContent = ftOnline
      ? `采样率 ${diag.rate_hz ?? "--"} Hz | 累计帧 ${diag.frames ?? 0} | 错帧 ${diag.bad ?? 0} | 重同步 ${diag.resyncs ?? 0} | 录制 ${t.ft_record_count ?? 0} 行`
      : `KWR75 传感器离线（无实时数据） | 录制 ${t.ft_record_count ?? 0} 行`;
    const st = t.ft_stats || {};
    if (!ftOnline) {
      $("#ftStatsBody").innerHTML = FT_NAMES.map(
        (nm) => `<tr class="muted"><td>${nm}</td><td class="mono">--</td><td class="mono">--</td><td class="mono">--</td><td class="mono">--</td><td class="mono">--</td></tr>`
      ).join("");
    } else if (Array.isArray(st.min)) {
      $("#ftStatsBody").innerHTML = FT_NAMES.map(
        (nm, i) => `
        <tr>
          <td>${nm}</td>
          <td class="mono">${Number(w[i]).toFixed(2)}</td>
          <td class="mono">${st.min[i]}</td>
          <td class="mono">${st.max[i]}</td>
          <td class="mono">${st.mean[i]}</td>
          <td class="mono">${st.std[i]}</td>
        </tr>`
      ).join("");
    }

    // Hand-guiding status
    const hg = t.hand_guide || {};
    $("#hgStateBadge").textContent = hg.active ? "拖动激活" : hg.armed ? "已预备" : "未预备";
    $("#hgStateBadge").className = "pill " + (hg.active ? "pill-ok" : hg.armed ? "pill-warn" : "");
    $("#hgLoadCheck").textContent = state.carrying ? "带件（禁止拖拽）" : "空载（满足）";
    $("#hgTareCheck").textContent = t.ft_tared ? "已静止归零" : "未归零（请先归零）";

    // Tab 03: Gripper
    $("#gripperSpanBig").textContent = `${state.gripperSpanMm.toFixed(1)} mm`;
    $("#gripperCarryBadge").textContent = state.carrying ? "带件（防坠落锁生效）" : "空载";
    $("#gripperCarryBadge").className = "pill " + (state.carrying ? "pill-warn" : "pill-ok");
    if ($("#chkCarrying").checked !== state.carrying) $("#chkCarrying").checked = state.carrying;
    state.gripperHist.push({ t: nowSec, span: state.gripperSpanMm });
    while (state.gripperHist.length > 10 && state.gripperHist[0].t < pruneBefore) {
      state.gripperHist.shift();
    }
    drawGripperPlot(state.gripperHist);

    // Tab 04: Camera Chain Telemetry (explicitly distinguishes Sim vs Real ROS 2 offline!)
    const ci = t.camera_info || {};
    const srcPill = $("#visionCamSourcePill");
    if (srcPill) {
      srcPill.textContent = ci.source_label || (isRos ? "真机 ROS 2 相机" : "MuJoCo 仿真离屏相机");
      srcPill.className = "pill " + (isRos ? (ci.color_ok ? "pill-ok" : "pill-bad") : "pill-info");
    }
    $("#cameraChainBody").innerHTML = [
      ["当前数据源", ci.source_label || (isRos ? "真机 ROS 2" : "MuJoCo 仿真")],
      ["腕部彩色流", ci.color_ok ? (isRos ? "在线（真机）" : "在线（仿真）") : "离线（未连接）"],
      ["腕部深度流", ci.depth_ok ? (isRos ? "在线（真机）" : "在线（仿真）") : "离线（未连接）"],
      ["顶置 USB 流", ci.overhead_ok ? (isRos ? "在线（真机）" : "在线（仿真）") : "离线（未连接）"],
      ["分辨率", ci.resolution || "—"],
      ["实时帧率", ci.fps ? `${ci.fps} fps` : "0 fps"],
      ["深度有效率", ci.depth_valid_pct != null ? `${ci.depth_valid_pct}%` : "—"],
      ["中位深度", ci.depth_median_m != null ? `${ci.depth_median_m} m` : "—"],
      ["相机焦距 fx/fy", ci.fx_fy || "—"],
      ["最新时间戳", ci.last_stamp || "无信号"],
    ]
      .map(([k, v]) => `<tr><td class="muted">${k}</td><td class="mono">${v}</td></tr>`)
      .join("");

    // Tab 05: Studio status
    if (t.studio_running) {
      $("#studioStatusPill").textContent = "Studio 运行中 (:8766)";
      $("#studioStatusPill").className = "pill pill-ok";
    } else if ($("#studioStatusPill").textContent !== "Studio 启动中...") {
      $("#studioStatusPill").textContent = "Studio 未启动";
      $("#studioStatusPill").className = "pill";
    }
    if (t.studio_url) $("#linkStudioOpen").href = t.studio_url;
  }

  /* ==================== WebSocket Telemetry Loop ==================== */
  function connectWs() {
    const proto = location.protocol === "https:" ? "wss" : "ws";
    const ws = new WebSocket(`${proto}://${location.host}/ws/telemetry`);
    ws.onopen = () => {
      $("#railWs").textContent = "在线 20Hz";
      $("#railWs").style.color = cssVar("--ok");
    };
    ws.onmessage = (ev) => {
      try {
        applyTelemetry(JSON.parse(ev.data));
      } catch (_) {}
    };
    ws.onclose = () => {
      $("#railWs").textContent = "重连中";
      $("#railWs").style.color = cssVar("--warn");
      setTimeout(connectWs, 1200);
    };
  }

  /* ==================== Bootstrap ==================== */
  applyModeVisibility();
  loadCatalog("load");
  loadBenchmarks();
  connectWs();
})();
