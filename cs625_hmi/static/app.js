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
    action: "dry-run",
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
    deadmanTimer: null,
    lastTelemetry: null,
    imgBusy: {},
    fullscreen: false,
    recordedPoses: [],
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

  /* ==================== Navigation Rail ==================== */
  $$(".rail-item").forEach((btn) => {
    btn.addEventListener("click", () => {
      $$(".rail-item").forEach((b) => b.classList.remove("active"));
      $$(".pane").forEach((p) => p.classList.remove("active"));
      btn.classList.add("active");
      state.activePane = btn.dataset.pane;
      const pane = $("#pane-" + btn.dataset.pane);
      if (pane) pane.classList.add("active");
      if (btn.dataset.pane === "vision" || btn.dataset.pane === "twin") {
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
      $("#viewportHud").textContent = `3D 预演动画 (${pr.speed_mult}×) · [${pr.phase_index}/${pr.phase_total}] ${pr.phase} · ${Number(pr.progress_pct || 0).toFixed(0)}% · 超限 ${pr.limit_violations || 0}`;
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

  function setFullscreen(on) {
    state.fullscreen = !!on;
    $("#fsOverlay").classList.toggle("hidden", !state.fullscreen);
    refreshVisibleCameras(true);
  }
  $("#btnFullscreen3d").addEventListener("click", () => setFullscreen(true));
  $("#btnFsExit").addEventListener("click", () => setFullscreen(false));
  $("#btnFsOpenStudio").addEventListener("click", () => launchStudio());

  $$("#modeSwitch .seg-btn").forEach((btn) => {
    btn.addEventListener("click", async () => {
      const src = btn.dataset.source;
      const r = await apiJson("/api/mode", { method: "POST", body: JSON.stringify({ source: src }) });
      if (r.ok && r.data.ok) {
        state.source = src;
        $$("#modeSwitch .seg-btn").forEach((b) => b.classList.toggle("active", b.dataset.source === src));
        state.world = src === "ros2" ? "real" : "sim";
        $$("#worldGroup .seg-btn").forEach((b) => b.classList.toggle("active", b.dataset.world === state.world));
        $("#simPushBox").classList.toggle("hidden", src === "ros2");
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
  $("#btnResetEstop").addEventListener("click", () => apiJson("/api/reset_estop", { method: "POST" }));
  document.addEventListener("keydown", (ev) => {
    if (ev.key === "Escape") triggerEstop();
  });

  /* ==================== Catalog & Real YAML Phases ==================== */
  function updatePhaseCount() {
    const checks = $$("#phaseChecklist input[type='checkbox']");
    const selected = checks.filter((c) => c.checked).length;
    $("#phaseCountText").textContent = `${selected}/${checks.length}`;
  }

  function renderPhaseChecklist(phases) {
    state.phases = phases || [];
    const box = $("#phaseChecklist");
    box.innerHTML = state.phases
      .map(
        (p) => `
      <label class="phase-row" title="YAML key: ${p.key}" data-phase-key="${p.key}">
        <input type="checkbox" data-idx="${p.index}" data-key="${p.key}" data-grp="${p.group}" ${p.default_checked ? "checked" : ""} />
        <span class="phase-idx">${String(p.index + 1).padStart(2, "0")}</span>
        <span>${p.label}</span>
        <span class="phase-grp">${p.group}</span>
      </label>`
      )
      .join("");
    $$("#phaseChecklist input[type='checkbox']").forEach((c) => c.addEventListener("change", updatePhaseCount));
    updatePhaseCount();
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
    Object.entries(cat.maintenance || {}).forEach(([key, spec]) => {
      const btn = document.createElement("button");
      btn.className = "btn btn-sm" + (spec.moves_robot ? " btn-danger-outline" : "");
      btn.textContent = spec.label;
      btn.title = spec.hint || "";
      btn.addEventListener("click", () => runMaintenanceAction(key, spec));
      if (spec.group === "quick") quickBox.appendChild(btn);
      else maintBox.appendChild(btn);
    });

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

  function syncScopeUi(scope) {
    state.scope = scope;
    const labels = { load: "运行装入演示", unload: "运行取出演示", full: "运行全流程演示" };
    $("#btnStartDemo").textContent = labels[scope] || "运行仿真演示";
    $("#btnFsStartDemo").textContent = labels[scope] || "运行仿真演示";
    $$("#scopeGroup .seg-btn").forEach((x) => x.classList.toggle("active", x.dataset.scope === scope));
    $$("#fsScopeGroup .seg-btn").forEach((x) => x.classList.toggle("active", x.dataset.scope === scope));
  }

  function populateRecordedPoses(poses) {
    if (!Array.isArray(poses)) return;
    state.recordedPoses = poses;
    const opts = ['<option value="default">默认离位 (+45/-35 mm, +18°)</option>']
      .concat(poses.map((p) => `<option value="${p.id}">实拍: ${p.label}</option>`))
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
    $("#yamlSourceTag").textContent = `${scope}_efficient.yaml`;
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
  $$("#worldGroup .seg-btn").forEach((b) => {
    b.addEventListener("click", () => {
      $$("#worldGroup .seg-btn").forEach((x) => x.classList.remove("active"));
      b.classList.add("active");
      state.world = b.dataset.world;
      const sel = $("#speedTierSel");
      if (state.world === "real" && sel && parseFloat(sel.value) > 0.20) {
        sel.value = "0.08";
      }
    });
  });
  $$("#actionGroup .seg-btn").forEach((b) => {
    b.addEventListener("click", () => {
      $$("#actionGroup .seg-btn").forEach((x) => x.classList.remove("active"));
      b.classList.add("active");
      state.action = b.dataset.action;
    });
  });

  $("#btnPhaseAll").addEventListener("click", () => {
    $$("#phaseChecklist input").forEach((c) => (c.checked = true));
    updatePhaseCount();
  });
  $("#btnPhaseNone").addEventListener("click", () => {
    $$("#phaseChecklist input").forEach((c) => (c.checked = false));
    updatePhaseCount();
  });
  $("#btnPhasePercept").addEventListener("click", () => {
    $$("#phaseChecklist input").forEach((c) => (c.checked = c.dataset.grp === "感知" || c.dataset.grp === "建模"));
    updatePhaseCount();
  });
  $("#btnPhaseManip").addEventListener("click", () => {
    $$("#phaseChecklist input").forEach((c) => (c.checked = !["感知", "建模"].includes(c.dataset.grp)));
    updatePhaseCount();
  });

  $("#btnRunMission").addEventListener("click", async () => {
    const selectedKeys = $$("#phaseChecklist input:checked").map((c) => c.dataset.key);
    let confirmed = false;
    if (state.action === "confirm" && state.world === "real") {
      if (!window.confirm("即将在真机执行效率主线，确认机械臂周围安全且已通过四项健康检查？")) return;
      confirmed = true;
    }
    setFeedback($("#missionFeedback"), state.action === "plan-only" ? "正在 MoveIt 规划并准备 3D 预演动画..." : "正在提交任务...", false);
    if (state.action === "plan-only") {
      setViewportCamera("overview");
    }
    const r = await apiJson("/api/mission/dry_run", {
      method: "POST",
      body: JSON.stringify({
        scope: state.scope,
        world: state.world,
        action: state.action,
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
        state.action === "dry-run"
          ? "配置检查通过"
          : state.action === "plan-only"
            ? "MoveIt 规划中，完成后自动播放 3D 预演动画（不动真机）"
            : `已启动后台执行（力控 ${state.controllerMode}），请在终端与遥测区实时监测`
      );
    } else {
      setFeedback($("#missionFeedback"), r.data.error || r.data.message || "任务执行失败", true);
    }
  });

  $("#btnStopProc").addEventListener("click", async () => {
    await apiJson("/api/task/stop", { method: "POST" });
    setFeedback($("#missionFeedback"), "已发送中止信号", false);
  });

  $("#btnClearConsole").addEventListener("click", () => {
    $("#consoleOutput").textContent = "";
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
  $("#btnStartDemo").addEventListener("click", startDemoAction);
  $("#btnFsStartDemo").addEventListener("click", startDemoAction);
  $("#btnStopDemo").addEventListener("click", () => apiJson("/api/sim/stop_demo", { method: "POST" }));
  $("#btnFsStopDemo").addEventListener("click", () => apiJson("/api/sim/stop_demo", { method: "POST" }));
  $("#btnReplayPlan").addEventListener("click", async () => {
    setViewportCamera("overview");
    const spd = parseFloat($("#planReplaySpeedSel")?.value || "4");
    const r = await apiJson("/api/plan/replay", { method: "POST", body: JSON.stringify({ speed_mult: spd }) });
    setFeedback($("#missionFeedback"), r.ok ? `正在播放 3D MoveIt 预演动画（${spd}×，不动真机）` : (r.data.error || "重播失败"), !r.ok);
  });
  $("#btnStopPlanReplay").addEventListener("click", async () => {
    await apiJson("/api/plan/stop", { method: "POST" });
    setFeedback($("#missionFeedback"), "已停止预演动画，切回真机实时关节姿态");
  });
  $("#btnHomeFtTare").addEventListener("click", async () => {
    const r = await apiJson("/api/ft/tare", { method: "POST" });
    setFeedback($("#missionFeedback"), r.ok ? "KWR75 已完成空载静止归零" : "归零失败", !r.ok);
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
    setFeedback($("#hgFeedback"), r.ok ? "KWR75 已完成空载静止归零" : "归零失败", !r.ok);
  });

  $("#btnFtBaseline").addEventListener("click", async () => {
    const next = !state.ftBaselineOn;
    const r = await apiJson("/api/ft/baseline", { method: "POST", body: JSON.stringify({ enable: next }) });
    if (r.ok) {
      state.ftBaselineOn = next;
      $("#btnFtBaseline").textContent = `自重基线: ${next ? "开" : "关"}`;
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
      $("#btnFtRecord").textContent = state.ftRecording ? "停止录制" : "录制 CSV";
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
  if ($("#btnCamHealth")) {
    $("#btnCamHealth").addEventListener("click", async () => {
      const r = await apiJson("/api/camera/action", { method: "POST", body: JSON.stringify({ action: "health" }) });
      setFeedback($("#missionFeedback"), r.ok && r.data.ok ? "腕部相机健康 (modeling 1280×960)" : `相机体检异常：${(r.data.output || r.data.error || "").slice(0, 120)}`, !(r.ok && r.data.ok));
    });
  }
  if ($("#btnCamStart")) {
    $("#btnCamStart").addEventListener("click", async () => {
      const r = await apiJson("/api/camera/action", { method: "POST", body: JSON.stringify({ action: "modeling" }) });
      setFeedback($("#missionFeedback"), r.ok && r.data.ok ? "正在独立启动腕部相机 modeling 档（详见终端）" : (r.data.error || r.data.message || "启动失败"), !(r.ok && r.data.ok));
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
    const rows = [
      ["定位判定", fmtVal(wp.verdict), fmtVal(sl.verdict)],
      ["模板覆盖率", fmtCov(wp.coverage), fmtCov(sl.coverage)],
      ["分组状态", fmtGrp(wp), fmtGrp(sl)],
      ["平移重复性", fmtVal(wp.trans_rep_mm, " mm"), fmtVal(sl.trans_rep_mm, " mm")],
      ["旋转重复性", fmtVal(wp.rot_rep_deg, "°"), fmtVal(sl.rot_rep_deg, "°")],
      ["目标中心", fmtCtr(wp.center_mm), fmtCtr(sl.center_mm)],
      ["更新时间", wp.updated_at ? `${wp.updated_at} (${wp.age_min} min 前)` : "未采集", sl.updated_at ? `${sl.updated_at} (${sl.age_min} min 前)` : "未采集"],
    ];
    $("#visionDataBoxBody").innerHTML = rows
      .map(([k, a, b]) => `<tr><td class="muted">${k}</td><td class="mono">${a}</td><td class="mono">${b}</td></tr>`)
      .join("");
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
        if (r.passive_mlp_C_RL) rows.push(["顶面撞沿+滚转 ±7mm/±1.5° · C_RL_v4", r.passive_mlp_C_RL]);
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

  $("#btnRefreshVision").addEventListener("click", () => loadBenchmarks());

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
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    const rect = c.getBoundingClientRect();
    const cssW = Math.max(120, Math.round(rect.width || c.clientWidth || 160));
    const cssH = Math.max(30, Math.round(rect.height || c.clientHeight || defaultCssH));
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

    if (series.length < 2) return;
    const last = series[series.length - 1];
    const ratio = last / limitNm;
    ctx.strokeStyle = ratio >= 0.9 ? cssVar("--danger") : ratio >= 0.7 ? cssVar("--warn") : (JOINT_META[idx].focus ? "#fbbf24" : cssVar("--accent"));
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    series.forEach((v, k) => {
      const x = (k / (Math.max(series.length - 1, 1))) * w;
      const y = h - Math.min(1.0, Math.abs(v) / limitNm) * (h - 4) - 2;
      if (k === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }

  function drawOscilloscope(canvasId, hist, idxs, colors, maxScale) {
    const c = $(canvasId);
    if (!c) return;
    const { ctx, w, h } = prepHiDpiCanvas(c, 115);

    // Horizontal grid & zero line
    ctx.strokeStyle = cssVar("--grid-line");
    ctx.lineWidth = 1;
    [0.25, 0.5, 0.75].forEach((f) => {
      ctx.beginPath();
      ctx.moveTo(0, h * f);
      ctx.lineTo(w, h * f);
      ctx.stroke();
    });
    if (hist.length < 2) return;

    let dynMax = maxScale;
    hist.forEach((pt) => idxs.forEach((i) => { dynMax = Math.max(dynMax, Math.abs(pt[i]) * 1.15); }));

    idxs.forEach((ch, ci) => {
      ctx.strokeStyle = colors[ci];
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      hist.forEach((pt, k) => {
        const x = (k / (hist.length - 1)) * w;
        const norm = Math.max(-1, Math.min(1, pt[ch] / dynMax));
        const y = h * 0.5 - norm * (h * 0.44);
        if (k === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    });
  }

  function drawGripperPlot(hist) {
    const c = $("#canvasGripper");
    if (!c) return;
    const { ctx, w, h } = prepHiDpiCanvas(c, 95);
    ctx.strokeStyle = cssVar("--grid-line");
    ctx.beginPath();
    ctx.moveTo(0, h * 0.5);
    ctx.lineTo(w, h * 0.5);
    ctx.stroke();
    if (hist.length < 2) return;
    ctx.strokeStyle = cssVar("--accent");
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    hist.forEach((pt, k) => {
      const span = Array.isArray(pt) ? pt[1] : pt;
      const x = (k / (hist.length - 1)) * w;
      const norm = (span - 240.0) / 60.0;
      const y = h - Math.max(0, Math.min(1, norm)) * (h - 10) - 5;
      if (k === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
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

    if (modeChanged) {
      $$("#modeSwitch .seg-btn").forEach((b) => b.classList.toggle("active", b.dataset.source === state.source));
      $("#simPushBox").classList.toggle("hidden", state.source === "ros2");
      refreshVisibleCameras(true);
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
    $("#envModelBadge").textContent = em.present ? `环境 ${em.points}点 / ${em.age_h ?? "--"}h` : "环境 缺失";
    $("#envModelBadge").className = "pill " + (em.fresh_ok ? "pill-ok" : em.present ? "pill-warn" : "");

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
        ? `3D 预演 · ${pr.phase} (${Number(pr.progress_pct || 0).toFixed(0)}%)`
        : t.demo_running
          ? `演示中 · ${t.mission_phase}`
          : t.mission_phase;
    $("#missionPhasePill").className = "pill " + (t.estop_active ? "pill-bad" : (t.demo_running || prRunning) ? "pill-ok" : "pill-info");
    if ($("#btnStopPlanReplay")) $("#btnStopPlanReplay").classList.toggle("hidden", !prRunning);
    if ($("#btnReplayPlan")) $("#btnReplayPlan").disabled = !t.plan_available;
    $$("#phaseChecklist .phase-row").forEach((row) => {
      row.classList.toggle("running", prRunning && row.dataset.phaseKey === pr.phase);
    });
    if (pr.summary && (prRunning || !t.demo_last_result)) {
      $("#demoSummaryLine").textContent = pr.summary;
    }
    if (t.proc_running) {
      $("#procRunningPill").classList.remove("hidden");
      $("#procRunningPill").textContent = `运行中: ${t.proc_label}`;
      $("#procRunningPill").className = "pill pill-warn";
    } else {
      $("#procRunningPill").classList.add("hidden");
    }

    $("#btnToggleObstacle").textContent = t.obstacle_visible ? "移除障碍" : "注入障碍";
    updateViewportHud();

    if (t.demo_last_result) {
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
        $("#demoSummaryLine").textContent = `最近仿真未通过: ${dr.reason || dr.insert_state}`;
      }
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
    const ftOnline = !isRos || Boolean(g.ft_connected);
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

    const effs = t.joint_efforts_nm || [0, 0, 0, 0, 0, 0];
    const effPcts = t.joint_effort_pcts || [0, 0, 0, 0, 0, 0];
    for (let i = 0; i < 6; i++) {
      state.effortHist[i].push(effs[i]);
      if (state.effortHist[i].length > 80) state.effortHist[i].shift();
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
      state.ftHist.push(w);
      if (state.ftHist.length > 140) state.ftHist.shift();
      drawOscilloscope("#canvasForce", state.ftHist, [0, 1, 2], ["#38bdf8", "#22c55e", "#f59e0b"], 25);
      drawOscilloscope("#canvasTorque", state.ftHist, [3, 4, 5], ["#c084fc", "#f43f5e", "#14b8a6"], 3);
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
    if (Array.isArray(t.gripper_history)) {
      drawGripperPlot(t.gripper_history);
    }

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
  loadCatalog("load");
  loadBenchmarks();
  connectWs();
})();
