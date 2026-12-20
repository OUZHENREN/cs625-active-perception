/* CS625 Unified Industrial HMI Frontend Logic (20 Hz WS Telemetry + 60 fps Canvas Oscilloscope) */

const JOINT_ORDER = [
  ["shoulder_pan_joint", "J1 Pan"],
  ["shoulder_lift_joint", "J2 Lift"],
  ["elbow_joint", "J3 Elbow"],
  ["wrist_1_joint", "J4 Wrist1"],
  ["wrist_2_joint", "J5 Wrist2"],
  ["wrist_3_joint", "J6 Wrist3"],
];

const state = {
  paused: false,
  history: [],          // {ts, w:[fx,fy,fz,mx,my,mz]}
  maxHistory: 240,
  latest: null,
  hbTimer: null,
};

const $ = (id) => document.getElementById(id);

function setTheme(theme) {
  document.documentElement.setAttribute("data-theme", theme);
  localStorage.setItem("cs625_hmi_theme", theme);
  $("btn-theme").textContent = theme === "dark" ? "LIGHT" : "DARK";
}

function initTabs() {
  document.querySelectorAll(".rail-item").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".rail-item").forEach((b) => b.classList.remove("active"));
      document.querySelectorAll(".pane").forEach((p) => p.classList.remove("active"));
      btn.classList.add("active");
      $(`tab-${btn.dataset.tab}`).classList.add("active");
    });
  });
}

async function postJson(url, payload = {}) {
  const res = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  const data = await res.json().catch(() => ({}));
  return { ok: res.ok, status: res.status, data };
}

function setLed(id, ok) {
  const el = $(id);
  if (!el) return;
  el.classList.toggle("ok", !!ok);
  el.classList.toggle("bad", !ok);
}

function renderState(s) {
  state.latest = s;
  $("badge-source").textContent = s.source === "ros2" ? "REAL / ROS 2" : "SIM / MUJOCO";
  setLed("gate-safety", s.four_gate.safety_normal);
  setLed("gate-robot", s.four_gate.robot_running);
  setLed("gate-ctrl", s.four_gate.arm_controller);
  setLed("gate-ft", s.four_gate.ft_connected);

  const carryBadge = $("badge-carry");
  carryBadge.textContent = s.carrying_workpiece ? "CARRYING 9.85 kg" : "UNLOADED";
  carryBadge.className = "pill " + (s.carrying_workpiece ? "pill-warn" : "pill-neutral");

  $("btn-reset-estop").classList.toggle("hidden", !s.estop_active);
  $("mission-phase-pill").textContent = s.mission_phase;

  // Rail summary
  $("rail-tcp-z").textContent = `${s.tcp_xyz_m[2].toFixed(3)} m`;
  $("rail-f-norm").textContent = `${s.force_norm_n.toFixed(1)} N`;
  $("rail-span").textContent = `${s.gripper_span_mm.toFixed(1)} mm`;

  // TCP & Pivot
  $("val-tcp").textContent = s.tcp_xyz_m.map((v) => v.toFixed(3)).join(", ") + " m";
  $("val-pivot").textContent = s.pivot_xyz_m.map((v) => v.toFixed(3)).join(", ") + " m";

  // Joint bars
  const jb = $("joint-bars");
  if (!jb.dataset.built) {
    jb.innerHTML = JOINT_ORDER.map(([key, label], i) => `
      <div class="joint-row">
        <span>${label}</span>
        <div class="bar-track"><div id="jbar-${i}" class="bar-fill" style="width:50%"></div></div>
        <span id="jval-${i}" class="mono" style="text-align:right">0.0°</span>
      </div>`).join("");
    jb.dataset.built = "1";
  }
  JOINT_ORDER.forEach(([key], i) => {
    const val = s.joints_deg[i] || 0;
    const lim = s.joint_limits_deg[key] || [-160, 160];
    const pct = Math.max(0, Math.min(100, ((val - lim[0]) / Math.max(1, lim[1] - lim[0])) * 100));
    $(`jbar-${i}`).style.width = `${pct.toFixed(1)}%`;
    $(`jval-${i}`).textContent = `${val.toFixed(1)}°`;
  });

  // 6-axis FT readouts
  const [fx, fy, fz, mx, my, mz] = s.wrench_n_nm;
  $("k-fx").textContent = fx.toFixed(2);
  $("k-fy").textContent = fy.toFixed(2);
  $("k-fz").textContent = fz.toFixed(2);
  $("k-mx").textContent = mx.toFixed(3);
  $("k-my").textContent = my.toFixed(3);
  $("k-mz").textContent = mz.toFixed(3);

  if (!state.paused) {
    state.history.push({ ts: s.ts, w: s.wrench_n_nm.slice() });
    if (state.history.length > state.maxHistory) state.history.shift();
  }

  // Hand-guide status
  const hgPill = $("hg-status-pill");
  if (s.hand_guide.active) {
    hgPill.textContent = "GUIDING (<=0.08 m/s)";
    hgPill.className = "pill pill-ok";
  } else if (s.hand_guide.armed) {
    hgPill.textContent = "ARMED · HOLD DEADMAN";
    hgPill.className = "pill pill-warn";
  } else {
    hgPill.textContent = "DISARMED";
    hgPill.className = "pill pill-neutral";
  }
  $("btn-deadman").disabled = !s.hand_guide.armed || s.carrying_workpiece || s.estop_active;

  // Gripper gauge
  $("val-span-big").textContent = s.gripper_span_mm.toFixed(1);
  const gPct = Math.max(0, Math.min(100, ((s.gripper_span_mm - 240) / 60) * 100));
  $("bar-span-fill").style.width = `${gPct.toFixed(1)}%`;
  $("grip-state-pill").textContent = `${s.gripper_span_mm.toFixed(1)} mm · ${s.gripper_span_mm >= 285 ? "FORM-CLOSURE" : "CLOSED"}`;
  $("chk-carrying").checked = s.carrying_workpiece;

  // Event log
  const ev = $("event-log");
  ev.innerHTML = (s.events || []).slice().reverse().map((e) =>
    `<div class="ev-line"><span class="meta">${e.ts}</span><span class="ev-${e.level}">${e.level}</span><span>${e.msg}</span></div>`
  ).join("");
}

function drawOsc(canvasId, indices, yRange, limitLines) {
  const canvas = $(canvasId);
  if (!canvas) return;
  const ctx = canvas.getContext("2d");
  const W = canvas.width, H = canvas.height;
  ctx.clearRect(0, 0, W, H);

  // Background grid
  ctx.strokeStyle = "#1e293b";
  ctx.lineWidth = 1;
  for (let i = 1; i < 4; i++) {
    const y = (H * i) / 4;
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
  }
  // Zero line
  ctx.strokeStyle = "#334155";
  ctx.beginPath(); ctx.moveTo(0, H / 2); ctx.lineTo(W, H / 2); ctx.stroke();

  // Safety limit lines
  limitLines.forEach(({ val, color }) => {
    const y = H / 2 - (val / yRange) * (H * 0.44);
    ctx.strokeStyle = color;
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
    ctx.setLineDash([]);
  });

  const colors = ["#38bdf8", "#4ade80", "#fb923c"];
  const hist = state.history;
  if (hist.length < 2) return;
  indices.forEach((idx, ci) => {
    ctx.strokeStyle = colors[ci];
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    for (let k = 0; k < hist.length; k++) {
      const x = (k / (state.maxHistory - 1)) * W;
      const v = Math.max(-yRange, Math.min(yRange, hist[k].w[idx]));
      const y = H / 2 - (v / yRange) * (H * 0.44);
      if (k === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    }
    ctx.stroke();
  });
}

function animateOscilloscopes() {
  drawOsc("osc-force", [0, 1, 2], 60, [
    { val: 25, color: "#f59e0b" }, { val: -25, color: "#f59e0b" },
    { val: 45, color: "#ef4444" }, { val: -45, color: "#ef4444" },
  ]);
  drawOsc("osc-torque", [3, 4, 5], 12, [{ val: 8, color: "#f59e0b" }, { val: -8, color: "#f59e0b" }]);
  requestAnimationFrame(animateOscilloscopes);
}

async function loadBenchmarks() {
  const res = await fetch("/api/benchmarks");
  const d = await res.json();

  if (d.full_demo) {
    $("nbv-cycle").textContent = `${d.full_demo.total_sim_cycle_s} s`;
    $("nbv-pos-err").textContent = `${d.full_demo.nbv.pos_err_mm} mm`;
    $("nbv-yaw-err").textContent = `${d.full_demo.nbv.yaw_err_deg}°`;
    $("nbv-obs").textContent = d.full_demo.obstacle_avoided ? "PASS" : "OFF";
  }

  if (d.nbv && d.nbv.nominal_summary) {
    const rows = Object.entries(d.nbv.nominal_summary).map(([arm, v]) => `
      <tr>
        <td class="mono"><strong>${arm}</strong></td>
        <td class="mono">${v.mean_pos_err_mm.toFixed(2)}</td>
        <td class="mono">${v.mean_yaw_err_deg.toFixed(2)}</td>
        <td class="mono">${v.mean_yaw_sigma_deg.toFixed(3)}</td>
        <td class="mono">${v.mean_views.toFixed(1)}</td>
        <td class="mono">${v.mean_time_s.toFixed(1)}</td>
        <td class="mono">${(v.real_strict_pass_rate * 100).toFixed(0)}%</td>
      </tr>`).join("");
    $("tbl-nbv-body").innerHTML = rows;
  }

  if (d.insertion && d.insertion.summary) {
    const rows = Object.entries(d.insertion.summary).map(([arm, v]) => `
      <tr>
        <td class="mono"><strong>${arm}</strong></td>
        <td class="mono">${v.success}/${v.n} (${(v.success_rate * 100).toFixed(1)}%)</td>
        <td class="mono">[${v.wilson_95_ci[0].toFixed(2)}, ${v.wilson_95_ci[1].toFixed(2)}]</td>
        <td class="mono">${v.mean_depth_mm.toFixed(1)}</td>
        <td class="mono">${v.mean_peak_fz_n.toFixed(1)}</td>
      </tr>`).join("");
    $("tbl-ins-body").innerHTML = rows;
  }

  if (d.digital_twin && d.digital_twin.sync_hz) {
    $("twin-hz").textContent = `${d.digital_twin.sync_hz.toLocaleString()} Hz`;
  }
}

function connectWs() {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  const ws = new WebSocket(`${proto}//${location.host}/ws/telemetry`);
  ws.onopen = () => { $("rail-ws").textContent = "LIVE 20Hz"; };
  ws.onmessage = (ev) => { renderState(JSON.parse(ev.data)); };
  ws.onclose = () => {
    $("rail-ws").textContent = "RETRY";
    setTimeout(connectWs, 1500);
  };
}

function wireControls() {
  $("btn-theme").addEventListener("click", () => {
    const cur = document.documentElement.getAttribute("data-theme") || "light";
    setTheme(cur === "dark" ? "light" : "dark");
  });

  $("btn-estop").addEventListener("click", () => postJson("/api/stop"));
  $("btn-reset-estop").addEventListener("click", () => postJson("/api/reset_estop"));
  window.addEventListener("keydown", (e) => { if (e.key === "Escape") postJson("/api/stop"); });

  $("btn-dry-run").addEventListener("click", async () => {
    $("mission-dryrun-out").textContent = "正在执行 scripts/run_task.py --dry-run ...";
    const r = await postJson("/api/mission/dry_run", { speed_tier_rad_s: parseFloat($("sel-speed").value) });
    $("mission-dryrun-out").textContent = (r.data.output || r.data.stderr || "完成").trim();
  });

  async function runPreview() {
    $("twin-preview-out").textContent = "正在 MuJoCo 中进行运动前幽灵臂预筛...";
    const r = await postJson("/api/twin/preview", { max_speed_rad_s: parseFloat($("sel-speed").value) });
    $("twin-preview-out").textContent = JSON.stringify(r.data.preview, null, 2);
    const v = $("twin-verdict");
    v.textContent = r.ok ? "SCREEN PASS" : "SCREEN REJECT";
    v.className = "pill " + (r.ok ? "pill-ok" : "pill-danger");
  }
  $("btn-mission-preview").addEventListener("click", runPreview);
  $("btn-twin-preview").addEventListener("click", runPreview);

  $("btn-ft-tare").addEventListener("click", async () => {
    await postJson("/api/ft/tare");
    $("hg-feedback").textContent = "已完成空载归零（Tare）。";
    $("hg-feedback").className = "feedback-bar ok";
  });

  $("btn-osc-pause").addEventListener("click", () => {
    state.paused = !state.paused;
    $("btn-osc-pause").textContent = state.paused ? "继续波形" : "暂停波形";
  });

  $("btn-osc-csv").addEventListener("click", () => {
    const lines = ["ts,fx,fy,fz,mx,my,mz", ...state.history.map((r) => `${r.ts},${r.w.join(",")}`)];
    const blob = new Blob([lines.join("\n")], { type: "text/csv" });
    const a = document.createElement("a");
    a.href = URL.createObjectURL(blob);
    a.download = `cs625_kwr75_${Date.now()}.csv`;
    a.click();
  });

  $("btn-hg-arm").addEventListener("click", async () => {
    const r = await postJson("/api/hand_guide/arm", { mode: $("sel-hg-mode").value });
    const fb = $("hg-feedback");
    fb.textContent = r.ok ? "拖拽已预备，按住死人开关移动机械臂。" : (r.data.error || "拒绝预备");
    fb.className = "feedback-bar " + (r.ok ? "ok" : "err");
  });

  $("btn-hg-disarm").addEventListener("click", () => postJson("/api/hand_guide/disarm"));

  const dm = $("btn-deadman");
  const startHb = () => {
    if (dm.disabled) return;
    dm.classList.add("holding");
    postJson("/api/hand_guide/heartbeat");
    state.hbTimer = setInterval(() => postJson("/api/hand_guide/heartbeat"), 300);
  };
  const stopHb = () => {
    dm.classList.remove("holding");
    if (state.hbTimer) { clearInterval(state.hbTimer); state.hbTimer = null; }
  };
  dm.addEventListener("pointerdown", startHb);
  window.addEventListener("pointerup", stopHb);
  window.addEventListener("pointercancel", stopHb);

  $("chk-carrying").addEventListener("change", async () => {
    await postJson("/api/gripper/command", {
      span_mm: state.latest ? state.latest.gripper_span_mm : 240.0,
      carrying_workpiece: $("chk-carrying").checked,
      allow_release: true,
    });
  });

  $("btn-grip-open").addEventListener("click", async () => {
    const r = await postJson("/api/gripper/command", { span_mm: 292.0, carrying_workpiece: $("chk-carrying").checked });
    const fb = $("grip-feedback");
    fb.textContent = r.ok ? "已撑紧至 292.0 mm（形锁抓持）。" : r.data.error;
    fb.className = "feedback-bar " + (r.ok ? "ok" : "err");
  });

  $("btn-grip-close").addEventListener("click", async () => {
    const r = await postJson("/api/gripper/command", {
      span_mm: 240.0,
      carrying_workpiece: $("chk-carrying").checked,
      allow_release: $("chk-allow-release").checked,
    });
    const fb = $("grip-feedback");
    fb.textContent = r.ok ? "已闭合至 240.0 mm。" : r.data.error;
    fb.className = "feedback-bar " + (r.ok ? "ok" : "err");
  });

  $("btn-refresh-bench").addEventListener("click", loadBenchmarks);
  $("btn-load-studio").addEventListener("click", () => {
    const url = state.latest ? state.latest.studio_url : "http://127.0.0.1:8766";
    $("studio-iframe").src = url;
    $("studio-placeholder").classList.add("hidden");
  });
}

setTheme(localStorage.getItem("cs625_hmi_theme") || "light");
initTabs();
wireControls();
loadBenchmarks();
connectWs();
requestAnimationFrame(animateOscilloscopes);
