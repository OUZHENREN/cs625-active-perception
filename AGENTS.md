# CS625 Active Perception Development Rules

> 本文件刻意控制在 15 KB 内（远低于 24 KB 截断线），确保顶部安全红线永远完整驻留上下文。详尽文档分工与归档规范见 `docs/reference/doc_governance.md`；当前权威值见 `docs/agent_memory.md`；六阶段总计划与统一仿真规格见 `docs/plans/2026-12-20_PLAN_MASTER_REFACTOR_MUJOCO_CPP_HMI.md` 与 `docs/plans/2026-12-20_SPEC_UNIFIED_MUJOCO_SIM_AND_REAL_TRANSFER.md`。

## 1. Execution Safety Contract & Prohibited Patterns (HIGHEST PRIORITY — NEVER BYPASS)

Speed, joint travel, workspace bounds, collision validity, and force/effort guards are enforced by code (`scripts/execute_assembly_chunks.py`, `scripts/plan_pose_ik.py`, `scripts/safety_limits.py`), never by good intentions.

- **Real execution defaults**: always `execute:=false`, `require_confirmation:=true`; releasing the 9.85 kg workpiece always requires explicit `--allow-release`. Never trigger physical arm motion without the owner present and explicit consent.
- **Pre-motion four-gate health check** (all must be True before real motion; stale latched topics do not prove health):
  `safety_mode = 1 (NORMAL)`, `robot_mode = 7 (RUNNING)`, `arm_controller` active, `python3 scripts/control_health.py` (`sockets/controller/joint_states/robot_task_running` all True).
- **Single authoritative safety limits** (`config/tasks/common.yaml:safety_limits`, loaded via `scripts/safety_limits.py`):
  - Real joint limits: `shoulder_pan -110°..+150°` (asymmetric: right-3/4 wooden table opened on `+J1`), `shoulder_lift -135°..+15°`, `elbow -160°..-45°`, `wrist_1/3 ±160°`, `wrist_2 ±120°` loaded (`±150°` unloaded_observe with `≥20 mm` self-clearance; planning recommendation: `J4 ±120°`, single-plan wrist delta `≤45°`).
  - Speed governor: executor re-times trajectories and never trusts planner timestamps — **default `0.30 rad/s` (17.2 °/s)** for unloaded load moves (`observe:*`/`nbv:*`/`baseline`/high-altitude `pre_grasp`, owner-approved 2026-12-26/27), **`0.20 rad/s` (11.5 °/s)** with smooth acceleration **`≤ 0.12 rad/s²`** for loaded/carried moves, and **`0.20 rad/s`** across all `unload` moves; near workpiece/slot `0.02–0.045 rad/s`, tight-clearance insertion `0.005 m/s`; single-joint chunk cap `MAX_JOINT_DELTA_RAD = 0.44 rad (25°)` unless owner explicitly consents (`--allow-large-move`). Higher carried speed-up tiers (`0.20 → 0.35 → 0.50 → 0.70 rad/s`) are pre-verified in MuJoCo and only stepped up on real hardware with owner approval.
  - Physical front-end & self-collision bottom line (owner 2026-12-25): all unloaded moves, pre-grasp, and parking MUST check physical `tool0_motor_guard` (`flange + 229.5 mm`) against tables/counterweight/workpiece; carried moves MUST check the full `454.6×131×465 mm` workpiece envelope in C++17; unloaded observation never weakens triple self-collision defense (SRDF + C++17 20-pt FK `≥ 20 mm` + prefer J1–J3 over unnecessary wrist spinning / `|J6| > 170°` block).
  - Effort & 6D FT guards: empty `30 N·m` (owner-approved 2026-12-29, single source `common.yaml` shared by Python & C++17) / loaded `45 N·m`; 6D FT guard requires `hold` consecutive samples over threshold.
  - Hand-guiding (`freedrive_controller` or KWR75 admittance): empty-tool only, mandatory tare before start, `>1 Hz` dead-man heartbeat, Cartesian speed cap `≤0.08 m/s`, virtual walls & joint limits enforced in code.
- **After any abort or manual drag**: re-verify state with `scripts/rehang_after_manual.py --apply --accept-drift` (after hand drag) or `scripts/ensure_robot_ready.py --force`; motion scripts must never auto-rearm `external_control`.
- **Prohibited patterns**:
  - Never use `pkill ros2` or wildcard kills (stop launch process group with SIGINT or verified PID).
  - Never move while `/check_state_validity` reports current-state contact, and never suppress contact pairs or ignore collisions to make a plan pass.
  - Never accept a flipped IK branch (`|wrist_3| > 170°` or J2 low with elbow extended) without printing all 6 joint angles and getting owner approval.
  - Never hand-edit generator-owned files (`cs625_real_cell.sdf`, `cs625_real_cell_scene.yaml`); edit the generator and regenerate.
  - Never duplicate constants across files, create duplicate backup scripts, commit `build*/install*/log*/runtime/` or `.dsh-created-plugins/`, or add a new ROS 2 package under `src/` without explicit owner approval.
  - Never publish the same TF or collision object from conflicting nodes, consume stale clouds/joint states after motion, or report synthetic smoke tests as real hardware validation.

## 2. Working Discipline & Communication

1. **Ask before assuming**: if any geometry, pose, mechanism, parameter, or conflicting authority is uncertain, read the authoritative source first; if still unresolved, ask the owner one specific question before editing.
2. **Single source of truth & clean edits**: every constant/pose/key has ONE authoritative definition (`config/tasks/common.yaml`, `config/handeye/tcp_to_camera.json`, `config/real/camera_intrinsics.json`). Changing a definition requires full-repo `grep`, updating every consumer, archiving obsolete definitions under `docs/archive/`, and logging any ambiguity in `docs/QUESTIONS.md`.
3. **Understandable development**: solve one clear problem per turn; explain what layer/data flow/files change before editing; give exact commands with expected normal/failure outputs; end each phase with a cross-perspective verification (trace to source, look for counterexamples, check cross-file consistency, verify commands run).
4. **Parallel delegation**: proactively fan out independent read-only audits or non-overlapping file edits to subagents, then cross-verify key claims firsthand before reporting.
5. **Real-hardware execution cadence**: one tool call per action; run real-arm actions in the background, report immediately upon dispatch and completion (metrics table + next step); abort/report if any real-arm action has no feedback for >1 minute; distinguish agent reasoning latency from robot latency.
6. **Dates & ledgers**: overnight work (00:00–06:00) belongs to the starting date; tasks live only in `docs/TODO.md` (not mirrored to Obsidian); worklogs live in `docs/worklogs/YYYY-MM/` and mirror via `scripts/sync_worklog.sh [--stars 0|1|2|3]` using leading importance stars in Obsidian (`⭐⭐⭐YYYY-MM-DD_...` milestone / `⭐⭐` major breakthrough / `⭐` key debug / none regular).
7. **Real-hardware-anchored analysis & end-to-end-first priority (owner 2026-12-22)**: always anchor every performance, NBV, speed, cycle-time, and force-control analysis to actual measured real-machine logs (`~/cs625_experiment_archive/*/phases.json`, real servo lag, speed slider, real captured clouds) — never extrapolate end-to-end real-cell timing from offline algorithm runtime alone. Prioritize getting the full physical end-to-end milestone working first (e.g., complete 450 mm seated insertion) before refining secondary details.
8. **Live-hardware execution vs offline refactor separation (owner 2026-12-25 / 12-26 — PROACTIVE REMINDER MANDATORY)**:
   - Keep **live real-cell runs** in a dedicated short conversation focused on execution, telemetry observation, safe stop/recovery, and evidence logging. **Isolated single-file fixes** (one parameter/threshold tweak, UI hint wording, or local recovery script with zero cross-file state or safety-envelope coupling) may be applied and immediately verified on site to avoid needless context switching; **cross-file state, safety bounds, control loops, URDF/SRDF, or monolith modules** MUST NEVER be hot-patched while connected to live hardware or inside an over-long compressed conversation (root cause of 2026-12-24/27 regressions).
   - **Proactive check before editing**: whenever a requested edit during a live-hardware or heavily compressed session crosses multiple coupled files (`common.yaml` + `safety_limits.py` + `run_pick_and_place.py` / C++ nodes / `cs625_hmi/` / URDF/SRDF), pause and advise logging it for an offline main conversation with full C++ / pytest / SIL / MuJoCo verification.
   - **Small incremental slices, zero-mock real-engine gates & sibling-branch sweeps (owner 2026-12-25 / 12-26)**: NEVER accumulate multi-day cross-module refactors before testing on hardware — ship small, independent, rollback-safe slices, each individually built, committed, and verified against **real consumer parsers, real C++17 executor/envelope checks, and closed-loop insertion/recovery loops** (plus `pyflakes` undefined-name check on `scripts/`, never self-validating mocks). Whenever one defect is uncovered, sweep every sibling branch and caller across the repo before closing.
   - **Architectural enforcement**: eliminate scattered duplicate state across files (single authoritative source only) and forbid further monolith growth (split orchestration into focused modules; run dirty-worktree / regression check before real-hardware launch).

## 3. Project Goal, Environment Entry & Architecture

- **Thesis**: **《面向遮挡光学元件精密装配的可达观测规划与视触柔顺控制研究》**
- **Baseline**: WSL2 Ubuntu 24.04 · ROS 2 Jazzy · MoveIt 2 Jazzy · C++17 (`g++ 13.3`, `Eigen 3.4`) · Python 3 · MuJoCo 4.1.0 (`mujoco.studio`) · Gazebo Harmonic (legacy/ROS check).
- **Mandatory environment entry** (fixed chain, never reorder or mix ROS distros):
  ```bash
  source scripts/source_dev_env.sh --full
  # /opt/ros/jazzy -> ~/cs625_underlay_jazzy -> <repo>/install
  # Camera driver (only when percipio_camera is needed): source ~/cs625_camport_ws/install/setup.bash AFTER entry
  ```
- **Real-machine mainline (ADR-006)**: `scripts/run_task.py --mode efficient` + `scripts/run_pick_and_place.py` + `config/tasks/load_efficient.yaml` + unified Web HMI (`cs625_hmi/`). Legacy teaching (`scripts/teaching/*`) and six-mode (`safe` / `cs625_ui.py` / `cs625_rviz_panel`) are retired from active development.
- **12 ROS 2 packages under `src/`** (must match `colcon list`; C++17 real-time nodes live inside `cs625_motion_adapter`, `cs625_sensor_adapter`, `cs625_target_perception` without adding new packages):
  `cs625_ap_interfaces`, `cs625_ap_description`, `cs625_sensor_adapter`, `cs625_target_perception`, `cs625_view_generation`, `cs625_view_evaluation`, `cs625_motion_adapter`, `cs625_task_orchestrator`, `cs625_experiment_tools`, `cs625_simulation`, `cs625_bringup`, `cs625_rviz_panel`.
- **Non-package layers**: `scripts/run_task.py` (orchestration/gates), `scripts/run_pick_and_place.py` (phase runner), `scripts/model_environment.py` (environment model), `scripts/experiment_recorder.py` + `archive_experiment.py` (20 Hz archive to `~/cs625_experiment_archive`), `sim_mujoco/` (unified MuJoCo 4.1 physics/vision/NBV/digital-twin stack), `cs625_hmi/` (unified Web industrial console).
- **Third-party code**: never edit vendor packages in place; senior's stack at `~/cs625_legacy_underlay_jazzy/` is read-only.

## 4. Authoritative Physical & Perception Contract

- **Required frames**: `base_link`, `flange`, `tool0` (`+45 mm`), `my_end_effector_link` (TCP `flange + (-30.5, 0, 99.5) mm`), workpiece rotation pivot (`flange + (-46.0, 0, 375.5) mm`, relative TCP `(-15.5, 0, 276.0) mm`), `camera_link`, `camera_color_optical_frame` (calibrated hand-eye `config/handeye/tcp_to_camera.json`, holdout `0.50 mm`, `T_tcp_cam = [125.74, 43.01, 18.44] mm`), `target_frame`.
- **Required normalized topics**: `/sensors/camera/points`, `/perception/target_pose`, `/perception/localization_quality`, `/scene/fused_cloud`, `/view_planner/raw_candidates`, `/view_planner/reachable_candidates`, `/view_planner/selected_view`, `/motion/status`, `/active_localization/state`, `/ft_sensor/wrench`, `/ft_sensor/wrench_compensated`.
- **Physical truth** (`config/tasks/common.yaml`): workpiece `9.85 kg` (downstream tool `5.897 kg`, empty payload `6.409 kg`, carried `16.259 kg`); outward form-closure grip (handle inner span `244 mm`, closed `240 mm`, expanded `292 mm` = `26 mm/side`, travel `0–30 mm/side`, top-down vertical grasp); insertion path `450 mm` / `ΔZ = 444.6 mm` (`1–2 mm` clearance, tilted `-10°` → progressive tilt around pivot → `+10°` straighten); **live measured `slot_origin` derivation is the runtime authority for `pre_insert`/`insert`/`straighten`** (static config is fallback reference only).
- **Environment model gate**: real cell accepts `≥12000` points and age `≤2.0 h` (efficiency mode skips `model:*` rebuild by default while keeping `apply_environment_collision` table voxels active).

## 5. Simulation vs Real Split & Verification Ladder

- **Unified MuJoCo 4.1 simulator (`sim_mujoco/`)**: handles form-closure grasping, pivot-based 444.6 mm piecewise admittance insertion, unloaded admittance hand-guiding, dual-camera (overhead USB coarse + wrist 6-DOF occlusion-aware closed-loop NBV), 24-core benchmarks, optional Ch. 5.5 RL, and 100+ Hz real-time digital-twin monitoring (`mujoco.studio`). Inside MuJoCo (`sim_relaxed`), engineering joint/speed/wrist/25° limits are relaxed while **IK continuity, smooth trajectories, and zero collision remain mandatory**; every trajectory/viewpoint is re-screened under `real_strict` before real-hardware transfer.
- **Real cell view planning**: verified station table + cross-check (`common.yaml:workpiece_views`, 200 mm gate) + constrained local 6-DOF ICP Fisher optimization (or overhead USB coarse + closed-loop NBV once calibrated).
- **Verification ladder (cheapest first)**:
  ```bash
  source scripts/source_dev_env.sh --full
  python3 -m pytest test/ -q
  python3 scripts/check_docs.py
  python3 test/contract_checks.py
  python3 scripts/run_task.py --scope load --mode efficient --world sim --dry-run
  python3 scripts/run_task.py --scope load --mode efficient --world sim --plan-only
  ```
- **HMI / UI live-click gate (2026-12-25 rule)**: after editing `cs625_hmi/` or any interactive panel, never declare done from static DOM checks alone — open a real browser and **actually click** each primary action button (sim start/stop, mode switch, real offline fail-fast, feedback banner update, layout/wrapping check) and inspect screenshots firsthand before reporting.
- **Branch policy**: `main` is the only active branch; commits run `.git/hooks/pre-commit` (`scripts/pre_commit_check.sh`).
