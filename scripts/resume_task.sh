#!/usr/bin/env bash
# One command for "the efficiency run stopped, get me going again where it left off".
#
# 为什么需要它（所有者 2026-11-19）：示教链早就有 resume_teaching.sh（重启驱动栈 + 断点续跑），
# 但面板效率页用的 run_task.py 从来没有——失败就退出，只能从流程开头重来。
# 这里补上对称的一键恢复，但**故意不自动执行**：
#   · 自动只做不动机器人的动作（重发外部控制脚本 ensure_robot_ready.py --force）；
#   · 重启驱动栈 + 继续运动必须由人执行这一条命令（急停后先人工确认安全的铁律）。
#
# 用法：
#   bash scripts/resume_task.sh                 # 重挂 + 重启驱动栈 + 从失败阶段重试
#   bash scripts/resume_task.sh                 # 先查四项门：健康就不重启驱动栈，只续跑
#   bash scripts/resume_task.sh --restart       # 强制重启驱动栈
#   bash scripts/resume_task.sh --no-restart    # 明确不重启（驱动栈已健康）
#   bash scripts/resume_task.sh --allow-no-grasp # 恢复点在 grasp 之后但夹爪没夹着件时放行
#   bash scripts/resume_task.sh -- --until insert   # 额外参数透传给 run_task.py（在 -- 之后）
#
# 退出码：run_task.py 的退出码；读不到续跑状态或安全检查不过时为 1。
set -u

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STATE="${REPO}/runtime/run_task_resume.json"
# 2026-12-18：默认改为"先判健康再决定"。以前无条件重启驱动栈，是今天反复
# "挂不上控制器 / 空等 120 s"的根源（重启与已在跑的栈抢端口，机器人不回连）。
RESTART=auto
ALLOW_NO_GRASP=0
EXTRA=()
while [ $# -gt 0 ]; do
  case "$1" in
    --no-restart) RESTART=0; shift ;;
    --restart) RESTART=1; shift ;;
    --allow-no-grasp) ALLOW_NO_GRASP=1; shift ;;
    --) shift; EXTRA=("$@"); break ;;
    *) EXTRA+=("$1"); shift ;;
  esac
done

if [ ! -f "${STATE}" ]; then
  echo "[resume] 没有续跑状态（${STATE} 不存在）——说明上次没有失败，或已成功跑完。"
  echo "         需要从头跑：python3 scripts/run_task.py --scope load --mode efficient --world real --confirm"
  exit 1
fi

echo "[resume] 续跑状态："
sed 's/^/         /' "${STATE}"

SCOPE=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1])).get('scope',''))" "${STATE}")
MODE=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1])).get('mode',''))" "${STATE}")
WORLD=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1])).get('world',''))" "${STATE}")
START_INDEX=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1])).get('start_index',0))" "${STATE}")
FAILED_PHASE=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1])).get('failed_phase','?'))" "${STATE}")

if [ -z "${SCOPE}" ] || [ -z "${MODE}" ] || [ -z "${WORLD}" ]; then
  echo "[resume] FAILED：续跑状态缺 scope/mode/world，拒绝执行"
  exit 1
fi
echo "[resume] 计划：scope=${SCOPE} mode=${MODE} world=${WORLD} 从第 $((START_INDEX + 1)) 个阶段（${FAILED_PHASE}）重试"

cd "${REPO}" || exit 1
# shellcheck disable=SC1091
source "${REPO}/scripts/source_dev_env.sh" --full >/dev/null 2>&1

# --- 安全检查 1：恢复点在 grasp 之后时，夹爪必须真的夹着件 -------------------
GRASP_INDEX=$(python3 - "${SCOPE}" "${MODE}" <<'PY'
import sys, yaml, pathlib
scope, mode = sys.argv[1], sys.argv[2]
path = pathlib.Path(f"runtime/effective_{scope}_{mode}_{scope}.yaml")
if not path.exists():
    path = pathlib.Path(f"runtime/effective_{scope}_{mode}.yaml")
try:
    phases = yaml.safe_load(path.read_text(encoding="utf-8")).get("phases") or []
    print(phases.index("grasp") if "grasp" in phases else -1)
except Exception:
    print(-1)
PY
)
if [ "${GRASP_INDEX}" -ge 0 ] && [ "${START_INDEX}" -gt "${GRASP_INDEX}" ]; then
  echo "[resume] 恢复点在 grasp（第 $((GRASP_INDEX + 1)) 阶段）之后，检查夹爪是否夹着工件…"
  GRIP_STATUS="$(bash scripts/gripper_link.sh --status 2>&1 | tail -2)"
  echo "         ${GRIP_STATUS}"
  GRIP_OK=$(python3 - "${GRIP_STATUS}" <<'PY'
import json, re, sys
text = sys.argv[1]
matches = re.findall(r"\{.*\}", text)
if not matches:
    print("unknown")
    raise SystemExit(0)
try:
    data = json.loads(matches[-1])
except json.JSONDecodeError:
    print("unknown")
    raise SystemExit(0)
pos = data.get("position_mm")
if pos is None:
    print("unknown")
elif float(pos) < 35.0:
    print("dropped")
else:
    print("ok")
PY
)
  if [ "${GRIP_OK}" != "ok" ]; then
    if [ "${ALLOW_NO_GRASP}" -eq 0 ]; then
      echo "[resume] REFUSED：夹爪未确认夹紧（${GRIP_OK}，需要 position_mm >= 35）。"
      echo "         工件可能已经掉落或没夹住；请先人工确认，再决定是否用 --allow-no-grasp。"
      exit 1
    fi
    echo "[resume] 警告：夹爪未确认夹持（${GRIP_OK}），但 --allow-no-grasp 已给出，继续。"
  fi
fi

# --- 安全检查 2：可选重启驱动栈，随后再重挂 ---------------------------------
if [ "${RESTART}" = "auto" ]; then
  if python3 scripts/control_health.py 2>/dev/null | grep -q "health: {'sockets': True, 'controller': True, 'joint_states': True, 'robot_program': True}"; then
    echo "[resume] 四项门已健康 → 跳过驱动栈重启（要强制重启用 --restart）"
    RESTART=0
  else
    echo "[resume] 四项门不健康 → 需要重启驱动栈"
    RESTART=1
  fi
fi

if [ "${RESTART}" -eq 1 ]; then
  # 串行化：两个恢复同时跑会互相抢端口，机器人永远不回连（今天就是这么卡住的）
  LOCK="${REPO}/runtime/recover_driver.lock"
  exec 9>"${LOCK}"
  if ! flock -n 9; then
    echo "[resume] 另一个恢复流程正在重启驱动栈，请等它结束（锁 ${LOCK}）"
    exit 1
  fi
  echo "[resume] 重启驱动栈（recover_driver_stack.sh --timeout 120）"
  if ! "${REPO}/scripts/recover_driver_stack.sh" --timeout 120; then
    echo "[resume] FAILED：驱动栈没回来；不继续"
    exit 1
  fi
  python3 scripts/control_health.py --activate >/dev/null 2>&1 || true
  exec 9>&-            # 释放锁
else
  echo "[resume] 按要求跳过驱动栈重启"
fi

echo "[resume] 重发外部控制脚本（ensure_robot_ready.py --force）"
python3 scripts/ensure_robot_ready.py --force || {
  echo "[resume] FAILED：重挂失败（code=$?）；先看示教器状态，不要继续动臂"
  exit 1
}

# --- 续跑（自动继承上次速度档/力控模式，并确认常驻 C++17 融合执行器在线） ---
SAVED_SPEED=$(python3 -c "import json,sys;v=json.load(open(sys.argv[1])).get('max_joint_speed',0.0);print(f'{float(v):.4f}' if v else '')" "${STATE}" 2>/dev/null || true)
SAVED_FC=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1])).get('force_controller',''))" "${STATE}" 2>/dev/null || true)
SAVED_NBV=$(python3 -c "import json,sys;print(json.load(open(sys.argv[1])).get('nbv_mode',''))" "${STATE}" 2>/dev/null || true)
INHERITED=()
[ -n "${SAVED_SPEED}" ] && INHERITED+=(--max-joint-speed "${SAVED_SPEED}")
[ -n "${SAVED_FC}" ] && INHERITED+=(--force-controller "${SAVED_FC}")
[ -n "${SAVED_NBV}" ] && INHERITED+=(--nbv-mode "${SAVED_NBV}")

if ! pgrep -f cs625_persistent_planner_executor >/dev/null 2>&1; then
  echo "[resume] 拉起常驻 C++17 平滑融合执行器（严禁静默回退分段启停）"
  nohup ros2 run cs625_motion_adapter cs625_persistent_planner_executor \
    --ros-args -p execute:=true -p max_joint_speed_rad_s:=0.30 > "${REPO}/runtime/logs/persistent_executor.log" 2>&1 &
  sleep 2
fi

echo "[resume] 继续效率流程：run_task.py --resume ${INHERITED[*]}"
python3 -u scripts/run_task.py --scope "${SCOPE}" --mode "${MODE}" --world "${WORLD}" \
        --confirm --resume "${INHERITED[@]}" "${EXTRA[@]}"
status=$?
echo "[resume] run_task 退出码 ${status}"
if [ "${status}" -eq 0 ] && [ -f "${STATE}" ]; then
  echo "[resume] 注意：run_task 成功时应已清除续跑状态；若仍在，说明是本次又失败留下的"
fi
exit "${status}"
