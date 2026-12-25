#!/usr/bin/env bash
# 顶置 USB 相机（LRCP 1080P-60fps, VID_0C45&PID_6370）一键启停、提权休眠与状态回读脚本。
#
# 做什么
# ------
#   off    : 1) 停 WSL 侧 overhead_usb_observer_node 与 Windows 侧推流桥；
#            2) 若通过 usbipd 挂在 WSL 则先 detach；
#            3) 优先触发一次性注册的 Windows SYSTEM 计划任务 CS625_OverheadCam_Off（无 UAC），
#               未注册时回退直接 pnputil /disable-device；
#            4) 强制执行 pnputil /enum-devices 回读核验真实状态：未真正进入 Disabled/已禁用 时
#               返回非零退出码并显式报错，绝不伪造成功。
#   on     : 优先触发 CS625_OverheadCam_On 唤醒，回读确认 Started/已启动 后自动 usbipd attach。
#   status : 查询设备实例、pnputil 真实电源/启用状态及 SYSTEM 计划任务注册状态。
#
# 用法
# ----
#   bash scripts/overhead_usb_power.sh on
#   bash scripts/overhead_usb_power.sh off [--dry-run] [--allow-soft-off]
#   bash scripts/overhead_usb_power.sh status
set -u

ACTION="${1:-status}"
DRY=0
ALLOW_SOFT_OFF=0
shift || true
for arg in "$@"; do
  case "$arg" in
    --dry-run) DRY=1 ;;
    --allow-soft-off) ALLOW_SOFT_OFF=1 ;;
  esac
done

if [ -f "$HOME/.cs625_local.env" ]; then . "$HOME/.cs625_local.env"; fi

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PNPUTIL="/mnt/c/Windows/System32/pnputil.exe"
SCHTASKS="/mnt/c/Windows/System32/schtasks.exe"
USBIPD="/mnt/c/Program Files/usbipd-win/usbipd.exe"
PSH="/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe"
DEFAULT_VID_PID="${CS625_OVERHEAD_USB_VIDPID:-VID_0C45&PID_6370}"
INSTANCE_ID="${CS625_OVERHEAD_USB_ID:-}"
TASK_OFF="CS625_OverheadCam_Off"
TASK_ON="CS625_OverheadCam_On"

resolve_instance_id() {
  if [ -n "$INSTANCE_ID" ]; then
    printf '%s\n' "$INSTANCE_ID"
    return 0
  fi
  if [ -x "$PNPUTIL" ]; then
    local found
    found=$(timeout 6 "$PNPUTIL" /enum-devices /class Camera < /dev/null 2>/dev/null \
      | tr -d '\r' | grep -a -i "$DEFAULT_VID_PID" | awk '{print $NF}' | head -n 1 || true)
    if [ -n "$found" ]; then
      printf '%s\n' "$found"
      return 0
    fi
  fi
  printf '%s\n' 'USB\VID_0C45&PID_6370&MI_00\6&14eca329&0&0000'
}

ID="$(resolve_instance_id)"

# 读取 pnputil 原始输出并转码为 UTF-8（中文 Windows pnputil 默认输出 GBK/CP936）
query_pnp_raw() {
  [ -x "$PNPUTIL" ] || return 1
  timeout 6 "$PNPUTIL" /enum-devices /instanceid "$ID" < /dev/null 2>/dev/null \
    | python3 -c '
import sys
b = sys.stdin.buffer.read()
for enc in ("utf-8", "gb18030", "gbk"):
    try:
        s = b.decode(enc)
        break
    except UnicodeDecodeError:
        continue
else:
    s = b.decode("gb18030", errors="replace")
sys.stdout.write(s.replace("\r", ""))
' || true
}

parse_pnp_state() {
  local raw="$1"
  # 兼容英文与中文 Windows pnputil 输出：
  #   Status: Disabled / 状态: 已禁用 / Problem Code: 22 (0x16) [CM_PROB_DISABLED]
  #   Status: Started  / 状态: 已启动
  #   Status: Disconnected / 状态: 已断开连接
  if [ -z "$raw" ] || printf '%s\n' "$raw" | grep -qiE "No devices were found|找不到|未找到"; then
    printf 'NOT_FOUND\n'
  elif printf '%s\n' "$raw" | grep -qiE "(Status|状态)[[:space:]]*:[[:space:]]*(Disabled|已禁用)|CM_PROB_DISABLED|Problem Code[[:space:]]*:[[:space:]]*22|问题代码[[:space:]]*:[[:space:]]*22"; then
    printf 'DISABLED\n'
  elif printf '%s\n' "$raw" | grep -qiE "(Status|状态)[[:space:]]*:[[:space:]]*(Disconnected|已断开)"; then
    printf 'DISCONNECTED\n'
  elif printf '%s\n' "$raw" | grep -qiE "(Status|状态)[[:space:]]*:[[:space:]]*(Started|已启动)"; then
    printf 'STARTED\n'
  else
    printf 'UNKNOWN\n'
  fi
}

task_exists() {
  local tname="$1"
  [ -x "$SCHTASKS" ] || return 1
  timeout 5 "$SCHTASKS" /Query /TN "$tname" < /dev/null >/dev/null 2>&1
}

run_power_task() {
  local tname="$1"
  if ! task_exists "$tname"; then
    return 2
  fi
  timeout 8 "$SCHTASKS" /Run /TN "$tname" < /dev/null >/dev/null 2>&1
}

wait_for_state() {
  local want="$1"
  local max_tries="${2:-12}"
  local raw st
  for _i in $(seq 1 "$max_tries"); do
    raw="$(query_pnp_raw)"
    st="$(parse_pnp_state "$raw")"
    if [ "$st" = "$want" ] || { [ "$want" = "DISABLED" ] && [ "$st" = "DISCONNECTED" ]; }; then
      printf '%s\n' "$st"
      return 0
    fi
    sleep 0.5
  done
  raw="$(query_pnp_raw)"
  printf '%s\n' "$(parse_pnp_state "$raw")"
  return 1
}

win_install_hint() {
  local win_ps1
  win_ps1="$(wslpath -w "$REPO_ROOT/scripts/install_overhead_usb_power_tasks.ps1" 2>/dev/null || printf '%s' 'scripts\install_overhead_usb_power_tasks.ps1')"
  echo "  请在 Windows「以管理员身份运行 PowerShell」执行一次注册（此后永久免 UAC）：" >&2
  echo "    powershell -ExecutionPolicy Bypass -File \"$win_ps1\"" >&2
}

case "$ACTION" in
  status)
    if [ ! -x "$PNPUTIL" ]; then
      echo "[顶置USB] 未检测到 Windows pnputil.exe（非 WSL 环境）"
      exit 0
    fi
    RAW="$(query_pnp_raw)"
    ST="$(parse_pnp_state "$RAW")"
    T_OFF="未注册"; task_exists "$TASK_OFF" && T_OFF="已注册"
    T_ON="未注册";  task_exists "$TASK_ON"  && T_ON="已注册"
    echo "[顶置USB] 设备实例: $ID"
    echo "[顶置USB] 解析状态: $ST  |  SYSTEM 任务: Off=${T_OFF}, On=${T_ON}"
    printf '%s\n' "$RAW" | sed 's/^/  /'
    ;;

  off)
    if [ "$DRY" = "1" ]; then
      echo "[顶置USB] --dry-run：将停止 overhead_usb_observer_node / win_usb_cam_bridge，detach usbipd，触发 $TASK_OFF 并用 pnputil 回读核验 Disabled 状态（$ID）"
      exit 0
    fi
    # 1) 停止 WSL2 侧顶置相机 ROS 节点（按校验名停止，绝不用 pkill ros2）
    if [ -f "$REPO_ROOT/runtime/overhead_usb.pid" ]; then
      OPID="$(cat "$REPO_ROOT/runtime/overhead_usb.pid" 2>/dev/null | tr -d '[:space:]')"
      [ -n "${OPID:-}" ] && kill -INT "$OPID" 2>/dev/null || true
      rm -f "$REPO_ROOT/runtime/overhead_usb.pid"
    fi
    for UPID in $(pgrep -f "overhead_usb_observer_node" 2>/dev/null || true); do
      [ "$UPID" = "$$" ] && continue
      kill -INT "$UPID" 2>/dev/null || true
    done
    # 2) 停止 Windows 侧 60fps MJPEG 推流桥（若在跑）
    if [ -x "$PSH" ]; then
      timeout 8 "$PSH" -NoProfile -Command \
        "Get-CimInstance Win32_Process | Where-Object {\$_.CommandLine -like '*win_usb_cam_bridge*'} | ForEach-Object { Stop-Process -Id \$_.ProcessId -Force }" \
        < /dev/null >/dev/null 2>&1 || true
    fi
    # 3) 若当前通过 usbipd 挂载在 WSL，先安全卸载回 Windows
    if [ -x "$USBIPD" ]; then
      BUSID=$(timeout 5 "$USBIPD" list < /dev/null 2>/dev/null | tr -d '\r' \
        | awk '/0c45:6370/ && /Attached/ {print $1; exit}' || true)
      if [ -n "${BUSID:-}" ]; then
        timeout 8 "$USBIPD" detach --busid "$BUSID" < /dev/null >/dev/null 2>&1 || true
        sleep 0.8
      fi
    fi
    # 4) 执行禁用：优先触发 SYSTEM 计划任务（免 UAC），否则回退直接 pnputil
    if [ ! -x "$PNPUTIL" ]; then
      echo "[顶置USB] 未检测到 Windows pnputil.exe，仅完成 WSL 侧停流"
      exit 0
    fi

    CUR_ST="$(parse_pnp_state "$(query_pnp_raw)")"
    if [ "$CUR_ST" = "DISABLED" ] || [ "$CUR_ST" = "DISCONNECTED" ]; then
      echo "[顶置USB] ✓ 回读确认设备已处于低功耗/断开状态（$ID, state=$CUR_ST）"
      exit 0
    fi

    METHOD="none"
    if run_power_task "$TASK_OFF"; then
      METHOD="schtasks:$TASK_OFF"
    elif timeout 8 "$PNPUTIL" /disable-device "$ID" < /dev/null >/dev/null 2>&1; then
      METHOD="pnputil:direct"
    fi

    # 5) 强制 pnputil /enum-devices 回读核验（绝不伪造成功）
    FINAL_ST="$(wait_for_state DISABLED 12)"
    if [ "$FINAL_ST" = "DISABLED" ] || [ "$FINAL_ST" = "DISCONNECTED" ]; then
      echo "[顶置USB] ✓ 已停流并通过 pnputil 回读确认真实禁用休眠（$ID, method=$METHOD, state=$FINAL_ST）"
      exit 0
    fi

    echo "[顶置USB] ✗ 真实断电核验失败：pnputil 回读状态仍为 ${FINAL_ST}（未进入 Disabled；method=${METHOD}，仅停流未禁用硬件）" >&2
    win_install_hint
    if [ "$ALLOW_SOFT_OFF" = "1" ]; then
      echo "[顶置USB] 已指定 --allow-soft-off，放行退出 0" >&2
      exit 0
    fi
    exit 1
    ;;

  on)
    if [ "$DRY" = "1" ]; then
      echo "[顶置USB] --dry-run：将触发 $TASK_ON / pnputil 唤醒 $ID，回读确认 Started 后检查 usbipd attach 挂回 /dev/video0"
      exit 0
    fi
    if [ -x "$PNPUTIL" ]; then
      CUR_ST="$(parse_pnp_state "$(query_pnp_raw)")"
      if [ "$CUR_ST" != "STARTED" ]; then
        METHOD="none"
        if run_power_task "$TASK_ON"; then
          METHOD="schtasks:$TASK_ON"
        elif timeout 8 "$PNPUTIL" /enable-device "$ID" < /dev/null >/dev/null 2>&1; then
          METHOD="pnputil:direct"
        fi
        FINAL_ST="$(wait_for_state STARTED 12)"
        if [ "$FINAL_ST" = "STARTED" ]; then
          echo "[顶置USB] ✓ 已唤醒并通过 pnputil 回读确认在线（$ID, method=$METHOD, state=$FINAL_ST）"
        else
          echo "[顶置USB] ✗ 唤醒核验失败：pnputil 回读状态为 ${FINAL_ST}（期望 STARTED；method=${METHOD}）" >&2
          win_install_hint
          exit 1
        fi
      else
        echo "[顶置USB] ✓ 回读确认设备已在线（$ID, state=STARTED）"
      fi
    fi
    # 若 WSL2 下尚无 /dev/video0，自动通过 usbipd 挂回 WSL2（解决收工 detach 后开工掉线）
    if [ ! -e /dev/video0 ] && [ -x "$USBIPD" ]; then
      BUSID=$(timeout 6 "$USBIPD" list < /dev/null 2>/dev/null | tr -d '\r' \
        | awk '/0c45:6370/ {print $1; exit}' || true)
      if [ -n "${BUSID:-}" ]; then
        echo "[顶置USB] 检测到 0c45:6370 (BUSID=${BUSID}) 未挂入 WSL2，正在自动 usbipd attach..."
        timeout 12 "$USBIPD" attach --wsl --busid "$BUSID" < /dev/null >/dev/null 2>&1 || true
        for _w in 1 2 3 4 5 6 7 8 9 10; do
          [ -e /dev/video0 ] && break
          sleep 0.5
        done
      fi
    fi
    if [ -e /dev/video0 ]; then
      echo "[顶置USB] WSL2 /dev/video0 就绪"
    else
      echo "[顶置USB] 提示：Windows 侧设备已在线，但 WSL2 未检测到 /dev/video0（如需挂载请确认 usbipd bind --busid <BUSID>）"
    fi
    ;;

  *)
    echo "用法: bash scripts/overhead_usb_power.sh {on|off|status} [--dry-run] [--allow-soft-off]" >&2
    exit 2
    ;;
esac
