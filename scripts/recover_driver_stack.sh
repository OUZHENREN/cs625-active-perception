#!/usr/bin/env bash
# Restart the real-machine driver stack and wait until motion is possible again.
#
# Why (owner, 2026-11-07): every protective stop leaves the robot in a state where it
# accepts goals without executing them ("NO_MOTION" with safety=1, robot=7, three ESTAB
# channels and an active controller).  Nothing on this side revives it except a full driver
# restart -- measured six times on 2026-11-05, each time costing a manual restart.
#
# What it does:
#   1. SIGINT the launch process group (verified PID, never a wildcard kill);
#   2. wait for the driver node to disappear;
#   3. relaunch the same command as a detached process, appending to /tmp/cs625_driver.log;
#   4. poll until: driver process alive + arm_controller active + 3 reverse-control channels;
#   5. exit 0 on success, 1 on timeout (with the reason printed).
#
# Usage:
#   scripts/recover_driver_stack.sh [--timeout 120] [--quiet]
#
# Environment overrides (both required, machine-local values live in
# ~/.cs625_local.env -- no hardcoded IPs in this repository):
#   CS625_ROBOT_IP   robot controller address
#   CS625_HOST_IP    the address advertised to the robot
set -u

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -f "${HOME}/.cs625_local.env" ]; then
  # shellcheck disable=SC1091
  . "${HOME}/.cs625_local.env"
fi
TIMEOUT=120
QUIET=0
while [ $# -gt 0 ]; do
  case "$1" in
    --timeout) TIMEOUT="$2"; shift 2 ;;
    --quiet)   QUIET=1; shift ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done

ROBOT_IP="${CS625_ROBOT_IP:-}"
HOST_IP="${CS625_HOST_IP:-}"
if [ -z "$ROBOT_IP" ]; then
  echo "[恢复] CS625_ROBOT_IP 未设置，请写进 ~/.cs625_local.env" >&2
  exit 1
fi
if [ -z "$HOST_IP" ]; then
  echo "[恢复] CS625_HOST_IP 未设置，请写进 ~/.cs625_local.env" >&2
  exit 1
fi
LOG=/tmp/cs625_driver.log
say() { [ "$QUIET" -eq 1 ] || echo "$@"; }

reverse_channels() {
  local count=0
  local estab
  estab="$(ss -tn 2>/dev/null | awk '$1 == "ESTAB"')"
  for port in 50001 50003 50004; do
    if printf '%s\n' "$estab" | grep -qE ":${port} "; then
      count=$((count + 1))
    fi
  done
  echo "$count"
}

driver_pid() {
  ps -eo pid,cmd | awk '/eli_ros2_control_no[d]e/ {print $1; exit}'
}

launch_pid() {
  ps -eo pid,cmd | awk '/ros2 laun[c]h cs625_bringup/ {print $1; exit}'
}

say "[recover] stopping the driver stack"
pid="$(launch_pid)"
if [ -n "${pid}" ]; then
  kill -INT "${pid}" 2>/dev/null || true
  for _ in $(seq 1 20); do
    sleep 1
    [ -z "$(driver_pid)" ] && break
  done
fi
if [ -n "$(driver_pid)" ]; then
  say "[recover] driver still alive after SIGINT; sending a second SIGINT"
  kill -INT "$(driver_pid)" 2>/dev/null || true
  sleep 5
fi
if [ -n "$(driver_pid)" ]; then
  say "[recover] FAILED: the driver node will not stop"
  exit 1
fi

say "[recover] relaunching (log: ${LOG})"
# shellcheck disable=SC1091
source "${REPO}/scripts/source_dev_env.sh" --full >/dev/null 2>&1
mkdir -p "${REPO}/runtime"
setsid nohup env CS625_HOST_IP="${HOST_IP}" ros2 launch cs625_bringup real_base.launch.py \
  launch_driver:=true \
  robot_ip:="${ROBOT_IP}" \
  local_ip:="${HOST_IP}" \
  description_package:=eli_cs_robot_description \
  description_file:="${REPO}/install/cs625_ap_description/share/cs625_ap_description/urdf/cs625_active_perception.urdf.xacro" \
  headless_mode:=true launch_moveit:=true launch_rviz:=false \
  launch_sensor_adapter:=false activate_joint_controller:=false \
  execute:=false require_confirmation:=true \
  >>"${LOG}" 2>&1 &
echo $! > "${REPO}/runtime/driver.pgid"
say "[recover] waiting for readiness (up to ${TIMEOUT}s)"

deadline=$(( $(date +%s) + TIMEOUT ))
activated=0
while [ "$(date +%s)" -lt "${deadline}" ]; do
  sleep 5
  alive="$(driver_pid)"
  channels="$(reverse_channels)"
  if [ -n "${alive}" ] && [ "${channels}" -ge 3 ] && [ "${activated}" -eq 0 ]; then
    if python3 "${REPO}/scripts/control_health.py" --activate >/dev/null 2>&1; then
      activated=1
    fi
  fi
  controller="$(ros2 control list_controllers --controller-manager /eli_ros2_control_node 2>/dev/null \
                | awk '/arm_controller/ {print $NF; exit}')"
  say "   driver=${alive:-none} channels=${channels}/3 controller=${controller:-?}"
  if [ -n "${alive}" ] && [ "${channels}" -ge 3 ] && [ "${controller}" = "active" ]; then
    python3 "${REPO}/scripts/set_speed_slider.py" || echo "[recover] 警告：速度滑块未设置成功"
    python3 "${REPO}/scripts/apply_real_cell_scene.py" --include-tables --table-margin-mm 20 >/dev/null 2>&1 \
      || echo "[recover] 警告：碰撞场景未加载成功"
    say "[recover] READY"
    exit 0
  fi
done

say "[recover] TIMEOUT after ${TIMEOUT}s"
say "   driver=$(driver_pid)"
say "   channels=$(reverse_channels)/3"
say "   If the channels are 0 while the driver is alive, the robot is not dialling back:"
say "   check the pendant (program running) and the Windows firewall for 50001/50003/50004."
exit 1
