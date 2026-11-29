#!/bin/bash
# Light controller recovery (2026-11-03 split).
# ONLY re-sends the external_control script and restores the speed slider.
# It NEVER deactivates the controller: a deactivate/activate cycle releases the
# servo for a moment, which let the arm drop 16 mm under a 6.8 kg payload on
# 2026-11-03.  When this light recovery is not enough, the operator must decide
# whether to run scripts/recover_control_full.sh.
# Usage: source_env; bash scripts/recover_control.sh
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${REPO}" || exit 1
# shellcheck disable=SC1091
source "${REPO}/scripts/source_dev_env.sh" --full || exit 1
resp="$(timeout 20 ros2 service call /io_and_status_controller/resend_external_script std_srvs/srv/Trigger "{}" 2>&1)" || {
  echo "FAIL: resend_external_script 调用异常: ${resp}" >&2
  exit 1
}
if ! printf '%s\n' "$resp" | grep -qE "success=(True|true)|success:[[:space:]]*true"; then
  echo "FAIL: resend_external_script 返回未成功: ${resp}" >&2
  exit 1
fi
sleep 1
# 2026-11-20：滑块按我们的关节速度上限换算（scripts/set_speed_slider.py），
# 不再写死 100%。失控跳变时这是唯一还生效的物理限速。
python3 scripts/set_speed_slider.py || echo "警告：速度滑块未设置成功"
echo "control recovered (light: resend + speed slider only)"
