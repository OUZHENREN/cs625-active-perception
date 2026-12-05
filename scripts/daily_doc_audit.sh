#!/usr/bin/env bash
# scripts/daily_doc_audit.sh -- 每日文档命名、目录归位与一致性巡检脚本。
#
# 用途：
#   调用 scripts/check_docs.py 对全仓 docs/ 做定期体检（含命名规范、目录归位、
#   反向链接、手册编号、agent_memory 常量、TODO 结构与工作日志时间戳），
#   并将报告写入 runtime/doc_audit/YYYY-MM-DD.log 与 latest.log（超过 30 天的旧回执自动归档至 archive/YYYY-MM/，不删除）。
#
# 用法：
#   bash scripts/daily_doc_audit.sh                # 完整巡检并打印摘要
#   bash scripts/daily_doc_audit.sh --naming-only  # 仅查文档命名与目录归位
#   bash scripts/daily_doc_audit.sh --quiet        # 仅在失败时输出详情（适合定时任务）
#   bash scripts/daily_doc_audit.sh --install-hint # 打印 Windows 任务计划 / WSL cron 注册命令
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd -- "${script_dir}/.." && pwd)"
audit_dir="${repo_root}/runtime/doc_audit"

QUIET=0
NAMING_ONLY=0
for arg in "$@"; do
  case "${arg}" in
    --quiet) QUIET=1 ;;
    --naming-only) NAMING_ONLY=1 ;;
    --install-hint)
      distro="${WSL_DISTRO_NAME:-Ubuntu-24.04-CS625}"
      cat <<EOF
# 方式 A（推荐，Windows 宿主机每天 09:00 自动触发，不依赖 WSL 常驻 cron）：
# 在 Windows PowerShell 中执行一次即可注册每日计划任务：
schtasks /Create /SC DAILY /ST 09:00 /TN "CS625_Daily_Doc_Audit" /TR "wsl.exe -d ${distro} -- bash ${repo_root}/scripts/daily_doc_audit.sh --quiet" /F

# 查看/删除计划任务：
schtasks /Query /TN "CS625_Daily_Doc_Audit"
schtasks /Delete /TN "CS625_Daily_Doc_Audit" /F

# 方式 B（若在 WSL 内开启了 cron 服务：sudo service cron start）：
# crontab -e 加入以下一行（每天 09:00 执行）：
0 9 * * * /usr/bin/env bash ${repo_root}/scripts/daily_doc_audit.sh --quiet
EOF
      exit 0
      ;;
    -h|--help)
      sed -n '2,15p' "${BASH_SOURCE[0]}"
      exit 0
      ;;
    *)
      echo "[daily_doc_audit] 未知参数: ${arg}" >&2
      exit 2
      ;;
  esac
done

mkdir -p "${audit_dir}"
today="$(date +%Y-%m-%d)"
stamp="$(date '+%Y-%m-%d %H:%M:%S')"
log_file="${audit_dir}/${today}.log"
latest_link="${audit_dir}/latest.log"

cmd=(python3 "${repo_root}/scripts/check_docs.py")
if [[ "${NAMING_ONLY}" == "1" ]]; then
  cmd+=(--naming-only)
fi

cd "${repo_root}"
set +e
output="$("${cmd[@]}" 2>&1)"
rc=$?
set -e

{
  echo "=== CS625 Daily Doc Audit (${stamp}) ==="
  echo "cmd: ${cmd[*]}"
  echo "exit_code: ${rc}"
  echo "---"
  printf '%s\n' "${output}"
} > "${log_file}"
cp -f "${log_file}" "${latest_link}"

# 超过 30 天的旧巡检回执按月移入 runtime/doc_audit/archive/YYYY-MM/ 留存（不删除）
while IFS= read -r -d '' old_log; do
  base="$(basename "${old_log}")"
  ym="${base:0:7}"
  mkdir -p "${audit_dir}/archive/${ym}"
  mv -f "${old_log}" "${audit_dir}/archive/${ym}/${base}"
done < <(find "${audit_dir}" -maxdepth 1 -type f -name '20*.log' -mtime +30 -print0 2>/dev/null)

if [[ "${rc}" -eq 0 ]]; then
  if [[ "${QUIET}" == "0" ]]; then
    echo "[daily_doc_audit] PASS (${stamp}) -> ${log_file}"
  fi
  exit 0
else
  echo "[daily_doc_audit] FAIL (rc=${rc}, ${stamp}) -> ${log_file}" >&2
  printf '%s\n' "${output}" >&2
  exit "${rc}"
fi
