#!/usr/bin/env bash
# Mirror a tracked document into the personal Obsidian vault.
#
# Usage:
#   scripts/sync_worklog.sh docs/worklogs/2026-09-16_WORKLOG_<TOPIC>.md
#   scripts/sync_worklog.sh docs/plans/<file>.md --to 01_研究规划
#
# --to <folder> redirects the copy to a SIBLING folder of the project folder that
# holds the work-log directory (e.g. 01_研究规划 next to 02_CS625项目).  Plans and
# manuals live there so they are not mixed in with the daily work logs.
#
# Destination resolution order:
#   1. $CS625_OBSIDIAN_WORKLOG_DIR from the environment;
#   2. CS625_OBSIDIAN_WORKLOG_DIR from ${HOME}/.cs625_local.env;
#   3. otherwise fail with instructions.
#
# The vault location is machine-local configuration and is deliberately not
# stored in this repository, for the same reason as the robot address.  When the
# vault drive is not mounted, this script fails loudly instead of silently
# skipping the mirror step.
set -euo pipefail
# 2026-12-17：WSL 的 PATH 有时不含 /mnt/c/...，Windows 侧 exe 按绝对路径兜底
if ! command -v powershell.exe >/dev/null 2>&1; then
  for cand in /mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe /mnt/c/Windows/System32/powershell.exe; do
    [ -x "$cand" ] && { PSH="$cand"; break; }
  done
fi
PSH="${PSH:-powershell.exe}"


readonly env_file="${HOME}/.cs625_local.env"

die() {
  echo "ERROR: $*" >&2
  exit 1
}

target_sibling=""
if [[ $# -eq 3 && "$2" == "--to" ]]; then
  source_file="$1"
  target_sibling="$3"
elif [[ $# -eq 1 ]]; then
  source_file="$1"
else
  echo "Usage: $0 <file> [--to <sibling-folder>]" >&2
  echo "  e.g. $0 docs/worklogs/2026-09-16_WORKLOG_GAZEBO_VISUALS_AND_SIM_REAL_BASES.md" >&2
  echo "       $0 docs/plans/2026-11-03_PLAN_X.md --to 01_研究规划" >&2
  exit 2
fi
[[ -f "${source_file}" ]] || die "work log not found: ${source_file}"

base_name="$(basename "${source_file}")"
# Two accepted shapes: dated work logs (YYYY-MM-DD_TOPIC.md) and the monthly plans
# introduced on 2026-11-08 (YYYY-MM.md, one file per month, see docs/plans/2026-10.md).
if [[ ! "${base_name}" =~ ^([0-9]{4}-[0-9]{2}-[0-9]{2}_|[0-9]{4}-[0-9]{2}\.) ]]; then
  die "filename must start with YYYY-MM-DD_ or YYYY-MM.: ${base_name}"
fi

# Mirror to Obsidian with a readable Chinese filename derived from the document's H1
# while leaving the WSL source filename completely untouched.
dest_name="${base_name}"
if [[ -z "${target_sibling}" ]] && command -v python3 >/dev/null 2>&1; then
  dest_name="$(python3 - "${source_file}" "${base_name}" <<'PYEOF'
import re, sys
from pathlib import Path

src = Path(sys.argv[1])
base = sys.argv[2]
stem = base[:-3] if base.endswith(".md") else base
m_date = re.match(r"^(\d{4}-\d{2}-\d{2})_", stem)
if not m_date or re.search(r"[\u4e00-\u9fff]", stem):
    print(base)
    sys.exit(0)
h1 = ""
for line in src.read_text(encoding="utf-8", errors="ignore").splitlines()[:35]:
    if line.startswith("# "):
        h1 = line[2:].strip()
        break
if not h1 or not re.search(r"[\u4e00-\u9fff]", h1):
    print(base)
    sys.exit(0)
t = h1.strip()
t = re.sub(r"^\d{4}-\d{2}-\d{2}[\s：:｜|—–-]*", "", t)
t = re.sub(r"[\s（(—–-]*\d{4}-\d{2}-\d{2}[）)]*$", "", t)
t = re.sub(r"^(?:工作日志|WORKLOG(?:\s+[A-Z0-9_]+)?)\s*(?:\d{4}-\d{2}-\d{2})?[\s：:｜|—–-]*", "", t, flags=re.I)
if not t or not re.search(r"[\u4e00-\u9fff]", t):
    t = "工作日志"
t = re.sub(r"\s*[/\\]\s*", "·", t)
t = re.sub(r"\s*[:：]\s*", "——", t)
t = re.sub(r'[*?"<>|#\[\]\^]', " ", t)
t = re.sub(r"\s+", " ", t).strip(" .-_")
if len(t) > 65:
    t = t[:65].rstrip(" .-_、，,·—")
print(f"{m_date.group(1)}_{t}.md")
PYEOF
)"
fi

# The local env file only holds machine-local values; loading it is best effort.
if [[ -z "${CS625_OBSIDIAN_WORKLOG_DIR:-}" && -f "${env_file}" ]]; then
  # shellcheck disable=SC1090
  . "${env_file}"
fi

# A sibling target is resolved against the folder that CONTAINS the project
# folder, so it stays correct wherever the vault is mounted.
if [[ -n "${target_sibling}" ]]; then
  project_folder="$(dirname "${CS625_OBSIDIAN_WORKLOG_DIR%/}")"       # .../02_CS625项目
  destination_directory="$(dirname "${project_folder}")/${target_sibling}"
else
  destination_directory="${CS625_OBSIDIAN_WORKLOG_DIR:-}"
fi
if [[ -z "${destination_directory}" ]]; then
  {
    echo "ERROR: CS625_OBSIDIAN_WORKLOG_DIR is not set."
    echo "       Add this line to ${env_file}:"
    echo "         CS625_OBSIDIAN_WORKLOG_DIR=\"<vault work-log directory>\""
  } >&2
  exit 3
fi

if [[ ! -d "${destination_directory}" ]]; then
  # The vault usually lives on a WSL-unmounted Windows drive (H:), so the native
  # path above does not exist inside WSL even though the vault is perfectly
  # reachable.  Rather than failing, hand the copy to Windows PowerShell, which
  # reads the file straight out of the distribution (\\wsl.localhost\...).  The
  # Windows path is derived from the same configured value, so there is still one
  # place to edit when the vault moves.
  if [ -n "${PSH:-}" ] && command -v wslpath >/dev/null 2>&1 \
     && [[ "${destination_directory}" =~ ^/mnt/([a-zA-Z])/(.*)$ ]]; then
    drive="${BASH_REMATCH[1]^^}"
    rest="${BASH_REMATCH[2]}"
    windows_directory="${drive}:\\${rest//\//\\}"
    windows_source="$(wslpath -w "${source_file}")"
    windows_destination="${windows_directory}\\${dest_name}"
    windows_legacy="${windows_directory}\\${base_name}"

    ps1="$(mktemp --suffix=.ps1)"
    trap 'rm -f "${ps1}"' EXIT
    {
      printf '\xef\xbb\xbf'          # BOM: Windows PowerShell 5.1 needs it for UTF-8
      printf '$ErrorActionPreference = "Stop"\n'
      printf '$src = %s\n' "'${windows_source//\'/\'\'}'"
      printf '$dst = %s\n' "'${windows_destination//\'/\'\'}'"
      printf '$old = %s\n' "'${windows_legacy//\'/\'\'}'"
      printf 'if (-not (Test-Path -LiteralPath (Split-Path -Parent $dst))) {\n'
      printf '  Write-Output ("ERROR: Obsidian work-log directory does not exist: " + (Split-Path -Parent $dst))\n'
      printf '  exit 4\n'
      printf '}\n'
      printf 'Copy-Item -LiteralPath $src -Destination $dst -Force\n'
      printf '$a = (Get-FileHash -LiteralPath $src -Algorithm SHA256).Hash\n'
      printf '$b = (Get-FileHash -LiteralPath $dst -Algorithm SHA256).Hash\n'
      printf 'if ($a -ne $b) { Write-Output "ERROR: checksum mismatch after copying"; exit 5 }\n'
      printf 'if (($old -ne $dst) -and (Test-Path -LiteralPath $old)) { Remove-Item -LiteralPath $old -Force }\n'
      printf 'Write-Output ("synced: " + $dst)\n'
      printf 'Write-Output ("sha256: " + $b)\n'
    } >"${ps1}"

    echo "vault drive is not mounted in WSL; copying through Windows PowerShell"
    if ! "$PSH" -NoProfile -ExecutionPolicy Bypass -File "$(wslpath -w "${ps1}")" \
         | tr -d '\r'; then
      die "PowerShell copy of ${dest_name} failed"
    fi
    echo "  from ${source_file}"
    echo "  to   ${windows_destination}"
    exit 0
  fi

  {
    echo "ERROR: Obsidian work-log directory does not exist:"
    echo "       ${destination_directory}"
    echo "       Mount the vault drive first, then re-run this script."
  } >&2
  exit 4
fi

cp "${source_file}" "${destination_directory}/${dest_name}"

if command -v sha256sum >/dev/null 2>&1; then
  source_hash="$(sha256sum < "${source_file}" | cut -d' ' -f1)"
  target_hash="$(sha256sum < "${destination_directory}/${dest_name}" | cut -d' ' -f1)"
  if [[ "${source_hash}" != "${target_hash}" ]]; then
    die "checksum mismatch after copying ${dest_name}"
  fi
fi

if [[ "${dest_name}" != "${base_name}" && -f "${destination_directory}/${base_name}" ]]; then
  rm -f "${destination_directory}/${base_name}"
fi

echo "synced work log:"
echo "  from ${source_file}"
echo "  to   ${destination_directory}/${dest_name}"