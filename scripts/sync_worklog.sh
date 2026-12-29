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
stars_override=""
source_file=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --to)
      [[ $# -ge 2 ]] || die "--to requires a sibling folder name"
      target_sibling="$2"
      shift 2
      ;;
    --stars)
      [[ $# -ge 2 ]] || die "--stars requires 0, 1, 2, or 3"
      [[ "$2" =~ ^[0-3]$ ]] || die "--stars must be 0, 1, 2, or 3 (got: $2)"
      stars_override="$2"
      shift 2
      ;;
    -h|--help)
      echo "Usage: $0 <file> [--to <sibling-folder>] [--stars 0|1|2|3]"
      exit 0
      ;;
    -*)
      die "unknown option: $1"
      ;;
    *)
      [[ -z "${source_file}" ]] || die "unexpected extra argument: $1"
      source_file="$1"
      shift
      ;;
  esac
done
if [[ -z "${source_file}" ]]; then
  echo "Usage: $0 <file> [--to <sibling-folder>] [--stars 0|1|2|3]" >&2
  echo "  e.g. $0 docs/worklogs/2026-12/2026-12-29_WORKLOG_MILESTONE.md --stars 3" >&2
  echo "       $0 docs/plans/2026-12-29_PLAN_X.md --to 01_研究规划" >&2
  exit 2
fi
[[ -f "${source_file}" ]] || die "work log not found: ${source_file}"

base_name="$(basename "${source_file}")"
# Accepted shapes: optional leading ⭐~⭐⭐⭐ + dated work logs/plans (YYYY-MM-DD_TOPIC.md)
# or monthly plans (YYYY-MM.md). Strip up to 3 leading ⭐ cleanly (locale-independent).
stripped_name="${base_name#⭐}"
stripped_name="${stripped_name#⭐}"
stripped_name="${stripped_name#⭐}"
if [[ ! "${stripped_name}" =~ ^([0-9]{4}-[0-9]{2}-[0-9]{2}_|[0-9]{4}-[0-9]{2}\.) ]]; then
  die "filename must start with [⭐..⭐]YYYY-MM-DD_ or [⭐..⭐]YYYY-MM.: ${base_name}"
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

# Mirror work logs AND plans (--to 01_研究规划) to Obsidian with a readable Chinese filename
# derived from the document's H1 while leaving the WSL source filename untouched.
# Star priority (⭐~⭐⭐⭐, max 3) follows WSL source filename/H1 first (or existing Obsidian
# starred copy) and is ALWAYS placed at the very front as a leading prefix:
#   ⭐⭐⭐2026-12-20_中文标题.md
dest_name="${base_name}"
dest_core="${base_name}"
if command -v python3 >/dev/null 2>&1; then
  IFS=$'\t' read -r dest_name dest_core < <(python3 - "${source_file}" "${base_name}" "${destination_directory}" "${stars_override}" <<'PYEOF'
import re, sys
from pathlib import Path

src = Path(sys.argv[1])
base = sys.argv[2]
dest_dir_arg = sys.argv[3] if len(sys.argv) > 3 else ""
stars_override = sys.argv[4] if len(sys.argv) > 4 else ""
stem = base[:-3] if base.endswith(".md") else base

# 1. Extract leading or post-date stars from WSL source filename (max 3)
stars = ""
m_lead = re.match(r"^(⭐{1,3})[_\s]*(.*)$", stem)
if m_lead:
    stars = m_lead.group(1)
    stem_clean = m_lead.group(2)
else:
    stem_clean = stem

m_date = re.match(r"^(\d{4}-\d{2}-\d{2})_(.*)$", stem_clean)
m_month = re.match(r"^(\d{4}-\d{2})$", stem_clean)
if m_date:
    date_part, rest_stem = m_date.group(1), m_date.group(2)
    m_post = re.match(r"^(⭐{1,3})[_\s]*(.*)$", rest_stem)
    if m_post and not stars:
        stars = m_post.group(1)
        rest_stem = m_post.group(2)
elif m_month:
    date_part, rest_stem = m_month.group(1), ""
else:
    print(f"{base}\t{base}")
    sys.exit(0)

# 2. Read H1 for Chinese title and optional stars
h1 = ""
for line in src.read_text(encoding="utf-8", errors="ignore").splitlines()[:35]:
    if line.startswith("# "):
        h1 = line[2:].strip()
        break

if not stars and h1:
    m_h1_star = re.search(r"(⭐{1,3})", h1)
    if m_h1_star:
        stars = m_h1_star.group(1)

# Explicit CLI --stars 0|1|2|3 always wins
if stars_override != "":
    stars = "⭐" * int(stars_override)

# Build clean unstarred core name
if re.search(r"[\u4e00-\u9fff]", rest_stem):
    core = f"{date_part}_{rest_stem}.md"
elif not h1 or not re.search(r"[\u4e00-\u9fff]", h1):
    core = f"{date_part}_{rest_stem}.md" if m_date else f"{date_part}.md"
else:
    t = h1.strip()
    t = re.sub(r"⭐+", "", t).strip()
    t = re.sub(r"^\d{4}-\d{2}(?:-\d{2})?[\s：:｜|—–-]*", "", t)
    t = re.sub(r"[\s（(—–-]*\d{4}-\d{2}(?:-\d{2})?[）)]*$", "", t)
    t = re.sub(r"^(?:工作日志|WORKLOG(?:\s+[A-Z0-9_]+)?)\s*(?:\d{4}-\d{2}-\d{2})?[\s：:｜|—–-]*", "", t, flags=re.I)
    if not t or not re.search(r"[\u4e00-\u9fff]", t):
        t = "工作日志"
    t = re.sub(r"\s*[/\\]\s*", "·", t)
    t = re.sub(r"\s*[:：]\s*", "——", t)
    t = re.sub(r'[*?"<>|#\[\]\^]', " ", t)
    t = re.sub(r"\s+", " ", t).strip(" .-_")
    if len(t) > 65:
        t = t[:65].rstrip(" .-_、，,·—")
    core = f"{date_part}_{t}.md"

# Preserve existing leading/mid-star level in Obsidian if neither file/H1 nor --stars specified
if stars_override == "" and not stars and dest_dir_arg:
    dest_dir = Path(dest_dir_arg)
    if dest_dir.is_dir():
        for s_cand in ("⭐⭐⭐", "⭐⭐", "⭐"):
            if (dest_dir / f"{s_cand}{core}").exists() or (dest_dir / f"{s_cand}_{core}").exists():
                stars = s_cand
                break
            if m_date and (dest_dir / f"{date_part}_{s_cand}{core[len(date_part)+1:]}").exists():
                stars = s_cand
                break

print(f"{stars}{core}\t{core}")
PYEOF
)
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

# Clean up superseded English, unstarred, mid-starred, or differently-starred duplicates
for old_cand in \
  "${base_name}" \
  "${dest_core}" \
  "⭐${dest_core}" "⭐⭐${dest_core}" "⭐⭐⭐${dest_core}" \
  "⭐_${dest_core}" "⭐⭐_${dest_core}" "⭐⭐⭐_${dest_core}"; do
  if [[ "${old_cand}" != "${dest_name}" && -f "${destination_directory}/${old_cand}" ]]; then
    rm -f "${destination_directory}/${old_cand}"
  fi
done
if [[ "${dest_core}" =~ ^([0-9]{4}-[0-9]{2}-[0-9]{2})_(.*)$ ]]; then
  _d="${BASH_REMATCH[1]}"
  _r="${BASH_REMATCH[2]}"
  for _s in "⭐" "⭐⭐" "⭐⭐⭐"; do
    _mid="${_d}_${_s}${_r}"
    if [[ "${_mid}" != "${dest_name}" && -f "${destination_directory}/${_mid}" ]]; then
      rm -f "${destination_directory}/${_mid}"
    fi
  done
fi

echo "synced work log:"
echo "  from ${source_file}"
echo "  to   ${destination_directory}/${dest_name}"