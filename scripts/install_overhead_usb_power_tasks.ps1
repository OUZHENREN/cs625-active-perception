# 一次性管理员安装脚本：注册 Windows SYSTEM 计划任务 CS625_OverheadCam_Off 与 CS625_OverheadCam_On，
# 使 WSL2 侧非提权脚本 (scripts/overhead_usb_power.sh / stop_all_drivers.sh) 可一键真实禁用/唤醒
# 顶置 USB 相机 (LRCP 1080P-60fps, VID_0C45&PID_6370) 并回读 pnputil 状态。
#
# 用法（在 Windows「以管理员身份运行 PowerShell」中执行一次即可）：
#   powershell -ExecutionPolicy Bypass -File "\\wsl.localhost\Ubuntu-24.04-CS625\home\oy\projects\cs625-active-perception\scripts\install_overhead_usb_power_tasks.ps1"

[CmdletBinding()]
param(
    [string]$VidPid = "VID_0C45&PID_6370",
    [string]$InstanceId = ""
)

$ErrorActionPreference = "Stop"
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8

# 1. 强制检查管理员权限
$identity  = [Security.Principal.WindowsIdentity]::GetCurrent()
$principal = New-Object Security.Principal.WindowsPrincipal($identity)
if (-not $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
    Write-Error "必须使用「以管理员身份运行」的 PowerShell 执行本脚本，才能注册 SYSTEM 计划任务。"
    exit 1
}

# 2. 解析当前顶置 USB 相机 Instance ID（支持动态匹配，换口也能工作）
function Resolve-CameraInstanceIds {
    param([string]$TargetVidPid, [string]$FallbackId)
    $ids = @()
    try {
        $pnp = Get-PnpDevice -ErrorAction SilentlyContinue | Where-Object {
            $_.InstanceId -like "*$TargetVidPid*" -and ($_.Class -eq "Camera" -or $_.Class -eq "Image" -or $_.InstanceId -like "*MI_00*")
        }
        if ($pnp) {
            $ids = @($pnp | Select-Object -ExpandProperty InstanceId -Unique)
        }
    } catch {}
    if (-not $ids -or $ids.Count -eq 0) {
        $raw = & pnputil.exe /enum-devices /class Camera 2>$null
        foreach ($line in $raw) {
            if ($line -match $TargetVidPid) {
                $parts = ($line.Trim() -split '\s+')
                if ($parts.Length -ge 1) {
                    $ids += $parts[-1]
                }
            }
        }
        $ids = @($ids | Select-Object -Unique)
    }
    if ((-not $ids -or $ids.Count -eq 0) -and $FallbackId) {
        $ids = @($FallbackId)
    }
    return $ids
}

$detected = @(Resolve-CameraInstanceIds -TargetVidPid $VidPid -FallbackId $InstanceId)
if (-not $InstanceId -and $detected.Count -gt 0) {
    $InstanceId = [string]$detected[0]
}
if (-not $InstanceId) {
    $InstanceId = "USB\VID_0C45&PID_6370&MI_00\6&14eca329&0&0000"
    Write-Warning "当前未检测到在线设备，使用默认 InstanceId=$InstanceId（任务运行时仍会按 $VidPid 动态枚举）。"
} else {
    Write-Host "[安装] 检测到顶置 USB 相机 InstanceId: $($detected -join ', ')" -ForegroundColor Cyan
}

# 3. 写入 SYSTEM 专用的防篡改执行脚本到 C:\ProgramData\CS625\
$helperDir  = "C:\ProgramData\CS625"
$helperPath = Join-Path $helperDir "overhead_usb_power_action.ps1"
if (-not (Test-Path $helperDir)) {
    New-Item -ItemType Directory -Path $helperDir -Force | Out-Null
}

$helperScript = @'
param(
    [Parameter(Mandatory=$true)]
    [ValidateSet("Off","On")]
    [string]$Action,
    [string]$VidPid = "VID_0C45&PID_6370",
    [string]$FallbackInstanceId = ""
)

$ErrorActionPreference = "Continue"
$statusFile = "C:\ProgramData\CS625\overhead_usb_last.json"

$ids = @()
try {
    $devs = Get-PnpDevice -ErrorAction SilentlyContinue | Where-Object {
        $_.InstanceId -like "*$VidPid*" -and ($_.Class -eq "Camera" -or $_.Class -eq "Image" -or $_.InstanceId -like "*MI_00*")
    }
    if ($devs) {
        $ids = @($devs | Select-Object -ExpandProperty InstanceId -Unique)
    }
} catch {}

if (-not $ids -or $ids.Count -eq 0) {
    $raw = & pnputil.exe /enum-devices /class Camera 2>$null
    foreach ($line in $raw) {
        if ($line -match $VidPid) {
            $toks = ($line.Trim() -split '\s+')
            if ($toks.Length -ge 1) { $ids += $toks[-1] }
        }
    }
    $ids = @($ids | Select-Object -Unique)
}
if ((-not $ids -or $ids.Count -eq 0) -and $FallbackInstanceId) {
    $ids = @($FallbackInstanceId)
}

$results = @()
foreach ($id in $ids) {
    if ($Action -eq "Off") {
        $out = (& pnputil.exe /disable-device "$id" 2>&1) -join "`n"
    } else {
        $out = (& pnputil.exe /enable-device "$id" 2>&1) -join "`n"
    }
    $rc = $LASTEXITCODE
    $enumOut = (& pnputil.exe /enum-devices /instanceid "$id" 2>&1) -join "`n"
    $results += [PSCustomObject]@{
        instance_id = $id
        exit_code   = $rc
        action_out  = $out
        enum_out    = $enumOut
    }
}

$payload = [PSCustomObject]@{
    timestamp = (Get-Date).ToString("o")
    action    = $Action
    vid_pid   = $VidPid
    devices   = $results
}
$payload | ConvertTo-Json -Depth 5 | Set-Content -Path $statusFile -Encoding UTF8
'@

[System.IO.File]::WriteAllText($helperPath, $helperScript, (New-Object System.Text.UTF8Encoding($true)))

# 锁定 helper 脚本权限：仅 SYSTEM 与 Administrators 可写，普通用户只读，避免计划任务提权被篡改
& icacls.exe $helperDir /inheritance:r /grant "SYSTEM:(OI)(CI)F" /grant "Administrators:(OI)(CI)F" /grant "Users:(OI)(CI)RX" | Out-Null
& icacls.exe $helperPath /inheritance:r /grant "SYSTEM:F" /grant "Administrators:F" /grant "Users:RX" | Out-Null

# 4. 注册两个 SYSTEM 计划任务（Off / On）并授予交互登录用户无 UAC 触发执行权（FRFX）
$service = New-Object -ComObject "Schedule.Service"
$service.Connect()
$rootFolder = $service.GetFolder("\")

# SDDL: SYSTEM Full, Administrators Full, Authenticated Users Read+Execute (允许 WSL 普通用户 schtasks /Run)
$taskSddl = "D:(A;;FA;;;SY)(A;;FA;;;BA)(A;;FRFX;;;AU)"

$taskSpecs = @(
    @{ Name = "CS625_OverheadCam_Off"; Action = "Off"; Desc = "CS625 disable overhead USB camera (low-power suspend)" },
    @{ Name = "CS625_OverheadCam_On";  Action = "On";  Desc = "CS625 enable overhead USB camera" }
)

foreach ($spec in $taskSpecs) {
    $tname = $spec.Name
    $actArg = "-NoProfile -NonInteractive -WindowStyle Hidden -ExecutionPolicy Bypass -File `"$helperPath`" -Action $($spec.Action) -VidPid `"$VidPid`" -FallbackInstanceId `"$InstanceId`""

    $action        = New-ScheduledTaskAction -Execute "powershell.exe" -Argument $actArg
    $principalTask = New-ScheduledTaskPrincipal -UserId "NT AUTHORITY\SYSTEM" -LogonType ServiceAccount -RunLevel Highest
    $settings      = New-ScheduledTaskSettingsSet -AllowStartIfOnBatteries -DontStopIfGoingOnBatteries -MultipleInstances IgnoreNew -ExecutionTimeLimit (New-TimeSpan -Minutes 2)

    Register-ScheduledTask -TaskName $tname -Action $action -Principal $principalTask -Settings $settings -Description $spec.Desc -Force | Out-Null

    # 应用 SDDL 使普通用户（含 WSL 调用 schtasks.exe）可直接 /Run 无需 UAC
    $comTask = $rootFolder.GetTask("\$tname")
    $comTask.SetSecurityDescriptor($taskSddl, 0)
    Write-Host "[安装] ✓ 已注册计划任务 \$tname (NT AUTHORITY\SYSTEM, 已授权普通用户触发)" -ForegroundColor Green
}

Write-Host ""
Write-Host "================ 安装完成 ================" -ForegroundColor Green
Write-Host "任务名称 : CS625_OverheadCam_Off / CS625_OverheadCam_On"
Write-Host "目标设备 : $VidPid ($InstanceId)"
Write-Host "辅助脚本 : $helperPath (已锁写权限)"
Write-Host ""
Write-Host "请在 WSL 中运行以下两条命令验证无 UAC 真实断电与唤醒：" -ForegroundColor Yellow
Write-Host "  bash scripts/overhead_usb_power.sh off && bash scripts/overhead_usb_power.sh status"
Write-Host "  bash scripts/overhead_usb_power.sh on  && bash scripts/overhead_usb_power.sh status"
