"""WSL → Windows 可执行文件定位（PATH 里没有 /mnt/c/... 时的兜底）。

为什么需要：WSL 的 Windows 路径通常由 shell 启动脚本追加到 PATH；但任务终端、
非登录 shell、或某些 IDE 里 PATH 可能没有 `/mnt/c/...`，于是 `powershell.exe`
解析失败，表现为"力传感器启动失败 / 夹爪 no powershell"，而实际设备与 PowerShell
都在。这里统一按"先 PATH，再绝对路径"查找，避免这类环境差异造成误判。
"""
from __future__ import annotations
import os
import shutil

_WINDOWS_DIRS = (
    "/mnt/c/Windows/System32/WindowsPowerShell/v1.0",
    "/mnt/c/Windows/System32",
)


def powershell_path() -> str | None:
    """返回可执行的 powershell.exe 路径；找不到返回 None。"""
    found = shutil.which("powershell.exe") or shutil.which("powershell")
    if found:
        return found
    for directory in _WINDOWS_DIRS:
        candidate = os.path.join(directory, "powershell.exe")
        if os.path.exists(candidate):
            return candidate
    return None
