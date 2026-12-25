#!/usr/bin/env python3
"""Single authoritative physical HITBOT gripper bridge client (TCP :7500 -> PowerShell fallback).

Replaces broken/nonexistent `scripts/gripper_ctl.py` calls and eliminates duplicate bridge logic
across recovery scripts (`return_workpiece_to_table.py`, etc.).
"""

from __future__ import annotations

import pathlib
import socket
import subprocess
from typing import Any

GRIPPER_PS1 = r"C:\Users\Public\hitbot_cmd.ps1"
BRIDGE_PORT = 7500


def _detect_win_host() -> str:
    try:
        for ln in pathlib.Path("/etc/resolv.conf").read_text(encoding="utf-8").splitlines():
            if ln.strip().startswith("nameserver"):
                return ln.split()[1].strip()
    except Exception:
        pass
    return "127.0.0.1"


def send_gripper_command(
    command: str,
    *,
    width_mm: float | None = None,
    speed: float | None = None,
    current: float = 0.1,
    timeout_s: float = 12.0,
) -> dict[str, Any]:
    """Send command (`status`, `init`, `grip`, `close`, `open`) to physical HITBOT gripper.

    Fast path: persistent Windows TCP bridge (`hitbot_bridge.ps1` on port 7500, <20 ms round-trip).
    Fallback: one-shot PowerShell invocation of `C:\\Users\\Public\\hitbot_cmd.ps1`.
    """
    cmd = str(command).strip().lower()
    if cmd == "close":
        cmd = "grip"
        width_mm = 0.0
    spd_val = float(speed) if speed is not None else (45.0 if (width_mm is not None and float(width_mm) <= 5.0) else 25.0)

    wire = ""
    if cmd == "grip" and width_mm is not None:
        wire = f"grip {float(width_mm):.2f} {spd_val:.1f} {float(current):.2f}\n"
    elif cmd in ("status", "init", "open"):
        wire = f"{cmd}\n"
    else:
        return {"ok": False, "via": "invalid", "error": f"unsupported gripper command: {command!r}"}

    # 1. Fast TCP bridge path
    hosts = list(dict.fromkeys(["127.0.0.1", _detect_win_host()]))
    for host in hosts:
        try:
            with socket.create_connection((host, BRIDGE_PORT), timeout=1.5) as sock:
                sock.settimeout(float(timeout_s))
                sock.sendall(wire.encode("ascii"))
                chunks: list[bytes] = []
                while True:
                    buf = sock.recv(4096)
                    if not buf:
                        break
                    chunks.append(buf)
                    if b"\n" in buf:
                        break
                reply = b"".join(chunks).decode("utf-8", errors="replace").strip()
                if reply:
                    ok = not any(k in reply.upper() for k in ("ERR", "FAIL", "TIMEOUT"))
                    return {"ok": ok, "via": f"tcp:{host}:{BRIDGE_PORT}", "output": reply}
        except Exception:
            continue

    # 2. PowerShell fallback
    ps_args = ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", GRIPPER_PS1, "-Cmd", cmd]
    if cmd == "grip" and width_mm is not None:
        ps_args += ["-Value", f"{float(width_mm):.2f}", "-Speed", f"{spd_val:.1f}", "-Current", f"{float(current):.2f}"]
    try:
        proc = subprocess.run(ps_args, capture_output=True, text=True, timeout=float(timeout_s) + 8.0)
        out = ((proc.stdout or "") + "\n" + (proc.stderr or "")).strip()
        ok = proc.returncode == 0 and "ERR" not in out.upper()
        return {"ok": ok, "via": "powershell", "returncode": proc.returncode, "output": out[-500:]}
    except Exception as exc:
        return {"ok": False, "via": "powershell", "error": str(exc)}
