#!/usr/bin/env python3
"""夹爪电机操作页面（单文件 Web UI，端口默认 7811）。

链路（与现有做法一致）：WSL 页面 → powershell.exe → C:\\Users\\Public\\hitbot_cmd.ps1
    Cmd ∈ {status, init, open, close, pos, grip}；pos/grip 用 -Value（位置 mm，0–80）
必须知道的三点：
  · 夹爪走 **Windows COM9（CH340，115200）**，与 KWR75 的 RS-485 不是同一个口
  · 首次上电常出现一次 "bad status response"，重试即通（2026-12-13 实测）
  · 位置范围 0–80 mm；`pos` 是"到位"，`grip` 是"夹持"

用法：python3 scripts/gripper_page.py --http-port 7811
"""
from __future__ import annotations

import json
import subprocess
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PS = r"C:\Users\Public\hitbot_cmd.ps1"
ALLOWED = ("status", "init", "open", "close", "pos", "grip")


def run_cmd(cmd: str, value: float | None = None, current: float | None = None) -> dict:
    if cmd not in ALLOWED:
        return {"ok": False, "error": f"不支持的命令 {cmd}"}
    args = ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", PS, "-Cmd", cmd]
    if value is not None:
        args += ["-Value", str(value)]
    if current is not None:
        args += ["-Current", str(current)]
    try:
        r = subprocess.run(args, capture_output=True, text=True, timeout=45)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "超时（COM9 可能被占）"}
    out = (r.stdout or "").strip().splitlines()
    line = out[-1] if out else ""
    try:
        parsed = json.loads(line)
    except Exception:  # noqa: BLE001
        parsed = {"ok": False, "error": line or (r.stderr or "").strip()[-200:]}
    parsed["cmd"] = cmd
    return parsed


PAGE = """<!doctype html><html lang=zh><meta charset=utf-8>
<title>夹爪电机操作</title>
<style>
body{font:14px/1.5 system-ui,sans-serif;margin:0;background:#0f172a;color:#e2e8f0}
header{padding:10px 16px;background:#1e293b;display:flex;gap:18px;align-items:center}
main{padding:16px;display:grid;grid-template-columns:repeat(auto-fit,minmax(340px,1fr));gap:16px}
.card{background:#1e293b;border-radius:10px;padding:14px}
button{background:#334155;color:#e2e8f0;border:0;padding:9px 16px;border-radius:8px;cursor:pointer;margin:4px 4px 4px 0}
button:hover{background:#475569}
input[type=range]{width:100%}
input[type=number]{width:90px;background:#0b1220;color:#e2e8f0;border:1px solid #334155;border-radius:6px;padding:4px}
.k{color:#94a3b8;font-size:12px}
.big{font-size:24px;font-variant-numeric:tabular-nums}
pre{background:#0b1220;padding:8px;border-radius:8px;max-height:180px;overflow:auto;font-size:12px}
</style>
<header><b>夹爪电机操作</b><span class=k>Windows COM9 · CH340 · 115200 · 从机1</span>
 <span class=k id=st>状态：—</span></header>
<main>
 <div class=card>
  <div class=k>状态</div>
  <div class=big id=pos>— mm</div>
  <div class=k id=flags>init=— state=—</div>
  <div style="margin-top:8px"><button onclick=go('status')>刷新状态</button><button onclick=go('init')>初始化</button></div>
 </div>
 <div class=card>
  <div class=k>动作</div>
  <div style="margin-top:8px"><button onclick=go('open')>全开</button><button onclick=go('close')>全闭</button></div>
  <div class=k style="margin-top:12px">到位 (0–80 mm)</div>
  <input type=range id=rng min=0 max=80 step=0.5 value=40 oninput=mmv.textContent=this.value>
  <div><b id=mmv>40</b> mm <button onclick=doPos()>到位</button></div>
  <div class=k style="margin-top:12px">夹持</div>
  <div class=k>力度参数（0.1–1.0）</div>
  <input type=range id=cur min=0.1 max=1 step=0.05 value=0.2 oninput=cuv.textContent=this.value>
  <div><b id=cuv>0.2</b> <button onclick=doGrip()>夹持</button></div>
  <div class=k style="margin-top:10px">首次上电可能出现一次 bad status response，重试即可。</div>
 </div>
 <div class=card>
  <div class=k>日志</div><pre id=log></pre>
 </div>
</main>
<script>
let LOG=[];
function add(s){LOG.unshift(new Date().toLocaleTimeString()+'  '+s);LOG=LOG.slice(0,60);log.textContent=LOG.join('\\n')}
async function go(cmd,value,cur){
 const r=await fetch('/api/cmd',{method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify({cmd,value,current:cur})});
 const s=await r.json();
 add(cmd+' → '+(s.ok?JSON.stringify(s):(s.error||'失败')));
 refresh();
}
function doPos(){go('pos',parseFloat(rng.value))}
function doGrip(){go('grip',parseFloat(rng.value),parseFloat(cur.value))}
async function refresh(){
 const r=await fetch('/api/state');const s=await r.json();
 const d=s.status||{};
 pos.textContent=(d.position_mm!==undefined&&d.position_mm!==null)?(d.position_mm.toFixed(2)+' mm'):'—';
 flags.textContent='init='+(d.init??'—')+'  state='+(d.state??'—')+'  current='+(d.current_a??'未采集');
 st.textContent=d.ok?'状态：在线':('状态：'+(d.error||'离线'));
}
setInterval(refresh,1500);refresh();
</script></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/api/state"):
            self._send(200, json.dumps({"status": run_cmd("status")}).encode())
        else:
            self._send(200, PAGE.encode(), "text/html; charset=utf-8")

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        req = json.loads(self.rfile.read(n) or b"{}") if n else {}
        cmd = req.get("cmd", "status")
        val = req.get("value")
        cur = req.get("current")
        self._send(200, json.dumps(run_cmd(cmd, val, cur)).encode())


def main() -> int:
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--http-port", type=int, default=7811)
    a = ap.parse_args()
    print(f"[gripper] 页面： http://127.0.0.1:{a.http_port}/   串口 COM9 @115200（Windows 侧）")
    ThreadingHTTPServer(("127.0.0.1", a.http_port), Handler).serve_forever()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
