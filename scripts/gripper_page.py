#!/usr/bin/env python3
"""夹爪电机操作页面（单文件 Web UI，默认 7811）。参照 HitBotDrive 的驱动器界面。

链路：WSL 页面 → powershell.exe → C:\\Users\\Public\\hitbot_cmd.ps1
       Cmd ∈ {status, init, open, close, pos, grip}

信息取舍（对照 HitBotDrive Figure 3-27）：
  ✅ 位置、状态码/初始化码、点动(步距+方向)、回零、目标定位、全开全闭、夹持力度、位置曲线、日志
  ⚠ 速度/反馈电流/累计里程/温度：**寄存器映射尚未确认，明确显示"未采集"**（不报假数）
"""
from __future__ import annotations

import json
import subprocess
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PS = r"C:\Users\Public\hitbot_cmd.ps1"
ALLOWED = ("status", "init", "open", "close", "pos", "grip")
STROKE_MM = 80.0          # Set-Target 允许 0..80
STATE = {"pos_history": deque(maxlen=600), "log": deque(maxlen=40), "last": None}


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
    if cmd == "status" and parsed.get("ok"):
        STATE["last"] = parsed
        p = parsed.get("position_mm")
        if isinstance(p, (int, float)):
            STATE["pos_history"].append(float(p))
    STATE["log"].appendleft(f"{cmd} {'ok' if parsed.get('ok') else 'fail'}")
    return parsed


PAGE = """<!doctype html><html lang=zh><meta charset=utf-8>
<title>夹爪 / 线性执行器</title>
<style>
*{box-sizing:border-box}
html,body{height:100%;margin:0}
body{font:14px/1.45 system-ui,sans-serif;background:#0f172a;color:#e2e8f0;display:flex;flex-direction:column;overflow:hidden}
header{padding:8px 14px;background:#1e293b;display:flex;gap:14px;align-items:center;flex-wrap:wrap;flex:0 0 auto}
.badge{padding:2px 8px;border-radius:6px;font-size:12px}
.ok{background:#166534}.bad{background:#991b1b}
main{flex:1 1 auto;display:grid;grid-template-columns:340px 1fr 300px;gap:10px;padding:10px;min-height:0}
.card{background:#1e293b;border-radius:10px;padding:12px;display:flex;flex-direction:column;min-height:0}
.k{color:#94a3b8;font-size:12px}
.big{font-size:40px;font-variant-numeric:tabular-nums;line-height:1.1}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap;padding-top:8px}
button{background:#334155;color:#e2e8f0;border:0;padding:8px 13px;border-radius:8px;cursor:pointer;white-space:nowrap}
button:hover{background:#475569}
button.primary{background:#1d4ed8}button.primary:hover{background:#2563eb}
button.wide{flex:1}
input[type=range]{width:100%}
input[type=number]{width:86px;background:#0b1220;color:#e2e8f0;border:1px solid #334155;border-radius:6px;padding:4px}
canvas{flex:1 1 auto;width:100%;min-height:0;background:#0b1220;border-radius:8px}
pre{flex:1 1 auto;margin:0;background:#0b1220;padding:8px;border-radius:8px;overflow:auto;font-size:12px}
table{width:100%;border-collapse:collapse;font-size:13px}
td{padding:3px 2px;border-bottom:1px solid #263449}
td:first-child{color:#94a3b8;width:96px}
select{background:#0b1220;color:#e2e8f0;border:1px solid #334155;border-radius:6px;padding:4px}
</style>
<header>
 <b>线性执行器 / 夹爪</b>
 <span id=conn class="badge bad">未连接</span>
 <span class=k>COM9 · CH340 · 115200 · 从机1</span>
 <button onclick=refresh(true)>刷新状态</button>
 <button onclick=go('init')>初始化</button>
</header>
<main>
 <div class=card>
  <div class=k>位置 (mm)</div>
  <div class=big id=pos>—</div>
  <div class=k id=range>行程 0–80 mm</div>
  <table style="margin-top:10px">
   <tr><td>初始化码</td><td id=init>—</td></tr>
   <tr><td>运行状态</td><td id=state>—</td></tr>
   <tr><td>速度 (mm/s)</td><td class=unk>未采集</td></tr>
   <tr><td>反馈电流 (A)</td><td class=unk>未采集</td></tr>
   <tr><td>累计里程 (m)</td><td class=unk>未采集</td></tr>
  </table>
  <div class=k style="margin-top:8px">速度/电流/里程 需确认 Modbus 寄存器映射后再显示</div>
 </div>
 <div class=card>
  <div class=k>位置曲线 (mm)</div>
  <canvas id=cv></canvas>
  <div class=row>
   <span class=k>步距</span>
   <select id=step><option>0.1</option><option>0.5</option><option selected>1</option><option>5</option><option>10</option></select>
   <span class=k>mm</span>
   <button class=wide onclick=jog(-1)>← 点动</button>
   <button class=wide onclick=jog(1)>点动 →</button>
   <button onclick=home()>回零</button>
  </div>
  <div class=row>
   <span class=k>目标</span><input type=number id=tgt value=40 min=0 max=80 step=0.5>
   <span class=k>mm</span>
   <button class=primary onclick=doPos()>定位</button>
   <button onclick=go('open')>全开</button><button onclick=go('close')>全闭</button>
  </div>
  <div class=row>
   <span class=k>夹持力度</span>
   <input type=range id=cur min=0.1 max=1 step=0.05 value=0.2 style="max-width:160px" oninput=cuv.textContent=this.value>
   <b id=cuv>0.2</b>
   <button class=primary onclick=doGrip()>夹持</button>
  </div>
 </div>
 <div class=card>
  <div class=k>日志</div>
  <pre id=log></pre>
 </div>
</main>
<script>
let H=[];
function draw(){
 const cv=document.getElementById('cv'), g=cv.getContext('2d');
 const W=cv.clientWidth||400,Hh=cv.clientHeight||200;
 if(cv.width!==W)cv.width=W; if(cv.height!==Hh)cv.height=Hh;
 g.clearRect(0,0,W,Hh);
 if(H.length<2)return;
 let mn=Math.min(...H),mx=Math.max(...H);
 if(mx-mn<0.5){const c=(mn+mx)/2;mn=c-0.25;mx=c+0.25}
 g.strokeStyle='#60a5fa';g.lineWidth=1.6;g.beginPath();
 H.forEach((v,k)=>{const x=k/(H.length-1)*W,y=Hh-(v-mn)/(mx-mn)*Hh;k?g.lineTo(x,y):g.moveTo(x,y)});g.stroke();
 g.fillStyle='#94a3b8';g.font='11px system-ui';
 g.fillText(mx.toFixed(1)+' mm',4,13);g.fillText(mn.toFixed(1)+' mm',4,Hh-5);
}
async function post(u,b){const r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b||{})});return r.json()}
async function refresh(force){
 const r=await fetch('/api/state');const s=await r.json();const d=s.status||{};
 const c=document.getElementById('conn');
 c.className='badge '+(d.ok?'ok':'bad'); c.textContent=d.ok?'已连接':(d.error||'离线');
 pos.textContent=(d.position_mm!==undefined&&d.position_mm!==null)?d.position_mm.toFixed(2):'—';
 init.textContent=(d.init!==undefined&&d.init!==null)?d.init+'（5=就绪）':'—';
 state.textContent=(d.state!==undefined&&d.state!==null)?d.state+'（0=正常）':'—';
 log.textContent=(s.log||[]).join('\\n');
 H=s.history||[]; draw();
 if(force) appendLog('状态已刷新');
}
function appendLog(t){fetch('/api/log',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({t:t}}))}
async function go(cmd,value,cur){const s=await post('/api/cmd',{cmd,value,current:cur}); appendLog(cmd+' → '+(s.ok?'ok':(s.error||'失败'))); refresh();}
function doPos(){const v=parseFloat(tgt.value); if(!(v>=0&&v<=80)){alert('位置需在 0–80 mm');return} go('pos',v)}
function doGrip(){go('grip',parseFloat(tgt.value),parseFloat(cur.value))}
async function jog(dir){const s=await post('/api/jog',{dir:dir,step:parseFloat(step.value)});
 appendLog('点动 '+(dir>0?'+':'−')+step.value+' → '+(s.ok?('到位 '+s.target):(s.error||'失败'))); refresh();}
async function home(){const s=await post('/api/home'); appendLog('回零 → '+(s.ok?'ok':(s.error||'失败'))); refresh();}
setInterval(()=>refresh(false),1500); refresh();
</script></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        self.send_response(code); self.send_header("Content-Type", ctype); self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/api/state"):
            st = run_cmd("status")
            self._send(200, json.dumps({"status": st, "history": list(STATE["pos_history"]),
                                        "log": list(STATE["log"])}).encode())
        else:
            self._send(200, PAGE.encode(), "text/html; charset=utf-8")

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        req = json.loads(self.rfile.read(n) or b"{}") if n else {}
        if self.path.startswith("/api/jog"):
            cur = run_cmd("status")
            base = cur.get("position_mm")
            if not cur.get("ok") or not isinstance(base, (int, float)):
                self._send(200, json.dumps({"ok": False, "error": "读不到当前位置"}).encode()); return
            tgt = max(0.0, min(STROKE_MM, float(base) + float(req.get("dir", 1)) * float(req.get("step", 1))))
            r = run_cmd("pos", round(tgt, 2))
            r["target"] = round(tgt, 2)
            self._send(200, json.dumps(r).encode())
        elif self.path.startswith("/api/home"):
            self._send(200, json.dumps(run_cmd("pos", 0.0)).encode())
        elif self.path.startswith("/api/log"):
            STATE["log"].appendleft(str(req.get("t", "")))
            self._send(200, json.dumps({"ok": True}).encode())
        else:
            self._send(200, json.dumps(run_cmd(req.get("cmd", "status"), req.get("value"), req.get("current"))).encode())


def main() -> int:
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--http-port", type=int, default=7811)
    a = ap.parse_args()
    print(f"[gripper] 页面 http://127.0.0.1:{a.http_port}/   串口 COM9 @115200（Windows 侧）")
    try:
        ThreadingHTTPServer(("127.0.0.1", a.http_port), Handler).serve_forever()
    except OSError as exc:
        print(f"[gripper] 端口 {a.http_port} 不可用：{exc}（可能已有实例）")
        return 0
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
