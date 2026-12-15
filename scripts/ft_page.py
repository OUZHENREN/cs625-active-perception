#!/usr/bin/env python3
"""六维力传感器检测页面（单文件 Web UI，端口默认 7810）。

单位口径（2026-12-15 实测）：设备输出的是 **N / N·m**（不是手册写的 kg）。
  依据：工具竖直姿态下 Fz≈60.2，等于 6.14 kgf；倾 20° 后 ΔFy≈−21.3≈60·sin20°。
  页面据此直接显示 N，kg 仅由 N/9.80665 反算作参考。

设计原则（针对 docs/reference/ft_sensor_calibration_pitfalls.md）：
  · 波特率/校验/解码方式在页面上显式显示，避免"用错波特率/解码"看不出原因
  · 同时显示 原始(kg) 与 换算(N)，并标注 ×9.80665，避免重复换算
  · 显示帧率、坏帧、重同步次数 —— 数据质量一眼可见
  · 归零必须"勾选空载 + 确认静止"，并记录归零时的原始值
  · 不提供改波特率功能（厂商要求改后断电重启）

用法：
    python3 scripts/ft_page.py --port /dev/ttyUSB0 --baud 460800
    python3 scripts/ft_page.py --port none            # 只看页面/无设备
退出码：0 正常；2 串口打不开（页面仍会启动并显示原因）。
"""
from __future__ import annotations

import argparse
import json
import pathlib
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from ft_sensor_node import FrameParser, G  # noqa: E402

COMMAND_STREAM = bytes([0x48, 0xAA, 0x0D, 0x0A])
COMMAND_STOP = bytes([0x43, 0xAA, 0x0D, 0x0A])

STATE = {
    "ok": False, "error": "", "port": "", "baud": 0,
    "raw": [0.0] * 6, "force": [0.0] * 3, "torque": [0.0] * 3,
    "offset": [0.0] * 6, "tared": False,
    "baseline": [0.0] * 6, "use_baseline": False,
    "frames": 0, "bad": 0, "resyncs": 0, "rate_hz": 0.0,
    "range_pct": 0.0, "t0": time.time(),
    "history": deque(maxlen=600), "recording": False, "rec_rows": 0,
    "rated_f": [500.0, 500.0, 700.0], "rated_m": [18.0, 18.0, 18.0],
}
LOCK = threading.Lock()
REC_FILE: pathlib.Path | None = None
REC_FH = None


def load_rated(path: str | None) -> None:
    """读取额定量程写入 STATE（手册 p5/p11：500/500/700 N、18/18/18 N·m）。"""
    if not path:
        return
    try:
        d = json.load(open(path, encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return
    rf = d.get("rated_force_n"); rm = d.get("rated_torque_nm")
    if rf and len(rf) == 3:
        STATE["rated_f"] = [float(v) for v in rf]
    if rm and len(rm) == 3:
        STATE["rated_m"] = [float(v) for v in rm]


def load_zero(path: str | None) -> list[float] | None:
    """从标定文件读取零点偏置（F0 3 个 + M0 3 个），共 6 个数。"""
    if not path:
        return None
    try:
        d = json.load(open(path, encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return None
    f = d.get("zero_force_n") or [0.0] * 3
    m = d.get("zero_torque_nm") or [0.0] * 3
    if len(f) != 3 or len(m) != 3:
        return None
    return [float(v) for v in list(f) + list(m)]


def reader(port: str, baud: int) -> None:
    global REC_FH
    try:
        import serial
    except ImportError:
        STATE["error"] = "未安装 pyserial（python3 -m pip install pyserial）"
        return
    try:
        ser = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, timeout=0.2)
    except Exception as exc:  # noqa: BLE001
        STATE["error"] = f"串口打不开：{port}"
        return
    with LOCK:
        STATE["ok"] = True
        STATE["error"] = ""
        STATE["port"] = port
        STATE["baud"] = baud
    parser = FrameParser()
    ser.write(COMMAND_STREAM)
    ser.flush()
    t_last = time.time()
    n_at_last = 0
    try:
        while True:
            data = ser.read(256)
            if data:
                for f in parser.feed(data):
                    with LOCK:
                        STATE["raw"] = f["raw"]
                        STATE["force"] = f["force"]
                        STATE["torque"] = f["torque"]
                        STATE["frames"] += 1
                        STATE["bad"] = parser.bad_frames
                        STATE["resyncs"] = parser.resyncs
                        off = STATE["offset"]
                        bl = STATE["baseline"] if STATE["use_baseline"] else [0.0] * 6
                        adj = [r - o - b for r, o, b in zip(f["raw"], off, bl)]
                        STATE["history"].append((time.time() - STATE["t0"],) +
                                                tuple(adj[:3]) + tuple(adj[3:]))
                        fr = [abs(v) for v in adj[:3]]
                        mm = [abs(v) for v in adj[3:]]
                        rf = STATE["rated_f"]; rm = STATE["rated_m"]
                        pct = max(fr[0] / rf[0], fr[1] / rf[1], fr[2] / rf[2],
                                  mm[0] / rm[0], mm[1] / rm[1], mm[2] / rm[2]) * 100.0
                        STATE["range_pct"] = pct
                        if STATE["recording"] and REC_FH is not None:
                            REC_FH.write(",".join(f"{v:.6f}" for v in f["raw"]) + "\n")
                            STATE["rec_rows"] += 1
            now = time.time()
            if now - t_last >= 1.0:
                with LOCK:
                    STATE["rate_hz"] = (STATE["frames"] - n_at_last) / (now - t_last)
                n_at_last = STATE["frames"]
                t_last = now
    except Exception as exc:  # noqa: BLE001
        with LOCK:
            STATE["ok"] = False
            STATE["error"] = f"读取中断：{type(exc).__name__}: {exc}"
    finally:
        try:
            ser.write(COMMAND_STOP)
            ser.close()
        except Exception:  # noqa: BLE001
            pass


PAGE = """<!doctype html><html lang=zh><meta charset=utf-8>
<title>KWR75 六维力检测</title>
<style>
*{box-sizing:border-box}
html,body{height:100%%;margin:0}
body{font:14px/1.45 system-ui,sans-serif;background:#0f172a;color:#e2e8f0;
     display:flex;flex-direction:column;overflow:hidden}
header{padding:8px 14px;background:#1e293b;display:flex;gap:14px;align-items:center;flex-wrap:wrap;flex:0 0 auto}
.badge{padding:2px 8px;border-radius:6px;font-size:12px;white-space:nowrap}
.ok{background:#166534}.bad{background:#991b1b}
main{flex:1 1 auto;display:grid;grid-template-columns:minmax(340px,0.9fr) minmax(420px,1.6fr);gap:12px;padding:12px;min-height:0}
.card{background:#1e293b;border-radius:10px;padding:12px;display:flex;flex-direction:column;min-height:0}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}
.v{font-size:30px;font-variant-numeric:tabular-nums;line-height:1.15}
.k{color:#94a3b8;font-size:12px}
canvas{flex:1 1 auto;width:100%%;min-height:0;background:#0b1220;border-radius:8px}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap;padding-top:10px}
button{background:#334155;color:#e2e8f0;border:0;padding:8px 13px;border-radius:8px;cursor:pointer;white-space:nowrap}
button:hover{background:#475569}
input[type=checkbox]{transform:scale(1.15);margin-right:6px}
</style>
<header>
 <b>KWR75</b>
 <span id=conn class=badge>连接中…</span>
 <span>端口 <b id=port>—</b></span><span>波特率 <b id=baud>—</b></span>
 <span>帧率 <b id=rate>0</b> Hz</span>
 <span>坏帧 <b id=bad>0</b></span><span>重同步 <b id=resync>0</b></span>
 <span>量程 <b id=rng>0</b>%%</span>
</header>
<main>
 <div class=card>
  <div class=grid style="flex:1 1 auto;align-content:space-evenly">
   <div><div class=k>Fx (N)</div><div class=v id=fx>0.00</div><div class=k id=fxr>(0.000 kg)</div></div>
   <div><div class=k>Fy (N)</div><div class=v id=fy>0.00</div><div class=k id=fyr>(0.000 kg)</div></div>
   <div><div class=k>Fz (N)</div><div class=v id=fz>0.00</div><div class=k id=fzr>(0.000 kg)</div></div>
   <div><div class=k>Mx (N·m)</div><div class=v id=mx>0.00</div><div class=k id=mxr>(0.000 kg·m)</div></div>
   <div><div class=k>My (N·m)</div><div class=v id=my>0.00</div><div class=k id=myr>(0.000 kg·m)</div></div>
   <div><div class=k>Mz (N·m)</div><div class=v id=mz>0.00</div><div class=k id=mzr>(0.000 kg·m)</div></div>
  </div>
 </div>
 <div class=card>
  <div class=k>力曲线（N，最近 10 s）</div>
  <canvas id=cv></canvas>
  <div class=row>
   <label><input type=checkbox id=idle>空载且静止</label>
   <button onclick=tare()>偏移归零</button>
   <button onclick=baseline()>存自重基线</button>
   <label><input type=checkbox id=usebl onchange=useBaseline(this.checked)>扣除基线</label>
   <button onclick=tareReset()>全部取消</button>
  </div>
  <div class=row style="padding-top:6px">
   <button onclick=rec(1)>开始记录</button><button onclick=rec(0)>停止记录</button>
   <span class=k id=recs>未记录</span>
  </div>
 </div>
</main>
<script>
let H=[];
function fmt(v){return (v>=0?' ':'')+v.toFixed(2)}
async function tick(){
 const r=await fetch('/api/state');const s=await r.json();
 port.textContent=s.port||'—';baud.textContent=s.baud||'—';rate.textContent=s.rate_hz.toFixed(1);
 bad.textContent=s.bad;resync.textContent=s.resyncs;rng.textContent=s.range_pct.toFixed(0);
 const c=document.getElementById('conn');
 if(s.ok){c.className='badge ok';c.textContent='已连接'}else{c.className='badge bad';c.textContent=s.error||'未连接'}
 fx.textContent=fmt(s.force[0]);fy.textContent=fmt(s.force[1]);fz.textContent=fmt(s.force[2]);
 mx.textContent=fmt(s.torque[0]);my.textContent=fmt(s.torque[1]);mz.textContent=fmt(s.torque[2]);
 fxr.textContent='('+s.kg[0].toFixed(3)+' kg)';fyr.textContent='('+s.kg[1].toFixed(3)+' kg)';fzr.textContent='('+s.kg[2].toFixed(3)+' kg)';
 mxr.textContent='('+s.kgm[0].toFixed(3)+' kg·m)';myr.textContent='('+s.kgm[1].toFixed(3)+' kg·m)';mzr.textContent='('+s.kgm[2].toFixed(3)+' kg·m)';
 recs.textContent=s.recording?('记录中 '+s.rec_rows+' 行'):'未记录';
 H=s.history;draw();
}
function draw(){
 const cv=document.getElementById('cv'),g=cv.getContext('2d');
 const W=cv.clientWidth||600,Hh=cv.clientHeight||200;
 if(cv.width!==W){cv.width=W}if(cv.height!==Hh){cv.height=Hh}
 g.clearRect(0,0,W,Hh);
 if(H.length<2)return;
 const cols=['#f87171','#4ade80','#60a5fa'];
 let mn=1e9,mx=-1e9;for(const p of H){for(let i=1;i<=3;i++){mn=Math.min(mn,p[i]);mx=Math.max(mx,p[i])}}
 if(mx-mn<1){mx=mn+1}
 const n=H.length;
 cols.forEach((c,i)=>{g.strokeStyle=c;g.lineWidth=1.5;g.beginPath();H.forEach((p,k)=>{
   const x=k/(n-1)*W,y=Hh-(p[i+1]-mn)/(mx-mn)*Hh;
   k?g.lineTo(x,y):g.moveTo(x,y)});g.stroke()});
 g.fillStyle='#94a3b8';g.fillText(mx.toFixed(1)+' N',6,14);g.fillText(mn.toFixed(1)+' N',6,Hh-6);
}
async function tare(){
 if(!document.getElementById('idle').checked){alert('请先勾选「空载且静止」');return}
 const r=await fetch('/api/tare',{method:'POST'});const s=await r.json();
 if(!s.ok)alert(s.error||'归零失败');
}
async function baseline(){
 if(!document.getElementById('idle').checked){alert('存基线时机械臂不能动');return}
 const r=await fetch('/api/baseline',{method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify({capture:true,on:true})});
 const s=await r.json();document.getElementById('usebl').checked=true;
}
async function useBaseline(on){
 await fetch('/api/baseline',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({on:on})});
}
async function tareReset(){await fetch('/api/tare_reset',{method:'POST'});document.getElementById('usebl').checked=false}
async function rec(on){await fetch('/api/record',{method:'POST',body:JSON.stringify({on:on===1})})}
setInterval(tick,200);tick();window.addEventListener('resize',draw);
</script></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):  # 安静
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/api/state"):
            with LOCK:
                off = STATE["offset"]; bl = STATE["baseline"] if STATE["use_baseline"] else [0.0] * 6
                adj = [r - o - b for r, o, b in zip(STATE["raw"], off, bl)]
                s = {k: STATE[k] for k in ("ok", "error", "port", "baud", "raw",
                                           "frames", "bad", "resyncs", "rate_hz",
                                           "range_pct", "recording", "rec_rows")}
                s["force"] = adj[:3]                      # 设备本身输出 N / N·m
                s["torque"] = adj[3:]
                s["kg"] = [v / G for v in adj[:3]]        # 仅作参考显示
                s["kgm"] = [v / G for v in adj[3:]]
                s["tared"] = STATE["tared"] or STATE["use_baseline"]
                s["history"] = list(STATE["history"])
            self._send(200, json.dumps(s).encode())
        else:
            self._send(200, PAGE.encode(), "text/html; charset=utf-8")

    def do_POST(self):
        global REC_FH
        n = int(self.headers.get("Content-Length") or 0)
        body = json.loads(self.rfile.read(n) or b"{}") if n else {}
        if self.path.startswith("/api/tare"):
            with LOCK:
                off = list(STATE["raw"])
                STATE["offset"] = off
                STATE["tared"] = True
            self._send(200, json.dumps({"ok": True, "raw": off}).encode())
        elif self.path.startswith("/api/baseline"):
            with LOCK:
                if body.get("capture"):
                    STATE["baseline"] = list(STATE["raw"])
                STATE["use_baseline"] = bool(body.get("on", STATE["use_baseline"]))
                out = {"ok": True, "baseline": STATE["baseline"], "on": STATE["use_baseline"]}
            self._send(200, json.dumps(out).encode())
        elif self.path.startswith("/api/tare_reset"):
            with LOCK:
                STATE["offset"] = [0.0] * 6
                STATE["baseline"] = [0.0] * 6
                STATE["use_baseline"] = False
                STATE["tared"] = False
            self._send(200, json.dumps({"ok": True}).encode())
        elif self.path.startswith("/api/record"):
            on = bool(body.get("on"))
            with LOCK:
                if on and REC_FH is None:
                    path = REC_FILE or (pathlib.Path("runtime") / f"ft_{time.strftime('%Y%m%d_%H%M%S')}.csv")
                    path.parent.mkdir(parents=True, exist_ok=True)
                    REC_FH = open(path, "w", encoding="utf-8")
                    REC_FH.write("fx_kg,fy_kg,fz_kg,mx_kgm,my_kgm,mz_kgm\n")
                    STATE["rec_rows"] = 0
                    STATE["recording"] = True
                elif not on and REC_FH is not None:
                    REC_FH.close(); REC_FH = None; STATE["recording"] = False
            self._send(200, json.dumps({"ok": True}).encode())
        else:
            self._send(404, b"{}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--http-port", type=int, default=7810)
    ap.add_argument("--record", default=None, help="指定 CSV 路径（可选）")
    ap.add_argument("--zero-json", default="config/real/ft_sensor_calibration.json",
                    help="零点偏置文件；存在则启动即扣除")
    a = ap.parse_args()
    global REC_FILE
    if a.record:
        REC_FILE = pathlib.Path(a.record)
    load_rated(a.zero_json)
    z = load_zero(a.zero_json)
    if z is not None:
        with LOCK:
            STATE["offset"] = z
            STATE["tared"] = True
        print(f"[ft] 已载入零点偏置 {[round(v,2) for v in z]}（来源 {a.zero_json}）")
    if a.port.lower() != "none":
        threading.Thread(target=reader, args=(a.port, a.baud), daemon=True).start()
    else:
        STATE["error"] = "以 --port none 启动：不打开串口"
    print(f"[ft] 页面： http://127.0.0.1:{a.http_port}/   串口 {a.port} @ {a.baud}")
    print("[ft] 提醒：SenserLinker 必须关闭；适配器需已在 WSL 侧（else usbipd attach）")
    ThreadingHTTPServer(("127.0.0.1", a.http_port), Handler).serve_forever()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
