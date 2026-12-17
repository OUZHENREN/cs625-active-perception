#!/usr/bin/env python3
"""KWR75 六维力检测页面（单文件 Web UI，默认 7810）。

单位口径（2026-12-15 实测）：设备输出 **N / N·m**（手册写 kg 有误）；kg 仅由 N/9.80665 反算。
数据源：
  · windows —— 拉起 C:\\Users\\Public\\kwr75_stream.ps1 读 COM7（当前设备所在侧，推荐）
  · serial  —— 直接读 /dev/ttyUSB*（适配器 usbipd 交给 WSL 时用）
  · none    —— 不接设备，只看界面

功能：六分量大字（N + kg 参考）、%FS、六色曲线、最小/最大/平均/标准差、
      一键清零（偏移）、存/扣自重基线、暂停、CSV 记录、重连。
"""
from __future__ import annotations

import argparse
import json
import pathlib
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    from wsl_win import powershell_path as _powershell_path
except Exception:  # noqa: BLE001
    def _powershell_path():  # type: ignore[misc]
        return None
PS_EXE = _powershell_path() or "powershell.exe"   # PATH 缺 /mnt 时也能找到

G = 9.80665
COMMAND_STREAM = bytes([0x48, 0xAA, 0x0D, 0x0A])
COMMAND_STOP = bytes([0x43, 0xAA, 0x0D, 0x0A])
STREAM_PS = r"C:\Users\Public\kwr75_stream.ps1"

STATE = {
    "ok": False, "error": "", "source": "", "port": "", "baud": 0,
    "raw": [0.0] * 6, "offset": [0.0] * 6, "baseline": [0.0] * 6, "use_baseline": False,
    "tared": False, "paused": False, "pause_snapshot": [0.0] * 6,
    "frames": 0, "bad": 0, "resyncs": 0, "rate_hz": 0.0,
    "rated_f": [500.0, 500.0, 700.0], "rated_m": [18.0, 18.0, 18.0],
    "history": deque(maxlen=3000), "recording": False, "rec_rows": 0,
    "last_tare": None, "gen": 0, "zero_start": None,
}
LOCK = threading.RLock()   # 可重入：/api/state 内部会再调用带锁的辅助函数
REC_FILE: pathlib.Path | None = None
REC_FH = None
PROC: subprocess.Popen | None = None


# ---------------------------------------------------------------- 配置
def load_cfg(path: str | None) -> dict:
    if not path:
        return {}
    try:
        return json.load(open(path, encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return {}


def load_zero(path: str | None) -> list[float] | None:
    d = load_cfg(path)
    f = d.get("zero_force_n"); m = d.get("zero_torque_nm")
    if not f or not m or len(f) != 3 or len(m) != 3:
        return None
    return [float(v) for v in list(f) + list(m)]


def load_rated(path: str | None) -> None:
    d = load_cfg(path)
    rf = d.get("rated_force_n"); rm = d.get("rated_torque_nm")
    if rf and len(rf) == 3:
        STATE["rated_f"] = [float(v) for v in rf]
    if rm and len(rm) == 3:
        STATE["rated_m"] = [float(v) for v in rm]


def effective(raw: list[float]) -> list[float]:
    off = STATE["offset"]; bl = STATE["baseline"] if STATE["use_baseline"] else [0.0] * 6
    return [r - o - b for r, o, b in zip(raw, off, bl)]


def push_sample(raw: list[float]) -> None:
    """写入一帧：更新原始值、历史与统计基础。"""
    with LOCK:
        STATE["raw"] = list(raw)
        if STATE["paused"]:
            return
        adj = effective(raw)
        STATE["history"].append(tuple([time.time()] + adj))
        if STATE["recording"] and REC_FH is not None:
            REC_FH.write(",".join(f"{v:.6f}" for v in raw) + "\n")
            STATE["rec_rows"] += 1


# ---------------------------------------------------------------- 数据源
def run_windows(gen: int) -> None:
    global PROC
    try:
        PROC = subprocess.Popen([PS_EXE, "-NoProfile", "-ExecutionPolicy", "Bypass",
                                 "-File", STREAM_PS, "-Port", "COM7", "-Baud", "460800"],
                                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    except Exception as exc:  # noqa: BLE001
        with LOCK:
            STATE["ok"] = False; STATE["error"] = f"无法启动 Windows 读取器：{exc}"
        return
    with LOCK:
        STATE["ok"] = True; STATE["error"] = ""; STATE["source"] = "Windows COM7"
        STATE["port"] = "COM7"; STATE["baud"] = 460800
    try:
        for line in PROC.stdout:  # type: ignore[union-attr]
            if STATE["gen"] != gen:
                break
            s = line.decode("utf-8", errors="replace").strip()
            if not s.startswith("{"):
                continue
            try:
                d = json.loads(s)
            except Exception:  # noqa: BLE001
                continue
            if d.get("ok"):
                with LOCK:
                    STATE["frames"] = d.get("frames", STATE["frames"])
                    STATE["bad"] = d.get("bad", STATE["bad"])
                    STATE["rate_hz"] = d.get("rate", STATE["rate_hz"])
                push_sample(d["raw"])
            else:
                with LOCK:
                    STATE["ok"] = False; STATE["error"] = str(d.get("error", ""))[:80]
    finally:
        try:
            if PROC:
                PROC.terminate()
        except Exception:  # noqa: BLE001
            pass


def run_serial(port: str, baud: int, gen: int) -> None:
    try:
        import serial
    except ImportError:
        with LOCK:
            STATE["error"] = "未安装 pyserial"
        return
    try:
        ser = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, timeout=0.2)
    except Exception as exc:  # noqa: BLE001
        with LOCK:
            STATE["ok"] = False; STATE["error"] = f"串口打不开：{port}（{type(exc).__name__}）"
        return
    with LOCK:
        STATE["ok"] = True; STATE["error"] = ""; STATE["source"] = f"串口 {port}"
        STATE["port"] = port; STATE["baud"] = baud
    ser.write(COMMAND_STREAM); ser.flush()
    from ft_sensor_node import FrameParser
    parser = FrameParser()
    t_last = time.time(); n_last = 0
    try:
        while STATE["gen"] == gen:
            data = ser.read(256)
            for f in parser.feed(data):
                with LOCK:
                    STATE["frames"] += 1
                    STATE["bad"] = parser.bad_frames
                    STATE["resyncs"] = parser.resyncs
                push_sample(f["raw"])
            now = time.time()
            if now - t_last >= 1.0:
                with LOCK:
                    STATE["rate_hz"] = (STATE["frames"] - n_last) / (now - t_last)
                n_last = STATE["frames"]; t_last = now
    finally:
        try:
            ser.write(COMMAND_STOP); ser.close()
        except Exception:  # noqa: BLE001
            pass


def run_ros(gen: int) -> None:
    """订阅 ft_sensor_node 发布的 /ft_sensor/wrench（节点已扣零点）。"""
    try:
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import WrenchStamped
        from std_msgs.msg import String
    except Exception as exc:  # noqa: BLE001
        with LOCK:
            STATE["ok"] = False; STATE["error"] = f"ROS 不可用：{exc}"
        return
    rclpy.init(args=None)
    node = Node("ft_page_ros")

    def on_w(m):
        f, tq = m.wrench.force, m.wrench.torque
        with LOCK:
            STATE["frames"] += 1
            STATE["_stamp"] = time.time()
        push_sample([f.x, f.y, f.z, tq.x, tq.y, tq.z])

    def on_d(s):
        try:
            d = json.loads(s.data)
        except Exception:  # noqa: BLE001
            return
        with LOCK:
            STATE["rate_hz"] = float(d.get("rate_hz") or STATE["rate_hz"])
            STATE["bad"] = int(d.get("bad_frames") or STATE["bad"])
            # 保留 "ROS /ft_sensor/wrench" 的表述，诊断里的 windows:COM7 只放进 note
            STATE["_diag_source"] = str(d.get("source") or "")

    node.create_subscription(WrenchStamped, "/ft_sensor/wrench", on_w, 50)
    node.create_subscription(String, "/ft_sensor/diagnostics", on_d, 10)
    with LOCK:
        STATE["ok"] = True; STATE["error"] = ""; STATE["source"] = "ROS /ft_sensor/wrench"
        STATE["offset"] = [0.0] * 6; STATE["tared"] = True      # 节点已扣零点
    try:
        while STATE["gen"] == gen and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            with LOCK:
                if STATE.get("_stamp") and time.time() - STATE["_stamp"] > 3.0:
                    STATE["ok"] = False
                    STATE["error"] = "3 s 没有收到 /ft_sensor/wrench（驱动未启动？）"
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


def start_reader(source: str, port: str, baud: int) -> None:
    with LOCK:
        STATE["gen"] += 1
        gen = STATE["gen"]
        STATE["ok"] = False; STATE["error"] = ""; STATE["history"].clear()
    if source == "ros":
        threading.Thread(target=run_ros, args=(gen,), daemon=True).start()
    elif source == "windows":
        threading.Thread(target=run_windows, args=(gen,), daemon=True).start()
    elif source == "serial":
        threading.Thread(target=run_serial, args=(port, baud, gen), daemon=True).start()


# ---------------------------------------------------------------- 页面
PAGE = """<!doctype html><html lang=zh><meta charset=utf-8>
<title>KWR75 六维力检测</title>
<style>
*{box-sizing:border-box}
html,body{height:100%;margin:0}
body{font:14px/1.45 system-ui,sans-serif;background:#0f172a;color:#e2e8f0;display:flex;flex-direction:column;overflow:hidden}
header{padding:8px 14px;background:#1e293b;display:flex;gap:14px;align-items:center;flex-wrap:wrap;flex:0 0 auto}
.badge{padding:2px 8px;border-radius:6px;font-size:12px;white-space:nowrap}
.ok{background:#166534}.bad{background:#991b1b}.warn{background:#a16207}
main{flex:1 1 auto;display:grid;grid-template-rows:auto 1fr auto;gap:10px;padding:10px;min-height:0}
.tiles{display:grid;grid-template-columns:repeat(6,1fr);gap:10px}
.tile{background:#1e293b;border-radius:10px;padding:10px 12px}
.tile .lab{color:#94a3b8;font-size:12px}
.tile .val{font-size:30px;font-variant-numeric:tabular-nums;line-height:1.15}
.tile .sub{color:#94a3b8;font-size:12px}
.tile .fs{color:#64748b;font-size:11px}
.mid{display:grid;grid-template-columns:1fr 340px;gap:10px;min-height:0}
.card{background:#1e293b;border-radius:10px;padding:10px 12px;display:flex;flex-direction:column;min-height:0}
canvas{flex:1 1 auto;width:100%;min-height:0;background:#0b1220;border-radius:8px}
table{width:100%;border-collapse:collapse;font-size:12px;font-variant-numeric:tabular-nums}
th,td{padding:3px 4px;text-align:right;border-bottom:1px solid #263449}
th{color:#94a3b8;font-weight:400}
td:first-child,th:first-child{text-align:left;color:#cbd5e1}
.ctl{background:#1e293b;border-radius:10px;padding:8px 12px;display:flex;gap:8px;align-items:center;flex-wrap:wrap}
button{background:#334155;color:#e2e8f0;border:0;padding:7px 13px;border-radius:8px;cursor:pointer;white-space:nowrap}
button:hover{background:#475569}
button.primary{background:#1d4ed8}button.primary:hover{background:#2563eb}
input[type=checkbox]{transform:scale(1.15);margin-right:5px}
.legend span{margin-right:10px;font-size:12px}
.dot{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:4px}
</style>
<header>
 <b>KWR75</b>
 <span id=conn class="badge bad">未连接</span>
 <span id=src class=k>数据源 —</span>
 <span>帧率 <b id=rate>0</b> Hz</span>
 <span>坏帧 <b id=bad>0</b></span><span>重同步 <b id=rs>0</b></span>
 <span>峰值 %FS <b id=fs>0</b></span>
 <button class=primary onclick=reconnect()>重连</button>
 <button onclick=pause()>暂停/继续</button>
</header>
<main>
 <div class=tiles>
  <div class=tile><div class=lab>Fx (N)</div><div class=val id=v0>—</div><div class=sub id=s0>—</div><div class=fs id=p0></div></div>
  <div class=tile><div class=lab>Fy (N)</div><div class=val id=v1>—</div><div class=sub id=s1>—</div><div class=fs id=p1></div></div>
  <div class=tile><div class=lab>Fz (N)</div><div class=val id=v2>—</div><div class=sub id=s2>—</div><div class=fs id=p2></div></div>
  <div class=tile><div class=lab>Mx (N·m)</div><div class=val id=v3>—</div><div class=sub id=s3>—</div><div class=fs id=p3></div></div>
  <div class=tile><div class=lab>My (N·m)</div><div class=val id=v4>—</div><div class=sub id=s4>—</div><div class=fs id=p4></div></div>
  <div class=tile><div class=lab>Mz (N·m)</div><div class=val id=v5>—</div><div class=sub id=s5>—</div><div class=fs id=p5></div></div>
 </div>
 <div class=mid>
  <div class=card>
   <div class=legend>
    <span style="color:#94a3b8">力 (N)：</span>
    <span style="color:#f87171"><i class=dot style="background:#f87171"></i>Fx</span>
    <span style="color:#4ade80"><i class=dot style="background:#4ade80"></i>Fy</span>
    <span style="color:#60a5fa"><i class=dot style="background:#60a5fa"></i>Fz</span>
   </div>
   <canvas id=cvf></canvas>
   <div class=legend style="margin-top:6px">
    <span style="color:#94a3b8">力矩 (N·m)：</span>
    <span style="color:#fbbf24"><i class=dot style="background:#fbbf24"></i>Mx</span>
    <span style="color:#a78bfa"><i class=dot style="background:#a78bfa"></i>My</span>
    <span style="color:#22d3ee"><i class=dot style="background:#22d3ee"></i>Mz</span>
   </div>
   <canvas id=cvm></canvas>
  </div>
  <div class=card>
   <div class=k style="color:#94a3b8;font-size:12px">统计（最近 10 s）</div>
   <table id=stats>
    <thead><tr><th>通道</th><th>最小</th><th>最大</th><th>平均</th><th>标准差</th></tr></thead>
    <tbody></tbody>
   </table>
  </div>
 </div>
 <div class=ctl>
  <label><input type=checkbox id=idle>空载且静止</label>
  <button class=primary onclick=tare()>清零（偏移归零）</button>
  <button onclick=baseline()>存自重基线</button>
  <label><input type=checkbox id=usebl onchange=useBaseline(this.checked)>扣除基线</label>
  <button onclick=tareReset()>全部取消</button>
  <span style="flex:1"></span>
  <span id=recst class=k>未记录</span>
  <button onclick=rec(1)>开始记录</button><button onclick=rec(0)>停止记录</button>
 </div>
</main>
<script>
const G=9.80665, RATED=[500,500,700,18,18,18];
const UNIT=['N','N','N','N·m','N·m','N·m'], KG=[1,1,1,1,1,1];
let H=[], TARED=false;
function fmt(v){return (v>=0?' ':'')+v.toFixed(3)}
async function tick(){
 const r=await fetch('/api/state'); const s=await r.json();
 const c=document.getElementById('conn');
 c.className='badge '+(s.ok?(s.paused?'warn':'ok'):'bad');
 c.textContent=s.ok?(s.paused?'已暂停':'已连接'):(s.error||'未连接');
 document.getElementById('src').textContent=s.source||'数据源 —';
 rate.textContent=(s.rate_hz||0).toFixed(1); bad.textContent=s.bad||0; rs.textContent=s.resyncs||0;
 const off=(s.ok&&!s.paused);
 for(let i=0;i<6;i++){
   const v=off?s.adj[i]:null;
   document.getElementById('v'+i).textContent = v===null?'—':fmt(v);
   document.getElementById('s'+i).textContent = v===null?'':('('+(v/G).toFixed(3)+(i<3?' kg':' kg·m')+')');
   document.getElementById('p'+i).textContent = v===null?'':(Math.abs(v)/RATED[i]*100).toFixed(1)+' %FS';
 }
 fs.textContent = s.max_fs? s.max_fs.toFixed(1):'0';
 const tb=document.querySelector('#stats tbody'); tb.innerHTML='';
 if(s.stats){ s.stats.forEach((row,i)=>{
   const tr=document.createElement('tr');
   tr.innerHTML='<td>'+['Fx','Fy','Fz','Mx','My','Mz'][i]+'</td>'+row.map(x=>'<td>'+x.toFixed(3)+'</td>').join('');
   tb.appendChild(tr);}); }
 recst.textContent = s.recording? ('记录中 '+s.rec_rows+' 行'):'未记录';
 H=s.history||[]; draw();
}
function drawSeries(cv, keys, cols){
 const g=cv.getContext('2d');
 const W=cv.clientWidth||400, Hh=cv.clientHeight||150;
 if(cv.width!==W) cv.width=W; if(cv.height!==Hh) cv.height=Hh;
 g.clearRect(0,0,W,Hh);
 if(!H.length) return;
 let mn=1e9,mx=-1e9;
 for(const p of H) for(const k of keys){ if(p[k]<mn)mn=p[k]; if(p[k]>mx)mx=p[k]; }
 if(mx-mn<1e-6){mx=mn+1e-6}
 const pad=(mx-mn)*0.08; mn-=pad; mx+=pad;
 keys.forEach((k,i)=>{ g.strokeStyle=cols[i]; g.lineWidth=1.4; g.beginPath();
  H.forEach((p,j)=>{ const x=j/(H.length-1||1)*W, y=Hh-(p[k]-mn)/(mx-mn)*Hh; j?g.lineTo(x,y):g.moveTo(x,y); });
  g.stroke(); });
 g.fillStyle='#94a3b8'; g.font='11px system-ui';
 g.fillText(mx.toFixed(2),4,12); g.fillText(mn.toFixed(2),4,Hh-4);
}
function draw(){
 drawSeries(document.getElementById('cvf'), [1,2,3], ['#f87171','#4ade80','#60a5fa']);
 drawSeries(document.getElementById('cvm'), [4,5,6], ['#fbbf24','#a78bfa','#22d3ee']);
}
async function post(url,body){ const r=await fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body||{})}); return r.json(); }
async function tare(){ if(!document.getElementById('idle').checked){alert('请先勾选「空载且静止」');return}
 const s=await post('/api/tare'); if(!s.ok) alert(s.error||'清零失败'); }
async function baseline(){ if(!document.getElementById('idle').checked){alert('存基线时机械臂不能动');return}
 await post('/api/baseline',{capture:true,on:true}); document.getElementById('usebl').checked=true; }
async function useBaseline(on){ await post('/api/baseline',{on:on}); }
async function tareReset(){ await post('/api/tare_reset'); document.getElementById('usebl').checked=false; }
async function rec(on){ await post('/api/record',{on:on===1}); }
async function pause(){ await post('/api/pause'); }
async function reconnect(){ await post('/api/reconnect'); }
setInterval(tick,200); tick(); window.addEventListener('resize',draw);
</script></html>"""


def stats_block(window_s: float = 10.0) -> list[list[float]] | None:
    with LOCK:
        hist = list(STATE["history"])
    if not hist:
        return None
    t_end = hist[-1][0]
    rows = [h for h in hist if t_end - h[0] <= window_s]
    if not rows:
        rows = hist[-1:]
    import statistics
    out = []
    for i in range(1, 7):
        col = [r[i] for r in rows]
        out.append([min(col), max(col), sum(col) / len(col), statistics.pstdev(col)])
    return out


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        self.send_response(code); self.send_header("Content-Type", ctype); self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/api/state"):
            with LOCK:
                adj = effective(STATE["raw"]) if (STATE["ok"] and not STATE["paused"]) else [0.0] * 6
                hist = [[round(h[0] - (STATE["history"][0][0] if STATE["history"] else 0), 3)] +
                        [round(v, 4) for v in h[1:]] for h in list(STATE["history"])[-1500:]]
                rf = STATE["rated_f"]; rm = STATE["rated_m"]
                max_fs = 0.0
                if STATE["ok"] and not STATE["paused"]:
                    v = adj
                    max_fs = max(abs(v[0]) / rf[0], abs(v[1]) / rf[1], abs(v[2]) / rf[2],
                                 abs(v[3]) / rm[0], abs(v[4]) / rm[1], abs(v[5]) / rm[2]) * 100
                s = {"ok": STATE["ok"], "error": STATE["error"], "source": STATE["source"],
                     "paused": STATE["paused"], "adj": [round(v, 4) for v in adj],
                     "rate_hz": STATE["rate_hz"], "bad": STATE["bad"], "resyncs": STATE["resyncs"],
                     "recording": STATE["recording"], "rec_rows": STATE["rec_rows"],
                     "max_fs": round(max_fs, 2), "history": hist}
                st = stats_block(10.0)
                s["stats"] = [[round(x, 4) for x in row] for row in st] if st else None
            self._send(200, json.dumps(s).encode())
        else:
            self._send(200, PAGE.encode(), "text/html; charset=utf-8")

    def do_POST(self):
        global REC_FH
        n = int(self.headers.get("Content-Length") or 0)
        body = json.loads(self.rfile.read(n) or b"{}") if n else {}
        if self.path.startswith("/api/tare"):
            with LOCK:
                off = list(STATE["raw"]); STATE["offset"] = off; STATE["tared"] = True
                STATE["last_tare"] = time.strftime("%H:%M:%S")
            self._send(200, json.dumps({"ok": True, "offset": off}).encode())
        elif self.path.startswith("/api/tare_reset"):
            with LOCK:
                STATE["offset"] = [0.0] * 6; STATE["baseline"] = [0.0] * 6
                STATE["use_baseline"] = False; STATE["tared"] = False
            self._send(200, json.dumps({"ok": True}).encode())
        elif self.path.startswith("/api/baseline"):
            with LOCK:
                if body.get("capture"):
                    STATE["baseline"] = list(STATE["raw"])
                STATE["use_baseline"] = bool(body.get("on", STATE["use_baseline"]))
                out = {"ok": True, "baseline": STATE["baseline"], "on": STATE["use_baseline"]}
            self._send(200, json.dumps(out).encode())
        elif self.path.startswith("/api/record"):
            on = bool(body.get("on"))
            with LOCK:
                if on and REC_FH is None:
                    path = REC_FILE or (pathlib.Path("runtime") / f"ft_{time.strftime('%Y%m%d_%H%M%S')}.csv")
                    path.parent.mkdir(parents=True, exist_ok=True)
                    REC_FH = open(path, "w", encoding="utf-8")
                    REC_FH.write("fx,fy,fz,mx,my,mz\n"); STATE["rec_rows"] = 0; STATE["recording"] = True
                elif not on and REC_FH is not None:
                    REC_FH.close(); REC_FH = None; STATE["recording"] = False
            self._send(200, json.dumps({"ok": True}).encode())
        elif self.path.startswith("/api/pause"):
            with LOCK:
                STATE["paused"] = not STATE["paused"]
                out = {"ok": True, "paused": STATE["paused"]}
            self._send(200, json.dumps(out).encode())
        elif self.path.startswith("/api/reconnect"):
            start_reader(SOURCE[0], SOURCE[1], SOURCE[2])
            self._send(200, json.dumps({"ok": True}).encode())
        else:
            self._send(404, b"{}")


SOURCE = ["auto", "/dev/ttyUSB0", 460800]


def pick_source(src: str, port: str) -> str:
    if src != "auto":
        return src
    try:
        r = subprocess.run(["ros2", "topic", "info", "/ft_sensor/wrench"], capture_output=True, timeout=8)
        txt = r.stdout.decode("utf-8", errors="replace")
        if "Publisher count: 0" not in txt and "Publisher count" in txt:
            return "ros"
    except Exception:  # noqa: BLE001
        pass
    import glob
    if glob.glob("/dev/ttyUSB*") or glob.glob("/dev/ttyACM*"):
        return "serial"
    try:
        r = subprocess.run([PS_EXE, "-NoProfile", "-Command",
                            "[System.IO.Ports.SerialPort]::GetPortNames() -join ','"],
                           capture_output=True, timeout=15)
        ports = r.stdout.decode("utf-8", errors="replace")
        if "COM7" in ports:
            return "windows"
    except Exception:  # noqa: BLE001
        pass
    return "windows"      # 设备固定挂在 Windows 侧时优先 Windows


def main() -> int:
    global REC_FILE
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="auto", choices=["auto", "ros", "windows", "serial", "none"])
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--http-port", type=int, default=7810)
    ap.add_argument("--record", default=None)
    ap.add_argument("--zero-json", default="config/real/ft_sensor_calibration.json")
    a = ap.parse_args()
    if a.record:
        REC_FILE = pathlib.Path(a.record)
    load_rated(a.zero_json)
    z = load_zero(a.zero_json)
    if z is not None:
        with LOCK:
            STATE["offset"] = z; STATE["tared"] = True
        print(f"[ft] 已载入零点偏置 {[round(v,2) for v in z]}")
    src = pick_source(a.source, a.port)
    SOURCE[0], SOURCE[1], SOURCE[2] = src, a.port, a.baud
    if src != "none":
        start_reader(src, a.port, a.baud)
    import socket
    with socket.socket() as probe:
        probe.settimeout(0.5)
        if probe.connect_ex(("127.0.0.1", a.http_port)) == 0:
            print(f"[ft] 端口 {a.http_port} 已有实例在跑，直接复用：http://127.0.0.1:{a.http_port}/")
            return 0
    print(f"[ft] 页面 http://127.0.0.1:{a.http_port}/   数据源={src}")
    try:
        ThreadingHTTPServer(("127.0.0.1", a.http_port), Handler).serve_forever()
    except OSError as exc:
        print(f"[ft] 端口 {a.http_port} 绑定失败：{exc}（已有实例在跑就忽略）")
        return 0
    return 0


if __name__ == "__main__":
    raise SystemExit(main())