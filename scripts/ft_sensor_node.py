#!/usr/bin/env python3
"""坤维 KWR75 六轴力/力矩传感器 → ROS 2（2026-11-25 接入）。

协议（KWR75用户手册 V21.6.75.3.3LB，非定制版长数据格式 28 字节 / RS485）
----------------------------------------------------------------------
  串口：460800 8N1（默认；可用 0x50 01/02/04 改，改后必须断电重启）
  命令帧（4 字节）：0x48 0xAA 0x0D 0x0A  → 1 kHz 连续发送，数据帧以 0x48 开头
                    0x49 0xAA 0x0D 0x0A  → 单次转换（第一次只启动刷新，第二次才回）
                    0x43 0xAA 0x0D 0x0A  → 停止发送
  数据帧（28 字节）：[0x48 或 0x49] 0xAA + 6 × float32(小端) + 0x0D 0x0A
     6 个分量顺序：Fx Fy Fz（**kg**，kgf）、Mx My Mz（**kg·m**）
     ROS 用 N / N·m，所以发布前乘 9.80665。
  手册给出的样例帧已在本仓库测试里逐位校验（Fx=-9.77873 vs 手册 -9.7787）。

WSL 侧接线（Windows 的 COM3 不能被 WSL 直接打开）
------------------------------------------------
  Windows（管理员 PowerShell）：
      usbipd list
      usbipd bind     --busid <BUSID>
      usbipd attach   --wsl --busid <BUSID>
  WSL：
      sudo usermod -aG dialout $USER           # 重新登录生效
      echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
      cat /sys/bus/usb-serial/devices/ttyUSB0/latency_timer   # 应为 1
  **互斥**：数采软件 SenserLinker 会独占 COM3；跑本节点前请先关闭它。
  （就像 RVS 与 ROS 相机互斥、HITBOT Studio 与夹爪桥互斥一样。）

用法
----
    source scripts/source_dev_env.sh --full

    # 先离线自检：用手册样例帧验证解析与单位换算（不需要硬件）
    python3 scripts/ft_sensor_node.py --self-test

    # 真机采集（默认流模式，1 kHz）
    python3 scripts/ft_sensor_node.py                      # 发布 /ft_sensor/wrench
    python3 scripts/ft_sensor_node.py --port /dev/ttyUSB0 --baud 460800
    python3 scripts/ft_sensor_node.py --poll --rate 100    # 轮询模式（40 Hz 级别）

发布：
    /ft_sensor/wrench        geometry_msgs/WrenchStamped  （N / N·m）
    /ft_sensor/diagnostics   std_msgs/String（JSON：帧数/坏帧/速率/温度无）
退出码：0 正常；2 串口打不开（被占用/未 attach）；3 自检失败；4 收不到数据。
"""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import pathlib
import struct
import sys
import threading
import time

sys.stdout.reconfigure(line_buffering=True)

REPO = pathlib.Path(__file__).resolve().parents[1]
CONFIG = REPO / "config" / "ft_sensor" / "kwr75.yaml"
G = 9.80665                      # kgf → N；kgf·m → N·m
FRAME_LEN = 28
HEADERS = (0x49, 0x48)
MARKER = 0xAA
TRAILER = b"\x0d\x0a"
COMPONENTS = ("fx", "fy", "fz", "mx", "my", "mz")


def parse_frame(frame: bytes, gravity: float = G, raw_unit: str = "N") -> dict | None:
    """解析一帧 28 字节；不合法返回 None。

    单位换算在这里完成：手册给的是 kg / kg·m，ROS 需要 N / N·m。
    """
    if len(frame) != FRAME_LEN:
        return None
    if frame[0] not in HEADERS or frame[1] != MARKER or frame[-2:] != TRAILER:
        return None
    raw = struct.unpack("<6f", frame[2:26])
    if any(not math.isfinite(v) for v in raw):
        return None
    scale = gravity if raw_unit.lower().startswith("kg") else 1.0   # 设备实测输出 N/N·m
    force = [raw[0] * scale, raw[1] * scale, raw[2] * scale]
    torque = [raw[3] * scale, raw[4] * scale, raw[5] * scale]
    return {"force": force, "torque": torque, "raw": list(raw),
            "frame_header": frame[0]}


class FrameParser:
    """从字节流里切出完整帧；容忍丢字节与噪声（靠 0xAA + 尾部 0D0A 双校验）。"""

    def __init__(self, gravity: float = G, raw_unit: str = "N") -> None:
        self.buffer = bytearray()
        self.gravity = gravity
        self.raw_unit = raw_unit
        self.bad_frames = 0
        self.resyncs = 0

    def feed(self, data: bytes) -> list[dict]:
        self.buffer.extend(data)
        out: list[dict] = []
        while True:
            if len(self.buffer) < FRAME_LEN:
                break
            if self.buffer[0] not in HEADERS or self.buffer[1] != MARKER:
                # 丢到下一个可能的帧头（下一个 0x49/0x48 后面紧跟 0xAA）
                index = self._next_header()
                if index <= 0:
                    self.buffer.clear()
                    self.resyncs += 1
                    break
                del self.buffer[:index]
                self.resyncs += 1
                continue
            frame = bytes(self.buffer[:FRAME_LEN])
            if frame[-2:] != TRAILER:
                del self.buffer[:1]        # 尾部不对：只丢一个字节，继续找
                self.bad_frames += 1
                continue
            parsed = parse_frame(frame, self.gravity, self.raw_unit)
            del self.buffer[:FRAME_LEN]
            if parsed is None:
                self.bad_frames += 1
                continue
            out.append(parsed)
        return out

    def _next_header(self) -> int:
        for i in range(1, len(self.buffer) - 1):
            if self.buffer[i] in HEADERS and self.buffer[i + 1] == MARKER:
                return i
        return -1



ZERO_FILE = REPO / "config" / "real" / "ft_sensor_calibration.json"
COMMON_YAML = REPO / "config" / "tasks" / "common.yaml"
STREAM_PS = r"C:\Users\Public\kwr75_stream.ps1"


def load_gravity_model(
    cal_path: pathlib.Path = ZERO_FILE,
    common_path: pathlib.Path = COMMON_YAML,
    gravity: float = G,
) -> dict:
    """加载单源空载/带件质量与传感器系质心（config/real/ft_sensor_calibration.json + common.yaml）。"""
    empty_mass = 6.353
    empty_cog = [0.0035, 0.0017, 0.0685]
    mount_rz_deg = 0.0
    try:
        d = json.loads(cal_path.read_text(encoding="utf-8"))
        if d.get("tool_mass_kg") is not None:
            empty_mass = float(d["tool_mass_kg"])
        cog_raw = d.get("cog_sensor_m") or d.get("cog_m")
        if isinstance(cog_raw, list) and len(cog_raw) == 3:
            empty_cog = [float(v) for v in cog_raw]
        if d.get("mount_rz_deg") is not None:
            mount_rz_deg = float(d["mount_rz_deg"])
    except Exception:  # noqa: BLE001
        pass

    wp_mass = 9.850
    wp_cog_sensor = [-0.0460, 0.0, 0.3305]  # flange (-46, 0, 375.5) mm - ft_sensor (0, 0, 45) mm
    try:
        import yaml

        cm = yaml.safe_load(common_path.read_text(encoding="utf-8")) or {}
        if cm.get("tool_payload_with_workpiece_kg") and cm.get("tool_payload_empty_kg"):
            wp_mass = float(cm["tool_payload_with_workpiece_kg"]) - float(cm["tool_payload_empty_kg"])
        piv_mm = cm.get("workpiece_pivot_in_flange_mm")
        if isinstance(piv_mm, list) and len(piv_mm) == 3:
            wp_cog_sensor = [
                float(piv_mm[0]) / 1000.0,
                float(piv_mm[1]) / 1000.0,
                (float(piv_mm[2]) - 45.0) / 1000.0,
            ]
    except Exception:  # noqa: BLE001
        pass

    carried_mass = empty_mass + wp_mass
    carried_cog = [
        (empty_mass * empty_cog[i] + wp_mass * wp_cog_sensor[i]) / max(carried_mass, 1e-6)
        for i in range(3)
    ]
    return {
        "empty_mass_kg": round(empty_mass, 4),
        "empty_cog_sensor_m": [round(v, 5) for v in empty_cog],
        "carried_mass_kg": round(carried_mass, 4),
        "carried_cog_sensor_m": [round(v, 5) for v in carried_cog],
        "mount_rz_deg": round(mount_rz_deg, 4),
        "gravity": float(gravity),
    }


class PoseGravityCompensator:
    """Thread-safe real-time pose-tracked gravity compensator using single-source CS625 FK.

    - Subscribes to `/joint_states` -> computes `R_base_to_sensor = cs625_fk(q)["T_ft"][:3, :3]`.
    - Supports empty (`6.353 kg`) vs carried (`16.203 kg` + combined CoG) via `/cs625/grasp_state_event`
      and `/ft_sensor/set_carrying` (`std_srvs/srv/SetBool`, aligned 1:1 with C++17 driver).
    - When `/joint_states` has not arrived yet, safely falls back to passthrough (static tare only).
    """

    JOINTS = (
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    )

    def __init__(self, model: dict | None = None) -> None:
        m = model or load_gravity_model()
        self._lock = threading.Lock()
        self._empty_mass = float(m["empty_mass_kg"])
        self._empty_cog = [float(v) for v in m["empty_cog_sensor_m"]]
        self._carried_mass = float(m["carried_mass_kg"])
        self._carried_cog = [float(v) for v in m["carried_cog_sensor_m"]]
        self._mount_rz_deg = float(m.get("mount_rz_deg", 0.0))
        self._gravity = float(m.get("gravity", G))
        self._carrying = False
        self._rot_bs = None  # 3x3 numpy array when /joint_states is live
        self._last_js_ts = 0.0
        self._fk_fn = None

    def _get_fk(self):
        if self._fk_fn is None:
            scripts_dir = str(REPO / "scripts")
            if scripts_dir not in sys.path:
                sys.path.insert(0, scripts_dir)
            from real_roller_admittance_insert import cs625_fk

            self._fk_fn = cs625_fk
        return self._fk_fn

    def update_joints(self, names: list[str] | tuple[str, ...], positions: list[float] | tuple[float, ...]) -> bool:
        idx = {n: i for i, n in enumerate(names)}
        q = []
        for j in self.JOINTS:
            i = idx.get(j)
            if i is None or i >= len(positions):
                return False
            q.append(float(positions[i]))
        import numpy as np

        fk = self._get_fk()(np.asarray(q, dtype=float))
        rot_bs = fk["T_ft"][:3, :3].copy()
        with self._lock:
            self._rot_bs = rot_bs
            self._last_js_ts = time.time()
        return True

    def set_carrying(self, carrying: bool) -> str:
        with self._lock:
            self._carrying = bool(carrying)
            m = self._carried_mass if self._carrying else self._empty_mass
        return f"payload_set_{'workpiece' if carrying else 'empty'}_{m:.3f}kg"

    def handle_grasp_event(self, event_text: str) -> bool | None:
        ev = (event_text or "").strip().lower()
        if any(k in ev for k in ("workpiece_detached", "carrying:false", "release", "detached")):
            self.set_carrying(False)
            return False
        if any(k in ev for k in ("workpiece_attached", "carrying:true", "grasp_confirmed", "attached")):
            self.set_carrying(True)
            return True
        return None

    def gravity_free(self, phys6: list[float] | tuple[float, ...]) -> list[float]:
        """Subtract posture-dependent gravity/moment from physical wrench (which already has zero_f/zero_m removed)."""
        with self._lock:
            rot_bs = self._rot_bs
            carrying = self._carrying
            mass = self._carried_mass if carrying else self._empty_mass
            cog = self._carried_cog if carrying else self._empty_cog
            mount_rz_deg = self._mount_rz_deg
            g = self._gravity
        if rot_bs is None:
            return [float(v) for v in phys6[:6]]
        f_ext, m_ext = compensate_gravity(
            phys6[:3], phys6[3:6], rot_bs, mass, cog,
            zero_force_n=(0.0, 0.0, 0.0), zero_torque_nm=(0.0, 0.0, 0.0),
            gravity=g, mount_rz_deg=mount_rz_deg,
        )
        return [f_ext[0], f_ext[1], f_ext[2], m_ext[0], m_ext[1], m_ext[2]]

    @property
    def has_pose(self) -> bool:
        with self._lock:
            return self._rot_bs is not None

    @property
    def carrying(self) -> bool:
        with self._lock:
            return self._carrying

    @property
    def active_mass_kg(self) -> float:
        with self._lock:
            return self._carried_mass if self._carrying else self._empty_mass


class SessionTareState:
    """Thread-safe session tare for /ft_sensor/wrench_compensated ONLY.

    CRITICAL CONTRACT:
      - `/ft_sensor/wrench` MUST remain untouched physical wrench (`raw - calibrated_zero`)
        so downstream safety guards (`DROP_DETECTED >= 120 N` in C++17 executor and
        gravity-based carrying hysteresis in `cs625_hmi/ros_bridge.py`) stay accurate.
      - `/ft_sensor/tare` averages the latest up to `window` physical frames and subtracts
        that offset exclusively from `/ft_sensor/wrench_compensated`.
    """

    def __init__(self, window: int = 10) -> None:
        self._lock = threading.Lock()
        self._buf: deque[list[float]] = deque(maxlen=max(1, int(window)))
        self._offset: list[float] = [0.0] * 6
        self._tared: bool = False

    def record(self, wrench6: list[float] | tuple[float, ...]) -> None:
        vals = [float(v) for v in wrench6[:6]]
        with self._lock:
            self._buf.append(vals)

    def tare(self) -> tuple[bool, str]:
        with self._lock:
            n = len(self._buf)
            if n == 0:
                return False, "尚未收到 KWR75 有效数据帧，无法执行会话归零"
            mean = [sum(sample[i] for sample in self._buf) / float(n) for i in range(6)]
            self._offset = mean
            self._tared = True
        return (
            True,
            f"KWR75 会话归零完成（近 {n} 帧均值 F=[{mean[0]:+.2f},{mean[1]:+.2f},{mean[2]:+.2f}] N, "
            f"M=[{mean[3]:+.3f},{mean[4]:+.3f},{mean[5]:+.3f}] N·m；仅作用于 /ft_sensor/wrench_compensated）",
        )

    def compensated(self, wrench6: list[float] | tuple[float, ...]) -> list[float]:
        with self._lock:
            off = self._offset
            return [float(wrench6[i]) - off[i] for i in range(6)]

    @property
    def tared(self) -> bool:
        with self._lock:
            return self._tared

    @property
    def offset(self) -> list[float]:
        with self._lock:
            return list(self._offset)


def _attach_tare_service(
    node,
    tare_state: SessionTareState,
    *,
    comp_topic: str = "/ft_sensor/wrench_compensated",
    tare_service: str = "/ft_sensor/tare",
    gravity_comp: PoseGravityCompensator | None = None,
    joint_states_topic: str = "/joint_states",
    grasp_event_topic: str = "/cs625/grasp_state_event",
    set_carrying_service: str = "/ft_sensor/set_carrying",
):
    """Attach `/ft_sensor/wrench_compensated`, `/ft_sensor/tare`, and optional live FK gravity-comp interfaces."""
    from geometry_msgs.msg import WrenchStamped
    from std_srvs.srv import Trigger

    # RELIABLE depth 50 is compatible with both BEST_EFFORT (SensorDataQoS) and RELIABLE subscribers.
    pub_comp = node.create_publisher(WrenchStamped, comp_topic, 50)

    def _on_tare(_req, resp):
        ok, msg = tare_state.tare()
        resp.success = bool(ok)
        resp.message = str(msg)
        if ok:
            node.get_logger().info(f"[ft_sensor_node] {msg}")
        else:
            node.get_logger().warning(f"[ft_sensor_node] {msg}")
        return resp

    srv = node.create_service(Trigger, tare_service, _on_tare)

    if gravity_comp is not None:
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from std_srvs.srv import SetBool

        js_sub = node.create_subscription(
            JointState,
            joint_states_topic,
            lambda m: gravity_comp.update_joints(m.name, m.position),
            qos_profile_sensor_data,
        )
        ge_sub = node.create_subscription(
            String,
            grasp_event_topic,
            lambda m: gravity_comp.handle_grasp_event(m.data),
            10,
        )

        def _on_set_carrying(req, resp):
            msg = gravity_comp.set_carrying(bool(req.data))
            resp.success = True
            resp.message = msg
            node.get_logger().info(f"[ft_sensor_node] /ft_sensor/set_carrying -> {msg}")
            return resp

        carry_srv = node.create_service(SetBool, set_carrying_service, _on_set_carrying)
        # Keep references alive on node to avoid GC
        setattr(node, "_ft_extra_handles", (js_sub, ge_sub, carry_srv))

    return pub_comp, srv


def _make_wrench_msg(stamp, frame_id: str, w6: list[float]):
    from geometry_msgs.msg import WrenchStamped

    msg = WrenchStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.wrench.force.x = float(w6[0])
    msg.wrench.force.y = float(w6[1])
    msg.wrench.force.z = float(w6[2])
    msg.wrench.torque.x = float(w6[3])
    msg.wrench.torque.y = float(w6[4])
    msg.wrench.torque.z = float(w6[5])
    return msg


def compensate_gravity(
    force_n: list[float] | tuple[float, ...],
    torque_nm: list[float] | tuple[float, ...],
    rot_base_to_sensor,
    mass_kg: float,
    cog_sensor_m: list[float] | tuple[float, ...],
    zero_force_n: list[float] | tuple[float, ...] = (0.0, 0.0, 0.0),
    zero_torque_nm: list[float] | tuple[float, ...] = (0.0, 0.0, 0.0),
    gravity: float = G,
    mount_rz_deg: float = 0.0,
) -> tuple[list[float], list[float]]:
    """实时在线重力补偿（传感器坐标系）：扣除零点偏置与当前姿态下的负载重力/弯矩。

    符号约定（2026-12-15 实测）：F_s = F0 + m * g_s, M_s = M0 + r_s x (m * g_s)，
    其中 g_s = (R_base_sensor @ Rz(mount_rz_deg))^T @ [0, 0, -g]。返回净外部接触力与力矩 (F_ext, M_ext)。
    """
    import numpy as np
    R_bs = np.asarray(rot_base_to_sensor, dtype=float).reshape(3, 3)
    if abs(float(mount_rz_deg)) > 1e-6:
        th = math.radians(float(mount_rz_deg))
        c, s = math.cos(th), math.sin(th)
        R_bs = R_bs @ np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)
    g_s = R_bs.T @ np.array([0.0, 0.0, -float(gravity)], dtype=float)
    fg = float(mass_kg) * g_s
    mg = np.cross(np.asarray(cog_sensor_m, dtype=float), fg)
    f_ext = np.asarray(force_n, dtype=float) - np.asarray(zero_force_n, dtype=float) - fg
    m_ext = np.asarray(torque_nm, dtype=float) - np.asarray(zero_torque_nm, dtype=float) - mg
    return [float(v) for v in f_ext], [float(v) for v in m_ext]


def load_zero(path: pathlib.Path = ZERO_FILE) -> tuple[list[float], list[float]]:
    """读取零点偏置（N / N·m）；读不到就返回全零。"""
    try:
        d = json.loads(path.read_text(encoding="utf-8"))
        f = d.get("zero_force_n") or [0.0] * 3
        m = d.get("zero_torque_nm") or [0.0] * 3
        return [float(v) for v in f], [float(v) for v in m]
    except Exception:  # noqa: BLE001
        return [0.0] * 3, [0.0] * 3


def windows_frames(port: str = "COM7", baud: int = 460800):
    """Windows 侧流式读取（设备挂在 Windows COM7 时用）。产出 raw(N) 与计数。"""
    import subprocess
    from wsl_win import powershell_path
    ps = powershell_path()
    if ps is None:
        raise FileNotFoundError("找不到 powershell.exe（PATH 与 /mnt/c 兜底都没有）")
    proc = subprocess.Popen([ps, "-NoProfile", "-ExecutionPolicy", "Bypass",
                             "-File", STREAM_PS, "-Port", port, "-Baud", str(baud)],
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    try:
        for line in proc.stdout:  # type: ignore[union-attr]
            s = line.decode("utf-8", errors="replace").strip()
            if not s.startswith("{"):
                continue
            try:
                d = json.loads(s)
            except ValueError:
                continue
            if d.get("ok"):
                yield d
    finally:
        try:
            if proc.stdout is not None:
                proc.stdout.close()
        except Exception:  # noqa: BLE001
            pass
        if proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=1.5)
            except Exception:  # noqa: BLE001
                try:
                    proc.kill()
                    proc.wait(timeout=1.0)
                except Exception:  # noqa: BLE001
                    pass


BAD_EVENTS_WARN_PER_MIN = 30.0    # 坏帧+重同步 合计超过它 → 告警（约 0.05% 帧；正常 3–6/min）


def event_rates(bad_now: int, resync_now: int, bad_prev: int, resync_prev: int,
                span_s: float) -> tuple[float, float, bool]:
    """(坏帧/分, 重同步/分, 是否告警)。纯函数，便于测试。"""
    span = max(1e-6, float(span_s))
    bad = (int(bad_now) - int(bad_prev)) / span * 60.0
    resync = (int(resync_now) - int(resync_prev)) / span * 60.0
    return bad, resync, (bad + resync) > BAD_EVENTS_WARN_PER_MIN


def self_test() -> int:
    """用手册样例帧做离线自检（不需要硬件）。"""
    sample = bytes.fromhex(
        "49AAB0751CC19B3FEDC0AE5CF040D4B52DBE5F55993E7C1AB0BB0D0A")
    parsed = parse_frame(sample, raw_unit="kgf")   # 手册样例是 kg
    if parsed is None:
        print("自检失败：样例帧解析不出来")
        return 3
    expect_raw = [-9.77873, -7.41401, 7.51131, -0.16964, 0.29948, -0.00537]
    for name, got, want in zip(COMPONENTS, parsed["raw"], expect_raw):
        if abs(got - want) > 1e-4:
            print(f"自检失败：{name} 期望 {want} 实得 {got}")
            return 3
    print("自检通过：28 字节帧解析与手册一致")
    print(f"  原始（kg / kg·m）  {[round(v, 5) for v in parsed['raw']]}")
    print(f"  换算后（N / N·m）  force {[round(v, 2) for v in parsed['force']]} "
          f"torque {[round(v, 3) for v in parsed['torque']]}")
    # 容错：前面塞垃圾、中间丢字节，仍应切出正确帧
    parser = FrameParser()
    frames = parser.feed(b"\x00\x11garbage" + sample + b"\x99" + sample)
    print(f"  容错测试：切出 {len(frames)} 帧（应为 2），坏帧 {parser.bad_frames}，重同步 {parser.resyncs}")
    return 0 if len(frames) == 2 else 3


def load_config() -> dict:
    import yaml
    payload = yaml.safe_load(CONFIG.read_text(encoding="utf-8")) or {}
    return payload


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default=None, help="串口设备（默认读 config）")
    parser.add_argument("--baud", type=int, default=None, help="波特率（默认 460800）")
    parser.add_argument("--poll", action="store_true",
                        help="轮询模式（发 0x49，适合低速率观察）；默认流模式 0x48")
    parser.add_argument("--rate", type=float, default=0.0,
                        help="轮询模式的目标频率 Hz（默认 20；流模式忽略）")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="采集时长秒（0 = 一直跑到 Ctrl+C）")
    parser.add_argument("--self-test", action="store_true", help="只跑离线自检")
    parser.add_argument("--source", default="auto", choices=["auto", "serial", "windows"],
                        help="auto：WSL 有 ttyUSB 走串口，否则走 Windows COM7")
    parser.add_argument("--topic", default=None)
    parser.add_argument("--frame-id", default=None)
    args = parser.parse_args()

    if args.self_test:
        return self_test()

    cfg = load_config()
    sensor = cfg.get("sensor") or {}
    ros = cfg.get("ros") or {}
    port = args.port or str(sensor.get("port", "/dev/ttyUSB0"))
    baud = args.baud or int(sensor.get("baudrate", 460800))
    topic = args.topic or str(ros.get("topic", "/ft_sensor/wrench"))
    frame_id = args.frame_id or str(ros.get("frame_id", "ft_sensor"))
    gravity = float(sensor.get("gravity_m_s2", G))
    raw_unit = str(sensor.get("force_unit", "N"))
    zero_f, zero_m = load_zero()
    commands = sensor.get("command") or {}
    stream_cmd = bytes(commands.get("stream_1khz", [0x48, 0xAA, 0x0D, 0x0A]))
    poll_cmd = bytes(commands.get("poll_once", [0x49, 0xAA, 0x0D, 0x0A]))
    stop_cmd = bytes(commands.get("stop", [0x43, 0xAA, 0x0D, 0x0A]))

    source = args.source
    if source == "auto":
        import glob as _glob
        source = "serial" if (_glob.glob("/dev/ttyUSB*") or _glob.glob("/dev/ttyACM*")) else "windows"
    if source == "windows":
        return run_windows_source(topic, frame_id, zero_f, zero_m, args.duration)

    try:
        import serial
    except ImportError:
        print("缺少 pyserial：pip install pyserial")
        return 2
    try:
        link = serial.Serial(port=port, baudrate=baud, bytesize=8, parity="N",
                             stopbits=1, timeout=0.05)
    except Exception as error:      # noqa: BLE001
        print(f"打不开串口 {port} @ {baud}：{error}")
        print("检查：① usbipd attach 是否完成（WSL）；② SenserLinker 是否还占用 COM3；"
              "③ 当前用户是否在 dialout 组")
        return 2

    if args.poll:
        link.write(poll_cmd)        # 手册：第一次只启动内部刷新
        time.sleep(0.05)
        period = 1.0 / max(1.0, args.rate or 20.0)
    else:
        link.write(stream_cmd)
        period = 0.0

    import rclpy
    from geometry_msgs.msg import WrenchStamped
    from rclpy.node import Node
    from std_msgs.msg import String

    rclpy.init(args=None)
    node = Node("ft_sensor_node")
    pub = node.create_publisher(WrenchStamped, topic, 50)
    comp_topic = str(ros.get("compensated_topic", "/ft_sensor/wrench_compensated"))
    tare_service = str(ros.get("tare_service", "/ft_sensor/tare"))
    tare_state = SessionTareState(window=10)
    gravity_comp = PoseGravityCompensator(load_gravity_model(gravity=gravity))
    pub_comp, _tare_srv = _attach_tare_service(
        node, tare_state, comp_topic=comp_topic, tare_service=tare_service,
        gravity_comp=gravity_comp,
    )
    diag = node.create_publisher(String, str(ros.get("diagnostics_topic", "/ft_sensor/diagnostics")), 10)
    print(
        f"已连接 {port} @ {baud}，{'轮询' if args.poll else '流模式 1 kHz'} → "
        f"发布 {topic} & {comp_topic}（FK 姿态重力补偿 + {tare_service} + /ft_sensor/set_carrying）"
    )

    stream = FrameParser(gravity, raw_unit)
    frames = 0
    started = time.time()
    last_report = started
    last_poll = 0.0
    # 2026-12-18：坏帧/重同步的变化率（每分钟），而不是只看累计值。
    # 累计值会随运行时间线性增长，"看起来变多"其实只是跑得久；
    # 代理/拓展坞/线路问题时它才会变快。
    prev_bad = stream.bad_frames
    prev_resync = stream.resyncs
    prev_mark = started
    bad_per_min = resync_per_min = 0.0
    try:
        while rclpy.ok():
            if args.poll and time.time() - last_poll >= period:
                link.write(poll_cmd)
                last_poll = time.time()
            chunk = link.read(link.in_waiting or 1)
            for item in stream.feed(chunk) if chunk else []:
                stamp = node.get_clock().now().to_msg()
                f = item["force"]; m = item["torque"]
                phys = [
                    f[0] - zero_f[0], f[1] - zero_f[1], f[2] - zero_f[2],
                    m[0] - zero_m[0], m[1] - zero_m[1], m[2] - zero_m[2],
                ]
                gfree = gravity_comp.gravity_free(phys)
                tare_state.record(gfree)
                pub.publish(_make_wrench_msg(stamp, frame_id, phys))
                pub_comp.publish(_make_wrench_msg(stamp, frame_id, tare_state.compensated(gfree)))
                frames += 1
            now = time.time()
            if now - last_report >= 2.0:
                rate = frames / max(1e-6, now - started)
                span = max(1e-6, now - prev_mark)
                bad_per_min = (stream.bad_frames - prev_bad) / span * 60.0
                resync_per_min = (stream.resyncs - prev_resync) / span * 60.0
                prev_bad, prev_resync, prev_mark = (
                    stream.bad_frames, stream.resyncs, now)
                warn = (bad_per_min + resync_per_min) > BAD_EVENTS_WARN_PER_MIN
                payload = {"frames": frames, "rate_hz": round(rate, 1),
                           "bad_frames": stream.bad_frames, "resyncs": stream.resyncs,
                           "bad_per_min": round(bad_per_min, 1),
                           "resync_per_min": round(resync_per_min, 1),
                           "warn": bool(warn),
                           "tared": tare_state.tared,
                           "tare_offset_f": [round(v, 3) for v in tare_state.offset[:3]],
                           "gravity_comp_active": gravity_comp.has_pose,
                           "carrying": gravity_comp.carrying,
                           "payload_mass_kg": gravity_comp.active_mass_kg,
                           "port": port, "baud": baud}
                diag.publish(String(data=json.dumps(payload, ensure_ascii=False)))
                message = (f"帧 {frames}｜{rate:.1f} Hz｜坏帧 {stream.bad_frames}"
                           f"（{bad_per_min:.1f}/min）｜重同步 {stream.resyncs}"
                           f"（{resync_per_min:.1f}/min）")
                if warn:
                    node.get_logger().warning(
                        message + f"｜**超过 {BAD_EVENTS_WARN_PER_MIN:.0f} 次/分**：查拓展坞/线路/usbip")
                else:
                    node.get_logger().info(message)
                last_report = now
            rclpy.spin_once(node, timeout_sec=0.0)
            if args.duration and now - started >= args.duration:
                break
            if frames == 0 and now - started > 5.0:
                print("5 s 内没有收到任何数据帧：检查波特率（460800）、接线 A/B、"
                      "传感器是否已上电，或是否被数采软件占用")
                break
    except KeyboardInterrupt:
        pass
    finally:
        try:
            link.write(stop_cmd)
            link.close()
        except Exception:      # noqa: BLE001
            pass
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:      # noqa: BLE001
            pass
    elapsed = time.time() - started
    print(f"结束：{frames} 帧 / {elapsed:.1f} s = {frames / max(1e-6, elapsed):.1f} Hz")
    return 0 if frames else 4


def run_windows_source(topic: str, frame_id: str, zero_f, zero_m, duration: float = 0.0) -> int:
    import signal as _signal
    import rclpy
    from geometry_msgs.msg import WrenchStamped
    from rclpy.node import Node
    from std_msgs.msg import String

    def _handle_stop(signum, _frame):
        raise KeyboardInterrupt(f"signal {signum}")

    try:
        _signal.signal(_signal.SIGTERM, _handle_stop)
        _signal.signal(_signal.SIGINT, _handle_stop)
    except ValueError:
        pass

    rclpy.init(args=None)
    node = Node("ft_sensor_node")
    pub = node.create_publisher(WrenchStamped, topic, 50)
    tare_state = SessionTareState(window=10)
    gravity_comp = PoseGravityCompensator(load_gravity_model())
    pub_comp, _tare_srv = _attach_tare_service(
        node, tare_state,
        comp_topic="/ft_sensor/wrench_compensated",
        tare_service="/ft_sensor/tare",
        gravity_comp=gravity_comp,
    )
    diag = node.create_publisher(String, "/ft_sensor/diagnostics", 10)
    print(
        f"Windows COM7 流式读取 → 发布 {topic} & /ft_sensor/wrench_compensated"
        f"（FK 姿态重力补偿 + /ft_sensor/tare + /ft_sensor/set_carrying；已扣校准零点 F={zero_f} M={zero_m}）"
    )
    started = time.time(); last = started; frames = 0; bad = 0; rate = 0.0
    try:
        for d in windows_frames():
            if not rclpy.ok():
                break
            raw = d["raw"]
            stamp = node.get_clock().now().to_msg()
            phys = [
                raw[0] - zero_f[0], raw[1] - zero_f[1], raw[2] - zero_f[2],
                raw[3] - zero_m[0], raw[4] - zero_m[1], raw[5] - zero_m[2],
            ]
            gfree = gravity_comp.gravity_free(phys)
            tare_state.record(gfree)
            pub.publish(_make_wrench_msg(stamp, frame_id, phys))
            pub_comp.publish(_make_wrench_msg(stamp, frame_id, tare_state.compensated(gfree)))
            frames += 1; bad = d.get("bad", bad); rate = d.get("rate", rate)
            now = time.time()
            if now - last >= 2.0:
                diag.publish(String(data=json.dumps(
                    {"frames": frames, "rate_hz": rate, "bad_frames": bad,
                     "source": "windows:COM7", "zero_applied": True,
                     "tared": tare_state.tared,
                     "tare_offset_f": [round(v, 3) for v in tare_state.offset[:3]],
                     "gravity_comp_active": gravity_comp.has_pose,
                     "carrying": gravity_comp.carrying,
                     "payload_mass_kg": gravity_comp.active_mass_kg},
                    ensure_ascii=False)))
                last = now
            rclpy.spin_once(node, timeout_sec=0.0)
            if duration and now - started >= duration:
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
    print(f"结束：{frames} 帧，{rate} Hz，坏帧 {bad}")
    return 0 if frames else 4


if __name__ == "__main__":
    raise SystemExit(main())
