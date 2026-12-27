#!/usr/bin/env python3
"""125 Hz 流式力控（力控主导），2026-12-18。

和旧 `force_control_admittance.py` 的区别（这是所有者指出的"走偏"）：
  旧：读力 → 算 20 µm → **MoveIt 规划 + 发一条轨迹** → 再读力   ≈0.3 Hz（力只是"监测"）
  新：读力 → 导纳律 → Δx → **J⁻¹ → q 指令直接流给 forward_position_controller**
      → 硬件 servoj 流式执行                    目标 125 Hz（控制周期 8 ms）

为什么现在能这么做（驱动侧证据）：
  · `cs625_controllers.yaml: update_rate: 125`；
  · 硬件接口声明 position **和 velocity** 命令接口；
  · 驱动 read() 使用 `servoj_gain / servoj_lookahead_time / servoj_time` → 底层就是位置流；
  · 驱动自带 `forward_position_controller`（JointGroupPositionController，直发位置）。

控制律（单轴，沿工具 −Z 下压）：阻尼型导纳
    v = (F_target − F_meas) / b          [mm/s]，b 单位 N·s/mm
    dz = clamp(v·dt, ±v_max·dt)
安全包络（每周期都查，任一触发立即停并退回 arm_controller）：
  · 速度 ≤ v_max（默认 5 mm/s）
  · 累计深度 ≤ max_depth_mm（默认 30）
  · |F| > over_force_n（默认 25 N）→ 停
  · 力数据超时（>50 ms）→ 停
  · 工作空间盒（config workspace_bounds）

用法：
    python3 scripts/force_admittance_stream.py --sil            # 离线验证控制律（不动臂）
    python3 scripts/force_admittance_stream.py --check          # 只查接口/雅可比可用性
    python3 scripts/force_admittance_stream.py --execute        # 真机流式力控（危险，需在场）
"""
from __future__ import annotations
import argparse
import math
import pathlib
import sys
import time


JOINTS = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")


def canonical_positions(name, position) -> list[float]:
    """把 /joint_states 的 (name, position) **按 JOINTS 顺序**重排。

    2026-12-18 事故：驱动发布的 name 顺序是
    (elbow, shoulder_lift, shoulder_pan, wrist_1..3)，直接 zip 过滤会把肘角塞给 J1，
    实测要求 J1 在一个 8 ms 周期内跳到 1.66 rad（207 rad/s），控制器拒绝并打印
    "exceeding the joint velocity limits"。**这条函数必须被复用，不能再手写。**
    """
    by_name = dict(zip(name, position))
    missing = [j for j in JOINTS if j not in by_name]
    if missing:
        raise ValueError(f"/joint_states 缺少关节 {missing}")
    return [float(by_name[j]) for j in JOINTS]


def too_far(current, target, max_delta_rad: float = 0.02) -> tuple[bool, float]:
    """单周期最大关节增量检查（8 ms 内 0.02 rad ≈ 2.5 rad/s，远低于上限）。"""
    worst = max((abs(float(a) - float(b)) for a, b in zip(current, target)), default=0.0)
    return worst > max_delta_rad, worst


sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from safety_limits import load_joint_limits_rad as _load_joint_limits_rad  # noqa: E402

SAFE_JOINT_LIMITS = {name: (lo, hi) for name, lo, hi in _load_joint_limits_rad()}
JOINT_EFFORT_LIMIT_NM = {"shoulder_pan_joint": 730.0, "shoulder_lift_joint": 730.0,
                         "elbow_joint": 430.0, "wrist_1_joint": 100.0,
                         "wrist_2_joint": 100.0, "wrist_3_joint": 100.0}


class SafetyLimits:
    """流式循环内的安全包络（2026-12-18）。

    为什么必须有这一层：`execute_assembly_chunks.py` 里的 Σ|τ|45、单关节 70%、
    关节区间，在切到 `forward_position_controller` 之后**一条都不生效**——那条路径
    根本不经过那个执行器。力控期间唯一的安全来源就是这里。
    """

    # 单关节**绝对**上限（N·m）。必须低于 Σ 上限 45，否则永远被 Σ 抢先，
    # 告警里也报不出是哪个关节（2026-12-18 子代理审计发现的原缺陷）。
    # 腕 100 → 35（35%），肘 430 → 250（58%），肩 730 → 500（68%）。
    DEFAULT_JOINT_ABS_NM = {"shoulder_pan_joint": 500.0, "shoulder_lift_joint": 500.0,
                            "elbow_joint": 250.0, "wrist_1_joint": 35.0,
                            "wrist_2_joint": 35.0, "wrist_3_joint": 35.0}

    def __init__(self, sum_tau_nm=45.0, joint_frac=0.70, max_force_n=25.0,
                 max_moment_nm=5.0, wrench_stale_ms=50.0, max_depth_mm=30.0,
                 max_off_mm=1.5, joint_abs_nm: dict | None = None) -> None:
        self.sum_tau_nm = float(sum_tau_nm)
        self.joint_frac = float(joint_frac)
        self.max_force_n = float(max_force_n)
        self.max_moment_nm = float(max_moment_nm)
        self.wrench_stale_ms = float(wrench_stale_ms)
        self.max_depth_mm = float(max_depth_mm)
        self.max_off_mm = float(max_off_mm)
        self.joint_abs_nm = dict(self.DEFAULT_JOINT_ABS_NM)
        if joint_abs_nm:
            self.joint_abs_nm.update({k: float(v) for k, v in joint_abs_nm.items()})

    @classmethod
    def from_rules(cls, rules: dict) -> "SafetyLimits":
        """从 `force_control_rules.load_rules()` 的包络段构造（单一权威）。"""
        env = rules.get("envelope") or {}
        return cls(sum_tau_nm=float(rules.get("sum_tau_nm", 45.0)),
                   joint_frac=float(rules.get("joint_frac", 0.70)),
                   max_force_n=float(env.get("force_n", 25.0)),
                   max_moment_nm=float(env.get("moment_nm", 5.0)),
                   wrench_stale_ms=float(env.get("wrench_stale_ms", 50.0)),
                   max_depth_mm=float(env.get("depth_mm", 30.0)),
                   max_off_mm=float(rules.get("slide", {}).get("off_mm", 1.5)))

    @classmethod
    def from_config(cls, data: dict | None) -> "SafetyLimits":
        d = data or {}
        return cls(sum_tau_nm=float(d.get("sum_tau_nm", 45.0)),
                   joint_frac=float(d.get("joint_frac", 0.70)),
                   max_force_n=float(d.get("max_force_n", 25.0)),
                   max_moment_nm=float(d.get("max_moment_nm", 5.0)),
                   wrench_stale_ms=float(d.get("wrench_stale_ms", 50.0)),
                   max_depth_mm=float(d.get("max_depth_mm", 30.0)),
                   max_off_mm=float(d.get("max_off_mm", 1.5)),
                   joint_abs_nm=d.get("joint_abs_nm"))


def check_cycle(limits: SafetyLimits, *, joints: dict[str, float] | None,
                efforts: dict[str, float] | None, force_n: float | None,
                moment_nm: float | None, wrench_age_ms: float | None,
                depth_mm: float | None, off_xy_mm: float | None) -> str | None:
    """逐项检查，返回 None 表示安全；否则返回触发原因字符串。

    纯函数：不发布、不阻塞，便于单元测试全覆盖。
    """
    if wrench_age_ms is None:
        return "力数据缺失"
    if wrench_age_ms > limits.wrench_stale_ms:
        return f"力数据超时 {wrench_age_ms:.0f} ms > {limits.wrench_stale_ms:.0f} ms"
    if force_n is not None and abs(force_n) > limits.max_force_n:
        return f"|F|={abs(force_n):.1f} N > {limits.max_force_n:.0f} N"
    if moment_nm is not None and abs(moment_nm) > limits.max_moment_nm:
        return f"|M|={abs(moment_nm):.2f} N·m > {limits.max_moment_nm:.1f} N·m"
    if depth_mm is not None and depth_mm > limits.max_depth_mm:
        return f"深度 {depth_mm:.1f} mm > {limits.max_depth_mm:.0f} mm"
    if off_xy_mm is not None and abs(off_xy_mm) > limits.max_off_mm:
        return f"横向偏移 {off_xy_mm:.2f} mm > {limits.max_off_mm:.1f} mm"
    if joints:
        for name, angle in joints.items():
            span = SAFE_JOINT_LIMITS.get(name)
            if span and not (span[0] - 1e-9 <= float(angle) <= span[1] + 1e-9):
                return (f"{name}={math.degrees(float(angle)):+.1f}° 超出安全区间 "
                        f"[{math.degrees(span[0]):+.0f}..{math.degrees(span[1]):+.0f}]°")
    if efforts:
        # ① 先判单关节：阈值取 min(绝对上限, 比例的额上限)。绝对上限<Σ上限，
        #    这样单轴过载会**先**被抓住并报出关节名（历史需求：腕 1 总超限）。
        for name, value in efforts.items():
            rating = JOINT_EFFORT_LIMIT_NM.get(name)
            if not rating:
                continue
            threshold = min(float(limits.joint_abs_nm.get(name, rating)),
                            limits.joint_frac * rating)
            if abs(float(value)) > threshold:
                return (f"{name} |τ|={abs(float(value)):.1f} N·m > {threshold:.0f} N·m"
                        f"（额上限 {rating:.0f} 的 {abs(float(value)) / rating * 100:.0f}%）")
        # ② 再判总量
        total = sum(abs(float(v)) for v in efforts.values())
        if total > limits.sum_tau_nm:
            return f"Σ|τ|={total:.1f} N·m > {limits.sum_tau_nm:.0f} N·m"
    return None


class StreamConfig:
    def __init__(self, target_n=5.0, damping=8.0, max_speed_mm_s=5.0,
                 max_depth_mm=30.0, over_force_n=25.0, rate_hz=125.0,
                 deadband_n=0.3) -> None:
        self.target_n = float(target_n)
        self.damping = float(damping)          # b: N·s/mm
        self.max_speed_mm_s = float(max_speed_mm_s)
        self.max_depth_mm = float(max_depth_mm)
        self.over_force_n = float(over_force_n)
        self.rate_hz = float(rate_hz)
        self.deadband_n = float(deadband_n)
        self.dt = 1.0 / self.rate_hz


class AxisAdmittance:
    """单轴阻尼导纳：输入力误差，输出本周期位移（mm）。纯逻辑，无 I/O。"""

    def __init__(self, cfg: StreamConfig) -> None:
        self.cfg = cfg
        self.depth_mm = 0.0
        self.state = "RUN"

    def step(self, f_meas: float) -> tuple[float, str]:
        c = self.cfg
        if self.state != "RUN":
            return 0.0, self.state
        if abs(f_meas) > c.over_force_n:
            self.state = "ABORT_FORCE"
            return 0.0, self.state
        error = c.target_n - f_meas
        if abs(error) <= c.deadband_n:
            return 0.0, self.state
        v = error / max(1e-9, c.damping)              # mm/s
        v = max(-c.max_speed_mm_s, min(c.max_speed_mm_s, v))
        dz = v * c.dt
        # 预算：只允许向前累计到 max_depth；回撤不受预算限制
        if dz > 0:
            dz = min(dz, max(0.0, c.max_depth_mm - self.depth_mm))
        if abs(dz) < 1e-12 and error > 0:
            self.state = "ABORT_DEPTH"
            return 0.0, self.state
        self.depth_mm += dz
        return dz, self.state


def simulate(k_surface_n_per_mm: float, cfg: StreamConfig, seconds: float = 3.0) -> dict:
    """SIL：刚性弹簧表面 + 一阶力响应；跑真实时间步长（dt=8 ms），不 sleep。"""
    ctrl = AxisAdmittance(cfg)
    force = 0.0
    cycles = int(seconds * cfg.rate_hz)
    peak = 0.0
    reached_at = None
    for i in range(cycles):
        dz, st = ctrl.step(force)
        if st != "RUN":
            break
        force = max(0.0, force + k_surface_n_per_mm * dz)
        peak = max(peak, force)
        if reached_at is None and abs(force - cfg.target_n) <= cfg.deadband_n:
            reached_at = i + 1
    return {
        "state": ctrl.state, "cycles": i + 1,
        "settle_ms": None if reached_at is None else round(reached_at * cfg.dt * 1000, 1),
        "final_force_n": round(force, 2), "peak_force_n": round(peak, 2),
        "depth_mm": round(ctrl.depth_mm, 4),
        "max_speed_mm_s": round(abs(cfg.target_n) / max(1e-9, cfg.damping), 2),
    }


class ForceStateBroadcaster:
    """把力控状态发到 `/force_control/state`（JSON，供只读监视窗显示）。

    只发状态，不发指令；窗口侧不订阅任何命令话题。
    """

    def __init__(self, node, topic: str = "/force_control/state", history: int = 60) -> None:
        from std_msgs.msg import String
        self._pub = node.create_publisher(String, topic, 10)
        self._events: list[list] = []
        self._history = history
        self._state = "—"
        self._since = time.time()

    def event(self, text: str) -> None:
        self._events.append([time.time(), str(text)])
        del self._events[:-self._history]

    def publish(self, *, state: str | None = None, limits: "SafetyLimits | None" = None,
                depths: tuple | None = None, theta: tuple | None = None,
                offset: tuple | None = None, force=None, moment=None,
                efforts: dict | None = None, rate_hz: float | None = None,
                jac_age_ms: float | None = None, latency_ms: float | None = None,
                protect_alive: bool | None = None, flags=None) -> None:
        import json as _json
        from std_msgs.msg import String
        if state and state != self._state:
            self._state = state
            self._since = time.time()
            self.event(f"进入 {state}")
        sum_tau = None
        joint_pct = {}
        if efforts:
            sum_tau = sum(abs(float(v)) for v in efforts.values())
            for name, value in efforts.items():
                rating = JOINT_EFFORT_LIMIT_NM.get(name)
                if rating:
                    joint_pct[name] = abs(float(value)) / rating * 100.0
        payload = {
            "stamp": time.time(), "state": self._state, "state_since": self._since,
            "depth_mm": None if not depths else float(depths[0]),
            "depth_target": None if not depths else float(depths[1]),
            "theta_deg": None if not theta else float(theta[0]),
            "theta_max_deg": None if not theta else float(theta[1]),
            "off_x_mm": None if not offset else float(offset[0]),
            "off_y_mm": None if not offset else float(offset[1]),
            "F": [float(v) for v in (force or [])] or None,
            "M": [float(v) for v in (moment or [])] or None,
            "limits": ({"sum_tau": limits.sum_tau_nm, "F": limits.max_force_n,
                        "M": limits.max_moment_nm, "depth": limits.max_depth_mm,
                        "off_in_slot": limits.max_off_mm,
                        "wrench_age_ms": limits.wrench_stale_ms}
                       if limits else None),
            "sum_tau": sum_tau, "joint_pct": joint_pct,
            "rate_hz": rate_hz, "jac_age_ms": jac_age_ms, "latency_ms": latency_ms,
            "protect_alive": bool(protect_alive), "flags": list(flags or []),
            "events": list(self._events),
        }
        msg = String()
        msg.data = _json.dumps(payload, ensure_ascii=False)
        self._pub.publish(msg)


def switch_controllers_safe(node, activate, deactivate, timeout_s: float = 20.0) -> tuple[bool, str]:
    """切换控制器：要么全成，要么回滚（2026-12-18 事故驱动）。

    事故：切换"半成功"（target active、原控制器 inactive）后，forward_position_controller
    一直重发缓存里的坏命令，控制器每周期拒绝并刷屏。所以切完必须复核，不合规立刻切回。
    """
    from controller_manager_msgs.srv import SwitchController, ListControllers

    client = None
    for name in ("/eli_ros2_control_node/switch_controller",
                 "/controller_manager/switch_controller"):
        candidate = node.create_client(SwitchController, name)
        if candidate.wait_for_service(timeout_sec=6.0):
            client = candidate
            break
    if client is None:
        return False, "找不到 switch_controller 服务"

    lister = None
    for name in ("/eli_ros2_control_node/list_controllers",
                 "/controller_manager/list_controllers"):
        candidate = node.create_client(ListControllers, name)
        if candidate.wait_for_service(timeout_sec=6.0):
            lister = candidate
            break

    def states() -> dict[str, str]:
        if lister is None:
            return {}
        fut = lister.call_async(ListControllers.Request())
        import rclpy
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
        result = fut.result()
        return {c.name: c.state for c in result.controller} if result else {}

    def do_switch(act, deact) -> bool:
        request = SwitchController.Request()
        request.activate_controllers = list(act)
        request.deactivate_controllers = list(deact)
        request.strictness = SwitchController.Request.STRICT
        request.timeout.sec = 10
        fut = client.call_async(request)
        import rclpy
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
        result = fut.result()
        return bool(result and result.ok)

    before = states()
    if (
        before
        and all(before.get(name) == "active" for name in activate)
        and all(before.get(name) != "active" for name in deactivate)
    ):
        return True, f"已在目标状态：{', '.join(activate)} active"

    act_req = [n for n in activate if before.get(n) != "active"] if before else list(activate)
    deact_req = [n for n in deactivate if before.get(n) == "active"] if before else list(deactivate)
    switched = False
    for attempt in range(3):
        if do_switch(act_req, deact_req):
            switched = True
            break
        if attempt < 2:
            time.sleep(0.25)
    if not switched:
        return False, "切换请求被拒（已重试 3 次，未做任何改动）"
    after = states()
    ok = all(after.get(name) == "active" for name in activate) and \
        all(after.get(name) != "active" for name in deactivate)
    if ok:
        return True, f"切换成功：{', '.join(activate)} active"
    # 回滚：把原来的激活集合恢复回去
    rollback_activate = [n for n in deactivate if before.get(n) == "active"]
    rollback_deactivate = [n for n in activate if before.get(n) != "active"]
    rolled = do_switch(rollback_activate, rollback_deactivate)
    final = states()
    return False, (f"切换不完整（目标={ {n: after.get(n) for n in activate} }），"
                   f"回滚{'成功' if rolled else '失败'}；当前 "
                   f"{ {n: final.get(n) for n in list(activate) + list(deactivate)} }")


def check_interfaces() -> int:
    """只读检查：forward_position_controller 话题、雅可比服务、力话题是否就绪。"""
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import WrenchStamped

    rclpy.init(args=None)
    node = Node("admittance_check")
    got = {}
    node.create_subscription(JointState, "/joint_states", lambda m: got.setdefault("j", m), 10)
    node.create_subscription(WrenchStamped, "/ft_sensor/wrench", lambda m: got.setdefault("w", m), 50)
    from moveit_msgs.srv import GetPositionFK
    cli = node.create_client(GetPositionFK, "/compute_fk")
    deadline = time.time() + 8
    while time.time() < deadline and not ("j" in got and "w" in got):
        rclpy.spin_once(node, timeout_sec=0.1)
    print("力话题:", "OK" if "w" in got else "缺失 /ft_sensor/wrench")
    print("关节状态:", "OK" if "j" in got else "缺失 /joint_states")
    print("FK 服务 /compute_fk（用于数值雅可比）:", cli.wait_for_service(timeout_sec=5.0))
    topics = {name: dtype for name, dtype in node.get_topic_names_and_types()}
    fwd = [t for t in topics if "forward_position_controller" in t]
    print("forward_position_controller 话题:", fwd or "（未激活，需先 switch_controller）")
    node.destroy_node(); rclpy.shutdown()
    return 0 if ("j" in got and "w" in got) else 1


def numeric_jacobian(node, joint_names, q, link="my_end_effector_link", eps=1e-4):
    """用 /compute_fk 差分求 6×6 雅可比（Jazzy 的 moveit_msgs 没有 Jacobian 服务）。

    返回 (J, xyz, quat)：J 为 6×6，前 3 行平移、后 3 行旋转（小角度近似）。
    每次刷新约 7 次 FK 调用；125 Hz 里每 ~160 ms 刷新一次即可。
    """
    import copy
    import numpy as np
    from moveit_msgs.srv import GetPositionFK
    from moveit_msgs.msg import RobotState
    from sensor_msgs.msg import JointState
    cli = node.create_client(GetPositionFK, "/compute_fk")
    if not cli.wait_for_service(timeout_sec=5.0):
        return None, None, None

    def fk(qq):
        req = GetPositionFK.Request()
        req.header.frame_id = "world"
        req.fk_link_names = [link]
        st = RobotState()
        st.joint_state = JointState(name=list(joint_names), position=[float(v) for v in qq])
        st.is_diff = False
        req.robot_state = st
        fut = cli.call_async(req)
        import rclpy
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        res = fut.result()
        if res is None or res.error_code.val != 1 or not res.pose_stamped:
            return None
        p = res.pose_stamped[0].pose
        return ([p.position.x, p.position.y, p.position.z],
                [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])

    base = fk(q)
    if base is None:
        return None, None, None
    from scipy.spatial.transform import Rotation as R
    J = np.zeros((6, 6))
    for i in range(6):
        qq = list(q)
        qq[i] += eps
        moved = fk(qq)
        if moved is None:
            return None, None, None
        J[0:3, i] = (np.array(moved[0]) - np.array(base[0])) / eps
        dR = R.from_quat(moved[1]) * R.from_quat(base[1]).inv()
        J[3:6, i] = dR.as_rotvec() / eps
    return J, base[0], base[1]


def run_hold_test(cfg: StreamConfig, seconds: float = 5.0,
                  limits: SafetyLimits | None = None) -> int:
    """零位移保持 + 全保护：流式发送**实测**关节角，跑满 seconds。

    这是规则 ④ 规定的"真机第一步"：不产生位移，但每周期都跑完整安全包络
    （Σ|τ|、单关节 70%、关节区间、|F|、|M|、力数据龄），任何一条触发即停并切回。
    """
    import statistics
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
    from geometry_msgs.msg import WrenchStamped

    if limits is None:
        try:
            import force_control_rules
            limits = SafetyLimits.from_rules(force_control_rules.load_rules())
        except Exception:  # noqa: BLE001
            limits = SafetyLimits()
    rclpy.init(args=None)
    node = Node("admittance_hold")
    latest: dict = {}

    def on_js(msg):
        if msg.position:
            try:
                latest["q"] = canonical_positions(msg.name, msg.position)
            except ValueError:
                return
            if msg.effort:
                latest["tau"] = {name: float(v) for name, v in zip(msg.name, msg.effort)}
                latest["tau_t"] = time.time()

    def on_wrench(msg):
        w = msg.wrench
        latest["F"] = [w.force.x, w.force.y, w.force.z]
        latest["M"] = [w.torque.x, w.torque.y, w.torque.z]
        latest["w_t"] = time.time()

    node.create_subscription(JointState, "/joint_states", on_js, 20)
    node.create_subscription(WrenchStamped, "/ft_sensor/wrench", on_wrench, 50)
    pub = node.create_publisher(Float64MultiArray, "/forward_position_controller/commands", 10)
    broadcaster = ForceStateBroadcaster(node)
    deadline = time.time() + 6
    while "q" not in latest and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if "q" not in latest:
        print("读不到 /joint_states"); return 2
    print("切到 forward_position_controller …")
    ok, detail = switch_controllers_safe(node, ["forward_position_controller"], ["arm_controller"])
    print("   ", detail)
    if not ok:
        print("切换未完成，已尝试回滚；不发送任何指令"); return 3
    watchdog: list[str] = []
    try:
        marks: list[float] = []
        period = cfg.dt
        end = time.perf_counter() + seconds
        next_tick = time.perf_counter()
        prev = list(latest["q"])
        # 记录静止初始六维力基线，扣除末端静态重力分量（避免 62.8 N 空载自重首拍误触 25 N 保护）
        f_base = list(latest["F"]) if "F" in latest else None
        m_base = list(latest["M"]) if "M" in latest else None
        while time.perf_counter() < end:
            rclpy.spin_once(node, timeout_sec=0.001)
            target = list(latest["q"])
            far, worst = too_far(prev, target, 0.02)
            if far:
                print(f"ABORT: 单周期关节增量 {worst:.3f} rad 过大（疑似顺序/跳变），停止发送")
                watchdog.append("delta")
                break
            force = None
            moment = None
            age = None
            if "F" in latest:
                if f_base is None:
                    f_base = list(latest["F"])
                    m_base = list(latest["M"])
                df = [a - b for a, b in zip(latest["F"], f_base)]
                dm = [a - b for a, b in zip(latest["M"], m_base)]
                force = math.sqrt(sum(v * v for v in df))
                moment = math.sqrt(sum(v * v for v in dm))
                age = (time.time() - latest["w_t"]) * 1000.0
            reason = check_cycle(limits,
                                 joints=dict(zip(JOINTS, target)),
                                 efforts=latest.get("tau"),
                                 force_n=force, moment_nm=moment,
                                 wrench_age_ms=age, depth_mm=0.0, off_xy_mm=0.0)
            if reason:
                print(f"PROTECT_ABORT: {reason} → 停止发送并切回")
                watchdog.append(reason)
                break
            msg = Float64MultiArray()
            msg.data = [float(v) for v in target]
            pub.publish(msg)
            broadcaster.publish(state="HOLD（零位移）", limits=limits,
                                depths=(0.0, 0.0), theta=(0.0, 0.0), offset=(0.0, 0.0),
                                force=latest.get("F"), moment=latest.get("M"),
                                efforts=latest.get("tau"), rate_hz=None,
                                jac_age_ms=None, latency_ms=None, protect_alive=True)
            prev = target
            marks.append(time.perf_counter())
            next_tick += period
            sleep = next_tick - time.perf_counter()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_tick = time.perf_counter()
        if marks:
            gaps = [(b - a) * 1000 for a, b in zip(marks, marks[1:])] or [0.0]
            print(f"发送 {len(marks)} 条 → 实际 {len(marks) / seconds:.1f} Hz")
            print(f"周期 中位 {statistics.median(gaps):.1f} ms  均值 {statistics.mean(gaps):.1f} ms  "
                  f"最大 {max(gaps):.1f} ms  >12 ms 占比 "
                  f"{100 * sum(1 for g in gaps if g > 12) / len(gaps):.1f}%")
    finally:
        print("切回 arm_controller …")
        restored, detail = switch_controllers_safe(
            node, ["arm_controller"], ["forward_position_controller"])
        print("恢复:", "OK" if restored else "失败——请立即人工确认", "|", detail)
        node.destroy_node(); rclpy.shutdown()
    if watchdog:
        print(f"本次被保护中止：{watchdog[0]}")
        return 6
    return 0 if restored else 4


def run_sim(seconds: float = 20.0, cfg: StreamConfig | None = None,
            limits: SafetyLimits | None = None, start_off_x: float = 2.0,
            start_off_y: float = 0.5, start_theta: float = 1.5) -> int:
    """真实时钟 125 Hz 的闭环联调（不动机器人、不发关节命令）。

    为什么需要这一步：仿真里**没有力传感器插件**（URDF 只关了重力，没有
    `force_torque` sensor），Gazebo 无法给 wrench。所以先用 `SpringPlant`
    当接触模型，把"控制律 → 状态机 → /force_control/state → 监视窗"整条链路
    按真实节拍跑一遍：验证节拍、状态推进、看门狗与界面，都与真机同一份代码。

    不发布任何 /forward_position_controller/commands，发布者计数恒为 0。
    """
    import statistics
    import rclpy
    from rclpy.node import Node
    import force_admittance_core as core

    limits = limits or SafetyLimits()
    rclpy.init(args=None)
    node = Node("admittance_sim")
    broadcaster = ForceStateBroadcaster(node)
    plant = core.SpringPlant()
    machine = core.Machine()
    machine.true_off_x = float(start_off_x)
    machine.true_off_y = float(start_off_y)
    machine.ctrl.theta = float(start_theta)

    rate = float(cfg.rate_hz) if cfg else 125.0
    dt = 1.0 / rate
    marks: list[float] = []
    states_seen: list[str] = []
    end = time.perf_counter() + float(seconds)
    next_tick = time.perf_counter()
    observation = None
    while time.perf_counter() < end:
        observation = machine.step(plant, dt)
        if not states_seen or states_seen[-1] != observation["state"]:
            states_seen.append(observation["state"])
        force = observation["force"]
        broadcaster.publish(
            state=observation["state"], limits=limits,
            depths=(observation["depth_mm"], machine.ctrl.depth_budget),
            theta=(observation["theta_deg"], machine.free_rotation_deg),
            offset=(observation["off_x_mm"], observation["off_y_mm"]),
            force=[force["Fx"], force["Fy"], force["Fz"]],
            moment=[force["Mx"], force["My"], force["Mz"]],
            efforts=None, rate_hz=rate, jac_age_ms=0.0, latency_ms=0.0,
            protect_alive=True, flags=[])
        rclpy.spin_once(node, timeout_sec=0.0)
        marks.append(time.perf_counter())
        next_tick += dt
        sleep = next_tick - time.perf_counter()
        if sleep > 0:
            time.sleep(sleep)
        else:
            next_tick = time.perf_counter()
        if observation["state"] in ("DONE", "ABORT"):
            break
    gaps = [(b - a) * 1000 for a, b in zip(marks, marks[1:])] or [0.0]
    print(f"[sim] {len(marks)} 周期 / 目标 {rate:.0f} Hz → 实际 {len(marks) / max(1e-9, (marks[-1] - marks[0])):.1f} Hz")
    print(f"[sim] 周期 中位 {statistics.median(gaps):.1f} ms  最大 {max(gaps):.1f} ms  "
          f">12 ms 占比 {100 * sum(1 for g in gaps if g > 12) / len(gaps):.1f}%")
    print(f"[sim] 状态序列: {' → '.join(states_seen)}")
    if observation:
        residual = math.hypot(observation["off_x_mm"], observation["off_y_mm"])
        print(f"[sim] 末态 {observation['state']}  深度 {observation['depth_mm']:.2f} mm  "
              f"残余横偏 {residual:.2f} mm  θ {observation['theta_deg']:+.2f}°")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if observation and observation["state"] == "DONE" else 7


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sil", action="store_true")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--sim", action="store_true",
                    help="真实时钟 125 Hz 闭环联调（SpringPlant 当接触模型；不发关节命令）")
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--hold-test", action="store_true",
                    help="无运动验证：切到 forward_position_controller，以 rate 流式发送"
                         "**当前关节角**（不产生位移），量实际频率/抖动后切回")
    ap.add_argument("--target-n", type=float, default=5.0)
    ap.add_argument("--damping", type=float, default=8.0)
    ap.add_argument("--max-speed-mm-s", type=float, default=5.0)
    ap.add_argument("--max-depth-mm", type=float, default=30.0)
    ap.add_argument("--rate-hz", type=float, default=125.0)
    a = ap.parse_args()
    cfg = StreamConfig(target_n=a.target_n, damping=a.damping,
                       max_speed_mm_s=a.max_speed_mm_s,
                       max_depth_mm=a.max_depth_mm, rate_hz=a.rate_hz)
    if a.check:
        return check_interfaces()
    if a.sim:
        return run_sim(a.seconds, cfg)
    if a.hold_test:
        return run_hold_test(cfg)
    if a.sil or not a.execute:
        print(f"SIL @ {cfg.rate_hz:.0f} Hz（dt={cfg.dt * 1000:.1f} ms，b={cfg.damping} N·s/mm，"
              f"v_max={cfg.max_speed_mm_s} mm/s，目标 {cfg.target_n} N）")
        for k in (20.0, 97.0, 300.0):
            r = simulate(k, cfg)
            print(f"  表面 {k:5.1f} N/mm → {r['state']:12s} 到位 {r['settle_ms']} ms  "
                  f"深度 {r['depth_mm']:.3f} mm  终值 {r['final_force_n']:.2f} N  峰值 {r['peak_force_n']:.2f} N")
        return 0
    print("真机流式力控尚未启用（先 SIL + 空载验证；切换控制器会让带件手臂下沉，需现场配合）")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
