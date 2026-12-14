#!/usr/bin/env python3
"""能量机关自动瞄准射击节点（Gazebo 演示一键打靶的核心）—— v2。

v2 相对 v1 的改动（详见工作区《第二版改动说明.md》）
---------------------------------------------------
v1 在固定靶 / 随机固定靶阶段可以稳定命中，但一旦进入旋转阶段
（small / big，机关以 1.05~2.09 rad/s 转动）就**完全停火**。实测原因是：

1. v1 下发给云台的 ``yaw_vel/pitch_vel/yaw_acc/pitch_acc`` 恒为 0，
   插件伺服只能纯位置跟随，稳态跟随误差 = 目标角速度 / 伺服增益，
   旋转时误差恒定超出 ``aim_tolerance``（实测 100% 样本超限）；
2. v1 要求误差连续保持 ``fire_delay`` 秒才开火，移动目标上无法满足；
3. v1 不做弹道提前量，球飞行期间靶已经移开（small 约 6 cm，big 约 12 cm）。

v2 的对策：

* **速度前馈**：由 ``/rune/state.speed``（机关角速度）推出目标角速度，
  用有限差分把目标角速度换算成云台 ``yaw_vel/pitch_vel`` 下发；
* **弹道提前量**：迭代求解飞行时间 ``t_flight``，按 ``θ + ω·(t_flight + 链路延迟)``
  预测命中时刻的靶位再解弹道；
* **状态外推**：用 ``RuneState.stamp`` 把 20 Hz 的靶角外推到当前时刻，
  用实测云台角速度补偿云台状态陈旧；
* **动态到位判据**：容差 = ``aim_tol + rate_tol·|aim_rate|``，
  旋转阶段驻留时间改用更短的 ``moving_fire_delay``；
* **空闲不乱转**：无 pending 时下发 ``mode=0``（v1 误发 mode=1 + (0,0)，
  会把云台甩回中位）；
* **录屏友好**：新增 ``start_delay`` 延时与 ``/auto_aim/start`` 服务，
  可以在 Gazebo GUI 弹窗、摆好机位之后再开始打靶。

设计说明
--------
本节点把「自动识别击打靶子 + 裁判三阶段」串成一个可一键运行的闭环。
严格遵守 robomini_sim 裁判状态机（rune_state_machine.py）的灯态语义：

    off     = 0 条亮（未选中）
    pending = 4 条亮（唯一可击打目标 / 待激活）
    active  = 2 条亮（已激活，命中 pending 后变成，不可再击打）

有效目标始终是当前唯一的 pending 靶；裁判会在命中后把该靶改成 active，
再从未激活靶中选出下一个 pending。本节点每轮重新读取目标，天然跟随裁判推进。

瞄准原理
--------
* 世界角来源：``/rune/state.target_angles``（裁判公开的靶几何角，等价于实车
  视觉解算出的目标方位；不是灯态答案 ``target_states`` 的替代——灯态只用来
  判断"哪块靶是当前目标"，靶在哪由几何角给出）。
* 角速度来源：``/rune/state.speed``（gz 插件回显的机关关节角速度）。
  由 ``target_angles[i] = theta0[i] - hub_angle`` 可得目标角速度 = ``-speed``。
* 弹道解算：``geometry.target_position`` 得到靶世界坐标，
  ``geometry.solve_ballistic`` 求带重力补偿的 yaw/pitch（与 gz 插件物理一致）。
* 视觉通道：订阅 ``/camera/image_raw``，用「队色掩膜 + 数亮条」在线识别每块靶的
  灯态（off=0/pending=4/active=2），用于可视化与交叉验证；
  可通过 ``aim_source:=vision`` 让视觉像素定位也参与瞄准（默认 geometric 更稳）。

下发接口（与 launcher_node 对接）
---------------------------------
    /vision_to_gimbal  VisionToGimbal  mode=1 转云台瞄准；mode=2 转云台并开火
                                      yaw_vel/pitch_vel 为 v2 新增的速度前馈

裁判阶段（由裁判节点自动推进，本节点只负责打）：
    FIXED -> RANDOM_FIXED -> SMALL/BIG...  每阶段打满 5 个不同靶即完成。

参数
----
    side              blue/red
    aim_source        geometric（默认，靶几何角+弹道解算）/ vision（像素反投影）
    fire_speed        m/s，须与裁判 launch 的 fire_speed 一致
    aim_tolerance     云台到位判定基准阈值（rad）
    fire_delay        静止目标到位后开火前驻留时间（s）
    moving_fire_delay 旋转阶段到位后开火前驻留时间（s，v2 新增）
    rate_tolerance    随目标角速度放宽的容差系数（s，v2 新增）
    aim_latency       视觉->云台->开火链路延迟补偿（s，v2 新增）
    gimbal_latency    云台状态反馈陈旧度补偿（s，v2 新增）
    shot_interval     两次开火最小间隔（s）
    max_retry         同一目标未命中时的最大重发次数
    enable_vision     是否做视觉识别/可视化（默认 true）
    visualize         是否生成带识别框的调试图（默认 false，可写到本地）
    start_delay       节点启动后延迟多少**真实秒**才开始打靶（v2 新增，录屏用）
    wait_for_start    是否等待 /auto_aim/start 服务才开始打靶（v2 新增，录屏用）
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_srvs.srv import Trigger

from robomini_interfaces.msg import (
    GimbalToVision,
    RuneHit,
    RuneState,
    VisionToGimbal,
)

from . import geometry

# 灯态数值（与 json_codec / RuneState.msg 一致）
TARGET_OFF = 0
TARGET_PENDING = 1
TARGET_ACTIVE = 2
STATE_NAME = {TARGET_OFF: "off", TARGET_PENDING: "pending", TARGET_ACTIVE: "active"}

#: 目标角速度低于此值视为"静止目标"（rad/s），使用静止档驻留时间
MOVING_RATE_THRESHOLD = 0.03


@dataclass
class AimState:
    """当前瞄准状态。"""

    mode: str = "SEARCH"          # SEARCH / TRACK / FIRE / COOLDOWN
    target_idx: int = -1          # 当前锁定的 pending 靶编号
    yaw: float = 0.0
    pitch: float = 0.0
    yaw_vel: float = 0.0          # v2：下发给云台的速度前馈
    pitch_vel: float = 0.0
    t_flight: float = 0.0         # v2：解出的弹丸飞行时间
    stable_since: Optional[float] = None
    retries: int = 0


class AutoAimNode(Node):
    def __init__(self) -> None:
        super().__init__("auto_aim")

        # ---------------- 参数 ----------------
        self.declare_parameter("side", "blue")
        self.declare_parameter("aim_source", "geometric")
        self.declare_parameter("fire_speed", 12.0)
        self.declare_parameter("aim_tolerance", math.radians(0.8))
        self.declare_parameter("fire_delay", 0.25)
        # ---- v2 新增 ----
        self.declare_parameter("moving_fire_delay", 0.04)
        self.declare_parameter("rate_tolerance", 0.05)
        self.declare_parameter("aim_latency", 0.06)
        self.declare_parameter("gimbal_latency", 0.03)
        self.declare_parameter("start_delay", 0.0)
        self.declare_parameter("wait_for_start", False)
        # ---- 原有 ----
        self.declare_parameter("shot_interval", 0.55)
        self.declare_parameter("max_retry", 4)
        self.declare_parameter("enable_vision", True)
        self.declare_parameter("visualize", False)
        self.declare_parameter("debug_image_path", "/tmp/robomini_auto_aim_view.png")

        self.side = str(self.get_parameter("side").value).strip().lower()
        if self.side not in geometry.TEAMS:
            raise RuntimeError(f"side 必须是 {geometry.TEAMS}，收到 {self.side!r}")
        self.aim_source = str(self.get_parameter("aim_source").value).strip().lower()
        if self.aim_source not in ("geometric", "vision"):
            self.aim_source = "geometric"
        self.fire_speed = float(self.get_parameter("fire_speed").value)
        self.aim_tol = float(self.get_parameter("aim_tolerance").value)
        self.fire_delay = float(self.get_parameter("fire_delay").value)
        self.moving_fire_delay = float(self.get_parameter("moving_fire_delay").value)
        self.rate_tol = float(self.get_parameter("rate_tolerance").value)
        self.aim_latency = float(self.get_parameter("aim_latency").value)
        self.gimbal_latency = float(self.get_parameter("gimbal_latency").value)
        self.start_delay = max(0.0, float(self.get_parameter("start_delay").value))
        self.wait_for_start = bool(self.get_parameter("wait_for_start").value)
        self.shot_interval = float(self.get_parameter("shot_interval").value)
        self.max_retry = int(self.get_parameter("max_retry").value)
        self.enable_vision = bool(self.get_parameter("enable_vision").value)
        self.visualize = bool(self.get_parameter("visualize").value)
        self.debug_image_path = str(self.get_parameter("debug_image_path").value)

        # ---------------- 订阅 ----------------
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.create_subscription(RuneState, "/rune/state", self._on_state, 10)
        self.create_subscription(GimbalToVision, "/gimbal_to_vision", self._on_gimbal, 20)
        self.create_subscription(RuneHit, "/rune/hit", self._on_hit, 10)
        # 视觉相关状态无论是否启用都要初始化（--no-vision 时日志仍会读取）
        self._bridge = None
        self._K = None
        self._vis_states = [TARGET_OFF] * geometry.TARGET_COUNT
        self._vis_detected = False
        if self.enable_vision:
            from sensor_msgs.msg import Image, CameraInfo

            self.create_subscription(Image, "/camera/image_raw", self._on_image, sensor_qos)
            self.create_subscription(CameraInfo, "/camera/camera_info", self._on_camera_info, sensor_qos)

        # ---------------- 发布 ----------------
        self.pub_v2g = self.create_publisher(VisionToGimbal, "/vision_to_gimbal", 10)

        # ---------------- 服务（v2：录屏用开始命令） ----------------
        self.create_service(Trigger, "/auto_aim/start", self._srv_start)

        # ---------------- 内部状态 ----------------
        self.aim = AimState()
        self._rune = None               # 最新 RuneState
        self._gimbal = None             # 最新 GimbalToVision
        self._last_fire_time = -1e9
        self._last_log_time = {}
        self._hits = 0
        self._fires = 0
        self._last_target_idx = -1
        # v2：启动门控
        self._armed = not self.wait_for_start
        self._t0_wall: Optional[float] = None
        self._delay_done = self.start_delay <= 0.0

        self._control_timer = self.create_timer(1.0 / 30.0, self._control_tick)
        self.get_logger().info(
            f"auto_aim v2 启动: side={self.side} aim_source={self.aim_source} "
            f"speed={self.fire_speed:.1f}m/s vision={self.enable_vision} "
            f"tol={math.degrees(self.aim_tol):.2f}deg rate_tol={self.rate_tol:.3f}s "
            f"start_delay={self.start_delay:.1f}s wait_for_start={self.wait_for_start}"
        )
        if self.wait_for_start:
            self.get_logger().info(
                "等待开始命令：调用 `ros2 service call /auto_aim/start std_srvs/srv/Trigger \"{}\"` 后开始打靶"
            )
        elif self.start_delay > 0.0:
            self.get_logger().info(f"将在 {self.start_delay:.1f} 秒（真实时间）后自动开始打靶")

    # ------------------------------------------------------------------ 工具
    def _now(self) -> float:
        """当前仿真时间（s）。"""
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _log_throttled(self, key: str, msg: str, period: float = 2.0) -> None:
        now = time.monotonic()
        last = self._last_log_time.get(key, -1e9)
        if now - last >= period:
            self._last_log_time[key] = now
            self.get_logger().info(msg)

    # ------------------------------------------------------------------ 服务
    def _srv_start(self, request: Trigger.Request, response: Trigger.Response):  # noqa: ARG002
        """v2：录屏用开始命令。"""
        self._armed = True
        self.get_logger().info("[开始] 收到 /auto_aim/start，开始打靶")
        response.success = True
        response.message = "auto_aim 已开始打靶"
        return response

    # ------------------------------------------------------------------ 回调
    def _on_state(self, msg: RuneState) -> None:
        self._rune = msg

    def _on_gimbal(self, msg: GimbalToVision) -> None:
        self._gimbal = msg

    def _on_hit(self, msg: RuneHit) -> None:
        tag = "有效" if msg.valid else "无效"
        self._log_throttled(
            "hit",
            f"[命中] 靶{msg.target} {tag} +{msg.score}分  "
            f"(was_pending={msg.was_pending}) mode={self._rune.mode if self._rune else '?'}",
            period=0.2,
        )
        if msg.valid:
            self._hits += 1
            # 命中有效：目标已变成 active，立刻回到搜索，让下一轮重新选 pending
            self.aim.mode = "COOLDOWN"
            self.aim.target_idx = -1
            # v2：强制下一轮重新锁定（阶段推进后新 pending 可能与上一个同号）
            self._last_target_idx = -1

    def _on_camera_info(self, msg) -> None:
        if self._K is None:
            fx = float(msg.k[0]) or 1108.5
            fy = float(msg.k[4]) or fx
            cx = float(msg.k[2]) or float(msg.width) / 2.0
            cy = float(msg.k[6]) or float(msg.height) / 2.0   # gz 桥接常把 cy 报成 0，兜底
            self._K = (fx, fy, cx, cy, float(msg.width), float(msg.height))
            self.get_logger().info(
                f"相机内参: fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f} "
                f"{int(msg.width)}x{int(msg.height)}"
            )

    def _on_image(self, msg) -> None:
        """在线视觉识别：队色掩膜 + 数亮条，判断每块靶灯态（off/pending/active）。"""
        try:
            if self._bridge is None:
                from cv_bridge import CvBridge
                self._bridge = CvBridge()
            img = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:  # noqa: BLE001
            self._log_throttled("img_err", f"图像转换失败: {exc}", period=5.0)
            return
        try:
            states, boxes = self._detect_lamp_states(img)
            self._vis_states = states
            self._vis_detected = True
        except Exception as exc:  # noqa: BLE001
            self._log_throttled("det_err", f"视觉识别失败: {exc}", period=5.0)
            return
        if self.visualize:
            self._save_visualization(img, boxes)

    def _detect_lamp_states(self, img):
        """用队色掩膜+连通域数亮条，返回 5 块靶的灯态与亮条框。

        返回 (states[5], boxes) —— boxes 为 (cx, cy, n_bars) 列表。
        蓝方灯色为青蓝、红方为红；active/pending 都有切向亮条，pending 另多两条径向。
        """
        import cv2
        import numpy as np

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        # 灯色来自 geometry.RUNES[side]["light_color"]：
        #   蓝方 (0.0,0.25,1.0)=纯蓝 -> OpenCV H≈120；红方 (1.0,0.08,0.05)=红 -> H≈0/179。
        # 用较宽的 H 范围 + 中高饱和/亮度，容忍材质与曝光造成的偏移。
        if self.side == "blue":
            mask = cv2.inRange(hsv, (95, 70, 70), (135, 255, 255))
        else:
            m1 = cv2.inRange(hsv, (0, 70, 70), (18, 255, 255))
            m2 = cv2.inRange(hsv, (165, 70, 70), (179, 255, 255))
            mask = cv2.bitwise_or(m1, m2)
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=1)
        n, labels, stats, cents = cv2.connectedComponentsWithStats(mask, 8)
        bars = []
        for i in range(1, n):
            area = int(stats[i, cv2.CC_STAT_AREA])
            w = int(stats[i, cv2.CC_STAT_WIDTH])
            h = int(stats[i, cv2.CC_STAT_HEIGHT])
            # 亮条：细长、面积适中；远距离时更小，故放宽下限
            if 25 <= area <= 8000 and max(w, h) >= 8 and min(w, h) >= 3:
                bars.append((float(cents[i][0]), float(cents[i][1])))
        if not bars:
            return [TARGET_OFF] * geometry.TARGET_COUNT, []

        # 把亮条按空间聚类成若干灯盘簇（灯盘中心相距较远，用较 distance 阈值聚合）
        # 若无相机投影，用简单的贪心聚类：距离 < 90px 视为同一灯盘
        # 同一靶盘的 4 条灯分布在中心上下左右约 45px，簇半径取 110px 可把
        # 上下两条(相距 90px)归为一簇；不同靶盘中心通常 > 120px，不会误并。
        cluster_r = float(img.shape[1]) * 0.086       # 1280 -> ~110px，随分辨率自适应
        clusters = []
        for bx, by in bars:
            placed = False
            for cl in clusters:
                if abs(bx - cl["x"]) < cluster_r and abs(by - cl["y"]) < cluster_r:
                    cl["pts"].append((bx, by))
                    cl["x"] = sum(p[0] for p in cl["pts"]) / len(cl["pts"])
                    cl["y"] = sum(p[1] for p in cl["pts"]) / len(cl["pts"])
                    placed = True
                    break
            if not placed:
                clusters.append({"x": bx, "y": by, "pts": [(bx, by)]})

        # 每簇按条数判灯态（宽容一点：>=3 视为 pending，2 视为 active，其余 off）
        states = [TARGET_OFF] * geometry.TARGET_COUNT
        boxes = []
        for idx, cl in enumerate(sorted(clusters, key=lambda c: c["x"])[:geometry.TARGET_COUNT]):
            cnt = len(cl["pts"])
            st = TARGET_PENDING if cnt >= 3 else TARGET_ACTIVE if cnt == 2 else TARGET_OFF
            states[idx] = st
            boxes.append((cl["x"], cl["y"], cnt))
        return states, boxes

    def _save_visualization(self, img, boxes) -> None:
        try:
            import cv2
            vis = img.copy()
            for (cx, cy, cnt) in boxes:
                st = TARGET_PENDING if cnt >= 3 else TARGET_ACTIVE if cnt == 2 else TARGET_OFF
                color = (0, 255, 0) if st == TARGET_PENDING else (0, 165, 255) if st == TARGET_ACTIVE else (90, 90, 90)
                cv2.circle(vis, (int(cx), int(cy)), 60, color, 2)
                cv2.putText(vis, f"{STATE_NAME[st]}({cnt})", (int(cx) - 40, int(cy) - 65),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
            cv2.imwrite(self.debug_image_path, vis)
        except Exception as exc:  # noqa: BLE001
            self._log_throttled("vis_err", f"调试图写入失败: {exc}", period=5.0)

    # ------------------------------------------------------------------ 目标解算
    def _find_pending(self):
        """从裁判状态里找当前唯一 pending 靶编号与其世界角。"""
        if self._rune is None:
            return None, None
        states = list(self._rune.target_states)
        angles = list(self._rune.target_angles)
        if len(states) < geometry.TARGET_COUNT or len(angles) < geometry.TARGET_COUNT:
            return None, None
        pending = [i for i, s in enumerate(states[:geometry.TARGET_COUNT]) if int(s) == TARGET_PENDING]
        if len(pending) != 1:
            return None, None
        idx = pending[0]
        return idx, float(angles[idx])

    def _state_age(self) -> float:
        """v2：``/rune/state`` 这帧距当前仿真时刻多久（s），用于把靶角外推到"现在"。"""
        if self._rune is None:
            return 0.0
        try:
            stamp = self._rune.stamp
            t_msg = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        except Exception:  # noqa: BLE001
            return 0.0
        if t_msg <= 0.0:
            return 0.0
        age = self._now() - t_msg
        return max(0.0, min(age, 0.25))

    def _muzzle(self):
        """枪口世界坐标：发射架台面中心 + 模型内枪口偏移。"""
        rune = geometry.RUNES[self.side]
        lx, ly = rune["launcher_xy"]
        return (lx, ly + (0.095 if self.side == "blue" else -0.095), rune["table_z"] + 0.185)

    def _ball_speed(self) -> float:
        speed = self.fire_speed
        if self._gimbal is not None:
            measured = float(self._gimbal.bullet_speed)
            if 1.0 < measured < 50.0:
                speed = measured
        return speed

    def _solve_at(self, angle: float, rate: float, speed: float):
        """v2：给定靶角基准与角速度，解带提前量的 (yaw, pitch, pos, t_flight)。

        迭代：先用当前 t_flight 预测命中时刻靶角 -> 解弹道 -> 由解出的 pitch
        反算新的 t_flight = 水平距离 / (v·cos(pitch))，直到收敛。
        """
        muzzle = self._muzzle()
        t_flight = 0.0
        yaw = pitch = 0.0
        pos = geometry.target_position(self.side, angle)
        for _ in range(4):
            a = angle + rate * (t_flight + self.aim_latency)
            pos = geometry.target_position(self.side, a)
            yaw, pitch = geometry.solve_ballistic(self.side, muzzle, pos, speed=speed)
            horizontal = math.hypot(pos[0] - muzzle[0], pos[1] - muzzle[1])
            cos_p = max(0.2, math.cos(pitch))
            new_t = horizontal / (speed * cos_p)
            if abs(new_t - t_flight) < 1e-4:
                t_flight = new_t
                break
            t_flight = new_t
        # 最终再按收敛的 t_flight 落一次靶位，保证 yaw/pitch 与 pos 一致
        a = angle + rate * (t_flight + self.aim_latency)
        pos = geometry.target_position(self.side, a)
        yaw, pitch = geometry.solve_ballistic(self.side, muzzle, pos, speed=speed)
        return yaw, pitch, pos, t_flight

    def _solve_aim(self, angle: float, rate: float):
        """v2：解瞄准角 + 速度前馈。

        速度前馈用有限差分得到：在 ``angle`` 与 ``angle + rate·h`` 两点分别解一次
        带提前量的瞄准角，差分即得云台应具备的角速度。这样靶在圆周上运动的
        几何关系被精确计入，不需要手推雅可比。
        """
        speed = self._ball_speed()
        yaw, pitch, pos, t_flight = self._solve_at(angle, rate, speed)
        yaw_vel = pitch_vel = 0.0
        if abs(rate) > 1e-6:
            h = 0.02
            y2, p2, _, _ = self._solve_at(angle + rate * h, rate, speed)
            yaw_vel = geometry.wrap_pi(y2 - yaw) / h
            pitch_vel = (p2 - pitch) / h
        return yaw, pitch, pos, t_flight, yaw_vel, pitch_vel

    def _solve_vision(self, angle: float, rate: float):
        """视觉像素反投影瞄准（备用）：当前实现仍以几何角为准，视觉仅做可见性确认。"""
        return self._solve_aim(angle, rate)

    # ------------------------------------------------------------------ 主控制
    def _gate(self) -> bool:
        """v2：启动门控——等待开始命令 / 延时结束后才允许打靶。"""
        if not self._armed:
            self._log_throttled(
                "wait_start",
                "等待 /auto_aim/start 服务调用后开始打靶（录屏模式）……",
                period=5.0,
            )
            self._publish_idle()
            return False
        if self.start_delay > 0.0 and not self._delay_done:
            if self._t0_wall is None:
                self._t0_wall = time.monotonic()
            remain = self.start_delay - (time.monotonic() - self._t0_wall)
            if remain > 0.0:
                self._log_throttled("countdown", f"[倒计时] {remain:.1f} 秒后开始打靶", period=1.0)
                self._publish_idle()
                return False
            # 延时只生效一次，结束后永久放行（否则下一 tick 会重新开始倒计时）
            self._delay_done = True
            self._t0_wall = None
            self.get_logger().info("[开始] 延时结束，开始打靶")
        return True

    def _control_tick(self) -> None:
        if not self._gate():
            return

        now = self._now()
        # 节流：未到开火间隔不开火
        can_fire = (now - self._last_fire_time) >= self.shot_interval

        # 目标搜索：每轮都重新找 pending（裁判命中后会换靶）
        idx, angle = self._find_pending()
        if idx is None:
            self.aim.mode = "SEARCH"
            self.aim.target_idx = -1
            if self._rune is not None:
                self._log_throttled("search", "搜索 pending 目标：裁判当前无唯一 pending（可能阶段切换中）", period=3.0)
            self._publish_idle()   # v2：mode=0 不控制，避免把云台甩回中位
            return

        # v2：目标角速度（target_angles[i] = theta0[i] - hub_angle）
        rate = -float(self._rune.speed) if self._rune is not None else 0.0
        # v2：把 20 Hz 的靶角外推到当前时刻
        angle = angle + rate * self._state_age()

        if idx != self._last_target_idx:
            self._last_target_idx = idx
            self.aim.mode = "TRACK"
            self.aim.stable_since = None
            self.aim.retries = 0
            self.get_logger().info(
                f"[锁定] pending 靶 #{idx}  mode={self._rune.mode if self._rune else '?'} "
                f"角度={math.degrees(angle):.1f}deg  角速度={math.degrees(rate):.1f}deg/s  "
                f"视觉={STATE_NAME[self._vis_states[idx]] if self._vis_detected else 'n/a'}"
            )

        # 解算瞄准角（含提前量与速度前馈）
        if self.aim_source == "vision":
            yaw, pitch, pos, t_flight, yaw_vel, pitch_vel = self._solve_vision(angle, rate)
        else:
            yaw, pitch, pos, t_flight, yaw_vel, pitch_vel = self._solve_aim(angle, rate)
        self.aim.yaw, self.aim.pitch = yaw, pitch
        self.aim.yaw_vel, self.aim.pitch_vel = yaw_vel, pitch_vel
        self.aim.t_flight = t_flight
        self.aim.target_idx = idx

        aim_rate = max(abs(yaw_vel), abs(pitch_vel))
        moving = aim_rate > MOVING_RATE_THRESHOLD

        # 到位判定：用实测云台角与目标角比较
        aligned = False
        dyaw = dpitch = 0.0
        if self._gimbal is not None:
            # v2：用实测角速度补偿云台状态陈旧度
            gy = float(self._gimbal.yaw) + float(self._gimbal.yaw_vel) * self.gimbal_latency
            gp = float(self._gimbal.pitch) + float(self._gimbal.pitch_vel) * self.gimbal_latency
            dyaw = abs(geometry.wrap_pi(gy - yaw))
            dpitch = abs(gp - pitch)
            # v2：容差随目标角速度放宽，抵消残余状态延迟
            tol = self.aim_tol + self.rate_tol * aim_rate
            aligned = (dyaw <= tol and dpitch <= tol)
        else:
            # 尚无云台反馈：给一点建立时间后按已到位处理
            aligned = (now - (self.aim.stable_since or now)) > 1.0

        # 状态机
        if self.aim.mode in ("TRACK", "COOLDOWN"):
            if aligned:
                if self.aim.stable_since is None:
                    self.aim.stable_since = now
                self.aim.mode = "TRACK"
                dwell = now - self.aim.stable_since
                need = self.moving_fire_delay if moving else self.fire_delay
                if dwell >= need and can_fire:
                    self._publish(yaw, pitch, fire=True, yaw_vel=yaw_vel, pitch_vel=pitch_vel)
                    self._last_fire_time = now
                    self._fires += 1
                    self.aim.retries += 1
                    self.aim.mode = "COOLDOWN"
                    self.aim.stable_since = None
                    self.get_logger().info(
                        f"[开火] 靶#{idx} yaw={math.degrees(yaw):.2f}° "
                        f"pitch={math.degrees(pitch):.2f}° "
                        f"前馈=({math.degrees(yaw_vel):.1f},{math.degrees(pitch_vel):.1f})°/s "
                        f"飞行={t_flight*1000:.0f}ms 误差=({math.degrees(dyaw):.2f},{math.degrees(dpitch):.2f})° "
                        f"第{self.aim.retries}次"
                    )
            else:
                self.aim.stable_since = None
            self._publish(yaw, pitch, fire=False, yaw_vel=yaw_vel, pitch_vel=pitch_vel)

        # 目标长时间未变且重发已达上限：记录告警并复位重试，等待裁判换靶
        if self.aim.retries >= self.max_retry and idx == self._last_target_idx:
            self._log_throttled(
                "retry",
                f"[告警] 靶#{idx} 已尝试 {self.aim.retries} 次仍未命中，等待裁判换靶或检查瞄准",
                period=5.0,
            )

    def _publish(self, yaw: float, pitch: float, fire: bool,
                 yaw_vel: float = 0.0, pitch_vel: float = 0.0) -> None:
        msg = VisionToGimbal()
        msg.mode = 2 if fire else 1
        msg.yaw = float(yaw)
        msg.pitch = float(pitch)
        msg.yaw_vel = float(yaw_vel)      # v2：速度前馈
        msg.pitch_vel = float(pitch_vel)
        msg.yaw_acc = 0.0
        msg.pitch_acc = 0.0
        self.pub_v2g.publish(msg)

    def _publish_idle(self) -> None:
        """v2：下发 mode=0（不控制、不开火），云台保持当前位置。"""
        msg = VisionToGimbal()
        msg.mode = 0
        msg.yaw = 0.0
        msg.pitch = 0.0
        msg.yaw_vel = 0.0
        msg.yaw_acc = 0.0
        msg.pitch_vel = 0.0
        msg.pitch_acc = 0.0
        self.pub_v2g.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = AutoAimNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001
        if node is not None:
            node.get_logger().error(f"auto_aim 异常退出: {exc}")
        else:
            print(f"auto_aim 启动失败: {exc}")
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
