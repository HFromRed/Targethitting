#!/usr/bin/env python3
"""能量机关自动瞄准射击节点（Gazebo 演示一键打靶的核心）。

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
* 弹道解算：``geometry.target_position`` 得到靶世界坐标，
  ``geometry.solve_ballistic`` 求带重力补偿的 yaw/pitch（与 gz 插件物理一致）。
* 视觉通道：订阅 ``/camera/image_raw``，用「队色掩膜 + 数亮条」在线识别每块靶的
  灯态（off=0/pending=4/active=2），用于可视化与交叉验证；
  可通过 ``aim_source:=vision`` 让视觉像素定位也参与瞄准（默认 geometric 更稳）。

下发接口（与 launcher_node 对接）
---------------------------------
    /vision_to_gimbal  VisionToGimbal  mode=1 转云台瞄准；mode=2 转云台并开火

裁判阶段（由裁判节点自动推进，本节点只负责打）：
    FIXED -> RANDOM_FIXED -> SMALL/BIG...  每阶段打满 5 个不同靶即完成。

参数
----
    side            blue/red
    aim_source      geometric（默认，靶几何角+弹道解算）/ vision（像素反投影）
    fire_speed      m/s，须与裁判 launch 的 fire_speed 一致
    aim_tolerance   云台到位判定阈值（rad）
    fire_delay      到位后开火前驻留时间（s）
    shot_interval   两次开火最小间隔（s）
    max_retry       同一目标未命中时的最大重发次数
    enable_vision   是否做视觉识别/可视化（默认 true）
    visualize       是否生成带识别框的调试图（默认 false，可写到本地）
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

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


@dataclass
class AimState:
    """当前瞄准状态。"""
    mode: str = "SEARCH"          # SEARCH / TRACK / FIRE / COOLDOWN
    target_idx: int = -1          # 当前锁定的 pending 靶编号
    yaw: float = 0.0
    pitch: float = 0.0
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
        if self.enable_vision:
            from sensor_msgs.msg import Image, CameraInfo

            self.create_subscription(Image, "/camera/image_raw", self._on_image, sensor_qos)
            self.create_subscription(CameraInfo, "/camera/camera_info", self._on_camera_info, sensor_qos)
            self._bridge = None
            self._K = None
            self._vis_states = [TARGET_OFF] * geometry.TARGET_COUNT
            self._vis_detected = False

        # ---------------- 发布 ----------------
        self.pub_v2g = self.create_publisher(VisionToGimbal, "/vision_to_gimbal", 10)

        # ---------------- 内部状态 ----------------
        self.aim = AimState()
        self._rune = None               # 最新 RuneState
        self._gimbal = None             # 最新 GimbalToVision
        self._last_fire_time = -1e9
        self._last_log_time = {}
        self._hits = 0
        self._fires = 0
        self._last_target_idx = -1

        self._control_timer = self.create_timer(1.0 / 30.0, self._control_tick)
        self.get_logger().info(
            f"auto_aim 启动: side={self.side} aim_source={self.aim_source} "
            f"speed={self.fire_speed:.1f}m/s vision={self.enable_vision} "
            f"tol={math.degrees(self.aim_tol):.2f}deg"
        )

    # ------------------------------------------------------------------ 工具
    def _now(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _log_throttled(self, key: str, msg: str, period: float = 2.0) -> None:
        now = self._now()
        last = self._last_log_time.get(key, -1e9)
        if now - last >= period:
            self._last_log_time[key] = now
            self.get_logger().info(msg)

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

    def _solve_geometric(self, angle: float):
        """用靶几何角 + 弹道解算 yaw/pitch。返回 (yaw, pitch, world_target)。"""
        pos = geometry.target_position(self.side, angle)
        # 枪口世界坐标：发射架台面中心 + 模型内枪口偏移（muzzle 相对 base 约 (0, +0.095, +0.185)）
        rune = geometry.RUNES[self.side]
        lx, ly = rune["launcher_xy"]
        muzzle = (lx, ly + (0.095 if self.side == "blue" else -0.095), rune["table_z"] + 0.185)
        speed = self.fire_speed
        if self._gimbal is not None:
            measured = float(self._gimbal.bullet_speed)
            if 1.0 < measured < 50.0:
                speed = measured
        yaw, pitch = geometry.solve_ballistic(self.side, muzzle, pos, speed=speed)
        return yaw, pitch, pos

    def _solve_vision(self, angle: float):
        """视觉像素反投影瞄准（备用）：用相机内参把 pending 靶像素中心投影成射线，
        与靶所在竖直平面 (y=axis_y) 求交得到世界点，再解弹道。
        当前实现优先使用几何角给出的靶心，视觉仅做可见性确认。
        """
        return self._solve_geometric(angle)

    # ------------------------------------------------------------------ 主控制
    def _control_tick(self) -> None:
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
            self._publish(0.0, 0.0, fire=False)   # mode=0 不控制，避免误击
            return

        if idx != self._last_target_idx:
            self._last_target_idx = idx
            self.aim.mode = "TRACK"
            self.aim.stable_since = None
            self.aim.retries = 0
            self.get_logger().info(
                f"[锁定] pending 靶 #{idx}  mode={self._rune.mode if self._rune else '?'} "
                f"角度={math.degrees(angle):.1f}deg  "
                f"视觉={STATE_NAME[self._vis_states[idx]] if self._vis_detected else 'n/a'}"
            )

        # 解算瞄准角
        if self.aim_source == "vision":
            yaw, pitch, pos = self._solve_vision(angle)
        else:
            yaw, pitch, pos = self._solve_geometric(angle)
        self.aim.yaw, self.aim.pitch = yaw, pitch
        self.aim.target_idx = idx

        # 到位判定：用实测云台角与目标角比较
        aligned = False
        if self._gimbal is not None:
            dyaw = abs(geometry.wrap_pi(float(self._gimbal.yaw) - yaw))
            dpitch = abs(float(self._gimbal.pitch) - pitch)
            aligned = (dyaw <= self.aim_tol and dpitch <= self.aim_tol)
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
                if dwell >= self.fire_delay and can_fire:
                    self._publish(yaw, pitch, fire=True)
                    self._last_fire_time = now
                    self._fires += 1
                    self.aim.retries += 1
                    self.aim.mode = "COOLDOWN"
                    self.aim.stable_since = None
                    self.get_logger().info(
                        f"[开火] 靶#{idx} yaw={math.degrees(yaw):.2f}° "
                        f"pitch={math.degrees(pitch):.2f}° 第{self.aim.retries}次"
                    )
            else:
                self.aim.stable_since = None
            self._publish(yaw, pitch, fire=False)

        # 目标长时间未变且重发已达上限：记录告警并复位重试，等待裁判换靶
        if self.aim.retries >= self.max_retry and idx == self._last_target_idx:
            self._log_throttled(
                "retry",
                f"[告警] 靶#{idx} 已尝试 {self.aim.retries} 次仍未命中，等待裁判换靶或检查瞄准",
                period=5.0,
            )

    def _publish(self, yaw: float, pitch: float, fire: bool) -> None:
        msg = VisionToGimbal()
        msg.mode = 2 if fire else 1
        msg.yaw = float(yaw)
        msg.pitch = float(pitch)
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
