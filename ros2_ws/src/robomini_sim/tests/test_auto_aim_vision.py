#!/usr/bin/env python3
"""auto_aim 视觉识别三态自测（合成图，无需 Gazebo/相机）。

运行：
    source /opt/ros/lyrical/setup.bash
    source ros2_ws/install/setup.bash
    python3 ros2_ws/src/robomini_sim/tests/test_auto_aim_vision.py
"""
import sys

import numpy as np
import cv2

sys.path.insert(0, "/home/hsy-ghost/Projects/Grain_shooting/ros2_ws/src/robomini_sim")

import rclpy
from robomini_sim.auto_aim import (
    AutoAimNode,
    TARGET_OFF,
    TARGET_PENDING,
    TARGET_ACTIVE,
)

# 蓝方灯色 geometry.RUNES["blue"]["light_color"]=(0,0.25,1.0) -> BGR
BLUE_BGR = (255, 64, 0)


def make_board(n_bars: int, cx=640, cy=360):
    """合成一块靶盘：0/2/4 条亮灯。2=active(切向上下)，4=pending(再加径向左右)。"""
    img = np.zeros((720, 1280, 3), np.uint8) + 200  # 灰背景，低饱和，不入队色掩膜
    pos = []
    if n_bars == 2:
        pos = [(cx, cy - 45, 14, 40), (cx, cy + 45, 14, 40)]
    elif n_bars >= 4:
        pos = [(cx, cy - 45, 14, 40), (cx, cy + 45, 14, 40),
               (cx - 45, cy, 40, 14), (cx + 45, cy, 40, 14)]
    for x, y, w, h in pos:
        cv2.rectangle(img, (x - w // 2, y - h // 2), (x + w // 2, y + h // 2), BLUE_BGR, -1)
    return img


def main():
    rclpy.init()
    node = AutoAimNode()
    cases = [
        (0, TARGET_OFF, "off"),
        (2, TARGET_ACTIVE, "active"),
        (4, TARGET_PENDING, "pending"),
    ]
    ok = True
    try:
        for bars, expect, name in cases:
            states, boxes = node._detect_lamp_states(make_board(bars))
            got = states[0] if states else -1
            passed = got == expect
            ok = ok and passed
            print(f"[{'PASS' if passed else 'FAIL'}] 合成 {bars} 条亮灯 -> {name} (检测={got})")
        print("结果:", "视觉三态识别全部通过 ✓" if ok else "存在失败 ✗")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
