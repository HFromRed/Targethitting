#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RoboMiniSim 自动识别击打靶场 + 仿真裁判系统（三阶段）
=================================================================
一个零第三方依赖的单文件程序（仅用 Python 标准库 tkinter）。

任务闭环（贴合《RoboMiniSim 项目实战》与 robomini_sim 裁判状态机）：
    相机画面 -> 视觉数亮条识别灯态(off/pending/active) + 定位 pending 靶
             -> 云台视觉伺服瞄准(pan/tilt) -> 发射乒乓球
             -> 落点命中判定 -> 仿真裁判计分
             -> 图形界面实时展示

灯态与亮条数（教材第 8/15 章；与 gz 插件 RobominiSim.cc 一致）：
    off      = 0 条亮   （全灭，未选中）
    pending  = 4 条亮   （径向+切向全亮，【唯一可击打目标 / 待激活】）
    active   = 2 条亮   （仅切向两条亮，【已激活 / 击中后变成】，不可再击打）

规则依据（rune_state_machine.py 规则 5.5 / 7.3）：
    * 同时只有一个靶处于 pending，它是当前唯一有效目标；
    * 有效命中该 pending 靶后，它由 pending 变成 active（已激活，灯条由 4 变 2）；
    * 已激活(active)靶永不重选；随后裁判从未激活靶中再选一个新的 pending；
    * 全部靶都变成 active 则本阶段完成。

裁判三阶段：
    阶段 1  固定靶   —— 靶位固定，依次激活，练习识别与瞄准
    阶段 2  随机靶   —— pending 靶在剩余未激活靶中随机出现，考验重新定位速度
    阶段 3  移动靶   —— 靶在画面内移动，需要跟踪瞄准

裁判判定（教材第 23 章：分清"命令灯态 / 图像证据 / 裁判判定"三类信息）：
    ✓ 有效命中：乒乓球落在 pending 靶圆内        +10 分（含连击加成），该靶 pending→active
    ✗ 误击    ：落在 active（已激活）/ off 靶圆内 +0 分，连击清零
    ○ 脱靶    ：未落在任何靶圆内                +0 分，连击清零

运行：
    python3 robomini_target_range.py            # 启动图形界面
    python3 robomini_target_range.py --selftest  # 无界面自测核心逻辑
"""

from __future__ import annotations

import argparse
import base64
import math
import random
import struct
import sys
import time
import zlib
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

# ============================================================
# 一、全局配置
# ============================================================
W, H = 480, 360                 # 内部相机画面分辨率
DETECT_STEP = 2                 # 视觉识别的降采样步长（性能与精度折中）

# 世界平面（虚拟靶场），比相机视野大，云台转动即移动相机窗口
WW, WH = 760, 560
VIEW_W, VIEW_H = W, H           # 相机视野 = 画面大小（1:1 像素）
PAN_LIMIT, TILT_LIMIT = 62.0, 46.0     # 云台机械限位（度）
PX_PER_DEG = 4.2                # 云台角度 -> 世界像素偏移的比例
FOV_X, FOV_Y = 70.0, 52.0       # 相机视场角（用于像素误差 -> 角度）

R = 30                          # 灯盘（靶）半径（画面像素）
HIT_R = 26                      # 命中判定半径
BAR_LONG, BAR_SHORT = 13, 8     # 亮条长/短边
BAR_DIST = 25                   # 亮条中心距盘心

# 颜色（RGB）
C_BG      = (16, 20, 28)
C_GRID    = (26, 32, 42)
C_BASE    = (48, 58, 70)     # 灯盘底盘（识别定位用）
C_RIM     = (90, 108, 128)    # 灯盘外环
C_BULB_OFF= (36, 44, 54)      # 灭灯
C_BULB_ON = (130, 235, 255)   # 亮灯（青色）
C_CROSS   = (70, 88, 104)     # 靶心十字（暗，避免被识别为亮条）

BRIGHT_TH = 450                # 亮条阈值 r+g+b
BASE_TOL  = 10                 # 底盘颜色容差（每通道）

OFF, ACTIVE, PENDING = 0, 1, 2
STATE_NAME = {OFF: "off", ACTIVE: "active", PENDING: "pending"}
BARS_OF_STATE = {OFF: 0, ACTIVE: 2, PENDING: 4}
STATE_OF_BARS = {0: OFF, 2: ACTIVE, 4: PENDING}

NB8 = ((-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1))


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def time_str(t):
    return f"{int(t // 60):02d}:{int(t % 60):02d}"


# ============================================================
# 二、像素画布 Frame（纯 Python RGB 缓冲 + 绘制原语）
# ============================================================
class Frame:
    """用 bytearray 保存 RGB 像素，提供矩形/圆/线等绘制原语。"""

    def __init__(self, w=W, h=H):
        self.w, self.h = w, h
        self.buf = bytearray(w * h * 3)

    def clear(self, color=C_BG):
        r, g, b = color
        row = bytes((r, g, b)) * self.w
        for y in range(self.h):
            self.buf[y * self.w * 3:(y + 1) * self.w * 3] = row

    def put(self, x, y, color):
        if 0 <= x < self.w and 0 <= y < self.h:
            i = (y * self.w + x) * 3
            self.buf[i], self.buf[i + 1], self.buf[i + 2] = color

    def rect(self, cx, cy, w, h, color):
        x0, y0 = int(cx - w / 2), int(cy - h / 2)
        r, g, b = color
        for y in range(max(0, y0), min(self.h, y0 + h)):
            base = y * self.w * 3
            for x in range(max(0, x0), min(self.w, x0 + w)):
                i = base + x * 3
                self.buf[i], self.buf[i + 1], self.buf[i + 2] = r, g, b

    def disk(self, cx, cy, rad, color):
        cx, cy, rad = int(cx), int(cy), int(rad)
        r2 = rad * rad
        r, g, b = color
        for y in range(max(0, cy - rad), min(self.h, cy + rad + 1)):
            dy2 = (y - cy) ** 2
            row = y * self.w * 3
            span = int(math.sqrt(max(0, r2 - dy2)))
            for x in range(max(0, cx - span), min(self.w, cx + span + 1)):
                i = row + x * 3
                self.buf[i], self.buf[i + 1], self.buf[i + 2] = r, g, b

    def ring(self, cx, cy, rad, thick, color):
        cx, cy = int(cx), int(cy)
        r2o, r2i = rad * rad, (rad - thick) ** 2
        r, g, b = color
        for y in range(max(0, cy - rad), min(self.h, cy + rad + 1)):
            dy2 = (y - cy) ** 2
            row = y * self.w * 3
            span = int(math.sqrt(max(0, r2o - dy2)))
            for x in range(max(0, cx - span), min(self.w, cx + span + 1)):
                d2 = (x - cx) ** 2 + dy2
                if r2i <= d2 <= r2o:
                    i = row + x * 3
                    self.buf[i], self.buf[i + 1], self.buf[i + 2] = r, g, b

    def line(self, x0, y0, x1, y1, color, thick=1):
        steps = int(max(abs(x1 - x0), abs(y1 - y0)))
        if steps == 0:
            self.put(int(x0), int(y0), color)
            return
        for s in range(steps + 1):
            t = s / steps
            x, y = int(x0 + (x1 - x0) * t), int(y0 + (y1 - y0) * t)
            for dy in range(thick):
                for dx in range(thick):
                    self.put(x + dx, y + dy, color)

    def grid(self):
        for x in range(0, self.w, 40):
            self.vline(x, C_GRID)
        for y in range(0, self.h, 40):
            self.hline(y, C_GRID)

    def vline(self, x, color):
        r, g, b = color
        for y in range(self.h):
            i = (y * self.w + x) * 3
            self.buf[i], self.buf[i + 1], self.buf[i + 2] = r, g, b

    def hline(self, y, color):
        r, g, b = color
        base = y * self.w * 3
        for x in range(self.w):
            i = base + x * 3
            self.buf[i], self.buf[i + 1], self.buf[i + 2] = r, g, b

    def to_png_data(self) -> bytes:
        """把像素缓冲编码成 base64(PNG)，供 tkinter 在 C 层高速解析。
        纯标准库实现：PNG = 签名 + IHDR + IDAT(zlib压缩的扫描行) + IEND。"""
        w, h, buf = self.w, self.h, self.buf
        raw = b"".join(b"\x00" + bytes(buf[y * w * 3:(y + 1) * w * 3])
                       for y in range(h))

        def chunk(tag, data):
            return (struct.pack(">I", len(data)) + tag + data
                    + struct.pack(">I", zlib.crc32(tag + data) & 0xffffffff))

        png = (b"\x89PNG\r\n\x1a\n"
               + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
               + chunk(b"IDAT", zlib.compress(raw, 1))
               + chunk(b"IEND", b""))
        return base64.b64encode(png)

    def to_photo_string(self) -> str:
        """兼容旧接口：返回可 put 的颜色串（速度慢，仅备用）。"""
        buf, w = self.buf, self.w
        return "\n".join(
            " ".join(f"{buf[y*w*3+x*3]} {buf[y*w*3+x*3+1]} {buf[y*w*3+x*3+2]}"
                     for x in range(w))
            for y in range(self.h))


# ============================================================
# 三、靶子 Target（仿真真值：命令灯态）
# ============================================================
@dataclass
class Target:
    id: int
    x: float
    y: float
    state: int = OFF
    vx: float = 0.0               # 移动靶速度（世界像素/秒）
    vy: float = 0.0
    home_x: float = 0.0
    home_y: float = 0.0

    def __post_init__(self):
        self.home_x, self.home_y = self.x, self.y

    def draw(self, frame: Frame, ox: float, oy: float, tick: int):
        """把靶投影到相机画面并绘制（ox/oy 为相机窗口左上角世界坐标）。"""
        x, y = self.x - ox, self.y - oy
        if x < -R or x > W + R or y < -R or y > H + R:
            return
        frame.disk(x, y, R, C_BASE)
        frame.ring(x, y, R, 3, C_RIM)
        # 靶心十字（暗色，不会被亮条阈值误判）
        frame.rect(x, y, 16, 3, C_CROSS)
        frame.rect(x, y, 3, 16, C_CROSS)
        # 四条灯：2 径向(水平左右) + 2 切向(垂直上下)
        radial_on = self.state == PENDING
        tangential_on = self.state in (PENDING, ACTIVE)
        for sgn in (-1, 1):
            rc = C_BULB_ON if radial_on else C_BULB_OFF
            tc = C_BULB_ON if tangential_on else C_BULB_OFF
            frame.rect(x + sgn * BAR_DIST, y, BAR_SHORT, BAR_LONG, rc)   # 径向
            frame.rect(x, y + sgn * BAR_DIST, BAR_LONG, BAR_SHORT, tc)   # 切向


# ============================================================
# 三、视觉识别 VisionDetector（连通域数亮条 + 定位靶心）
# ============================================================
@dataclass
class Detection:
    x: float
    y: float
    rad: float
    bars: int
    state: int
    confidence: float


class VisionDetector:
    """
    真正的"从像素识别"：
      1) 亮度阈值 -> 连通域 -> 亮条段（数亮条判定灯态）
      2) 底盘颜色阈值 -> 连通域 -> 灯盘候选（定位，含 off 靶）
      3) 亮条归属到最近底盘，得到每个靶的 bars -> state
    """

    def _components(self, mask: bytearray, min_area, max_area):
        w, h = self.w, self.h
        step = self.step
        visited = bytearray(w * h)
        comps = []
        for y in range(0, h, step):
            row = y * w
            for x in range(0, w, step):
                i = row + x
                if not mask[i] or visited[i]:
                    continue
                stack = [i]
                visited[i] = 1
                pts = []
                while stack:
                    p = stack.pop()
                    pts.append(p)
                    px, py = p % w, p // w
                    for dx, dy in NB8:
                        nx, ny = px + dx * step, py + dy * step
                        if 0 <= nx < w and 0 <= ny < h:
                            q = ny * w + nx
                            if mask[q] and not visited[q]:
                                visited[q] = 1
                                stack.append(q)
                n = len(pts)
                if min_area <= n <= max_area:
                    sx = sy = 0
                    for p in pts:
                        sx += p % w
                        sy += p // w
                    comps.append((sx / n, sy / n, n))
        return comps

    def detect(self, frame: Frame) -> List[Detection]:
        self.w, self.h, self.step = frame.w, frame.h, DETECT_STEP
        w, h, step, buf = frame.w, frame.h, self.step, frame.buf

        bright = bytearray(w * h)
        base = bytearray(w * h)
        br, bg, bb = C_BASE
        for y in range(0, h, step):
            row = y * w
            for x in range(0, w, step):
                i = (row + x) * 3
                r, g, b = buf[i], buf[i + 1], buf[i + 2]
                if r + g + b > BRIGHT_TH:
                    bright[row + x] = 1
                if (abs(r - br) <= BASE_TOL and abs(g - bg) <= BASE_TOL
                        and abs(b - bb) <= BASE_TOL):
                    base[row + x] = 1

        # step=2 下的面积阈值（真实面积 / step^2）
        bar_comps = self._components(bright, 8, 90)        # 亮条段
        base_comps = self._components(base, 120, 1400)      # 灯盘底盘

        discs = []
        for cx, cy, area in base_comps:
            rad = math.sqrt(area / math.pi) * step
            # 过滤被画面边缘截断的残缺底盘（质心不可靠、易误归属亮条）
            if cx < rad * 0.7 or cx > w - rad * 0.7 or cy < rad * 0.7 or cy > h - rad * 0.7:
                continue
            discs.append({"x": cx, "y": cy, "rad": rad})
        bars = [{"x": cx, "y": cy, "area": a} for cx, cy, a in bar_comps]

        # 每条亮条只归属给"最近的"底盘，避免被多个盘重复计数
        counts = [0] * len(discs)
        for b in bars:
            best, best_d = -1, 1e9
            for j, d in enumerate(discs):
                dist = math.hypot(b["x"] - d["x"], b["y"] - d["y"])
                # 亮条距盘心约 BAR_DIST（25）；用窄带避免相邻盘的亮条误归属
                if BAR_DIST - 8 <= dist <= BAR_DIST + 8 and dist < best_d:
                    best, best_d = j, dist
            if best >= 0:
                counts[best] += 1

        results = []
        for d, n in zip(discs, counts):
            # 合法灯态只有 0/2/4；异常亮条数(1/3)一律判 off，绝不误报可击打目标
            state = STATE_OF_BARS.get(n, OFF)
            conf = 1.0 if n in STATE_OF_BARS else 0.5
            results.append(Detection(d["x"], d["y"], d["rad"], n, state, conf))
        results.sort(key=lambda t: t.x)
        return results


# ============================================================
# 四、云台 Gimbal（视觉伺服）+ 弹丸 Ball
# ============================================================
class Gimbal:
    def __init__(self):
        self.pan = 0.0
        self.tilt = 0.0
        self.rate = 95.0            # 度/秒（舵机转速）
        self.scan_dir = -1          # 丢失目标时的搜索方向

    @property
    def win_cx(self):
        return clamp(WW / 2 + self.pan * PX_PER_DEG, VIEW_W / 2, WW - VIEW_W / 2)

    @property
    def win_cy(self):
        return clamp(WH / 2 - self.tilt * PX_PER_DEG, VIEW_H / 2, WH - VIEW_H / 2)

    def origin(self):
        """相机窗口左上角的世界坐标。"""
        return (self.win_cx - VIEW_W / 2, self.win_cy - VIEW_H / 2)

    def world_to_screen(self, wx, wy):
        ox, oy = self.origin()
        return wx - ox, wy - oy

    def track(self, target_screen: Optional[Tuple[float, float]], dt: float):
        """视觉伺服：把目标拉向画面中心。返回是否稳定对准。"""
        if target_screen is None:
            # 搜索模式：视野里没有 pending 目标时水平扫描，直到目标进入画面
            self.pan += self.scan_dir * self.rate * 0.55 * dt
            if self.pan <= -PAN_LIMIT:
                self.pan = -PAN_LIMIT
                self.scan_dir = 1
            elif self.pan >= PAN_LIMIT:
                self.pan = PAN_LIMIT
                self.scan_dir = -1
            return False
        tx, ty = target_screen
        du, dv = tx - W / 2, ty - H / 2
        # 像素误差 -> 角度增量（闭环负反馈）
        pan_t = self.pan + du * (FOV_X / W)
        tilt_t = self.tilt - dv * (FOV_Y / H)
        pan_t, tilt_t = clamp(pan_t, -PAN_LIMIT, PAN_LIMIT), clamp(tilt_t, -TILT_LIMIT, TILT_LIMIT)
        step = self.rate * dt
        dpan, dtilt = pan_t - self.pan, tilt_t - self.tilt
        self.pan += clamp(dpan, -step, step)
        self.tilt += clamp(dtilt, -step, step)
        return abs(dpan) < 6 and abs(dtilt) < 6 and math.hypot(du, dv) < 26


@dataclass
class Ball:
    sx: float = W / 2               # 枪口（画面底部中央）
    sy: float = H - 16
    ex: float = W / 2               # 落点（画面坐标）
    ey: float = H / 2
    t: float = 0.0
    dur: float = 0.38
    verdict: str = ""
    color: tuple = C_BULB_ON
    done: bool = False


@dataclass
class HitFx:
    x: float = W / 2
    y: float = H / 2
    t: float = 0.0
    dur: float = 0.55
    color: tuple = C_BULB_ON
    good: bool = True


# ============================================================
# 五、仿真场景 SimWorld（靶子真值 + 阶段布局）
# ============================================================
# goal = 该阶段靶数：所有靶都从 pending 被打成 active 即达标（贴合裁判规则：
# 每个靶只能激活一次，已激活(active)靶不再成为目标）。
PHASES = [
    {"name": "阶段 1 · 固定靶", "mode": "fixed",  "n": 3, "goal": 3, "time": 70,
     "spread": 2.2, "speed": 0.0},
    {"name": "阶段 2 · 随机靶", "mode": "random", "n": 3, "goal": 3, "time": 70,
     "spread": 3.2, "speed": 0.0},
    {"name": "阶段 3 · 移动靶", "mode": "moving", "n": 2, "goal": 2, "time": 80,
     "spread": 3.6, "speed": 46.0},
]

# 靶位必须落在云台视野中心可达区内，否则无法被拉到准星中心：
#   x ∈ [VIEW_W/2, WW-VIEW_W/2] = [240, 520]
#   y ∈ [VIEW_H/2, WH-VIEW_H/2] = [180, 380]
REACH_X = (VIEW_W / 2, WW - VIEW_W / 2)
REACH_Y = (VIEW_H / 2, WH - VIEW_H / 2)
FIXED_SPOTS = [(260, 205), (505, 215), (382, 355)]


class SimWorld:
    def __init__(self):
        self.targets: List[Target] = []
        self.phase = 0
        self.active_id = None
        self.rng = random.Random(2024)

    def setup_phase(self, phase):
        self.phase = phase
        cfg = PHASES[phase]
        self.targets = []
        if cfg["mode"] == "fixed":
            spots = FIXED_SPOTS[:cfg["n"]]
        else:
            spots = self._random_spots(cfg["n"])
        for i, (x, y) in enumerate(spots):
            vx = vy = 0.0
            if cfg["mode"] == "moving":
                vx = cfg["speed"] * self.rng.choice((-1, 1))
            t = Target(id=i, x=x, y=y, state=OFF, vx=vx, vy=vy)
            self.targets.append(t)
        self.pick_next_pending()

    def _random_spots(self, n):
        spots = []
        tries = 0
        while len(spots) < n and tries < 800:
            tries += 1
            x = self.rng.uniform(REACH_X[0] + 20, REACH_X[1] - 20)
            y = self.rng.uniform(REACH_Y[0] + 20, REACH_Y[1] - 20)
            if all(math.hypot(x - a, y - b) > 95 for a, b in spots):
                spots.append((x, y))
        while len(spots) < n:
            spots.append((REACH_X[0] + 25 + 120 * len(spots), 280))
        return spots

    def pick_next_pending(self, exclude=None):
        """从尚未激活(OFF)的靶中选一个作为当前唯一待击打目标(pending)。

        贴合真实裁判规则：已激活(ACTIVE)靶永不重选；命中后调用
        activate() 把该靶变成 ACTIVE，再选下一个 pending。
        """
        cfg = PHASES[self.phase]
        # 候选 = 未激活的靶；排除刚刚命中的那个（它已被 activate）
        cands = [t for t in self.targets
                 if t.state == OFF and t.id != exclude]
        if not cands:                       # 全部激活：无可选项
            self.active_id = None
            return None
        pend = self.rng.choice(cands)
        pend.state = PENDING
        # 移动靶重选时给一个新方向
        if cfg["mode"] == "moving":
            pend.vx = cfg["speed"] * self.rng.choice((-1, 1))
            pend.vy = cfg["speed"] * 0.45 * self.rng.choice((-1, 1))
        self.active_id = pend.id
        return pend

    def activate(self, target):
        """有效命中：把 pending 靶变成 active（已激活），灯条由 4 变 2。"""
        if target is not None and target.state == PENDING:
            target.state = ACTIVE
            return True
        return False

    def step(self, dt):
        cfg = PHASES[self.phase]
        if cfg["mode"] != "moving":
            return
        ox, oy = VIEW_W / 2, VIEW_H / 2
        for t in self.targets:
            t.x += t.vx * dt
            t.y += t.vy * dt
            if t.x < ox + 60 or t.x > WW - ox - 60:
                t.vx *= -1
                t.x = clamp(t.x, ox + 60, WW - ox - 60)
            if t.y < oy + 60 or t.y > WH - oy - 60:
                t.vy *= -1
                t.y = clamp(t.y, oy + 60, WH - oy - 60)

    def render(self, frame: Frame, gimbal: Gimbal, detections=None, crosshair=True):
        frame.clear(C_BG)
        ox, oy = gimbal.origin()
        # 背景参考网格
        for gx in range(-int(ox) % 48, W, 48):
            for y in range(0, H, 4):
                frame.put(gx, y, C_GRID)
        for gy in range(-int(oy) % 48, H, 48):
            for x in range(0, W, 4):
                frame.put(x, gy, C_GRID)
        for t in self.targets:
            sx, sy = gimbal.world_to_screen(t.x, t.y)
            if -R <= sx <= W + R and -R <= sy <= H + R:
                t._draw_at(frame, sx, sy)
        if crosshair:
            _cross(frame, W / 2, H / 2, 13, C_BULB_ON)

    def hit_test(self, wx, wy):
        """返回落点命中的靶（用真值坐标；裁判视角）。"""
        for t in self.targets:
            if math.hypot(wx - t.x, wy - t.y) <= HIT_R:
                return t
        return None


# 把 Target.draw 拆出一个"画在指定屏幕坐标"的方法（渲染时靶心随相机移动）
def _target_draw_at(self, frame, sx, sy):
    frame.disk(sx, sy, R, C_BASE)
    frame.ring(sx, sy, R, 3, C_RIM)
    frame.rect(sx, sy, 2, 12, C_CROSS)
    frame.rect(sx, sy, 12, 2, C_CROSS)
    radial_on = self.state in (PENDING,)
    tangential_on = self.state in (PENDING, ACTIVE)
    for sgn in (-1, 1):
        rc = C_BULB_ON if radial_on else C_BULB_OFF
        tc = C_BULB_ON if tangential_on else C_BULB_OFF
        frame.rect(sx + sgn * BAR_DIST, sy, BAR_SHORT, BAR_LONG, rc)
        frame.rect(sx, sy + sgn * BAR_DIST, BAR_LONG, BAR_SHORT, tc)


Target._draw_at = _target_draw_at


def _cross(frame, cx, cy, n, color):
    frame.line(cx - n, cy, cx + n, cy, color)
    frame.line(cx, cy - n, cx, cy + n, color)


# ============================================================
# 六、裁判系统 Referee（三阶段状态机 + 计分）
# ============================================================
@dataclass
class Referee:
    phase_idx: int = 0
    score: int = 0
    shots: int = 0
    hits: int = 0           # 有效命中（active）
    wrong: int = 0          # 误击
    misses: int = 0
    combo: int = 0
    best_combo: int = 0
    time_left: float = 0.0
    phase_done: bool = False
    all_done: bool = False
    total_score: int = 0
    logs: List[Tuple[str, str]] = field(default_factory=list)

    def begin_phase(self, idx):
        self.phase_idx = idx
        self.time_left = PHASES[idx]["time"]
        self.phase_done = False
        self.logs.append(("sys", f"—— {PHASES[idx]['name']} 开始 ——"))

    def judge(self, target: Optional[Target], spread_px=0):
        """裁判一次落点判定。返回 (判定标签, 颜色)。
        散布已在开火时通过落点坐标体现；这里只按落点命中的靶给出判定。"""
        self.shots += 1
        if target is None:
            self.misses += 1
            self.combo = 0
            self.logs.append(("miss", "○ 脱靶 —— 未命中任何靶盘"))
            return ("○ 脱靶", C_BULB_OFF)
        if target.state == PENDING:
            self.hits += 1
            self.combo += 1
            self.best_combo = max(self.best_combo, self.combo)
            gain = 10 + (self.combo - 1) * 2
            self.score += gain
            self.logs.append(("hit", f"✓ 有效命中 pending #{target.id}  +{gain} 分（连击×{self.combo}）→ 已激活 active"))
            return ("✓ 有效命中", C_BULB_ON)
        else:
            self.wrong += 1
            self.combo = 0
            name = STATE_NAME[target.state]
            why = "已激活" if target.state == ACTIVE else "未选中"
            self.logs.append(("wrong", f"✗ 误击 #{target.id}（{name}·{why}，当前唯一目标是 pending）  连击清零"))
            return ("✗ 误击", (255, 170, 70))

    def tick(self, dt):
        if self.phase_done:
            return
        self.time_left -= dt
        cfg = PHASES[self.phase_idx]
        if self.hits >= cfg["goal"] or self.time_left <= 0:
            self.phase_done = True
            reason = "达标" if self.hits >= cfg["goal"] else "超时"
            self.logs.append(("sys", f"—— 阶段结算（{reason}）：{self.hits}/{cfg['goal']}，本阶段 {self.score} 分 ——"))
            self.total_score += self.score
            if self.phase_idx >= len(PHASES) - 1:
                self.all_done = True
                self.logs.append(("sys", f"==== 三阶段完成！总分 {self.total_score} ===="))

    def accuracy(self):
        return (self.hits / self.shots * 100) if self.shots else 0.0


# ============================================================
# 七、自测（无界面）验证核心逻辑
# ============================================================
def selftest():
    print("=" * 64)
    print("RoboMiniSim 靶场核心逻辑自测")
    print("=" * 64)
    det = VisionDetector()
    ok = True

    def check(label, cond, extra=""):
        nonlocal ok
        ok = ok and cond
        print(f"  [{'PASS' if cond else 'FAIL'}] {label} {extra}")

    # 1) 数亮条 -> 灯态（用真实渲染画面）
    frame = Frame()
    world = SimWorld()
    world.setup_phase(0)
    gim = Gimbal()
    for target_state, want_bars, want_state in ((OFF, 0, OFF), (ACTIVE, 2, ACTIVE), (PENDING, 4, PENDING)):
        t = Target(0, WW / 2, WH / 2, target_state)
        world.targets = [t]
        frame.clear(C_BG)
        t._draw_at(frame, W / 2, H / 2)
        ds = det.detect(frame)
        got_bars = ds[0].bars if ds else -1
        got_state = ds[0].state if ds else -1
        check(f"数亮条: {STATE_NAME[target_state]} 应为 {want_bars} 条", got_bars == want_bars, f"(检测={got_bars})")
        check(f"灯态判定: {STATE_NAME[target_state]}", got_state == want_state, f"(检测={STATE_NAME.get(got_state, got_state)})")

    # 2) 定位：pending 靶偏心，检测靶心误差应较小
    t = Target(0, WW / 2 + 90, WH / 2 - 55, PENDING)
    world.targets = [t]
    frame.clear(C_BG)
    t._draw_at(frame, W / 2 + 90, H / 2 - 55)
    ds = det.detect(frame)
    err = math.hypot(ds[0].x - (W / 2 + 90), ds[0].y - (H / 2 - 55)) if ds else 999
    check("视觉定位靶心误差 < 12px", err < 12, f"(误差={err:.1f}px)")

    # 3) 云台视觉伺服收敛
    gim = Gimbal()
    for _ in range(240):
        sx, sy = gim.world_to_screen(t.x, t.y)
        stable = gim.track((sx, sy), 1 / 60)
        if stable:
            break
    sx, sy = gim.world_to_screen(t.x, t.y)
    center_err = math.hypot(sx - W / 2, sy - H / 2)
    check("云台伺服把靶心拉到画面中心", center_err < 30, f"(残差={center_err:.1f}px, 迭代收敛={stable})")

    # 4) 命中判定 + 裁判计分（只有 pending 有效；命中后 pending->active）
    ref = Referee()
    ref.begin_phase(0)
    world.setup_phase(0)
    pend = next(x for x in world.targets if x.state == PENDING)
    v, _ = ref.judge(pend, 0)
    check("命中 pending 靶 -> 有效命中 +10", ref.hits == 1 and ref.score >= 10, f"({v}, 分={ref.score})")
    check("命中后 pending -> active（已激活）", world.activate(pend) and pend.state == ACTIVE)
    act = next(x for x in world.targets if x.state == ACTIVE)
    ref.judge(act, 0)
    check("击中 active（已激活）靶 -> 误击且连击清零", ref.wrong == 1 and ref.combo == 0)
    ref.judge(None, 0)
    check("未命中 -> 脱靶", ref.misses == 1)

    # 5) 完整闭环自动通关：渲染->识别->伺服->搜索->开火->裁判，三阶段全部达标
    sky = SimWorld()
    cg = Gimbal()
    cr = Referee()
    rng = random.Random(7)
    all_pass = True
    for ph in range(3):
        sky.setup_phase(ph)
        cr.begin_phase(ph)
        cfg = PHASES[ph]
        frames, cd = 0, 0.0
        while not cr.phase_done and frames < 1200:
            frames += 1
            dt = 1 / 30
            cd = max(0.0, cd - dt)
            sky.step(dt)
            cr.tick(dt)
            if cr.phase_done:
                break
            sky.render(frame, cg, crosshair=False)
            ds = det.detect(frame)
            pends = [d for d in ds if d.state == PENDING]
            aim = (pends[0].x, pends[0].y) if pends else None
            stable = cg.track(aim, dt)
            if stable and cd <= 0:
                wx = cg.win_cx + rng.gauss(0, cfg["spread"])
                wy = cg.win_cy + rng.gauss(0, cfg["spread"])
                tgt = sky.hit_test(wx, wy)
                cr.judge(tgt)
                if tgt and tgt.state == PENDING:
                    sky.activate(tgt)
                    sky.pick_next_pending(exclude=tgt.id)
                cd = 0.45
        passed = cr.phase_done and cr.hits >= cfg["goal"]
        all_pass = all_pass and passed
        check(f"阶段{ph+1} 自动通关（识别→瞄准→击打→计分）", passed,
              f"命中{cr.hits}/{cfg['goal']}, {frames}帧")
        cr.total_score += cr.score
        cr.score = 0
        cr.hits = cr.wrong = cr.misses = cr.shots = 0
    check("三阶段闭环全部完成", all_pass)

    # 6) 渲染/识别性能
    world.setup_phase(2)
    t0 = time.perf_counter()
    for _ in range(20):
        world.render(frame, gim, crosshair=False)
        det.detect(frame)
    per = (time.perf_counter() - t0) / 20 * 1000
    check("单帧渲染+识别 < 120ms", per < 120, f"({per:.1f} ms/帧)")

    print("-" * 64)
    print("结果:", "全部通过 ✓" if ok else "存在失败项 ✗")
    return 0 if ok else 1


# ============================================================
# 八、图形界面 TargetRangeApp
# ============================================================
try:
    import tkinter as tk
    from tkinter import ttk
    HAS_TK = True
except ImportError:
    HAS_TK = False


if HAS_TK:
    class TargetRangeApp:
        def __init__(self, root):
            self.root = root
            root.title("RoboMiniSim · 自动识别击打靶场 + 仿真裁判系统")
            root.configure(bg="#10141c")

            self.frame = Frame()
            self.det = VisionDetector()
            self.world = SimWorld()
            self.gim = Gimbal()
            self.ref = Referee()

            self.auto = True
            self.running = True
            self.fire_cd = 0.0
            self.balls: List[Ball] = []
            self.fx: List[HitFx] = []
            self.dets: List[Detection] = []
            self.active_screen = None
            self.stable = False

            self._build_ui()
            self.world.setup_phase(0)
            self.ref.begin_phase(0)
            self.world.render(self.frame, self.gim, crosshair=False)   # 初始帧
            self._log_lines()
            self._loop()

        # ---------- 界面 ----------
        def _build_ui(self):
            root = self.root
            style = ttk.Style()
            style.theme_use("clam")
            style.configure("TFrame", background="#10141c")
            style.configure("Card.TFrame", background="#18202c", relief="groove")
            style.configure("TLabel", background="#10141c", foreground="#dfe8f2")
            style.configure("Card.TLabel", background="#18202c", foreground="#dfe8f2")
            style.configure("Title.TLabel", background="#10141c", foreground="#7fe3ff",
                            font=("Microsoft YaHei UI", 14, "bold"))
            style.configure("Big.TLabel", background="#18202c", foreground="#7fe3ff",
                            font=("Consolas", 20, "bold"))
            style.configure("Accent.TButton", foreground="#08202a", background="#7fe3ff")
            style.configure("TButton", padding=4)

            top = ttk.Frame(root)
            top.pack(fill="x", padx=12, pady=(10, 4))
            ttk.Label(top, text="RoboMiniSim 自动识别击打靶场 · 仿真裁判系统",
                      style="Title.TLabel").pack(side="left")
            self.phase_lbl = ttk.Label(top, text="", style="Title.TLabel")
            self.phase_lbl.pack(side="right")

            body = ttk.Frame(root)
            body.pack(fill="both", expand=True, padx=12, pady=6)

            # 左侧画面
            left = ttk.Frame(body, style="Card.TFrame")
            left.pack(side="left", fill="both", padx=(0, 8))
            self.canvas = tk.Canvas(left, width=W, height=H, bg="#0c1017",
                                    highlightthickness=1, highlightbackground="#2b3b4d")
            self.canvas.pack(padx=8, pady=8)
            self.frame.clear(C_BG)
            self.img = tk.PhotoImage(data=self.frame.to_png_data())
            self.img_item = self.canvas.create_image(0, 0, image=self.img, anchor="nw")
            self.overlay = self.canvas.create_text(8, 8, anchor="nw", text="",
                                                   fill="#7fe3ff", font=("Consolas", 11),
                                                   justify="left")

            # 右侧面板
            right = ttk.Frame(body)
            right.pack(side="left", fill="both", expand=True)

            score_card = ttk.Frame(right, style="Card.TFrame")
            score_card.pack(fill="x", pady=(0, 6))
            grid = ttk.Frame(score_card, style="Card.TFrame")
            grid.pack(padx=10, pady=8)
            self.score_lbl = ttk.Label(grid, text="0", style="Big.TLabel")
            self.score_lbl.grid(row=0, column=0, sticky="w")
            ttk.Label(grid, text="本阶段得分", style="Card.TLabel").grid(row=1, column=0, sticky="w")
            self.kpi = {}
            for j, (k, name) in enumerate([("time", "剩余时间"), ("prog", "命中进度"),
                                           ("acc", "命中率"), ("combo", "当前连击")]):
                v = ttk.Label(grid, text="-", style="Big.TLabel")
                v.grid(row=0, column=j + 1, padx=14, sticky="w")
                ttk.Label(grid, text=name, style="Card.TLabel").grid(row=1, column=j + 1, padx=14, sticky="w")
                self.kpi[k] = v

            det_card = ttk.LabelFrame(right, text=" 视觉识别（图像证据） ", padding=6)
            det_card.pack(fill="x", pady=6)
            cols = ("id", "state", "bars", "pos", "conf")
            self.det_tree = ttk.Treeview(det_card, columns=cols, show="headings", height=5)
            for c, name, wid in zip(cols, ("靶#", "灯态", "亮条", "画面坐标", "置信度"),
                                    (46, 70, 50, 120, 60)):
                self.det_tree.heading(c, text=name)
                self.det_tree.column(c, width=wid, anchor="center")
            self.det_tree.pack(fill="x")
            self.gim_lbl = ttk.Label(det_card, text="云台 pan=0.0° tilt=0.0°  锁定: 否",
                                     style="Card.TLabel")
            self.gim_lbl.pack(fill="x", pady=(6, 2))

            log_card = ttk.LabelFrame(right, text=" 裁判判定日志 ", padding=6)
            log_card.pack(fill="both", expand=True, pady=6)
            self.log = tk.Text(log_card, height=8, bg="#0c1017", fg="#cfe0ee",
                               font=("Consolas", 10), wrap="word")
            self.log.pack(fill="both", expand=True, side="left")
            sb = ttk.Scrollbar(log_card, command=self.log.yview)
            sb.pack(side="right", fill="y")
            self.log.config(yscrollcommand=sb.set)

            ctrl = ttk.Frame(root)
            ctrl.pack(fill="x", padx=12, pady=8)
            self.btn_fire = ttk.Button(ctrl, text="发射 (空格)", command=self.fire)
            self.btn_fire.pack(side="left", padx=(0, 6))
            self.btn_auto = ttk.Button(ctrl, text="自动: 开", command=self.toggle_auto)
            self.btn_auto.pack(side="left", padx=6)
            self.btn_pause = ttk.Button(ctrl, text="暂停", command=self.toggle_pause)
            self.btn_pause.pack(side="left", padx=6)
            ttk.Button(ctrl, text="重开本阶段", command=self.restart_phase).pack(side="left", padx=6)
            ttk.Button(ctrl, text="下一阶段 →", command=self.next_phase).pack(side="left", padx=6)
            ttk.Button(ctrl, text="重置全部", command=self.reset_all).pack(side="left", padx=6)
            ttk.Label(ctrl, text="图例: 青=亮条/准星  实心盘=灯盘靶  仅 pending(4条亮)可击打→命中变 active(2条)",
                      style="TLabel").pack(side="right")

            root.bind("<space>", lambda e: self.fire())

        # ---------- 控制 ----------
        def toggle_auto(self):
            self.auto = not self.auto
            self.btn_auto.config(text=f"自动: {'开' if self.auto else '关'}")

        def toggle_pause(self):
            self.running = not self.running
            self.btn_pause.config(text="继续" if not self.running else "暂停")

        def restart_phase(self):
            self.world.setup_phase(self.ref.phase_idx)
            self.ref.score = 0
            self.ref.shots = self.ref.hits = self.ref.wrong = self.ref.misses = 0
            self.ref.combo = self.ref.best_combo = 0
            self.ref.begin_phase(self.ref.phase_idx)
            self.balls.clear(); self.fx.clear()
            self._log_lines()

        def next_phase(self):
            nxt = self.ref.phase_idx + 1
            if nxt >= len(PHASES):
                self._log("sys", "已是最后一阶段")
                return
            self.ref.total_score += self.ref.score
            self.ref.score = 0
            self.ref.shots = self.ref.hits = self.ref.wrong = self.ref.misses = 0
            self.ref.combo = self.ref.best_combo = 0
            self.world.setup_phase(nxt)
            self.ref.begin_phase(nxt)
            self.balls.clear(); self.fx.clear()
            self._log_lines()

        def reset_all(self):
            self.ref = Referee()
            self.world.setup_phase(0)
            self.ref.begin_phase(0)
            self.gim = Gimbal()
            self.balls.clear(); self.fx.clear()
            self._log_lines()

        # ---------- 发射 ----------
        def fire(self):
            if self.fire_cd > 0 or self.ref.all_done:
                return
            self.fire_cd = 0.45
            cfg = PHASES[self.ref.phase_idx]
            spread = cfg["spread"]
            # 落点 = 光轴世界点 + 散布
            gx = random.gauss(0, spread)
            gy = random.gauss(0, spread)
            wx = self.gim.win_cx + gx
            wy = self.gim.win_cy + gy
            target = self.world.hit_test(wx, wy)
            verdict, color = self.ref.judge(target, spread)
            # 有效命中：pending -> active，再从剩余未激活靶中选新 pending
            if target is not None and target.state == PENDING:
                self.world.activate(target)
                self.world.pick_next_pending(exclude=target.id)
            ex, ey = self.gim.world_to_screen(wx, wy)
            b = Ball(ex=ex, ey=ey, color=color, verdict=verdict)
            self.balls.append(b)
            self._log("hit" if verdict.startswith("✓") else
                      "wrong" if verdict.startswith("✗") else "miss", verdict)

        # ---------- 主循环 ----------
        def _loop(self):
            dt = 1 / 30
            if self.running:
                self._update(dt)
            self._render_view()
            self.root.after(33, self._loop)

        def _update(self, dt):
            self.fire_cd = max(0.0, self.fire_cd - dt)
            self.world.step(dt)
            if not self.ref.phase_done:
                self.ref.tick(dt)

            # 渲染 -> 视觉识别（模型只看画面像素；不把 UI 准星当亮条）
            self.world.render(self.frame, self.gim, crosshair=False)
            self.dets = self.det.detect(self.frame)
            act_screen = None
            # 用识别结果驱动云台：找 pending 靶（4 条亮，唯一可击打目标，与裁判真值独立）
            # 选置信度最高的 pending 目标（重叠时误判导致异常亮条数的假目标 conf<=0.8），
            # 避免云台锁定假目标
            cands = [d for d in self.dets if d.state == PENDING]
            if cands:
                best = max(cands, key=lambda d: d.confidence)
                act_screen = (best.x, best.y)
            self.active_screen = act_screen
            self.stable = self.gim.track(act_screen, dt)

            if self.auto and self.stable and self.fire_cd <= 0 and not self.ref.phase_done:
                self.fire()

            for b in self.balls:
                if not b.done:
                    b.t += dt
                    if b.t >= b.dur:
                        b.done = True
                        self.fx.append(HitFx(x=b.ex, y=b.ey, t=0.0,
                                             color=b.color,
                                             good=b.verdict.startswith("✓")))
            self.balls = [b for b in self.balls if not b.done]
            for f in self.fx:
                f.t += dt
            self.fx = [f for f in self.fx if f.t < f.dur]

            if self.ref.phase_done and self.ref.all_done:
                self.running = False

            self._sync_ui()

        def _screen_to_world_x(self, sx):
            ox, _ = self.gim.origin()
            return sx + ox

        def _screen_to_world_y(self, sy):
            _, oy = self.gim.origin()
            return sy + oy

        def _render_view(self):
            # 直接复用 _update 中已渲染的帧（叠加层用 Canvas 绘制，不参与识别）
            self.root.tk.call(self.img.name, "configure", "-data",
                              self.frame.to_png_data())

            cv = self.canvas
            cv.delete("dyn")
            # 识别框
            for d in self.dets:
                col = "#7fe3ff" if d.state == PENDING else "#8a97a5"
                cv.create_rectangle(d.x - d.rad, d.y - d.rad, d.x + d.rad, d.y + d.rad,
                                    outline=col, width=2, tags="dyn")
                cv.create_text(d.x, d.y - d.rad - 10, text=STATE_NAME[d.state],
                               fill=col, tags="dyn", font=("Consolas", 9))
            # 弹丸轨迹
            for b in self.balls:
                k = min(1.0, b.t / b.dur)
                px = b.sx + (b.ex - b.sx) * k
                py = b.sy + (b.ey - b.sy) * k - 90 * math.sin(math.pi * k)
                cv.create_oval(px - 4, py - 4, px + 4, py + 4,
                               fill="#ffffff", outline="#7fe3ff", tags="dyn")
            # 命中特效
            for f in self.fx:
                k = f.t / f.dur
                rr = 8 + 26 * k
                hx = "#7fe3ff" if f.good else "#ffaa46"
                cv.create_oval(f.x - rr, f.y - rr, f.x + rr, f.y + rr,
                              outline=hx, width=3, tags="dyn")
            # 准星 + 锁定提示
            cv.create_line(W / 2 - 14, H / 2, W / 2 + 14, H / 2, fill="#7fe3ff", tags="dyn")
            cv.create_line(W / 2, H / 2 - 14, W / 2, H / 2 + 14, fill="#7fe3ff", tags="dyn")
            lock = "LOCK" if self.stable else "SEARCH"
            lc = "#7fe3ff" if self.stable else "#ffaa46"
            cv.create_text(W / 2, H / 2 + 22, text=lock, fill=lc,
                           font=("Consolas", 10, "bold"), tags="dyn")
            cv.itemconfig(self.overlay,
                          text=f"pan={self.gim.pan:+.1f}°  tilt={self.gim.tilt:+.1f}°\n"
                               f"视觉目标: {'pending 已锁定' if self.active_screen else '搜索中...'}")

        def _sync_ui(self):
            cfg = PHASES[self.ref.phase_idx]
            self.phase_lbl.config(text=f"{cfg['name']}  ({self.ref.phase_idx+1}/{len(PHASES)})")
            self.score_lbl.config(text=str(self.ref.score))
            self.kpi["time"].config(text=time_str(max(0, self.ref.time_left)))
            self.kpi["prog"].config(text=f"{self.ref.hits}/{cfg['goal']}")
            self.kpi["acc"].config(text=f"{self.ref.accuracy():.0f}%")
            self.kpi["combo"].config(text=f"x{self.ref.combo}")
            self.gim_lbl.config(text=f"云台 pan={self.gim.pan:+.1f}°  tilt={self.gim.tilt:+.1f}°  "
                                     f"锁定: {'是' if self.stable else '否'}  "
                                     f"发射数={self.ref.shots}  误击={self.ref.wrong}  脱靶={self.ref.misses}")
            for row in self.det_tree.get_children():
                self.det_tree.delete(row)
            # 用裁判真值补 id（视觉只给位置/灯态，体现两类信息来源）
            for i, d in enumerate(self.dets):
                self.det_tree.insert("", "end", values=(f"#{i}", STATE_NAME[d.state],
                                                        d.bars, f"({d.x:.0f},{d.y:.0f})",
                                                        f"{d.confidence:.2f}"))

        def _log(self, kind, text):
            colors = {"sys": "#ffd479", "hit": "#7fe3ff", "wrong": "#ffaa46",
                      "miss": "#8a97a5"}
            self.log.insert("end", text + "\n", kind)
            self.log.tag_configure(kind, foreground=colors[kind])
            self.log.see("end")

        def _log_lines(self):
            self.log.delete("1.0", "end")
            for kind, text in self.ref.logs[-40:]:
                self._log(kind, text)


def main():
    ap = argparse.ArgumentParser(description="RoboMiniSim 自动识别击打靶场 + 仿真裁判系统")
    ap.add_argument("--selftest", action="store_true", help="运行无界面自测并退出")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    if not HAS_TK:
        print("未找到 tkinter，无法启动图形界面。可用 --selftest 运行核心自测。", file=sys.stderr)
        return 2
    root = tk.Tk()
    app = TargetRangeApp(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
