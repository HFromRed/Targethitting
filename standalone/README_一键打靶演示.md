# RoboMiniSim 一键自动打靶演示（真实 Gazebo）

把"自动识别击打靶子 + 仿真裁判三阶段"接进**真实的 Gazebo 仿真**，一条命令启动整套闭环：

```
Gazebo(gz sim) → 相机/灯态桥接 → 裁判状态机 → 自动瞄准射击 → 云台/发射 → 命中判定 → 计分/阶段推进
```

---

## 0. 灯态规则（重要，已按真实仿真修正）

依据 `robomini_sim/rune_state_machine.py`（规则 5.5 / 7.3）与 gz 插件 `RobominiSim.cc`：

| 灯态 | 亮条数 | 含义 |
|------|--------|------|
| `off` | 0 | 未选中/未激活 |
| `pending` | 4（径向+切向全亮）| **当前唯一可击打目标** |
| `active` | 2（仅切向）| **命中 pending 后变成**，已激活，不可再打 |

闭环规则：
1. 同时只有**一个** pending 靶是有效目标；
2. 命中它 → 该靶 **pending → active**（灯条 4→2，已激活）；
3. 裁判从未激活靶中再选一个新的 pending；
4. 一个阶段把 5 个靶全打成 active → 完成，自动进入下一阶段；
5. 阶段顺序：`固定靶 → 随机固定靶 → 小能量机关 → 大能量机关 …`。

> 这纠正了最初独立演示程序 `robomini_target_range.py` 里把 active 当可击打目标的错误——那个程序已同步修正（自测 17/17 通过）。

---

## 1. 一键启动

```bash
bash /home/hsy-ghost/WorkBuddy/2026-12-13-16-46-53/一键打靶演示.sh
```

或进入仿真工程：

```bash
cd /home/hsy-ghost/Projects/Grain_shooting
scripts/demo_auto_aim.sh            # 无头（推荐）
scripts/demo_auto_aim.sh --gui      # 打开 Gazebo GUI（需 DISPLAY）
scripts/demo_auto_aim.sh --side red # 红方
scripts/demo_auto_aim.sh --manual   # 人工分值档
scripts/demo_auto_aim.sh --visualize # 保存带识别框的调试图到 /tmp/robomini_auto_aim_view.png
scripts/demo_auto_aim.sh --help     # 全部参数
```

`Ctrl+C` 退出。启动后观察终端日志：

```
[锁定] pending 靶 #0  mode=fixed …
[开火] 靶#0 yaw=5.62° pitch=7.79° 第1次
[命中] 靶0 有效 +30分  (was_pending=True) mode=fixed
[锁定] pending 靶 #3 …        ← 裁判已把上一靶变 active，换新目标
```

---

## 2. 自动瞄准是怎么工作的

核心节点 `robomini_sim/auto_aim.py`（已注册进 setup.py 与 launch）：

- **目标来源**：订阅 `/rune/state`（RuneState），从 `target_states` 找唯一 pending 靶，读它的 `target_angles[i]`（靶的几何角，等价于实车视觉解算出的目标方位；灯态消息只用来判断"哪块是当前目标"，靶在哪由几何角给出）。
- **弹道解算**：`geometry.target_position()` 得到靶世界坐标 → `geometry.solve_ballistic()` 求带重力补偿的 yaw/pitch（与 gz 插件物理模型一致，含飞行时间补偿）。
- **视觉通道**：订阅 `/camera/image_raw`，用"队色掩膜 + 数亮条"在线识别每块靶的灯态（off=0 / pending=4 / active=2），用于可视化与交叉验证；`aim_source:=vision` 可切换为像素反投影瞄准（默认 `geometric` 更稳）。
- **下发接口**：`/vision_to_gimbal`（VisionToGimbal），mode=1 转云台瞄准、到位后 mode=2 开火。
- **开火节奏**：到位驻留 0.25s、两次开火最小间隔 0.55s、同目标最多重发 4 次（均可通过 launch 参数覆盖）。

**命中反馈**：裁判发布 `/rune/hit`（RuneHit），节点据此统计并在命中有效的下一轮自动换靶。

---

## 3. 目录与改动清单

仿真工程 `/home/hsy-ghost/Projects/Grain_shooting/`：

| 文件 | 改动 |
|------|------|
| `ros2_ws/src/robomini_sim/robomini_sim/auto_aim.py` | **新增**：自动瞄准射击节点 |
| `ros2_ws/src/robomini_sim/setup.py` | 注册 `auto_aim` 可执行 |
| `ros2_ws/src/robomini_sim/launch/sim.launch.py` | 新增 `auto_aim`/`aim_source`/`aim_vision`/`aim_visualize` 参数 |
| `scripts/demo_auto_aim.sh` | **新增**：一键启动脚本 |

工作区 `/home/hsy-ghost/WorkBuddy/2026-12-13-16-46-53/`：

| 文件 | 说明 |
|------|------|
| `一键打靶演示.sh` | 便捷入口（转发到仿真工程脚本）|
| `robomini_target_range.py` | 独立演示程序，已修正灯态语义（pending 可打→active）|
| `README_一键打靶演示.md` | 本文档 |

---

## 4. 环境与验证

- 平台：Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Sim Jetty(v10.7)，CPU（llvmpipe）渲染。
- 若改了源码需重新编译：
  ```bash
  cd /home/hsy-ghost/Projects/Grain_shooting/ros2_ws
  source /opt/ros/lyrical/setup.bash
  colcon build --packages-select robomini_sim --symlink-install
  source install/setup.bash
  ```
- **端到端实测**（`auto_aim:=true`，无头）：连续两次有效命中，裁判累计 30→60 分，`was_pending=True`，命中后正确换靶。首轮即命中，弹道解算准确。
- **视觉三态自测**（无需 Gazebo）：`python3 ros2_ws/src/robomini_sim/tests/test_auto_aim_vision.py`，合成 0/2/4 条亮灯 → off/active/pending 全部通过。
- 说明：本机为软件渲染，仿真时钟推进较慢（约每十几秒完成一次"锁定→开火→命中"），这是 CPU 渲染的环境限制；有 NVIDIA GPU 时可用 `scripts/demo_auto_aim.sh --ros-args render_backend:=gpu` 大幅加速。
- 视觉识别灯色依据 `geometry.RUNES[side]["light_color"]`（蓝=纯蓝 H≈120、红 H≈0/179）；换光照可在 `auto_aim.py::_detect_lamp_states` 调 HSV 范围。默认瞄准源是 `geometric`（靶几何角+弹道解算，稳定），视觉识别用于展示与交叉验证；可 `scripts/demo_auto_aim.sh --ros-args aim_source:=vision` 切换像素反投影瞄准。
