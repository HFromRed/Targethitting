# TargetHitting — RoboMiniSim 自动识别击打靶核心代码

能量机关自动瞄准打靶系统的**核心代码快照**：视觉数亮条识别、弹道解算、云台瞄准、自动开火、裁判三阶段判定，以及一个零依赖的独立演示版。

> 本仓库只收录**核心源码与配置**，不含 Gazebo 世界/模型/已编译插件 `.so`（体积大且平台相关）。真实运行需配合本机 RoboMiniSim 仿真工程（含 `worlds/robomini.sdf`、`assets/models`、`gz_plugins`）。

## 灯态规则（与真实裁判一致）

| 灯态 | 数值 | 亮条 | 含义 |
|---|---|---|---|
| `off` | 0 | 0 | 未选中 |
| `pending` | 1 | 4（全亮） | **唯一可击打目标** |
| `active` | 2 | 2（切向） | 命中 pending 后变成，已激活 |

闭环：亮 pending → 击中 → pending 变 active → 裁判换新的 pending → 5 靶全 active 完成阶段。

## 目录结构

```
ros2_ws/src/
  robomini_interfaces/msg/     # 自定义消息定义
    RuneState.msg  VisionToGimbal.msg  GimbalToVision.msg  RuneHit.msg  ScoreBoard.msg
  robomini_sim/
    robomini_sim/
      auto_aim.py              # ★ 核心新增：自动瞄准射击节点
      geometry.py              # 场地几何 + 带重力补偿弹道解算
      rune_state_machine.py    # 裁判状态机（纯逻辑）
      rune_referee.py          # 裁判 ROS 节点
      launcher_node.py         # 云台/发射架 ROS 节点
      json_codec.py            # gz JSON 编解码
    launch/sim.launch.py       # 一键 launch（新增 auto_aim 参数与节点）
    config/bridge.yaml         # ROS↔Gazebo 桥接配置
    tests/test_auto_aim_vision.py  # 视觉三态自测
    setup.py
scripts/
  demo_auto_aim.sh             # 仿真工程内一键启动脚本
standalone/
  robomini_target_range.py     # 独立版：零依赖单文件演示（Python 标准库）
  一键打靶演示.sh               # 工作区便捷入口
  README_一键打靶演示.md
  技术实现文档.md               # 先总体后具体的技术文档（v1）
  第二版改动说明.md             # v2：旋转阶段修复 + 录屏延迟/开始命令
```

## 核心实现要点

- **自动瞄准**：`auto_aim` 订阅 `/rune/state` 找唯一 pending 靶，取其几何角 `target_angles[i]`，用 `geometry.solve_ballistic` 求带重力补偿的 yaw/pitch（与 gz 物理一致），发 `/vision_to_gimbal` 控制云台并在到位驻留后开火；命中后裁判自动换靶，节点每轮重读目标。
- **v2 旋转阶段前馈**（`small`/`big` 机关转动时必需）：由 `/rune/state.speed` 推出目标角速度，用有限差分换算 `yaw_vel/pitch_vel` 前馈下发；迭代求弹道飞行时间做提前量 `θ + ω·(t_flight + 链路延迟)`；用 `RuneState.stamp` 把 20 Hz 靶角外推到当前时刻；到位容差随目标角速度放宽，旋转阶段驻留缩短到 0.04 s。
- **视觉识别**：订阅 `/camera/image_raw`，队色 HSV 掩膜 + 连通域数亮条判灯态（off=0/active=2/pending=4），用于展示与交叉验证；`aim_source` 可切 `geometric`（默认，稳）/`vision`。
- **裁判三阶段**：`FIXED → RANDOM_FIXED → (SMALL|BIG)*`，每阶段打满 5 个不同靶；分值按模式与 control_mode 查表。
- **独立版**：纯 Python 逐像素渲染 + 数亮条识别 + 云台伺服 + 命中特效 + tkinter 界面，零第三方依赖，`--selftest` 17/17 通过。

## 运行

真实 Gazebo（需先具备完整仿真工程与 ROS 2 Lyrical + Gazebo）：

```bash
bash scripts/demo_auto_aim.sh            # 无头一键演示
bash scripts/demo_auto_aim.sh --gui      # 打开 Gazebo 界面观察乒乓球击打
bash scripts/demo_auto_aim.sh --no-vision  # 关闭相机渲染，提升实时率
```

### 录屏：延迟开打 / 手动开始

GUI 弹出和摆机位需要时间，用下面两种方式保证录到完整过程（延时按**真实时间**计时，不受仿真实时率影响）：

```bash
bash scripts/demo_auto_aim.sh --gui --wait-start            # 等你在终端按回车再开打
bash scripts/demo_auto_aim.sh --gui --start-delay 25        # 启动后固定等 25 秒
bash scripts/demo_auto_aim.sh --gui --wait-start --start-delay 5  # 回车后再留 5 秒缓冲
```

对应的 launch 参数：`aim_start_delay`、`aim_wait_start`。

独立版（任意 Python 3，无需 ROS/Gazebo）：

```bash
python3 standalone/robomini_target_range.py            # 图形界面
python3 standalone/robomini_target_range.py --selftest # 自测
```

## 验证

v2（修复旋转阶段后）四阶段连续实跑 `fixed → small(r1) → big(r2) → small(r3)`：

- **15 发开火 / 15 次有效命中 / 0 无效 / 0 次 3 秒换靶 / 0 崩溃，累计 780 分**，全部「第 1 次开火即中」。
- `big` 阶段前馈速度最高 18.9°/s，开火时实际误差 0.05°~0.45°。
- 视觉三态合成测试（0/2/4 条 → off/active/pending）全部通过。
- 独立版自测 17/17 通过，含三阶段完整自动通关。

v2 同时修掉三个会中断演示的既有 bug：`rune_referee.py`/`launcher_node.py` 误用 `logger.warn`（rclpy 只有 `warning`）导致进入 `big` 阶段必然崩溃、`--no-vision` 时 `_vis_detected` 未初始化、无 pending 时误发 `mode=1`+`(0,0)`。

详见 `standalone/技术实现文档.md`（v1 总体设计）与 `standalone/第二版改动说明.md`（v2 问题定位、逐处改动、参数与验证）。
