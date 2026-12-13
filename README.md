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
  技术实现文档.md               # 先总体后具体的技术文档
```

## 核心实现要点

- **自动瞄准**：`auto_aim` 订阅 `/rune/state` 找唯一 pending 靶，取其几何角 `target_angles[i]`，用 `geometry.solve_ballistic` 求带重力补偿的 yaw/pitch（与 gz 物理一致），发 `/vision_to_gimbal` 控制云台并在到位驻留后开火；命中后裁判自动换靶，节点每轮重读目标。
- **视觉识别**：订阅 `/camera/image_raw`，队色 HSV 掩膜 + 连通域数亮条判灯态（off=0/active=2/pending=4），用于展示与交叉验证；`aim_source` 可切 `geometric`（默认，稳）/`vision`。
- **裁判三阶段**：`FIXED → RANDOM_FIXED → (SMALL|BIG)*`，每阶段打满 5 个不同靶；分值按模式与 control_mode 查表。
- **独立版**：纯 Python 逐像素渲染 + 数亮条识别 + 云台伺服 + 命中特效 + tkinter 界面，零第三方依赖，`--selftest` 17/17 通过。

## 运行

真实 Gazebo（需先具备完整仿真工程与 ROS 2 Lyrical + Gazebo）：

```bash
bash scripts/demo_auto_aim.sh            # 无头一键演示
bash scripts/demo_auto_aim.sh --gui      # 打开 Gazebo 界面观察乒乓球击打
```

独立版（任意 Python 3，无需 ROS/Gazebo）：

```bash
python3 standalone/robomini_target_range.py            # 图形界面
python3 standalone/robomini_target_range.py --selftest # 自测
```

## 验证

- 端到端实跑：首轮即命中，裁判累计 30→60 分，`was_pending=True`，命中后正确换靶。
- 视觉三态合成测试（0/2/4 条 → off/active/pending）全部通过。
- 独立版自测 17/17 通过，含三阶段完整自动通关。

详见 `standalone/技术实现文档.md`。
