# TargetHitting — RoboMiniSim 自动识别击打靶核心代码喵

能量机关自动瞄准打靶系统的**核心代码快照**：视觉数亮条识别、弹道解算、云台瞄准、自动开火、裁判三阶段判定，以及一个零依赖的独立演示版。

> 本仓库只收录**核心源码与配置**，不含 Gazebo 世界/模型/已编译插件 `.so`（体积大且平台相关）。真实运行需配合本机 RoboMiniSim 26仿真工程（含 `worlds/robomini.sdf`、`assets/models`、`gz_plugins`）。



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



## 运行

真实 Gazebo（需先具备完整仿真工程与 ROS 2 Lyrical + Gazebo）：

```bash
bash scripts/demo_auto_aim.sh            # 无头一键演示
bash scripts/demo_auto_aim.sh --gui      # 打开 Gazebo 界面观察乒乓球击打
bash scripts/demo_auto_aim.sh --no-vision  # 实时效率
```




