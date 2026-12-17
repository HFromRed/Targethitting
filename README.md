# TargetHitting — RoboMiniSim 自动识别击打靶核心代码喵

能量机关自动瞄准打靶系统的**核心代码快照**：视觉数亮条识别、弹道解算、云台瞄准、自动开火、裁判三阶段判定，以及一个零依赖的独立演示版。

> 本仓库只收录**核心源码与配置**，不含 Gazebo 世界/模型/已编译插件 `.so`（体积大且平台相关）。真实运行需配合本机 RoboMiniSim 26仿真工程（含 `worlds/robomini.sdf`、`assets/models`、`gz_plugins`）。






## 运行

真实 Gazebo（需先具备完整仿真工程与 ROS 2 Lyrical + Gazebo）：

```bash
bash scripts/demo_auto_aim.sh            # 无头一键演示
bash scripts/demo_auto_aim.sh --gui      # 打开 Gazebo 界面观察乒乓球击打
bash scripts/demo_auto_aim.sh --no-vision  # 实时效率
```

# 详细说明在说明文档中喵呜




