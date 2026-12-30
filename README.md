# Drone Dynamic Avoidance ROS 2

在 Ubuntu 22.04、ROS 2 Humble 和 Gazebo Fortress 下运行室内无人机动态障碍巡逻。场景包含 3 个移动箱、2 个行人、5 个方门和独立飞行的红色目标机。巡逻机按五个 Nav2 航点依次飞行，在 RViz2 查看前视相机、实时激光点云、路线和代价地图。

**当前验证范围**　红机按脚本飞行，巡逻机使用固定航点。这个入口没有启动视觉跟踪或 FAST-LIVO2。航点到达不代表全程无接触，尚未完成动态障碍下的闭环跟踪验收。仅用于仿真。

## 快速启动

在配置 ROS 2 Humble 软件源的系统中安装依赖。

```bash
sudo apt install build-essential pkg-config python3-colcon-common-extensions python3-numpy python3-opencv \
  ros-humble-ros-base ros-humble-ros-gz ros-humble-rviz2 ros-humble-tf2-geometry-msgs \
  ros-humble-sensor-msgs-py ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-nav2-regulated-pure-pursuit-controller libignition-transport11-dev \
  libignition-msgs8-dev libignition-math6-dev
./build_dynamic.sh
./run_dynamic.sh --check
./run_dynamic.sh
```

默认使用 ROS 域 73，仅本机通信。需要可用的图形桌面和 OGRE2 渲染。终端输出本轮日志目录，查看其中的 `drone_patrol.log` 和 `drone_controller.log`。按 Ctrl+C 结束。巡逻入口无需 ONNX 模型。

- `DYNAMIC_MODE=block ./run_dynamic.sh` 让障碍物停在航线附近。
- `DYNAMIC_SPEED_SCALE=1.0 ./run_dynamic.sh` 调整往返速度。默认 0.85。
- `dynamic/` 包含航点、Nav2 参数、恢复行为树和 RViz 配置。
- `src/sim_robot/worlds/indoor_office_dynamic.sdf` 与 `tools/move_dynamic_obstacles.cc` 提供动态场景和障碍物驱动。

## 来源与范围

基于 [UAST-DroneAutoNav-ROS2 的 b3919be](https://github.com/hquanran-stack/UAST-DroneAutoNav-ROS2/tree/b3919be8aafff4cba55d98effc39692881410332) 本地工作副本独立整理。保留各组件原有许可和作者信息。原双机演示、[原工程说明](README-UAST.md) 和 [历史验证记录](VALIDATION.md) 只对应原跟踪项目。原入口 `./run.sh office` 仍需另行恢复权重，默认加载原 Office 场景。
