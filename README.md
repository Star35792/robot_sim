# robot_sim

基于 ROS 2 Jazzy + Gazebo Sim + Nav2 + SLAM Toolbox 的 AGV 小车建图、定位与导航仿真工程。

## 环境

- ROS 2 Jazzy
- Gazebo Sim (gz-sim 8)
- Nav2、SLAM Toolbox、RViz2
- Ubuntu 24.04

## 工程结构

```
src/
├── my_robot_description/   # 机器人 URDF 与仿真世界
│   ├── urdf/my_robot.urdf.xacro
│   └── worlds/sim_world.sdf
└── my_robot_bringup/       # 启动、配置、脚本与地图
    ├── launch/             # sim / slam / localization / nav2 启动文件
    ├── config/             # SLAM 与 Nav2 参数
    ├── scripts/            # 激光雷达仿真与自主巡航节点
    ├── maps/               # 建好的 2D 栅格地图
    └── rviz/               # RViz 可视化配置
```

## 编译

```bash
source /opt/ros/jazzy/setup.bash
cd robot_ws
colcon build --symlink-install
source install/setup.bash
```

## 使用

> 本机 OpenGL 环境不支持 Gazebo 渲染传感器，因此激光雷达由 `fake_lidar.py`
> 根据 `/odom` 与世界障碍物几何实时射线投射生成；Gazebo 负责物理与差速里程计。
> `/odom` 原点在机器人 spawn 点，脚本通过 `spawn_x/spawn_y/spawn_yaw` 参数
> 将里程计反馈变换到 Gazebo world 坐标后再使用。
> 本机也无法创建 Gazebo GUI / RViz2 所需的 OpenGL 上下文，因此本机运行时
> 必须显式传 `gui:=false`；可视化可用地图 PNG 等离线 2D 产物。
> 详见 `docs/spec/06-build-run-acceptance-spec.md` 的 KR-14。

### 1. 启动仿真

```bash
# 本机（无可用 OpenGL）：
ros2 launch my_robot_bringup sim.launch.py gui:=false
# 有显卡驱动、可创建 GL 上下文的机器：默认 gui:=true，可直接显示 Gazebo 界面
# 可选：rviz:=true teleop:=true（默认均为 false）
# 修改出生点：spawn_x:=-2.0 spawn_y:=-2.0 spawn_z:=0.05 spawn_yaw:=0.0
```

发布 `/scan`(10Hz)、`/odom`(50Hz)、`/tf`、`/tf_static`。
`spawn_*` 参数同时控制 Gazebo 实体位置与 `fake_lidar` 的 odom→world 变换；
若单独运行 `patrol.py`，需通过 ROS 参数传入相同的 `spawn_x/spawn_y/spawn_yaw`。

### 2. SLAM 建图

```bash
ros2 launch my_robot_bringup slam.launch.py
# 另开终端控制机器人移动（或运行巡航节点）
ros2 run my_robot_bringup patrol.py
# 保存地图
ros2 run nav2_map_server map_saver_cli -f ~/robot_ws/src/my_robot_bringup/maps/agv_map
```

### 3. AMCL 定位

```bash
ros2 launch my_robot_bringup localization.launch.py \
  map:=$HOME/robot_ws/src/my_robot_bringup/maps/agv_map.yaml
# 在 RViz 中用 2D Pose Estimate 设置初始位姿
```

SLAM 地图以机器人建图起点为原点；默认出生点下，初始位姿通常设为 map 坐标
`(0, 0)`，不要直接使用 world 坐标 `(-2, -2)`。设置后应看到 `map→odom` TF。

### 4. Nav2 自主导航

```bash
ros2 launch my_robot_bringup nav2.launch.py
# 在 RViz 中用 2D Goal Pose 设置目标点
```

## 规格文档

项目的 as-built 规格说明位于 [`docs/spec/`](docs/spec/README.md)，包含项目范围、系统架构、机器人与仿真世界、ROS 接口、导航建图、构建验收与 AI 协作规则七个分册。

## 备注

- 如遇 DDS 节点发现异常，可设置独立的 `ROS_DOMAIN_ID` 隔离其他 ROS 进程。
- `sim.launch.py` 不再注入 Qt / OpenGL 环境变量；本机无可用 OpenGL 上下文，需显式传 `gui:=false`（详见 `docs/spec/06-build-run-acceptance-spec.md` 的 KR-14）。
