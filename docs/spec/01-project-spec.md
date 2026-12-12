---
summary: "项目目标、范围与非目标、运行环境、工程结构、关键约束、术语表"
read_when:
  - 需要确认某个能力是否属于本项目范围
  - 需要了解运行环境与关键约束（如 OpenGL 不可用、离线世界）
  - 需要查术语含义
---

# 01 项目规格

## 1. 项目定义

**【规格】** `robot_sim` 是一个差速驱动 AGV 的 ROS 2 仿真工程，用于在同一套环境中完成：

1. 机器人在 Gazebo 中的物理仿真与差速里程计输出；
2. 基于 2D 激光雷达的 SLAM 建图并保存栅格地图；
3. 基于已保存地图的 AMCL 定位；
4. 基于 Nav2 的点到点自主导航（配合 SLAM 或 AMCL）；
5. 预设路点自主巡航，用于建图时覆盖全场。

来源：`README.md`、`src/my_robot_bringup/launch/*.py`

## 2. 范围与非目标

### 2.1 范围内

| 能力 | 实现载体 |
| --- | --- |
| 差速底盘运动学、里程计、速度限幅 | Gazebo `DiffDrive` 插件（URDF + SDF 各一份） |
| 2D 激光扫描 `/scan` | `fake_lidar.py` 射线投射节点 |
| 场地与障碍物仿真 | `sim_world.sdf`（12 m × 12 m） |
| 在线异步建图 | `slam_toolbox` + `online_async_launch.py` |
| 地图持久化 | `nav2_map_server map_saver_cli` + `maps/agv_map.*` |
| 全局定位 | `map_server` + AMCL |
| 路径规划与跟踪 | Nav2（NavFn 规划器 + MPPI 控制器） |
| 可视化与调试 | RViz2、`view_frames`、键盘遥操作 |
| 自主巡航（建图辅助） | `patrol.py` |

### 2.2 非目标

**【现状】** 以下能力未实现，不应从本规格中推断：

- 真实硬件驱动、真实传感器接入；
- 3D 感知、机械臂、多机器人协同；
- 生产级 localization 精度指标或导航成功率 SLA；
- ROS 1 兼容；
- 自动充电、路网（docking/route 参数虽配置文件中存在，但不参与默认启动链路）。

## 3. 运行环境

| 项目 | 要求 / 当前值 |
| --- | --- |
| 操作系统 | Ubuntu 24.04 |
| ROS 发行版 | ROS 2 Jazzy |
| 仿真器 | Gazebo Sim（gz-sim 8） |
| 导航栈 | Nav2（含 `nav2_mppi_controller`） |
| 建图 | `slam_toolbox`（Ceres 求解器） |
| 可视化 | RViz2 |
| 构建工具 | `colcon` + `ament_cmake` |
| 时钟 | **【规格】** `use_sim_time = true`（所有相关节点） |

来源：`README.md`、`src/my_robot_bringup/package.xml`、`src/my_robot_bringup/launch/*.py`

## 4. 工程结构

```
robot_ws/
├── src/
│   ├── my_robot_description/        # 机器人描述与仿真世界
│   │   ├── urdf/my_robot.urdf.xacro # TF 树 / Gazebo DiffDrive / 材质
│   │   ├── models/my_robot/         # 原生 SDF 模型（物理实体）
│   │   └── worlds/sim_world.sdf     # 场地、光照、障碍物、系统插件
│   └── my_robot_bringup/            # 启动、参数、脚本、地图
│       ├── launch/                  # sim / slam / localization / nav2
│       ├── config/                  # slam_toolbox.yaml / nav2_params.yaml
│       ├── scripts/                 # fake_lidar.py / patrol.py
│       ├── maps/agv_map.{pgm,yaml}  # 已保存的 2D 栅格地图
│       └── rviz/my_robot_view.rviz
├── docs/spec/                       # 本规格文档集
├── build/ install/ log/             # colcon 产物（不纳入版本控制）
```

来源：`README.md`、`.gitignore`

## 5. 关键约束

### 5.1 传感器替代方案

**【约束】** 本机 OpenGL 上下文不可用，Gazebo 的 `gpu_lidar` 无法初始化，gz-sim 8 亦无可用的 CPU 激光雷达实现。
因此 `/scan` 由 `fake_lidar.py` 根据 `/odom` 位姿与 `sim_world.sdf` 的障碍物几何实时射线投射生成；Gazebo 仍负责物理与差速里程计。

来源：`README.md`、`src/my_robot_bringup/scripts/fake_lidar.py` 文件头注释

### 5.2 图形渲染与无头运行

**【约束】** `sim.launch.py` 只设置 `GZ_SIM_SYSTEM_PLUGIN_PATH` / `GZ_SIM_RESOURCE_PATH`，**不注入任何 Qt / OpenGL 环境变量**：`QT_QUICK_BACKEND=software` 会让 Gazebo MinimalScene 在 `QOpenGLContext::doneCurrent()` 段错误（见文档 06 的 KR-14），`QT_XCB_GL_INTEGRATION=none` 与 `LIBGL_ALWAYS_SOFTWARE=1` 会屏蔽真实 GPU。需要软件渲染时须在启动终端自行 `export`，子进程继承父环境。

**【现状】** 当前环境无 `/dev/dri`、`/dev/nvidia*`，无法创建有效 GL 上下文，Gazebo GUI 与 RViz2 均不可用；本机运行必须显式传 `gui:=false`。`gui` 默认值仍为 `true`，有显卡驱动的机器可直接显示图形界面。

来源：`src/my_robot_bringup/launch/sim.launch.py`、`docs/spec/06-build-run-acceptance-spec.md`

### 5.3 离线可用

**【规格】** `sim_world.sdf` 全部使用内联几何体，不依赖 Gazebo Fuel 模型下载。

来源：`src/my_robot_description/worlds/sim_world.sdf` 文件头注释

### 5.4 构图互斥

**【规格】** `slam.launch.py`（SLAM）与 `localization.launch.py`（AMCL）互斥，二者都会发布 `map → odom` 变换，不得同时启动。

来源：`src/my_robot_bringup/launch/localization.launch.py` 文档字符串

### 5.5 DDS 隔离

**【现状】** 若出现节点发现异常，可通过设置独立的 `ROS_DOMAIN_ID` 与其他 ROS 进程隔离。

来源：`README.md`「备注」

## 6. 术语表

| 术语 | 含义 |
| --- | --- |
| AGV | Automated Guided Vehicle，本文特指差速驱动移动底盘 |
| base_footprint | 贴地的虚拟基座坐标系，Nav2 与 AMCL 的 `base_frame` |
| DiffDrive | Gazebo 差速驱动系统插件，订阅 `/cmd_vel`、发布 `/odom` 与 `/tf` |
| SLAM Toolbox | 在线异步图优化建图节点，发布 `map → odom` TF |
| AMCL | 自适应蒙特卡洛定位，基于已有地图发布 `map → odom` TF |
| MPPI | Nav2 的 Model Predictive Path Integral 控制器 |
| 射线投射 | 从机器人位置按角度发射射线，与已知几何求交得到测距值 |
| sim time | 使用 `/clock` 话题的仿真时钟，而非系统时钟 |
