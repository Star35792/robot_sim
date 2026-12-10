---
summary: "构建与运行流程、验收判据、验证命令、已知问题与规避、变更影响指南"
read_when:
  - 构建、启动或排查运行故障
  - 需要验收判据或验证命令
  - 评估一次改动会波及哪些文件
---

# 06 构建、运行与验收规格

## 1. 前置条件

**【规格】**

- Ubuntu 24.04，已安装 ROS 2 Jazzy（含 `gz-sim 8`、`nav2_*`、`slam_toolbox`、`rviz2`、`xacro`、`ros_gz_sim`、`ros_gz_bridge`、`teleop_twist_keyboard`）。
- 工作区已 source ROS 环境：`source /opt/ros/jazzy/setup.bash`。
- 工作区路径：`~/robot_ws`（本文命令默认在该目录下执行）。

## 2. 构建规格

```bash
source /opt/ros/jazzy/setup.bash
cd ~/robot_ws
colcon build --symlink-install
source install/setup.bash
```

**【规格】**

- 构建系统：`colcon` + `ament_cmake`；两个包 `my_robot_description` 与 `my_robot_bringup` 均为 `ament_cmake` 类型。
- `my_robot_bringup` 安装 `launch/`、`config/`、`rviz/`、`maps/` 到 `share/${PROJECT_NAME}`，脚本 `fake_lidar.py`、`patrol.py` 安装为可执行程序。
- `my_robot_description` 安装 `urdf/`、`worlds/`、`models/` 到 `share/${PROJECT_NAME}`。
- **【约束】** 每次打开新终端需重新 `source install/setup.bash`。

来源：`src/*/CMakeLists.txt`、`README.md`

## 3. 运行流程

### 3.1 模式 A：建图 + 导航

```bash
# 终端 1
ros2 launch my_robot_bringup sim.launch.py
# 终端 2
ros2 launch my_robot_bringup slam.launch.py
# 终端 3（可选，自动覆盖场地）
ros2 run my_robot_bringup patrol.py
# 终端 4
ros2 launch my_robot_bringup nav2.launch.py
# 保存地图
ros2 run nav2_map_server map_saver_cli -f ~/robot_ws/src/my_robot_bringup/maps/agv_map
```

### 3.2 模式 B：定位 + 导航

```bash
ros2 launch my_robot_bringup sim.launch.py
ros2 launch my_robot_bringup localization.launch.py map:=$HOME/robot_ws/src/my_robot_bringup/maps/agv_map.yaml
ros2 launch my_robot_bringup nav2.launch.py
```

**【规格】** 需在 RViz 用「2D Pose Estimate」设置初始位姿，再用「2D Nav Goal」下发目标。

### 3.3 仿真启动参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `gui` | `true` | 为 `false`/`0`/`no` 时 Gazebo 以 `-s` 无头模式运行 |
| `rviz` | `false` | 是否启动 RViz2 |
| `teleop` | `false` | 是否启动键盘遥操作（通过 `xterm -e`） |
| `use_sim_time` | `true` | 使用仿真时钟 |

**【约束】** Gazebo 可执行文件查找顺序：`shutil.which('gz')`，回退到 `/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz`；启动参数强制 `--force-version 8`。

来源：`src/my_robot_bringup/launch/sim.launch.py`、`README.md`

## 4. 验收判据

| 编号 | 验收项 | 判据 |
| --- | --- | --- |
| AC-1 | 编译 | `colcon build --symlink-install` 成功，`install/setup.bash` 存在 |
| AC-2 | 节点启动 | `ros2 node list` 可见 `/gz_bridge`、`/robot_state_publisher`、`/spawn_my_robot`、`/fake_lidar` |
| AC-3 | 里程计 | `ros2 topic hz /odom` 约 50 Hz，`frame_id = odom` |
| AC-4 | 激光扫描 | `ros2 topic hz /scan` 约 10 Hz，`len(ranges) = 360`，范围 `[0.15, 12.0]` |
| AC-5 | TF 树 | `ros2 run tf2_tools view_frames` 得到 `map → odom → base_footprint → base_link → {lidar_link, camera_link, wheels, caster}`（建图/定位运行时含 `map → odom`） |
| AC-6 | 运动控制 | `/cmd_vel` 发出速度后机器人位姿按差速模型变化，撞墙前不穿透 |
| AC-7 | SLAM | 启动 `slam_toolbox` 后出现 `/map`，移动机器人后栅格地图逐步完整 |
| AC-8 | 地图保存 | `map_saver_cli` 生成 `.pgm` 与 `.yaml`，`resolution = 0.05` |
| AC-9 | AMCL | 加载地图并设置初始位姿后，粒子收敛，`map → odom` 稳定 |
| AC-10 | Nav2 导航 | RViz 下发「2D Nav Goal」后机器人到达目标（容差 0.25 m / 0.25 rad） |
| AC-11 | 巡航 | `patrol.py` 走完 9 个路点后发布 `/patrol/done = true` |

**【现状】** AC-2 中 `spawn_my_robot` 是短时间运行的节点，完成后可能不在节点列表中；应以机器人实体出现在 Gazebo 为准。

## 5. 验证命令速查

```bash
ros2 node list
ros2 topic list
ros2 topic hz /odom
ros2 topic hz /scan
ros2 topic echo /odom --once
ros2 topic echo /scan --once
ros2 run tf2_tools view_frames            # 生成 frames_*.pdf
ros2 lifecycle list /slam_toolbox
ros2 action list
```

来源：项目 `README.md` 与 `frames_*.gv` 调试产物

## 6. 已知问题与规避

| 编号 | 问题 | 规避 / 说明 |
| --- | --- | --- |
| KR-1 | 本机 OpenGL 上下文不可用，`gpu_lidar` 无法初始化 | 使用 `fake_lidar.py` 射线投射 `/scan` |
| KR-2 | 虚拟机/远程桌面 GLX 不稳定 | launch 已注入 Qt 软件渲染环境变量；必要时 `gui:=false` |
| KR-3 | DDS 节点发现异常 | 设置独立 `ROS_DOMAIN_ID` 隔离其他 ROS 进程 |
| KR-4 | SLAM 与 AMCL 同时运行会争抢 `map → odom` | 二者互斥，按模式矩阵选择 |
| KR-5 | `use_composition` 小写 `false` 导致官方 launch 的 `PythonExpression` 报 `NameError` | 传 `'False'`（首字母大写） |
| KR-6 | `/scan` 潜在双发布者（`gpu_lidar` 与 `fake_lidar`） | 当前 GPU 不可用故无冲突；恢复渲染后需二选一 |
| KR-7 | 障碍物几何在 SDF 与 `fake_lidar.py` 重复维护 | 修改世界时同步更新 `BOXES` / `CIRCLES` |
| KR-8 | README 称 `sim.launch.py` 默认启动 RViz 与遥操作，实际默认均为 `false` | 需要时显式传 `rviz:=true teleop:=true` |
| KR-9 | 地图保存路径在 README 与 `slam.launch.py` 中写法不同 | 统一保存到 `src/my_robot_bringup/maps/` |
| KR-10 | `patrol.py` 绕过 Nav2 安全链路 | 不要与 Nav2 导航同时运行 |

来源：见各条目对应文档章节

## 7. 变更影响指南

| 变更 | 必须同步的位置 |
| --- | --- |
| 修改车轮半径 / 轮距 | `urdf/my_robot.urdf.xacro`、`models/my_robot/model.sdf`、`DiffDrive` 插件参数（`URDF`/`SDF` 两处）、`base_footprint → base_link` 平移 |
| 修改场地或障碍物几何 | `worlds/sim_world.sdf` 与 `scripts/fake_lidar.py` 的 `BOXES` / `CIRCLES`；必要时重跑建图并更新 `maps/` |
| 修改地图分辨率 | `slam_toolbox.yaml`、`maps/agv_map.yaml`、`nav2_params.yaml` 中全局/局部代价地图 `resolution` |
| 修改传感器坐标系 | `fake_lidar.py` 的 `frame_id`、`nav2_params.yaml` 的 `scan_frame_id`、TF 树 |
| 修改速度上限 | URDF/SDF `DiffDrive` 硬限、MPPI、`velocity_smoother`、`patrol.py` 四层取交集 |
| 新增 launch 参数 | `README.md`、本文档 3.3 节参数表 |
