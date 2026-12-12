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
ros2 launch my_robot_bringup sim.launch.py gui:=false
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
ros2 launch my_robot_bringup sim.launch.py gui:=false
ros2 launch my_robot_bringup localization.launch.py map:=$HOME/robot_ws/src/my_robot_bringup/maps/agv_map.yaml
ros2 launch my_robot_bringup nav2.launch.py
```

**【规格】** 需在 RViz 用「2D Pose Estimate」设置初始位姿，再用「2D Nav Goal」下发目标。

### 3.3 仿真启动参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `gui` | `true` | 默认显示 Gazebo GUI；传 `false`/`0`/`no` 以 `-s` 无头运行。本机无可用 OpenGL，必须显式传 `gui:=false`（见 KR-14） |
| `rviz` | `false` | 是否启动 RViz2 |
| `teleop` | `false` | 是否启动键盘遥操作（通过 `xterm -e`） |
| `use_sim_time` | `true` | 使用仿真时钟 |
| `spawn_x` / `spawn_y` | `-2.0` / `-2.0` | 机器人 spawn 世界坐标；同时传给 fake_lidar 做 odom→world 变换 |
| `spawn_z` | `0.05` | 机器人 spawn 世界坐标 Z |
| `spawn_yaw` | `0.0` | 机器人 spawn 世界航向角（弧度）；同时传给 fake_lidar |

**【约束】** Gazebo 可执行文件查找顺序：`shutil.which('gz')`，回退到 `/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz`；启动参数强制 `--force-version 8`。launch 只设置 `GZ_SIM_SYSTEM_PLUGIN_PATH` / `GZ_SIM_RESOURCE_PATH`，**不再强制注入任何 Qt/GL 环境变量**：`QT_QUICK_BACKEND=software` 会让 MinimalScene 段错误（KR-14），`QT_XCB_GL_INTEGRATION=none` 与 `LIBGL_ALWAYS_SOFTWARE=1` 会屏蔽真实 GPU；需要软件渲染时请在启动终端自行 `export`（子进程继承父环境）。`gui` 默认值保持 `true`（有 GL 的机器可直接显示 GUI），本机因无可用 OpenGL 必须显式传 `gui:=false`；2026-12-10 仅移除变量注入，未改默认值。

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

**【现状】2026-12-10 端到端实测（无头模式 `gui:=false`，独立 ROS_DOMAIN_ID；Python 节点与 launch 同 domain 且 `use_sim_time=true`）：**

| 验收项 | 结果 | 实测数据 |
| --- | --- | --- |
| AC-1 编译 | 通过 | `colcon build --symlink-install` 成功 |
| AC-2 节点启动 | 通过 | `/gz_bridge`、`robot_state_publisher`、`fake_lidar`、`gz sim` 均启动；`ros2 node list` 因 DDS 发现延迟仅显示部分节点，以话题/日志为准 |
| AC-3 里程计 | 通过 | `/odom` 平均 49.9 Hz，frame `odom` |
| AC-4 激光扫描 | 通过 | `/scan` 平均 9.99 Hz，360 射线，`frame_id=lidar_link`，量程 [0.15, 12.0] |
| AC-5 TF 树 | 通过 | `odom→base_footprint→base_link→{lidar_link,camera_link,caster}`；AMCL 运行时含 `map→odom` |
| AC-6 运动控制 | 通过 | `/cmd_vel` 发 0.2 m/s 3 秒，x 位移 0.556 m，符合差速模型 |
| AC-7 SLAM | 通过 | 修复坐标后重建 `/map`，最终 239×241 @ 0.05 m |
| AC-8 地图保存 | 通过 | `map_saver_cli` 生成 `.pgm`+`.yaml`，resolution 0.05，已替换正式地图 |
| AC-9 AMCL | 通过 | 加载新地图 + `/initialpose (0,0)` 后 `map→odom` 稳定 |
| AC-10 Nav2 导航 | **通过（修复后）** | 机器人 20 s 到达 map 目标 `(0,4)`，最小误差 0.074 m，`bt_navigator: Goal succeeded` |
| AC-11 巡航 | 通过 | 修复坐标后 `patrol.py` 走完 9 路点，`/patrol/done=true`，用时约 115 s |

**【约束】** 实测中 `/map` 流式更新时中间帧尺寸可能为 `(6,100)` 等小值，最终保存地图为完整 239×241，判定建图完整应以 `map_saver_cli` 产物为准。SLAM map 原点在机器人起点，AMCL 初始位姿应使用 map 坐标（默认 spawn 下为 `(0,0)`），不要直接填 world 坐标 `(-2,-2)`。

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
| KR-2 | 虚拟机/远程桌面 GLX 不稳定 | launch 不再强制注入 Qt/GL 变量，需要软件渲染时在终端自行 `export`；**软件渲染救不了 Gazebo GUI**（见 KR-14），本机运行需显式 `gui:=false` |
| KR-3 | DDS 节点发现异常 | 设置独立 `ROS_DOMAIN_ID` 隔离其他 ROS 进程 |
| KR-4 | SLAM 与 AMCL 同时运行会争抢 `map → odom` | 二者互斥，按模式矩阵选择 |
| KR-5 | `use_composition` 小写 `false` 导致官方 launch 的 `PythonExpression` 报 `NameError` | 传 `'False'`（首字母大写） |
| KR-6 | `/scan` 潜在双发布者（`gpu_lidar` 与 `fake_lidar`） | 当前 GPU 不可用故无冲突；恢复渲染后需二选一 |
| KR-7 | 障碍物几何在 SDF 与 `fake_lidar.py` 重复维护 | 修改世界时同步更新 `BOXES` / `CIRCLES` |
| KR-8 | README 称 `sim.launch.py` 默认启动 RViz 与遥操作，实际默认均为 `false` | 需要时显式传 `rviz:=true teleop:=true` |
| KR-9 | 地图保存路径在 README 与 `slam.launch.py` 中写法不同 | 统一保存到 `src/my_robot_bringup/maps/` |
| KR-10 | `patrol.py` 绕过 Nav2 安全链路 | 不要与 Nav2 导航同时运行 |
| KR-11 | WorkBuddy/IDE 自带 Python（如 3.13）在 PATH 中优先于系统 Python，导致 `fake_lidar.py` / `patrol.py` 的 `#!/usr/bin/env python3` 解析到错误解释器，报 `No module named 'yaml'` / `numpy`，`/scan` 无发布者 | 用 uv 建 Python 3.12 venv（`--system-site-packages` 无法继承 Ubuntu `/usr/lib/python3/dist-packages`，需 `uv pip install pyyaml numpy`），启动前把 `.venv/bin` 置于 PATH 最前；ROS 节点 `rclpy` 只存在于 `/opt/ros/jazzy/lib/python3.12/site-packages` |
| KR-12 | Nav2 导航曾失败：planner 报 `Failed to create plan with tolerance 0.5` | 【已修复 2026-12-10】根因是 `fake_lidar.py` 把 `/odom` 位置直接当 world 坐标，射线从 world `(0,0)`（中央隔墙内）发出，costmap 将机器人所在格标为 99。已为 fake_lidar/patrol 增加 odom→world 变换、参数化 spawn 位姿并重建地图；修复后机器人格 cost=40，导航 20 s 到达、误差 0.074 m。另：早期测试脚本 domain/时钟不一致会造成 `Invalid frame ID "map"` 假象，验收时须保证 Python 节点与 launch 同 domain 且 `use_sim_time=true` |
| KR-13 | AMCL 设置初始位姿时偶发 `Failed to transform initial pose in time (extrapolation into the future)` 警告（约 19ms） | 【无害】随后 `Setting pose` 成功且 `map→odom` TF 稳定，不影响定位 |
| KR-14 | `gui:=true` 时 Gazebo GUI 必崩：栈底 `libMinimalScene.so` → `QOpenGLContext::doneCurrent()` 段错误，launch 随即因 `on_exit=Shutdown` 关闭整个系统 | **根因分两层**：① 段错误的直接触发者是 launch 注入的 `QT_QUICK_BACKEND=software` —— 该后端不创建 `QOpenGLContext`，而 `RenderWindowItem::updatePaintNode` 调用 `doneCurrent()` → 空指针；**已从 launch 移除全部 Qt/GL 变量注入**，有 GPU 驱动的机器不再被误伤。② 更底层是当前环境无 `/dev/dri`、`/dev/nvidia*`，X11 虽有 GLX/NV-GLX 扩展但无法创建有效 GL 上下文。2026-12-10 在 `DISPLAY=:1` 五组实测均失败：软件 Qt Quick 后端 → 段错误；仅 `LIBGL_ALWAYS_SOFTWARE=1`、不注入任何变量、软件 GLX+llvmpipe → 均 `Failed to create OpenGL context` / `handleContextCreationFailure` → abort；EGL surfaceless → xcb EGL 插件崩溃。与 KR-1（`gpu_lidar` 不可用）同源，纯软件渲染救不了 GUI。**规避**：本机显式 `gui:=false` 无头运行（launch 默认值仍为 `true`，有 GL 的机器可直接显示）；要在本机显示 GUI 需宿主透传 GPU/DRI 并装好驱动。RViz2 同样依赖 GL，本机可用地图 PNG 等离线 2D 产物查看 |
| KR-15 | launch 关停时 `fake_lidar.py` / `patrol.py` 报 `RCLError: failed to shutdown: rcl_shutdown already called`，进程 exit code 1 | 【已修复 2026-12-10】rclpy 的 SIGINT 处理器会先关闭默认 context 并抛出 `KeyboardInterrupt`，`finally` 里再次 `rclpy.shutdown()` 即报错。两个脚本的清理块改为 `if rclpy.ok():` 后再 shutdown，并整体用 `except (KeyboardInterrupt, RuntimeError)` 兜底（`RCLError` 继承 `RuntimeError`；实测连按 Ctrl+C 的二次 SIGINT 还会打断 `destroy_node()` 让进程以 exit -2 结束，同样被兜住）。该报错只是关停噪音，不是 Gazebo 崩溃的原因 |

来源：见各条目对应文档章节；KR-11/12/13 来自 2026-12-10 端到端实测；KR-14/15 来自 2026-12-10 GUI 崩溃日志复现与 rclpy 关停流程实测

## 7. 变更影响指南

| 变更 | 必须同步的位置 |
| --- | --- |
| 修改车轮半径 / 轮距 | `urdf/my_robot.urdf.xacro`、`models/my_robot/model.sdf`、`DiffDrive` 插件参数（`URDF`/`SDF` 两处）、`base_footprint → base_link` 平移 |
| 修改场地或障碍物几何 | `worlds/sim_world.sdf` 与 `scripts/fake_lidar.py` 的 `BOXES` / `CIRCLES`；必要时重跑建图并更新 `maps/` |
| 修改地图分辨率 | `slam_toolbox.yaml`、`maps/agv_map.yaml`、`nav2_params.yaml` 中全局/局部代价地图 `resolution` |
| 修改传感器坐标系 | `fake_lidar.py` 的 `frame_id`、`nav2_params.yaml` 的 `scan_frame_id`、TF 树 |
| 修改速度上限 | URDF/SDF `DiffDrive` 硬限、MPPI、`velocity_smoother`、`patrol.py` 四层取交集 |
| 新增 launch 参数 | `README.md`、本文档 3.3 节参数表 |
