---
summary: "分层架构、节点职责与数据流、TF 树、启动单元与时序、生命周期"
read_when:
  - 需要了解节点之间如何通过话题/TF 交互
  - 需要确认 TF 树结构或某变换由谁发布
  - 需要确认启动顺序与互斥关系
---

# 02 系统架构规格

## 1. 分层结构

**【规格】** 系统按职责分为六层，层间仅通过 ROS 2 话题 / TF / Action 交互。

| 层 | 组成 | 输入 | 输出 |
| --- | --- | --- | --- |
| L1 仿真层 | `gz sim`、物理引擎（Bullet，1 ms 步长） | `/cmd_vel`（经桥接） | 物理状态、`/clock` |
| L2 机器人层 | `robot_state_publisher`、`spawn_my_robot`、SDF/URDF 模型、`DiffDrive` 插件 | URDF/Xacro、SDF | `/odom`、`/tf`、`/tf_static` |
| L3 感知层 | `fake_lidar.py` | `/odom`、`sim_world.sdf` 几何常量 | `/scan`（10 Hz） |
| L4 建图/定位层 | `slam_toolbox`（模式 A）或 `map_server` + `amcl`（模式 B） | `/scan`、`/tf`、地图 | `map → odom` TF、`/map` |
| L5 导航层 | Nav2：controller / planner / costmap / BT navigator / smoother / collision monitor | `/map`、`/scan`、`/tf`、`/odom` | `/cmd_vel`、导航 Action 结果 |
| L6 交互层 | RViz2、键盘遥操作、`patrol.py` | 用户指令 / 预设路点 | `/cmd_vel`、 RViz 目标位姿 |

来源：`src/my_robot_bringup/launch/*.py`、`src/my_robot_bringup/config/*.yaml`

## 2. 节点与数据流

```mermaid
flowchart LR
  subgraph G[Gazebo Sim]
    DD[DiffDrive 插件]
    PHY[物理世界 / sim_world.sdf]
  end
  BR[ros_gz_bridge] -->|/cmd_vel| DD
  DD -->|/odom, /tf, /clock| BR
  BR --> ODOM[/odom/]
  BR --> TF[/tf/]
  BR --> CLK[/clock/]
  ODOM --> FL[fake_lidar.py]
  FL -->|/scan 10Hz| SCAN[/scan/]
  RSP[robot_state_publisher] -->|/tf_static| TFSTATIC[/tf_static/]
  SLAM[slam_toolbox] -->|map → odom| TF
  MAPSV[map_server] -->|/map| NAV
  AMCL[amcl] -->|map → odom| TF
  SCAN --> SLAM
  SCAN --> AMCL
  SCAN --> NAV[Nav2 costmaps]
  SLAM -->|/map| NAV
  NAV -->|/cmd_vel_smoothed → /cmd_vel| BR
  PATROL[patrol.py] -->|/cmd_vel| BR
  TELEOP[teleop_twist_keyboard] -->|/cmd_vel| BR
  RVIZ[RViz2] -->|2D Goal / Pose Estimate| NAV
```

**【规格】** 关键数据路径：

1. **控制下行**：Nav2 / `patrol.py` / 遥操作 → `/cmd_vel` → `parameter_bridge` → Gazebo `DiffDrive` → 车轮关节。
2. **里程计上行**：`DiffDrive` → Gazebo `/odom` + `/tf` → `parameter_bridge` → ROS `/odom`、`/tf`。
3. **激光上行**：`/odom` → `fake_lidar.py` 射线投射 → `/scan` → SLAM / AMCL / Nav2 代价地图。
4. **地图上行**：SLAM 或 `map_server` → `/map` + `map → odom` TF → Nav2 全局代价地图。

来源：`src/my_robot_bringup/launch/sim.launch.py`、`src/my_robot_bringup/scripts/fake_lidar.py`

## 3. 坐标系（TF）规格

```mermaid
graph TD
  MAP[map] -->|slam_toolbox 或 amcl| ODOM[odom]
  ODOM -->|DiffDrive 插件, 经 /tf 桥接| FP[base_footprint]
  FP -->|固定: z=0.08| BL[base_link]
  BL -->|固定: z=0.10| LIDAR[lidar_link]
  BL -->|固定: x=0.225, z=0.04| CAM[camera_link]
  BL -->|continuous, y=±0.17| WHEELS[left/right_wheel]
  BL -->|固定: x=0.15, z=-0.05| CASTER[caster]
```

**【规格】** TF 约定：

| 变换 | 发布者 | 性质 | 说明 |
| --- | --- | --- | --- |
| `map → odom` | `slam_toolbox` **或** `amcl` | 动态 | 两种模式互斥 |
| `odom → base_footprint` | Gazebo `DiffDrive`（经 `/tf` 桥接） | 动态，50 Hz | 里程计累计位姿 |
| `base_footprint → base_link` | `robot_state_publisher` | 静态，`z = 0.08 m` | 车轮半径高度 |
| `base_link → lidar_link / camera_link / wheels / caster` | `robot_state_publisher` | 静态 | 见文档 03 |

**【风险】** `sim.launch.py` 的桥接参数未包含 `/tf_static`；静态变换由 `robot_state_publisher` 在 ROS 侧直接发布，`Gazebo → ROS` 的 `/tf` 桥接仅承载 `odom → base_footprint`。

来源：`src/my_robot_description/urdf/my_robot.urdf.xacro`、`src/my_robot_bringup/launch/sim.launch.py`

## 4. 启动单元与时序

**【规格】** 四种 launch 文件职责单一，通过多终端组合使用：

| 启动文件 | 内容 | 前置条件 | 关键参数 |
| --- | --- | --- | --- |
| `sim.launch.py` | Gazebo + `robot_state_publisher` + spawn + `fake_lidar` + 桥接 + 可选 RViz/遥操作 | 已 source 工作区 | `gui`(true，本机需传 false)、`rviz`(false)、`teleop`(false)、`use_sim_time`(true) |
| `slam.launch.py` | 引入 `slam_toolbox/online_async_launch.py` | 已启动 `sim.launch.py` | `slam_params_file`、`use_sim_time=true`、`autostart=true` |
| `localization.launch.py` | `map_server` + AMCL | 已启动 `sim.launch.py`、`slam.launch.py` 已停止 | `map`（默认 `~/my_map.yaml`）、`rviz`、`use_sim_time`、`use_composition` |
| `nav2.launch.py` | 引入 `nav2_bringup/navigation_launch.py` | 已启动建图或定位 | `params_file`、`use_sim_time=true`、`autostart=true`、`use_composition=False` |

**【规格】** 标准使用顺序：

```
终端 1: ros2 launch my_robot_bringup sim.launch.py gui:=false  # 本机无 OpenGL；有 GL 的机器可省略
终端 2: ros2 launch my_robot_bringup slam.launch.py        # 建图模式
       或 ros2 launch my_robot_bringup localization.launch.py map:=<地图 yaml>  # 定位模式
终端 3: ros2 run my_robot_bringup patrol.py                # 建图时可选
终端 4: ros2 launch my_robot_bringup nav2.launch.py        # 导航阶段
```

**【风险】** `README.md` 中「`sim.launch.py` 发布 `/scan`、`/odom`、`/tf`、`/tf_static`，并启动 RViz2 与键盘遥操作」的描述与 launch 默认值不一致：`rviz`、`teleop` 默认均为 `false`，需显式置 `true` 才会启动。

**【风险】** `localization.launch.py` 与 `nav2.launch.py` 向官方 launch 传入 `use_composition: 'False'`（首字母大写）。这是为了规避官方文件内部 `PythonExpression(['not ', use_composition])` 对小写 `false` 的解析问题，修改时不要改成小写。

来源：`src/my_robot_bringup/launch/*.py`、`README.md`

## 5. 生命周期与时钟

**【规格】**

- `slam_toolbox` 与 Nav2 均为 lifecycle 节点，通过官方 launch 的 `autostart=true` 完成 configure/activate；直接 `ros2 run` 不会加载参数或订阅话题。
- **【约束】** 所有节点使用仿真时钟（`use_sim_time=true`），否则 TF 时间戳与 `/clock` 不一致。
- Gazebo 进程退出会通过 `on_exit=[Shutdown()]` 关闭整个 launch。

来源：`src/my_robot_bringup/launch/sim.launch.py`、`slam.launch.py`、`nav2.launch.py`
