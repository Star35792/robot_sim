---
summary: "URDF/SDF 参数、连杆关节、场地与障碍物几何、fake_lidar 射线投射、巡航路点、地图参数"
read_when:
  - 修改机器人尺寸、轮系、质量、摩擦或 URDF/SDF 模型
  - 修改仿真世界、障碍物几何或 fake_lidar.py 的 BOXES/CIRCLES
  - 修改 patrol.py 路点或处理地图文件
---

# 03 机器人与仿真世界规格

## 1. 模型文件职责

**【规格】** 机器人有两份描述，用途不同、几何参数保持一致：

| 文件 | 用途 | 关键点 |
| --- | --- | --- |
| `urdf/my_robot.urdf.xacro` | 供 `robot_state_publisher` 生成 `/tf_static` 与 `/robot_description`；同时携带 Gazebo `DiffDrive` 插件与材质配置 | 参数化（xacro property），含 `camera_link` |
| `models/my_robot/model.sdf` | 供 `ros_gz_sim create` 在 Gazebo 中生成物理实体 | 原生 SDF，含 `gpu_lidar` 传感器定义；不含 `camera_link` |

**【现状】** 采用原生 SDF 的原因是 URDF→SDF 转换对 `<gazebo>` 标签内 sensor 的支持在 gz-sim 8 上有兼容问题。

**【风险】** `model.sdf` 定义了发布 `/scan` 的 `gpu_lidar` 传感器，而 `fake_lidar.py` 也发布 `/scan`，二者存在话题冲突。当前环境中 OpenGL 不可用使前者无法工作，因而实际由后者提供数据；若将来恢复 GPU 渲染，需显式禁用其中一个发布者。

来源：`src/my_robot_description/urdf/my_robot.urdf.xacro`、`models/my_robot/model.sdf`，`README.md`

## 2. 底盘参数

**【规格】** 所有长度单位为米，角度为弧度。

| 参数 | 值 | 来源 |
| --- | --- | --- |
| 车轮半径 `wheel_radius` | 0.08 | URDF / SDF |
| 车轮宽度 `wheel_width` | 0.05 | URDF / SDF |
| 轮距 `wheel_separation` | 0.34 | URDF / SDF / DiffDrive 插件 |
| 车身长 × 宽 × 高 | 0.42 × 0.30 × 0.14 | URDF / SDF |
| 车身质量 | 8.0 kg | URDF / SDF |
| 车身惯量（ixx / iyy / izz） | 0.0731 / 0.1307 / 0.1776 | URDF / SDF |
| 单轮质量 | 0.5 kg | URDF / SDF |
| 万向轮质量 / 球半径 | 0.1 kg / 0.03 | URDF / SDF |
| 雷达质量 | 0.2 kg | URDF / SDF |
| 相机质量 | 0.1 kg | URDF（仅 URDF） |

**【规格】** 运动与摩擦参数：

| 项 | 值 |
| --- | --- |
| 车轮关节 | `left_wheel_joint` / `right_wheel_joint`，continuous（URDF）/ revolute（SDF），轴 `0 1 0` |
| 关节阻尼 / 摩擦（URDF） | damping 0.1 / friction 0.1 |
| 驱动轮摩擦（URDF/SDF） | μ = μ₂ = 1.2 |
| 万向轮摩擦（URDF/SDF） | μ = μ₂ = 0.001（几乎无摩擦，避免拖拽车身） |
| 行驶速度上限 | 线速度 ±1.0 m/s；角速度 ±2.0 rad/s |
| 加速度上限 | 线加速度 ±2.0 m/s²；角加速度 ±4.0 rad/s² |
| 里程计发布频率 | 50 Hz |

来源：`src/my_robot_description/urdf/my_robot.urdf.xacro`、`models/my_robot/model.sdf`

## 3. 连杆与关节

**【规格】** TF 树与物理模型中的相对位姿（`xyz` / `rpy`）：

| 子坐标系 | 父坐标系 | 关节类型 | 平移 (x, y, z) | 备注 |
| --- | --- | --- | --- | --- |
| `base_link` | `base_footprint` | fixed | (0, 0, 0.08) | 抬升一个车轮半径 |
| `left_wheel` | `base_link` | continuous / revolute | (0, 0.17, 0) | SDF 中附 `roll = 1.5708` |
| `right_wheel` | `base_link` | continuous / revolute | (0, -0.17, 0) | 同上 |
| `caster` | `base_link` | fixed | (0.15, 0, -0.05) | 球底刚好贴地 |
| `lidar_link` | `base_link` | fixed | (0, 0, 0.10) | 2D 雷达 |
| `camera_link` | `base_link` | fixed | (0.225, 0, 0.04) | RGBD 相机，**仅 URDF** |

**【规格】** 机器人初始生成位姿：`(-2.0, -2.0, 0.05)`，航向角 `0.0`（`sim.launch.py` 中 `spawn_my_robot` 参数）。

来源：`src/my_robot_description/urdf/my_robot.urdf.xacro`、`models/my_robot/model.sdf`、`src/my_robot_bringup/launch/sim.launch.py`

## 4. 差速驱动（DiffDrive）接口

**【规格】** URDF 与 SDF 中的插件配置一致：

| 配置项 | 值 |
| --- | --- |
| 插件 | `gz-sim-diff-drive-system` / `gz::sim::systems::DiffDrive` |
| 左 / 右关节 | `left_wheel_joint` / `right_wheel_joint` |
| 控制输入话题 | `/cmd_vel`（全局话题，显式以 `/` 开头避免模型名前缀） |
| 里程计话题 | `/odom` |
| TF 话题 | `/tf` |
| 里程计坐标系 | `frame_id = odom`，`child_frame_id = base_footprint` |
| 频率 | 50 Hz |

## 5. 仿真世界几何

**【规格】** `sim_world.sdf` 定义 12 m × 12 m 围栏场地，地面为 30 m × 30 m × 0.1 m 静态盒体。

| 系统插件 | 作用 |
| --- | --- |
| `gz-sim-physics-system` | Bullet 物理 |
| `gz-sim-user-commands-system` | 用户命令（spawn / delete 等） |
| `gz-sim-scene-broadcaster-system` | 场景广播 |
| `gz-sim-sensors-system`（`ogre2`） | 传感器渲染 |

**【规格】** 物理参数：引擎 `bullet`，`max_step_size = 0.001 s`，`real_time_factor = 1.0`，`real_time_update_rate = 1000`。

### 5.1 障碍物清单

| 名称 | 中心 (x, y, z) | 尺寸 (x, y, z) / 半径 | 偏航角 | 类型 |
| --- | --- | --- | --- | --- |
| `wall_north` | (0, 6, 0.5) | 12.4 × 0.2 × 1.0 | 0 | 外墙 |
| `wall_south` | (0, -6, 0.5) | 12.4 × 0.2 × 1.0 | 0 | 外墙 |
| `wall_east` | (6, 0, 0.5) | 0.2 × 12.4 × 1.0 | 0 | 外墙 |
| `wall_west` | (-6, 0, 0.5) | 0.2 × 12.4 × 1.0 | 0 | 外墙 |
| `obstacle_center_wall` | (0, 1.5, 0.5) | 0.2 × 5.0 × 1.0 | 0 | 中央隔墙 |
| `obstacle_box_1` | (-3.0, -2.5, 0.4) | 1.0 × 1.0 × 0.8 | 0.3 | 方箱 |
| `obstacle_box_2` | (3.0, -2.0, 0.4) | 0.8 × 1.4 × 0.8 | -0.4 | 方箱 |
| `obstacle_pillar` | (3.2, 3.0, 0.5) | r = 0.35, h = 1.0 | 0 | 圆柱 |
| `obstacle_pillar_2` | (-3.5, 3.2, 0.5) | r = 0.3, h = 1.0 | 0 | 圆柱 |
| `obstacle_slanted` | (-1.5, -4.2, 0.5) | 3.0 × 0.2 × 1.0 | 0.785 | 斜向矮墙（狭窄通道） |

来源：`src/my_robot_description/worlds/sim_world.sdf`

## 6. 射线投射激光雷达规格

**【规格】** `fake_lidar.py` 的 `/scan` 输出契约：

| 项 | 值 |
| --- | --- |
| 发布频率 | 10 Hz（`create_timer(0.1)`） |
| 射线数 `NUM_RAYS` | 360（角分辨率 1°） |
| 角度范围 | `angle_min = -π`，`angle_max = π`，`angle_increment = 2π/360` |
| 距离范围 | `range_min = 0.15 m`，`range_max = 12.0 m`（超出范围做 clamp） |
| `frame_id` | `lidar_link` |
| 姿态来源 | 订阅 `/odom`，通过 `spawn_x/spawn_y/spawn_yaw` 参数做 odom→world 刚体变换，再取 world 位置 (x, y) 与 yaw |
| 求交算法 | 旋转矩形用 slab 法（旋转到局部系后取最近正距离）；圆用二次方程求根；取所有障碍物的最小值 |
| 几何数据 | 8 个旋转矩形（4 面墙 + 中央隔墙 + 2 个方箱 + 斜墙）+ 2 个圆（立柱），与 SDF 障碍物一一对应 |

**【规格】** 障碍物几何常量表（`BOXES` 为 `(cx, cy, half_x, half_y, yaw)`，`CIRCLES` 为 `(cx, cy, radius)`）：

| 对应 SDF 模型 | `fake_lidar.py` 常量 |
| --- | --- |
| 北/南/东/西外墙 | `(0, 6, 6.2, 0.1, 0)` / `(0, -6, 6.2, 0.1, 0)` / `(6, 0, 0.1, 6.2, 0)` / `(-6, 0, 0.1, 6.2, 0)` |
| 中央隔墙 | `(0, 1.5, 0.1, 2.5, 0)` |
| 方箱 1 / 方箱 2 | `(-3.0, -2.5, 0.5, 0.5, 0.3)` / `(3.0, -2.0, 0.4, 0.7, -0.4)` |
| 斜墙 | `(-1.5, -4.2, 1.5, 0.1, 0.785)` |
| 立柱 1 / 立柱 2 | `(3.2, 3.0, 0.35)` / `(-3.5, 3.2, 0.3)` |

**【风险】** 障碍物几何在 `sim_world.sdf` 与 `fake_lidar.py` 中手工维护两份；修改世界时必须同步更新脚本常量，否则 `/scan` 与物理世界不一致，导致建图与导航失真。

**【规格】** Gazebo DiffDrive 的 `/odom` 原点位于机器人 spawn 点，而 `BOXES` / `CIRCLES` 使用 Gazebo world 坐标。`fake_lidar.py` 与 `patrol.py` 均通过 `spawn_x/spawn_y/spawn_yaw`（默认 `-2.0/-2.0/0.0`）执行 odom→world 变换；`sim.launch.py` 将同一组 spawn 参数传给 Gazebo 实体与 fake_lidar。修改 spawn 位姿时必须使用 launch 参数，不要分别硬编码。

**【现状】** 2026-12-10 修复前 `fake_lidar.py` 直接把 `/odom` 位置当作 world 坐标，导致射线从 world `(0,0)`（中央隔墙内）发出，scan 最小回波被钳制到 0.15 m，Nav2 代价地图把机器人所在格标为 99 而无法规划。修复后最小回波约 0.603 m，Nav2 到达目标误差 0.074 m。

**【风险】** 射线原点使用 `base_footprint` 的 (x, y) 而 `frame_id` 标为 `lidar_link`。由于二者仅有 z 向偏移（0.08 + 0.10 = 0.18 m），在 2D 建图中可接受；但若雷达安装出现水平偏移，需改为使用雷达真实位姿。

来源：`src/my_robot_bringup/scripts/fake_lidar.py`、`scripts/patrol.py`、`launch/sim.launch.py`

## 7. 巡航节点规格

**【规格】** `patrol.py` 以 10 Hz 运行，按预设路点行驶，使用简单 P 控制器（无避障）：

| 项 | 值 |
| --- | --- |
| 路点坐标系 | Gazebo world 坐标；`/odom` 反馈先经 spawn 参数变换到 world |
| 路点数量 | 9 |
| 路点序列 | `(-4,-4) → (-4,4) → (-2,4.5) → (2,4.5) → (4,4) → (4,-4) → (2,-4.5) → (-2,-4.5) → (-2,-2)` |
| 到达判定 | 与目标距离 < 0.35 m |
| 转向判定 | 航向误差 > 0.4 rad 时原地转向，角速度 `clamp(1.2×误差, ±0.6)` |
| 前进控制 | 线速度 `clamp(0.6×距离, 0.05, 0.35)`，角速度 `clamp(1.0×误差, ±0.4)` |
| 完成信号 | 全部路点到达后发布 `/patrol/done`（`std_msgs/Bool`，`data=true`）并停止 |

**【风险】** `patrol.py` 直接向 `/cmd_vel` 发布速度，绕过 Nav2 的 velocity_smoother 与 collision_monitor 链路；不应与 Nav2 导航同时运行。

来源：`src/my_robot_bringup/scripts/patrol.py`

## 8. 已保存地图规格

**【规格】** `src/my_robot_bringup/maps/agv_map.{yaml,pgm}`：

| 项 | 值 |
| --- | --- |
| 图像 | `agv_map.pgm`（239×241 像素） |
| 模式 | `trinary` |
| 分辨率 | 0.050 m/像素 |
| 原点 | `[-3.943, -4.051, 0]`（SLAM 以机器人起点为 map 原点） |
| `negate` | 0 |
| 占据阈值 | 0.65 |
| 空闲阈值 | 0.196 |

**【现状】** 仓库根目录的 `agv_map.pgm/yaml` 为旧副本，已被 `.gitignore` 排除；正式地图位于 `src/my_robot_bringup/maps/`。

来源：`src/my_robot_bringup/maps/agv_map.yaml`、`.gitignore`
