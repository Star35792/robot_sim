---
summary: "话题/消息/频率/方向总表、桥接映射、数据契约、Action、RViz 显示、跨文件一致性清单"
read_when:
  - 修改话题、消息类型、坐标系或单位约定
  - 修改 ros_gz_bridge 映射或 RViz 配置
  - 排查接口不一致（如量程、坐标系、话题名不匹配）
---

# 04 ROS 接口规格

## 1. 话题总表

**【规格】** 方向以 ROS 侧为基准；`G→R` 表示 Gazebo → ROS，`R→G` 表示 ROS → Gazebo。

| 话题 | 类型 | 方向 | 频率 | 发布者 | 主要订阅者 |
| --- | --- | --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | R→G | 事件驱动 | `patrol.py`、键盘遥操作、Nav2 `collision_monitor` | `parameter_bridge` → `DiffDrive` |
| `/odom` | `nav_msgs/msg/Odometry` | G→R | 50 Hz | `DiffDrive`（经桥接） | `fake_lidar`、`patrol`、AMCL、Nav2 控制器/速度平滑 |
| `/tf` | `tf2_msgs/msg/TFMessage` | G→R | 50 Hz | `DiffDrive`（经桥接） + `slam_toolbox` / `amcl`（ROS 侧） | 全部需要 TF 的节点 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | ROS 内 | 静态 | `robot_state_publisher` | 全部需要 TF 的节点 |
| `/clock` | `rosgraph_msgs/msg/Clock` | G→R | 仿真步进 | Gazebo（经桥接） | 所有 `use_sim_time=true` 的节点 |
| `/scan` | `sensor_msgs/msg/LaserScan` | ROS 内 | 10 Hz | `fake_lidar.py` | `slam_toolbox`、`amcl`、局部/全局代价地图、`collision_monitor` |
| `/map` | `nav_msgs/msg/OccupancyGrid` | ROS 内 | 建图时 5 s 更新 | `slam_toolbox` 或 `map_server` | Nav2 全局代价地图、RViz |
| `/robot_description` | `std_msgs/msg/String` | ROS 内 | 启动时一次 | `robot_state_publisher` 参数 | `ros_gz_sim create` |
| `/patrol/done` | `std_msgs/msg/Bool` | ROS 内 | 完成时一次 | `patrol.py` | 调试/外部逻辑（当前无订阅者） |
| `/cmd_vel_smoothed` | `geometry_msgs/msg/Twist` | ROS 内 | 20 Hz | Nav2 `velocity_smoother` | `collision_monitor` |
| `/local_costmap/costmap_raw` | `nav_msgs/msg/OccupancyGrid` | ROS 内 | 2 Hz | 局部代价地图 | `collision_monitor` |
| `/local_costmap/published_footprint` | `geometry_msgs/msg/PolygonStamped` | ROS 内 | 2 Hz | 局部代价地图 | `collision_monitor` |
| `/collision_monitor_state` | `nav2_msgs/msg/CollisionMonitorState` | ROS 内 | 事件驱动 | `collision_monitor` | 调试/BT |

来源：`src/my_robot_bringup/launch/sim.launch.py`、`scripts/*.py`、`config/nav2_params.yaml`

## 2. 桥接映射

**【规格】** `parameter_bridge` 的参数采用 `[ = Gazebo→ROS`、`] = ROS→Gazebo` 的方向标记：

| 参数 | 含义 |
| --- | --- |
| `/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist` | ROS `Twist` → Gazebo `Twist` |
| `/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry` | Gazebo `Odometry` → ROS |
| `/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V` | Gazebo `Pose_V` → ROS `TFMessage` |
| `/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock` | Gazebo `Clock` → ROS |

**【风险】** 桥接未包含 `/tf_static`；如后续需要 Gazebo 侧的静态变换进入 ROS，须新增映射。

来源：`src/my_robot_bringup/launch/sim.launch.py`

## 3. 数据契约

### 3.1 LaserScan

**【规格】**

| 字段 | 约定值 |
| --- | --- |
| `header.frame_id` | `lidar_link` |
| `header.stamp` | `fake_lidar` 节点的仿真时钟当前时刻 |
| `angle_min` / `angle_max` | `-π` / `π` |
| `angle_increment` | `2π / 360 ≈ 0.01745 rad` |
| `range_min` / `range_max` | `0.15` / `12.0` m |
| `ranges` | 长度 360；`ranges[0]` 对应 `-π`，逆时针递增；无回波为 `range_max` |
| 射线原点坐标系 | Gazebo world（`/odom` 经 `spawn_x/spawn_y/spawn_yaw` 变换）；`frame_id` 仍为 `lidar_link`，由 TF 负责转换到 map/odom |
| 时间戳源 | `use_sim_time=true` |

### 3.2 Twist（速度指令）

**【规格】** 线速度沿机器人 `base_footprint` 的 +X 前向，角速度绕 +Z 逆时针为正。
实际有效上限由多级限制共同决定，从严到宽依次为：

| 环节 | 线速度上限 | 角速度上限 |
| --- | --- | --- |
| Nav2 `velocity_smoother` | 0.5 m/s（倒车 -0.5） | 2.0 rad/s |
| Nav2 MPPI 控制器 | 0.5 m/s（倒车 -0.35） | 1.9 rad/s |
| `patrol.py` 巡航 | 0.35 m/s | 0.6 rad/s |
| Gazebo `DiffDrive` 硬限 | 1.0 m/s | 2.0 rad/s |

### 3.3 坐标系与单位

**【规格】**

- 位置：米（m）；角度：弧度（rad）；时间：仿真时钟（秒）。
- TF 约定：`map → odom → base_footprint → base_link → 传感器/车轮`。
- Nav2 全局坐标 `map`，局部坐标 `odom`，基座 `base_footprint`。
- 四元数转 yaw 采用 `atan2(2(wz+xy), 1-2(y²+z²))`，两个节点实现一致。

来源：`src/my_robot_bringup/scripts/fake_lidar.py`、`scripts/patrol.py`、`config/nav2_params.yaml`

## 4. Action / Service

**【规格】** Nav2 默认行为树提供以下 Action（由 `nav2.launch.py` 拉起，非本项目自定义）：

| Action | 类型 | 触发方式 |
| --- | --- | --- |
| `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | RViz「2D Nav Goal」 |
| `navigate_through_poses` | `nav2_msgs/action/NavigateThroughPoses` | 程序调用 |

**【现状】** BT 使用默认 XML：`navigate_to_pose_w_replanning_and_recovery.xml` 与 `navigate_through_poses_w_replanning_and_recovery.xml`（配置中未覆盖）。

**【现状】** 地图保存通过命令行工具 `ros2 run nav2_map_server map_saver_cli -f <路径>` 完成，本项目未额外封装服务接口。

来源：`src/my_robot_bringup/config/nav2_params.yaml`、`launch/nav2.launch.py`

## 5. 接口一致性检查清单

**【规格】** 修改配置时须保持以下跨文件一致：

| 检查项 | 涉及文件 | 期望关系 |
| --- | --- | --- |
| 雷达测距范围 | `fake_lidar.py`、`slam_toolbox.yaml`、`nav2_params.yaml` | `range_max = 12.0`；SLAM `max_laser_range = 12.0` |
| 地图分辨率 | `slam_toolbox.yaml`、`maps/agv_map.yaml` | 均为 `0.05` m/像素 |
| 基座坐标系 | `urdf`、`slam_toolbox.yaml`、`nav2_params.yaml` | 统一 `base_footprint` |
| 里程计坐标系 | `urdf`、`model.sdf`、`slam_toolbox.yaml`、`nav2_params.yaml` | 统一 `odom` |
| 扫描话题 | `fake_lidar.py`、`slam_toolbox.yaml`、`nav2_params.yaml` | 统一 `/scan` |
| 速度指令话题 | `urdf`、`model.sdf`、`nav2_params.yaml`（collision monitor 输出） | 统一 `/cmd_vel` |

**【风险】** `nav2_params.yaml` 中 AMCL 的 `laser_max_range = 100.0` 大于 `/scan` 的 `range_max = 12.0`。AMCL 使用 likelihood_field 模型，通常不影响功能，但参数语义不一致，建议收敛到 12.0。

**【风险】** `loopback_simulator.scan_frame_id` 配置为 `base_scan`，与实际雷达坐标系 `lidar_link` 不一致。该节点不在默认启动链路中，属于潜在配置偏差。

来源：`src/my_robot_bringup/config/*.yaml`、`src/my_robot_bringup/scripts/fake_lidar.py`

## 6. RViz 可视化规格

**【规格】** `rviz/my_robot_view.rviz` 由 `localization.launch.py` 以 `-d` 方式加载（`rviz` 参数默认 `true`）；`sim.launch.py` 中的 RViz 不加载该配置。

| 项 | 值 |
| --- | --- |
| Fixed Frame | `map` |
| 工具 | `SetInitialPose`（`/initialpose`）、`PublishPoint`（`/clicked_point`）、`nav2_rviz_plugins/GoalTool` |

**【规格】** 显示项与订阅话题：

| 显示项 | 话题 |
| --- | --- |
| RobotModel | `/robot_description` |
| TF | 全部坐标系 |
| LaserScan | `/scan` |
| Map | `/map`、`/map_updates` |
| Amcl Particle Swarm | `/particle_cloud` |
| Global Planner 组 | `/global_costmap/costmap`、`/global_costmap/costmap_updates`、`/downsampled_costmap`、`/plan`、`/global_costmap/voxel_marked_cloud`、`/global_costmap/published_footprint` |
| Controller 组 | `/local_costmap/costmap`、`/local_costmap/costmap_updates`、`/local_plan`、`/marker`、`/local_costmap/published_footprint`、`/local_costmap/voxel_marked_cloud` |
| MarkerArray | `/waypoints` |
| Camera 组 | `/camera/image`、`/camera/points` |
| PointCloud2「Bumper Hit (未使用)」 | `/mobile_base/sensors/bumper_pointcloud` |

**【风险】** 存在三处无对应发布者的显示项：Camera 组（URDF 有 `camera_link` 但无图像数据源）、`/waypoints`（无发布者）、`/mobile_base/sensors/bumper_pointcloud`（配置中已标注「未使用」）。这些显示项在运行时会持续等待数据，属预期外冗余。

**【风险】** Fixed Frame 为 `map`，在仅启动 `sim.launch.py`（无 SLAM / 定位）时没有 `map` 坐标系，RViz 会报 TF 错误；此时应改用 `odom` 或启动建图/定位。

来源：`src/my_robot_bringup/rviz/my_robot_view.rviz`、`launch/localization.launch.py`、`launch/sim.launch.py`
