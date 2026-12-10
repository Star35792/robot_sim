---
summary: "SLAM Toolbox、AMCL、Nav2 参数规格，三种模式矩阵，四层速度限制一致性"
read_when:
  - 修改 slam_toolbox.yaml / nav2_params.yaml 参数
  - 选择或排查建图/定位/导航模式
  - 调整速度、加速度、代价地图或控制器行为
---

# 05 导航与建图规格

## 1. 模式矩阵

**【规格】** 系统支持三种工作模式，建图与定位不可并存：

| 模式 | 启动组合 | `map → odom` 来源 | 用途 |
| --- | --- | --- | --- |
| A. 建图 + 导航 | `sim` → `slam` → `nav2` | `slam_toolbox` | 未知环境探索、现场建图 |
| B. 定位 + 导航 | `sim` → `localization` → `nav2` | `amcl` | 使用已有地图的重复运行 |
| C. 建图巡航 | `sim` → `slam` → `patrol.py` | `slam_toolbox` | 自动覆盖场地生成地图 |

来源：`src/my_robot_bringup/launch/*.py`、`README.md`

## 2. SLAM 建图规格

**【规格】** `slam.launch.py` 引入 `slam_toolbox/launch/online_async_launch.py`，模式为在线异步（`mode: mapping`），通过官方 lifecycle launch 完成 configure/activate。

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `solver_plugin` | `solver_plugins::CeresSolver` | 图优化后端 |
| `ceres_linear_solver` | `SPARSE_NORMAL_CHOLESKY` | 线性求解器 |
| `ceres_preconditioner` | `SCHUR_JACOBI` | 预条件 |
| `ceres_trust_strategy` | `LEVENBERG_MARQUARDT` | 信赖域策略 |
| `odom_frame` / `map_frame` / `base_frame` | `odom` / `map` / `base_footprint` | TF 约定 |
| `scan_topic` | `/scan` | 来自 `fake_lidar.py` |
| `resolution` | 0.05 m/像素 | 与已保存地图一致 |
| `max_laser_range` | 12.0 m | 与 `/scan` range_max 一致 |
| `min_laser_range` | 0.0 m | 栅格化用 |
| `map_update_interval` | 5.0 s | `/map` 更新周期 |
| `transform_publish_period` | 0.02 s | `map → odom` 发布周期 |
| `throttle_scans` | 1 | 不抽帧 |
| `use_scan_matching` / `use_scan_barycenter` | true / true | 扫描匹配 |
| `do_loop_closing` | true | 闭环检测 |
| `minimum_travel_distance` / `minimum_travel_heading` | 0.5 m / 0.5 rad | 建图关键帧阈值 |
| `use_map_saver` | true | 允许地图保存 |

**【规格】** 地图保存命令：

```bash
ros2 run nav2_map_server map_saver_cli -f <输出前缀>
```

**【风险】** 文档中路径写法不一致：`README.md` 使用 `~/robot_ws/src/my_robot_bringup/maps/agv_map`，而 `slam.launch.py` 文档字符串使用 `~/agv_map`。两者均可工作，但正式地图应落在 `src/my_robot_bringup/maps/`，以便 colcon 安装到 `share/my_robot_bringup/maps/`。

来源：`src/my_robot_bringup/config/slam_toolbox.yaml`、`launch/slam.launch.py`、`README.md`

## 3. 定位（AMCL）规格

**【规格】** `localization.launch.py` 组合 `map_server` 与 AMCL，因二者都是 lifecycle 节点，采用官方 launch 引入方式。

| 参数 | 值 |
| --- | --- |
| `base_frame_id` / `odom_frame_id` / `global_frame_id` | `base_footprint` / `odom` / `map` |
| `robot_model_type` | `nav2_amcl::DifferentialMotionModel` |
| `laser_model_type` | `likelihood_field` |
| `scan_topic` | `scan` |
| `laser_min_range` / `laser_max_range` | -1.0 / 100.0 |
| `max_beams` | 60 |
| 粒子数 | `min_particles = 500`，`max_particles = 2000` |
| 运动噪声 α1–α5 | 均为 0.2 |
| 更新阈值 | `update_min_d = 0.25 m`，`update_min_a = 0.2 rad` |
| `tf_broadcast` | true |
| `transform_tolerance` | 1.0 s |

**【规格】** 使用前必须通过 RViz「2D Pose Estimate」给定初始位姿。

**【风险】** `laser_max_range = 100.0` 与实际 `/scan` 的 12.0 m 不一致（见文档 04）。

来源：`src/my_robot_bringup/launch/localization.launch.py`、`config/nav2_params.yaml`

## 4. Nav2 导航规格

### 4.1 规划器与控制器

| 组件 | 插件 | 关键参数 |
| --- | --- | --- |
| 全局规划 | `nav2_navfn_planner::NavfnPlanner` | `tolerance = 0.5`，`use_astar = false`，`allow_unknown = true` |
| 路径平滑 | `nav2_smoother::SimpleSmoother` | `tolerance = 1e-10`，`max_its = 1000`，`do_refinement = true` |
| 局部控制 | `nav2_mppi_controller::MPPIController` | `time_steps = 56`，`model_dt = 0.05 s`，`batch_size = 2000`，`motion_model = DiffDrive` |
| 控制器频率 | — | 20 Hz |
| 目标检查 | `nav2_controller::SimpleGoalChecker` | `xy_goal_tolerance = 0.25 m`，`yaw_goal_tolerance = 0.25 rad`，`stateful = true` |
| 进度检查 | `nav2_controller::SimpleProgressChecker` | `required_movement_radius = 0.5 m`，`movement_time_allowance = 10 s` |

**【规格】** MPPI 速度/加速度上限：`vx_max = 0.5`、`vx_min = -0.35`、`wz_max = 1.9`、`ax_max/min = ±3.0`、`az_max = 3.5`。Critics 启用：`ConstraintCritic`、`CostCritic`、`GoalCritic`、`GoalAngleCritic`、`PathAlignCritic`、`PathFollowCritic`、`PathAngleCritic`、`PreferForwardCritic`。

### 4.2 代价地图

| 项 | 全局 | 局部 |
| --- | --- | --- |
| `global_frame` | `map` | `odom` |
| `robot_base_frame` | `base_footprint` | `base_footprint` |
| 滚动窗口 | 否 | 是，3 m × 3 m |
| 分辨率 | 0.05 m | 0.05 m |
| `robot_radius` | 0.30 m | 0.30 m |
| 插件 | `static_layer`、`obstacle_layer`、`inflation_layer` | `voxel_layer`、`inflation_layer` |
| 更新 / 发布频率 | 1.0 / 1.0 Hz | 5.0 / 2.0 Hz |
| 膨胀半径 / 系数 | 0.7 m / 3.0 | 0.70 m / 3.0 |
| 激光观测 | `/scan`，`raytrace_max_range = 3.0`，`obstacle_max_range = 2.5`，clearing + marking | 同左 |

**【规格】** 全局代价地图 `track_unknown_space = true`，静态层使用 `map_subscribe_transient_local = true`。

### 4.3 速度平滑与碰撞监控

| 组件 | 关键参数 |
| --- | --- |
| `velocity_smoother` | 20 Hz，`feedback = OPEN_LOOP`，`max_velocity = [0.5, 0.0, 2.0]`，`max_accel = [2.5, 0.0, 3.2]`，输入 `odom` |
| `collision_monitor` | 输入 `cmd_vel_smoothed` → 输出 `cmd_vel`；区域 `FootprintApproach`（polygon / approach），`time_before_collision = 1.2 s`，`min_points = 6`；观测源 `scan` |

**【规格】** 链路为：`BT Navigator → Controller → velocity_smoother → collision_monitor → /cmd_vel → DiffDrive`。

### 4.4 行为与任务

| 组件 | 配置 |
| --- | --- |
| `bt_navigator` | `navigators = [navigate_to_pose, navigate_through_poses]`，默认恢复行为 BT |
| `behavior_server` | `spin`、`backup`、`drive_on_heading`、`assisted_teleop`、`wait` |
| `waypoint_follower` | `wait_at_waypoint`，停靠 200 ms |
| `map_saver` | `save_map_timeout = 5 s`，`free_thresh_default = 0.25`，`occupied_thresh_default = 0.65` |

### 4.5 配置但未参与默认链路的服务器

**【现状】** 参数文件中还包含 `route_server`、`docking_server`、`loopback_simulator` 的配置块，但 `nav2.launch.py` 未显式启用相应节点/插件组合；不应视为已实现能力。

来源：`src/my_robot_bringup/config/nav2_params.yaml`、`launch/nav2.launch.py`

## 5. 参数一致性矩阵

| 约束 | 相关取值 | 结论 |
| --- | --- | --- |
| 速度上限 | Gazebo ±1.0/±2.0；MPPI 0.5/1.9；smoother 0.5/2.0；patrol 0.35/0.6 | 实际以 MPPI 与 smoother 的较小值为准；Gazebo 硬限不会先触发 |
| 加速度上限 | Gazebo 线 ±2.0、角 ±4.0；MPPI ax ±3.0、az 3.5；smoother 2.5/3.2 | **【风险】** 三层限制不完全一致，极端指令下可能先被 Gazebo 截断 |
| 机器人半径 | URDF 车身宽 0.30（半宽 0.15）；代价地图 `robot_radius = 0.30` | 代价地图更保守，含安全裕量 |
| 地图分辨率 | SLAM 0.05；保存地图 0.05；代价地图 0.05 | 一致 |
| 雷达量程 | `/scan` 12.0；SLAM 12.0；AMCL 100.0；代价地图 3.0/2.5 | **【风险】** AMCL 配置偏差，见文档 04 |
