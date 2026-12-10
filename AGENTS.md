# AGENTS.md

本文件是 `robot_sim` 项目的 **AI 协作规则入口**，供各类 AI 编码助手（CodeBuddy / WorkBuddy、Codex、Claude Code、Cursor 等）在本仓库工作时遵循。人类协作者同样适用。

## 1. 项目定位

ROS 2 Jazzy + Gazebo Sim 8 + Nav2 + SLAM Toolbox 的差速驱动 AGV 仿真工程，覆盖仿真、建图、定位、导航四阶段。

**规格文档在 [`docs/spec/`](docs/spec/README.md)，按 1.1 的路由按需读取。**

### 1.1 渐进披露：按需读取

本文件是唯一常驻上下文（硬上限 8000 字符，超出会被静默截断）。细节分三层披露，**只在命中任务时读对应分册，不要通读 `docs/spec/`**：

| 层 | 内容 | 何时读 |
| --- | --- | --- |
| L1 | 本文件 `AGENTS.md` | 始终（会话首轮自动注入） |
| L2 | `docs/spec/README.md` 索引 | 不确定该读哪个分册时 |
| L3 | `docs/spec/0X-*.md` 分册 | 命中下表任务类型时 |

| 你要做的事 | 读这个分册 |
| --- | --- |
| 改机器人尺寸、轮系、URDF/SDF、场地与障碍物、`fake_lidar` 几何、巡航路点、地图 | `03-robot-world-spec.md` |
| 改话题、坐标系、消息类型、桥接、RViz 显示 | `04-interface-spec.md` |
| 改 SLAM / AMCL / Nav2 参数，或选择建图/定位模式 | `05-navigation-spec.md` |
| 改启动流程、构建、排障、验收，评估变更影响 | `06-build-run-acceptance-spec.md` |
| 改 AI 规则本身，或排查规则未生效 | `07-ai-collaboration-spec.md` |
| 了解项目范围、约束、术语、节点与 TF 架构 | `01-project-spec.md`、`02-architecture-spec.md` |

每个分册顶部的 `read_when` 声明了触发条件，据此判断是否展开；未命中就不要读，避免上下文膨胀。

## 2. 事实来源优先级

1. 源码与配置（`src/**`）—— 最高权威；
2. `docs/spec/` 规格文档；
3. `README.md` 使用说明。

发现文档与代码不一致时：**以代码为准**，修正文档，并在对应文档的「风险」章节登记该偏差。

## 3. 目录职责

| 路径 | 职责 |
| --- | --- |
| `src/my_robot_description/{urdf,models,worlds}` | 机器人 URDF、原生 SDF 模型、仿真世界 |
| `src/my_robot_bringup/{launch,config,scripts,maps,rviz}` | 启动文件、参数、节点脚本、地图、RViz 配置 |
| `docs/spec/` | as-built 规格文档（改动行为后需同步） |
| `build/ install/ log/` | colcon 产物，**禁止提交** |

## 4. 高频陷阱（改代码必须遵守）

1. **改世界障碍物几何** → 必须同步 `scripts/fake_lidar.py` 的 `BOXES` / `CIRCLES`，否则 `/scan` 与物理世界不一致。
2. **改车轮半径 / 轮距** → `urdf/my_robot.urdf.xacro`、`models/my_robot/model.sdf`、`DiffDrive` 插件参数三处同步。
3. **SLAM 与 AMCL 互斥** → `slam.launch.py` 与 `localization.launch.py` 都发布 `map → odom`，不可同时启动。
4. **`use_composition` 必须传 `'False'`**（首字母大写），否则官方 launch 内部 `PythonExpression` 会报 `NameError`。
5. **`/scan` 由 `fake_lidar.py` 提供**（本机 OpenGL 不可用，`gpu_lidar` 不工作）→ 不要新增第二个 `/scan` 发布者。
6. **所有节点 `use_sim_time = true`** → 不要改成系统时钟，否则 TF 时间戳对不上。
7. **`patrol.py` 直接发布 `/cmd_vel`**，绕过 Nav2 安全链路 → 不要与 Nav2 导航同时运行。
8. **速度/加速度限制分四层**（DiffDrive、MPPI、velocity_smoother、patrol）→ 改一处要检查其余三层。
9. **正式地图在 `src/my_robot_bringup/maps/`**；仓库根目录的 `agv_map.*` 是旧副本（已被 `.gitignore` 排除）。
10. **`/odom` 原点在机器人 spawn 点，不是 Gazebo world 原点** → `fake_lidar.py` / `patrol.py` 已用 `spawn_x/spawn_y/spawn_yaw` 做 odom→world 变换；改出生点必须通过 `sim.launch.py` 的 `spawn_*` 参数，单独运行 patrol 时传同名 ROS 参数。SLAM map 以机器人起点为原点，AMCL 初始位姿用 map 坐标（默认 `(0,0)`）。

## 5. 构建与验证

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

常用验证：`ros2 node list`、`ros2 topic hz /odom`、`ros2 topic hz /scan`、`ros2 run tf2_tools view_frames`。
验收判据见 `docs/spec/06-build-run-acceptance-spec.md`。

## 6. 文档与代码约定

- 文档正文用中文；代码标识符、命令、提交信息用英文。
- 配置与代码中的引号一律用 ASCII 直引号（`"` `'`）。
- 规格文档使用【规格】【现状】【约束】【风险】【建议】标签，并尽量标注来源文件。
- 新增或删除规格分册时，同步更新 `docs/spec/README.md` 索引。
- 行为变更（参数、话题、几何、启动方式）必须回写对应规格文档。

## 7. Git 约定

- 主分支 `main`；提交信息用英文祈使句，例如 `Add as-built spec docs under docs/spec`。
- 不提交 `build/`、`install/`、`log/`、`frames_*.gv/pdf`、`.workbuddy/`。
- **推送由用户手动执行**（当前连接器对该仓库无写权限），AI 只负责本地提交并说明状态。

## 8. 不要做的事

- 不要删除或覆盖 `.workbuddy/memory/` 下的记忆文件（只追加）。
- 不要在未确认的情况下重构 `nav2_params.yaml` 的插件结构（`plugins` / `critics` 列表）。
- 不要为了「清理」而删除地图、配置或未跟踪的源码文件。
- 不要在本仓库引入需要联网下载的 Gazebo Fuel 模型（世界必须离线可用）。

## 9. 规则维护

本文件是**唯一 AI 规则入口**，请勿另建 `CODEBUDDY.md`、`CLAUDE.md`、`.cursorrules` 等副本。
规则条目的完整说明、加载机制与验证方法见 [`docs/spec/07-ai-collaboration-spec.md`](docs/spec/07-ai-collaboration-spec.md)。
