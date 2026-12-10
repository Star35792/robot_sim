import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# 某些虚拟机 / 远程桌面环境的 GLX 无法创建 OpenGL 上下文，
# 使用软件渲染后端可以让 Gazebo 稳定运行（对纯仿真无视觉损失）。
_SOFTWARE_GL_ENV = {
    'QT_QUICK_BACKEND': 'software',
    'QT_XCB_GL_INTEGRATION': 'none',
    'LIBGL_ALWAYS_SOFTWARE': '1',
}


def _launch_gazebo(context):
    """根据 gui 参数动态生成 Gazebo 进程，并显式注入渲染环境变量。

    不使用 ros_gz_sim 自带的 gz_sim.launch.py，是因为它的 shell=True 启动
    方式在某些机器上不会把额外环境变量可靠地传给 Gazebo 子进程。
    """
    # 在 launch 执行进程内设置，确保 ExecuteProcess 创建的子进程继承
    for key, value in _SOFTWARE_GL_ENV.items():
        os.environ[key] = value

    desc_pkg = get_package_share_directory('my_robot_description')
    world_file = os.path.join(desc_pkg, 'worlds', 'sim_world.sdf')
    gui_value = LaunchConfiguration('gui').perform(context).lower()

    gz_bin = shutil.which('gz')
    if not gz_bin:
        # source /opt/ros/jazzy/setup.bash 后应该能找到 gz
        gz_bin = '/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz'

    cmd = [gz_bin, 'sim', '-r', world_file]
    if gui_value in ('false', '0', 'no'):
        cmd.append('-s')  # 无头模式：只运行物理服务端
    cmd += ['--force-version', '8']

    env = dict(_SOFTWARE_GL_ENV)
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.environ.get('LD_LIBRARY_PATH', '')
    env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join([
        os.path.join(desc_pkg, 'worlds'),
        os.path.join(desc_pkg, 'models'),
    ])

    return [ExecuteProcess(
        cmd=cmd,
        name='gazebo',
        output='screen',
        additional_env=env,
        on_exit=[Shutdown()],
    )]


def generate_launch_description():

    desc_pkg = get_package_share_directory('my_robot_description')

    world_file = os.path.join(desc_pkg, 'worlds', 'sim_world.sdf')
    model_file = os.path.join(desc_pkg, 'models', 'my_robot', 'model.sdf')
    xacro_file = os.path.join(desc_pkg, 'urdf', 'my_robot.urdf.xacro')

    # ---------- 启动参数 ----------
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    rviz_arg = LaunchConfiguration('rviz', default='false')
    teleop_arg = LaunchConfiguration('teleop', default='false')
    gui_arg = LaunchConfiguration('gui', default='true')
    # 单源 spawn 位姿：Gazebo 实体与 fake_lidar 的 odom->world 变换共用
    spawn_x = LaunchConfiguration('spawn_x', default='-2.0')
    spawn_y = LaunchConfiguration('spawn_y', default='-2.0')
    spawn_z = LaunchConfiguration('spawn_z', default='0.05')
    spawn_yaw = LaunchConfiguration('spawn_yaw', default='0.0')

    # URDF 里有冒号等字符会被当成 YAML 解析，必须显式声明为 str
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str)

    # ---------- 1. Gazebo 仿真器 ----------
    gz_sim = OpaqueFunction(function=_launch_gazebo)

    # ---------- 2. robot_state_publisher ----------
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
    )

    # ---------- 3. 把机器人放进 Gazebo ----------
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_my_robot',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'my_robot',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', spawn_z,
            '-Y', spawn_yaw,
        ],
    )

    # ---------- 4. 射线投射式激光雷达 ----------
    # 本机 OpenGL 不可用，用世界几何生成的 /scan 替代渲染型激光雷达
    fake_lidar = Node(
        package='my_robot_bringup',
        executable='fake_lidar.py',
        name='fake_lidar',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'spawn_x': spawn_x,
            'spawn_y': spawn_y,
            'spawn_yaw': spawn_yaw,
        }],
    )

    # ---------- 5. ROS <-> Gazebo 话题桥接 ----------
    # 方向符号: [ = Gazebo->ROS   ] = ROS->Gazebo
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
    )

    # ---------- 5. 可选: RViz ----------
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz_arg),
    )

    # ---------- 6. 可选: 键盘遥控 ----------
    teleop = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        prefix='xterm -e',
        condition=IfCondition(teleop_arg),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='使用仿真时钟'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='是否启动 RViz'),
        DeclareLaunchArgument('teleop', default_value='false',
                              description='是否启动键盘遥控'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='是否显示 Gazebo 图形界面'),
        DeclareLaunchArgument('spawn_x', default_value='-2.0',
                              description='机器人 spawn 世界坐标 X（fake_lidar/patrol 需一致）'),
        DeclareLaunchArgument('spawn_y', default_value='-2.0',
                              description='机器人 spawn 世界坐标 Y（fake_lidar/patrol 需一致）'),
        DeclareLaunchArgument('spawn_z', default_value='0.05',
                              description='机器人 spawn 世界坐标 Z'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0',
                              description='机器人 spawn 世界航向角（弧度）'),

        gz_sim,
        robot_state_publisher,
        spawn_robot,
        fake_lidar,
        bridge,
        rviz,
        teleop,
    ])
