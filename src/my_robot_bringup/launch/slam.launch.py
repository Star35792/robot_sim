import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    """SLAM 建图（在线异步模式）。

    slam_toolbox 是 lifecycle 节点，必须使用官方 launch 文件完成
    configure/activate 状态切换，否则不会加载参数、也不会订阅 /scan。

    用法（需先启动 sim.launch.py）:
        ros2 launch my_robot_bringup slam.launch.py

    建完图保存:
        ros2 run nav2_map_server map_saver_cli -f ~/agv_map
    """
    pkg = get_package_share_directory('my_robot_bringup')
    slam_config = os.path.join(pkg, 'config', 'slam_toolbox.yaml')
    slam_launch = os.path.join(
        get_package_share_directory('slam_toolbox'),
        'launch', 'online_async_launch.py')

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch),
        launch_arguments={
            'slam_params_file': slam_config,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items(),
    )

    return LaunchDescription([slam])
