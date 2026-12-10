import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    """
    Nav2 自主导航（配合 SLAM 使用，不含 map_server/amcl）。

    用法:
        1) 终端1: ros2 launch my_robot_bringup sim.launch.py
        2) 终端2: ros2 launch my_robot_bringup slam.launch.py
        3) 终端3: ros2 launch my_robot_bringup nav2.launch.py
        4) 在 RViz 里用 "2D Nav Goal" 下发目标点

    注意: 导航依赖 slam_toolbox 提供的 map -> odom TF，
          所以必须先启动 SLAM（或用 map_server + AMCL 加载已保存的地图）。
    """
    pkg = get_package_share_directory('my_robot_bringup')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    nav2_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={
            'params_file': nav2_params,
            'use_sim_time': 'true',
            'autostart': 'true',
            # 注意: 官方 launch 内部用 PythonExpression(['not ', use_composition])
            # 做 Python 求值，这里必须传首字母大写的 'False'，传小写 'false' 会
            # 报 NameError: name 'false' is not defined
            'use_composition': 'False',
        }.items(),
    )

    return LaunchDescription([
        nav2,
    ])
